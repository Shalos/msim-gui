#include "pack.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <system_error>

#include "mse/core/checksum.h"

namespace mse
{
    namespace
    {
        constexpr std::array<uint8_t, 8> PackMagic = {'M', 'S', 'I', 'M', 'P', 'A', 'K', 0};
        constexpr std::array<uint8_t, 8> TrailerMagic = {'M', 'S', 'I', 'M', 'E', 'X', 'E', 0};
        constexpr uint32_t TrailerVersion = 1;
        // Entries are read, checked and hashed in pieces of this size, so that neither needs the entry in memory.
        constexpr uint64_t ChunkBytes = 1024ull * 1024;

        void put16(std::vector<uint8_t>& data, uint16_t value)
        {
            data.push_back(static_cast<uint8_t>(value));
            data.push_back(static_cast<uint8_t>(value >> 8));
        }

        void put32(std::vector<uint8_t>& data, uint32_t value)
        {
            for(uint32_t i = 0; i < 4; ++i)
            {
                data.push_back(static_cast<uint8_t>(value >> (8 * i)));
            }
        }

        void put64(std::vector<uint8_t>& data, uint64_t value)
        {
            for(uint32_t i = 0; i < 8; ++i)
            {
                data.push_back(static_cast<uint8_t>(value >> (8 * i)));
            }
        }

        uint16_t get16(const uint8_t* data)
        {
            return static_cast<uint16_t>(data[0] | (data[1] << 8));
        }

        uint32_t get32(const uint8_t* data)
        {
            return static_cast<uint32_t>(data[0]) | (static_cast<uint32_t>(data[1]) << 8) | (static_cast<uint32_t>(data[2]) << 16) | (static_cast<uint32_t>(data[3]) << 24);
        }

        uint64_t get64(const uint8_t* data)
        {
            return static_cast<uint64_t>(get32(data)) | (static_cast<uint64_t>(get32(data + 4)) << 32);
        }

        // A name as a pack holds it: in normalized form, relative, at most MaxPackNameBytes long.
        bool isPackName(std::string_view name)
        {
            //a name that ends with a separator names a directory; one that starts with it is absolute, which no
            //file of a project is in a pack (docs/pack-format.md)
            if(name.empty() || name.size() > MaxPackNameBytes || name.back() == '/' || name.front() == '/' || name.find('\\') != std::string_view::npos)
            {
                return false;
            }
            // Reject Windows drive-letter paths ("C:/...", "C:...") on every platform.
            if(name.size() >= 2 && name[1] == ':' && ((name[0] >= 'A' && name[0] <= 'Z') || (name[0] >= 'a' && name[0] <= 'z')))
            {
                return false;
            }
            const std::optional<std::string> normalized = normalizeFileName(name);
            return normalized.has_value() && *normalized == name;
        }

        // The size of a file, or false.
        bool getFileSize(std::ifstream& stream, uint64_t& size)
        {
            stream.clear();
            stream.seekg(0, std::ios::end);
            const std::streamoff end = stream.tellg();
            if(!stream.good() || end < 0)
            {
                return false;
            }
            size = static_cast<uint64_t>(end);
            return true;
        }

        bool readAt(std::ifstream& stream, uint64_t offset, uint8_t* data, uint64_t size)
        {
            stream.clear();
            stream.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
            if(!stream.good())
            {
                return false;
            }
            if(size == 0)
            {
                return true;
            }
            stream.read(reinterpret_cast<char*>(data), static_cast<std::streamsize>(size));  // bytes as characters
            return stream.good() && static_cast<uint64_t>(stream.gcount()) == size;
        }

        // Where a PE32 or PE32+ executable ends by its own headers (max PointerToRawData + SizeOfRawData across
        // sections, plus the Security / Certificate directory if present and within file bounds), or 0 if invalid.
        uint64_t getPeProgramEnd(std::ifstream& stream, uint64_t fileSize, const std::array<uint8_t, 64>& dosHeader)
        {
            const uint64_t peOffset = get32(dosHeader.data() + 0x3c);
            if(peOffset < dosHeader.size() || peOffset > MaxPackBytes || peOffset > fileSize || fileSize - peOffset < 24)
            {
                return 0;
            }
            std::array<uint8_t, 24> coffHeader{};
            if(!readAt(stream, peOffset, coffHeader.data(), coffHeader.size()))
            {
                return 0;
            }
            if(coffHeader[0] != 'P' || coffHeader[1] != 'E' || coffHeader[2] != 0 || coffHeader[3] != 0)
            {
                return 0;
            }
            const uint16_t sectionCount = get16(coffHeader.data() + 6);
            const uint16_t optionalHeaderSize = get16(coffHeader.data() + 20);
            const uint64_t optionalHeaderOffset = peOffset + 24;
            if(sectionCount == 0 || optionalHeaderSize < 2 || optionalHeaderSize > fileSize - optionalHeaderOffset)
            {
                return 0;
            }
            // PE32 (0x10B): 96-byte fixed optional header, Security directory (index 4) at [128..136).
            // PE32+ (0x20B): 112-byte fixed optional header, Security directory (index 4) at [144..152).
            std::array<uint8_t, 152> optionalHead{};
            const uint64_t optionalRead = std::min<uint64_t>(optionalHeaderSize, optionalHead.size());
            if(!readAt(stream, optionalHeaderOffset, optionalHead.data(), optionalRead))
            {
                return 0;
            }
            const uint16_t magic = get16(optionalHead.data());
            uint64_t dataDirectoryOffset = 0;
            if(magic == 0x10bu)
            {
                dataDirectoryOffset = 96;
            }
            else if(magic == 0x20bu)
            {
                dataDirectoryOffset = 112;
            }
            else
            {
                return 0;
            }
            if(optionalHeaderSize < dataDirectoryOffset)
            {
                return 0;
            }
            const uint64_t sectionTableOffset = optionalHeaderOffset + optionalHeaderSize;
            const uint64_t sectionTableBytes = static_cast<uint64_t>(sectionCount) * 40;
            if(sectionTableOffset > fileSize || sectionTableBytes > fileSize - sectionTableOffset)
            {
                return 0;
            }
            uint64_t programEnd = sectionTableOffset + sectionTableBytes;
            std::array<uint8_t, 40> section{};
            for(uint32_t i = 0; i < sectionCount; ++i)
            {
                if(!readAt(stream, sectionTableOffset + static_cast<uint64_t>(i) * 40, section.data(), section.size()))
                {
                    return 0;
                }
                const uint64_t rawSize = get32(section.data() + 16);
                const uint64_t rawOffset = get32(section.data() + 20);
                if(rawOffset > 0 && rawSize > 0)
                {
                    programEnd = std::max(programEnd, rawOffset + rawSize);
                }
            }
            const uint32_t numberOfRvaAndSizes = get32(optionalHead.data() + dataDirectoryOffset - 4);
            const uint64_t securityEntryOffset = dataDirectoryOffset + 4 * 8;
            if(numberOfRvaAndSizes > 4 && optionalHeaderSize >= securityEntryOffset + 8)
            {
                const uint64_t certOffset = get32(optionalHead.data() + securityEntryOffset);
                const uint64_t certSize = get32(optionalHead.data() + securityEntryOffset + 4);
                if(certOffset != 0 && certSize != 0 && certOffset <= fileSize && certSize <= fileSize - certOffset)
                {
                    programEnd = std::max(programEnd, certOffset + certSize);
                }
            }
            return programEnd <= MaxPackBytes ? programEnd : 0;
        }
    }

    std::span<const PackEntryKind> getPackEntryKinds()
    {
        // in the order of the enumeration: an entry's kind byte is an index into this table
        static constexpr PackEntryKind Kinds[] = {PackEntryKind::FILE, PackEntryKind::SCENE, PackEntryKind::INFO, PackEntryKind::NOTICES};
        return Kinds;
    }

    std::string_view getPackEntryKindName(PackEntryKind kind)
    {
        switch(kind)
        {
        case PackEntryKind::FILE:
            return "file";
        case PackEntryKind::SCENE:
            return "scene";
        case PackEntryKind::INFO:
            return "info";
        case PackEntryKind::NOTICES:
            return "notices";
        }
        return "file";
    }

    std::string_view getPackErrorName(PackError error)
    {
        switch(error)
        {
        case PackError::NONE:
            return "none";
        case PackError::MISSING:
            return "missing";
        case PackError::TRUNCATED:
            return "truncated";
        case PackError::NOT_A_PACK:
            return "not_a_pack";
        case PackError::VERSION:
            return "version";
        case PackError::CORRUPT:
            return "corrupt";
        case PackError::LIMIT:
            return "limit";
        case PackError::IO:
            return "io";
        }
        return "none";
    }

    bool buildPack(std::vector<PackEntryData> entries, std::vector<uint8_t>& pack, std::string& error)
    {
        pack.clear();
        if(entries.size() > MaxPackEntries)
        {
            error = "a pack holds at most " + std::to_string(MaxPackEntries) + " entries; " + std::to_string(entries.size()) + " were given";
            return false;
        }
        std::sort(entries.begin(), entries.end(), [](const PackEntryData& a, const PackEntryData& b)
                  {
                      return a.Name < b.Name;
                  });
        uint64_t indexBytes = 0;
        uint64_t dataBytes = 0;
        for(uint32_t i = 0; i < entries.size(); ++i)
        {
            const PackEntryData& entry = entries[i];
            if(!isPackName(entry.Name))
            {
                error = "'" + entry.Name.substr(0, 200) + "' is not a name a pack can hold (a normalized path of at most " + std::to_string(MaxPackNameBytes) + " bytes without control characters)";
                return false;
            }
            if(i > 0 && entries[i - 1].Name == entry.Name)
            {
                error = "the entry '" + entry.Name + "' was given twice";
                return false;
            }
            if(entry.Data.size() > MaxPackEntryBytes)
            {
                error = "the entry '" + entry.Name + "' is larger than " + std::to_string(MaxPackEntryBytes) + " bytes";
                return false;
            }
            indexBytes += PackRecordFixedBytes + entry.Name.size();
            dataBytes += entry.Data.size();
        }
        if(indexBytes > MaxPackIndexBytes)
        {
            error = "the index of the pack would be larger than " + std::to_string(MaxPackIndexBytes) + " bytes";
            return false;
        }
        const uint64_t packBytes = PackHeaderBytes + indexBytes + dataBytes;
        if(packBytes > MaxPackBytes)
        {
            error = "the pack would be larger than " + std::to_string(MaxPackBytes) + " bytes";
            return false;
        }

        std::vector<uint8_t> index;
        index.reserve(indexBytes);
        uint64_t offset = PackHeaderBytes + indexBytes;
        for(const PackEntryData& entry : entries)
        {
            put16(index, static_cast<uint16_t>(entry.Name.size()));
            index.insert(index.end(), entry.Name.begin(), entry.Name.end());
            index.push_back(static_cast<uint8_t>(entry.Kind));
            //compression: 0, stored
            index.push_back(0);
            put16(index, 0);
            put64(index, offset);
            put64(index, entry.Data.size());
            put32(index, crc32(entry.Data));
            offset += entry.Data.size();
        }

        pack.reserve(packBytes);
        pack.insert(pack.end(), PackMagic.begin(), PackMagic.end());
        put32(pack, PackFormatVersion);
        put32(pack, static_cast<uint32_t>(entries.size()));
        put64(pack, indexBytes);
        put64(pack, packBytes);
        put32(pack, crc32(index));
        put32(pack, crc32(std::span<const uint8_t>(pack.data(), PackHeaderBytes - 4)));
        pack.insert(pack.end(), index.begin(), index.end());
        for(const PackEntryData& entry : entries)
        {
            pack.insert(pack.end(), entry.Data.begin(), entry.Data.end());
        }
        return true;
    }

    struct PackReader::Impl
    {
        std::string Name;
        // One of the two holds the pack: the open file, in which the pack starts at Base, or the bytes.
        mutable std::ifstream Stream;
        std::vector<uint8_t> Memory;
        bool InMemory = false;
        uint64_t Base = 0;
        uint64_t PackSize = 0;
        uint32_t Version = 0;
        std::vector<PackEntry> Entries;

        // `size` bytes from byte `offset` of the pack. False if they cannot be read; the caller has checked that
        // they lie inside the pack.
        bool ReadBytes(uint64_t offset, uint8_t* data, uint64_t size) const
        {
            if(InMemory)
            {
                if(offset > Memory.size() || size > Memory.size() - offset)
                {
                    return false;
                }
                if(size > 0)
                {
                    std::memcpy(data, Memory.data() + offset, size);
                }
                return true;
            }
            return readAt(Stream, Base + offset, data, size);
        }

        // Reads and checks header and index. `available`: the bytes there are from the pack's start (to the end
        // of the file or of the range the trailer names).
        bool Load(uint64_t available, PackError& kind, std::string& error)
        {
            const auto fail = [&](PackError why, std::string what)
            {
                kind = why;
                error = Name + ": " + std::move(what);
                return false;
            };
            std::array<uint8_t, PackHeaderBytes> header{};
            const uint64_t headBytes = std::min<uint64_t>(available, PackHeaderBytes);
            if(!ReadBytes(0, header.data(), headBytes))
            {
                return fail(PackError::IO, "the file cannot be read");
            }
            if(headBytes == 0)
            {
                return fail(PackError::NOT_A_PACK, "not a pack: the file is empty");
            }
            if(std::memcmp(header.data(), PackMagic.data(), std::min<uint64_t>(headBytes, PackMagic.size())) != 0)
            {
                return fail(PackError::NOT_A_PACK, "not a pack: the data does not start with the .msimpak signature");
            }
            if(available < PackHeaderBytes)
            {
                return fail(PackError::TRUNCATED, "the pack is truncated: it ends after " + std::to_string(available) + " bytes, inside its header of " + std::to_string(PackHeaderBytes) + " bytes");
            }
            if(get32(header.data() + 36) != crc32(std::span<const uint8_t>(header.data(), PackHeaderBytes - 4)))
            {
                return fail(PackError::CORRUPT, "the pack is damaged: the checksum of its header is wrong");
            }
            Version = get32(header.data() + 8);
            if(Version > PackFormatVersion)
            {
                return fail(PackError::VERSION, "the pack has format version " + std::to_string(Version) + "; this program reads up to version " + std::to_string(PackFormatVersion));
            }
            if(Version == 0)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: format version 0");
            }
            const uint32_t count = get32(header.data() + 12);
            const uint64_t indexBytes = get64(header.data() + 16);
            PackSize = get64(header.data() + 24);
            const uint32_t indexCrc = get32(header.data() + 32);
            if(count > MaxPackEntries)
            {
                return fail(PackError::LIMIT, "the pack names " + std::to_string(count) + " entries; at most " + std::to_string(MaxPackEntries) + " are read");
            }
            if(indexBytes > MaxPackIndexBytes)
            {
                return fail(PackError::LIMIT, "the index of the pack is " + std::to_string(indexBytes) + " bytes long; at most " + std::to_string(MaxPackIndexBytes) + " are read");
            }
            if(PackSize > MaxPackBytes)
            {
                return fail(PackError::LIMIT, "the pack is " + std::to_string(PackSize) + " bytes long; at most " + std::to_string(MaxPackBytes) + " are read");
            }
            if(PackSize < PackHeaderBytes || indexBytes > PackSize - PackHeaderBytes || static_cast<uint64_t>(count) * (PackRecordFixedBytes + 1) > indexBytes)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: its header names sizes that do not fit each other (" + std::to_string(count) + " entries, an index of " + std::to_string(indexBytes) + " bytes, " + std::to_string(PackSize) + " bytes in all)");
            }
            if(PackSize > available)
            {
                return fail(PackError::TRUNCATED, "the pack is truncated: it ends after " + std::to_string(available) + " of " + std::to_string(PackSize) + " bytes");
            }
            if(PackSize < available)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: " + std::to_string(available - PackSize) + " bytes follow its end");
            }
            //the index: its size is bounded and lies inside the data that is there
            std::vector<uint8_t> index(indexBytes);
            if(!ReadBytes(PackHeaderBytes, index.data(), indexBytes))
            {
                return fail(PackError::IO, "the index of the pack cannot be read");
            }
            if(crc32(index) != indexCrc)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: the checksum of its index is wrong");
            }
            Entries.reserve(count);
            uint64_t position = 0;
            uint64_t expected = PackHeaderBytes + indexBytes;
            for(uint32_t i = 0; i < count; ++i)
            {
                const std::string which = "entry " + std::to_string(i);
                if(indexBytes - position < 2)
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: the index ends inside " + which);
                }
                const uint64_t nameBytes = get16(index.data() + position);
                position += 2;
                if(nameBytes == 0 || nameBytes > MaxPackNameBytes || indexBytes - position < nameBytes + (PackRecordFixedBytes - 2))
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: the index ends inside " + which + ", or its name has no valid length (" + std::to_string(nameBytes) + ")");
                }
                PackEntry entry;
                entry.Name.assign(reinterpret_cast<const char*>(index.data() + position), nameBytes);  // bytes as characters
                position += nameBytes;
                const uint8_t entryKind = index[position];
                const uint8_t compression = index[position + 1];
                const uint16_t reserved = get16(index.data() + position + 2);
                entry.Offset = get64(index.data() + position + 4);
                entry.Size = get64(index.data() + position + 12);
                entry.Crc = get32(index.data() + position + 20);
                position += PackRecordFixedBytes - 2;
                if(!isPackName(entry.Name))
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: the name of " + which + " is not a normalized path");
                }
                if(i > 0 && !(Entries.back().Name < entry.Name))
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: " + which + " ('" + entry.Name + "') is not after the entry before it in the order of names");
                }
                if(static_cast<uint64_t>(entryKind) >= getPackEntryKinds().size() || reserved != 0)
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: " + which + " ('" + entry.Name + "') has a kind or flags this format version does not have");
                }
                if(compression != 0)
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: " + which + " ('" + entry.Name + "') is stored with compression " + std::to_string(compression) + ", which format version " + std::to_string(Version) + " does not have");
                }
                entry.Kind = static_cast<PackEntryKind>(entryKind);
                if(entry.Size > MaxPackEntryBytes)
                {
                    return fail(PackError::LIMIT, "the entry '" + entry.Name + "' is " + std::to_string(entry.Size) + " bytes long; at most " + std::to_string(MaxPackEntryBytes) + " are read");
                }
                //one after the other: none overlaps another, the index or the header, and none leaves the pack
                if(entry.Offset != expected || entry.Size > PackSize - expected)
                {
                    return fail(PackError::CORRUPT, "the pack is damaged: the entry '" + entry.Name + "' (offset " + std::to_string(entry.Offset) + ", " + std::to_string(entry.Size) + " bytes) does not lie where the entry before it ends (" + std::to_string(expected) + ") inside the pack of " + std::to_string(PackSize) + " bytes");
                }
                expected += entry.Size;
                Entries.push_back(std::move(entry));
            }
            if(position != indexBytes)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: " + std::to_string(indexBytes - position) + " bytes of the index belong to no entry");
            }
            if(expected != PackSize)
            {
                return fail(PackError::CORRUPT, "the pack is damaged: its entries end at byte " + std::to_string(expected) + " of " + std::to_string(PackSize));
            }
            kind = PackError::NONE;
            error.clear();
            return true;
        }
    };

    PackReader::PackReader()
        : mImpl(std::make_unique<Impl>())
    {
    }

    PackReader::~PackReader() = default;

    std::shared_ptr<PackReader> PackReader::Open(const std::filesystem::path& file, uint64_t offset, uint64_t size, PackError& kind, std::string& error)
    {
        std::shared_ptr<PackReader> reader(new PackReader());
        Impl& impl = *reader->mImpl;
        impl.Name = file.generic_string();
        std::error_code code;
        const std::filesystem::file_status status = std::filesystem::status(file, code);
        if(code || !std::filesystem::exists(status))
        {
            kind = PackError::MISSING;
            error = impl.Name + ": there is no such file";
            return nullptr;
        }
        if(!std::filesystem::is_regular_file(status))
        {
            kind = PackError::IO;
            error = impl.Name + ": not a file";
            return nullptr;
        }
        impl.Stream.open(file, std::ios::in | std::ios::binary);
        uint64_t fileSize = 0;
        if(!impl.Stream.is_open() || !getFileSize(impl.Stream, fileSize))
        {
            kind = PackError::IO;
            error = impl.Name + ": the file cannot be opened for reading";
            return nullptr;
        }
        uint64_t available = 0;
        if(offset == 0 && size == 0)
        {
            available = fileSize;
        }
        else if(offset > fileSize || size > fileSize - offset)
        {
            kind = PackError::TRUNCATED;
            error = impl.Name + ": the pack is truncated: it is said to be " + std::to_string(size) + " bytes from byte " + std::to_string(offset) + ", and the file has " + std::to_string(fileSize) + " bytes";
            return nullptr;
        }
        else
        {
            available = size;
        }
        impl.Base = offset;
        if(!impl.Load(available, kind, error))
        {
            return nullptr;
        }
        return reader;
    }

    std::shared_ptr<PackReader> PackReader::OpenMemory(std::vector<uint8_t> data, std::string_view name, PackError& kind, std::string& error)
    {
        std::shared_ptr<PackReader> reader(new PackReader());
        Impl& impl = *reader->mImpl;
        impl.Name = std::string(name);
        impl.Memory = std::move(data);
        impl.InMemory = true;
        if(!impl.Load(impl.Memory.size(), kind, error))
        {
            return nullptr;
        }
        return reader;
    }

    std::span<const PackEntry> PackReader::GetEntries() const
    {
        return mImpl->Entries;
    }

    const PackEntry* PackReader::Find(std::string_view name) const
    {
        const auto found = std::lower_bound(mImpl->Entries.begin(), mImpl->Entries.end(), name, [](const PackEntry& entry, std::string_view wanted)
                                            {
                                                return entry.Name < wanted;
                                            });
        return found != mImpl->Entries.end() && found->Name == name ? &*found : nullptr;
    }

    bool PackReader::Read(const PackEntry& entry, uint64_t maxBytes, std::vector<uint8_t>& data, std::string& error) const
    {
        data.clear();
        if(entry.Size > maxBytes)
        {
            error = "the entry '" + entry.Name + "' of " + mImpl->Name + " is larger than " + std::to_string(maxBytes) + " bytes";
            return false;
        }
        //Open has checked that the entry lies inside the pack, and the pack inside the file
        data.resize(entry.Size);
        if(!mImpl->ReadBytes(entry.Offset, data.data(), entry.Size))
        {
            data.clear();
            error = "the entry '" + entry.Name + "' of " + mImpl->Name + " cannot be read";
            return false;
        }
        if(crc32(data) != entry.Crc)
        {
            data.clear();
            error = "the entry '" + entry.Name + "' of " + mImpl->Name + " is damaged: its checksum is wrong";
            return false;
        }
        return true;
    }

    bool PackReader::VerifyAll(std::string& error) const
    {
        uint64_t largest = 0;
        for(const PackEntry& entry : mImpl->Entries)
        {
            largest = std::max(largest, entry.Size);
        }
        std::vector<uint8_t> chunk(std::min(ChunkBytes, largest));
        for(const PackEntry& entry : mImpl->Entries)
        {
            uint32_t crc = crc32Begin();
            //bounded: every round reads at least one byte of the entry
            for(uint64_t done = 0; done < entry.Size;)
            {
                const uint64_t take = std::min<uint64_t>(ChunkBytes, entry.Size - done);
                if(!mImpl->ReadBytes(entry.Offset + done, chunk.data(), take))
                {
                    error = "the entry '" + entry.Name + "' of " + mImpl->Name + " cannot be read";
                    return false;
                }
                crc = crc32Update(crc, std::span<const uint8_t>(chunk.data(), take));
                done += take;
            }
            if(crc32End(crc) != entry.Crc)
            {
                error = "the entry '" + entry.Name + "' of " + mImpl->Name + " is damaged: its checksum is wrong";
                return false;
            }
        }
        return true;
    }

    std::string PackReader::ComputeSha256(std::string& error) const
    {
        Sha256 hash;
        std::vector<uint8_t> chunk(ChunkBytes);
        for(uint64_t done = 0; done < mImpl->PackSize;)
        {
            const uint64_t take = std::min<uint64_t>(ChunkBytes, mImpl->PackSize - done);
            if(!mImpl->ReadBytes(done, chunk.data(), take))
            {
                error = mImpl->Name + ": the pack cannot be read";
                return std::string();
            }
            hash.Update(std::span<const uint8_t>(chunk.data(), take));
            done += take;
        }
        const std::array<uint8_t, 32> digest = hash.Finish();
        return toHex(digest);
    }

    const std::string& PackReader::GetName() const
    {
        return mImpl->Name;
    }

    uint64_t PackReader::GetPackSize() const
    {
        return mImpl->PackSize;
    }

    uint32_t PackReader::GetFormatVersion() const
    {
        return mImpl->Version;
    }

    PackFileSource::PackFileSource(std::shared_ptr<const PackReader> pack)
        : mPack(std::move(pack))
    {
    }

    FileStat PackFileSource::Stat(std::string_view name) const
    {
        FileStat stat;
        const std::optional<std::string> key = normalizeFileName(name);
        const PackEntry* entry = key.has_value() ? mPack->Find(*key) : nullptr;
        if(entry != nullptr)
        {
            stat.Status = FileStatus::OK;
            stat.Size = entry->Size;
            stat.Name = entry->Name;
        }
        return stat;
    }

    std::optional<std::vector<uint8_t>> PackFileSource::Read(std::string_view name, uint64_t maxBytes, std::string& error) const
    {
        const std::optional<std::string> key = normalizeFileName(name);
        const PackEntry* entry = key.has_value() ? mPack->Find(*key) : nullptr;
        if(entry == nullptr)
        {
            error = "the file '" + std::string(name.substr(0, 200)) + "' is not in the pack";
            return std::nullopt;
        }
        std::vector<uint8_t> data;
        if(!mPack->Read(*entry, maxBytes, data, error))
        {
            return std::nullopt;
        }
        return data;
    }

    std::string PackFileSource::Describe() const
    {
        return "the pack '" + mPack->GetName() + "'";
    }

    FileSourceKind PackFileSource::GetKind() const
    {
        return FileSourceKind::PACK;
    }

    const PackReader& PackFileSource::GetPack() const
    {
        return *mPack;
    }

    std::array<uint8_t, PackTrailerBytes> makePackTrailer(uint64_t offset, uint64_t size)
    {
        std::vector<uint8_t> bytes;
        bytes.reserve(PackTrailerBytes);
        put64(bytes, offset);
        put64(bytes, size);
        put32(bytes, TrailerVersion);
        put32(bytes, crc32(std::span<const uint8_t>(bytes.data(), 20)));
        bytes.insert(bytes.end(), TrailerMagic.begin(), TrailerMagic.end());
        std::array<uint8_t, PackTrailerBytes> trailer{};
        std::copy(bytes.begin(), bytes.end(), trailer.begin());
        return trailer;
    }

    TrailerStatus findAppendedPack(const std::filesystem::path& file, uint64_t& offset, uint64_t& size, std::string& error)
    {
        offset = 0;
        size = 0;
        //only a regular file: opening a pipe or a device would wait for a writer, or read without end
        std::error_code code;
        if(!std::filesystem::is_regular_file(file, code))
        {
            error = file.generic_string() + (std::filesystem::exists(file, code) ? ": not a regular file" : ": the file cannot be opened for reading");
            return TrailerStatus::IO;
        }
        std::ifstream stream(file, std::ios::in | std::ios::binary);
        uint64_t fileSize = 0;
        if(!stream.is_open() || !getFileSize(stream, fileSize))
        {
            error = file.generic_string() + ": the file cannot be opened for reading";
            return TrailerStatus::IO;
        }
        if(fileSize < PackTrailerBytes)
        {
            return TrailerStatus::NONE;
        }
        std::array<uint8_t, PackTrailerBytes> trailer{};
        if(!readAt(stream, fileSize - PackTrailerBytes, trailer.data(), PackTrailerBytes))
        {
            error = file.generic_string() + ": the end of the file cannot be read";
            return TrailerStatus::IO;
        }
        if(std::memcmp(trailer.data() + 24, TrailerMagic.data(), TrailerMagic.size()) != 0)
        {
            return TrailerStatus::NONE;
        }
        if(get32(trailer.data() + 20) != crc32(std::span<const uint8_t>(trailer.data(), 20)))
        {
            error = file.generic_string() + ": the trailer that locates the pack is damaged: its checksum is wrong";
            return TrailerStatus::DAMAGED;
        }
        if(get32(trailer.data() + 16) != TrailerVersion)
        {
            error = file.generic_string() + ": the trailer that locates the pack has version " + std::to_string(get32(trailer.data() + 16)) + "; this program reads version " + std::to_string(TrailerVersion);
            return TrailerStatus::DAMAGED;
        }
        const uint64_t packOffset = get64(trailer.data());
        const uint64_t packSize = get64(trailer.data() + 8);
        const uint64_t before = fileSize - PackTrailerBytes;
        if(packOffset > before || packSize != before - packOffset)
        {
            error = file.generic_string() + ": the trailer that locates the pack is damaged: a pack of " + std::to_string(packSize) + " bytes from byte " + std::to_string(packOffset) + " does not end where the trailer starts (" + std::to_string(before) + ")";
            return TrailerStatus::DAMAGED;
        }
        offset = packOffset;
        size = packSize;
        return TrailerStatus::FOUND;
    }

    uint64_t getProgramEnd(const std::filesystem::path& file)
    {
        std::error_code code;
        if(!std::filesystem::is_regular_file(file, code))
        {
            return 0;
        }
        std::ifstream stream(file, std::ios::in | std::ios::binary);
        uint64_t fileSize = 0;
        //the ELF header of a 64-bit file is 64 bytes: e_shoff at 0x28 (8 bytes), e_shentsize at 0x3A and e_shnum
        //at 0x3C (2 bytes each)
        std::array<uint8_t, 64> header{};
        if(!stream.is_open() || !getFileSize(stream, fileSize) || fileSize < header.size() || !readAt(stream, 0, header.data(), header.size()))
        {
            return 0;
        }
        //the ELF signature, the class (2: 64 bits) and the byte order (1: little-endian)
        if(header[0] == 0x7f && header[1] == 'E' && header[2] == 'L' && header[3] == 'F' && header[4] == 2 && header[5] == 1)
        {
            const uint64_t sectionOffset = get64(header.data() + 0x28);
            const uint64_t entrySize = get16(header.data() + 0x3a);
            const uint64_t entryCount = get16(header.data() + 0x3c);
            if(sectionOffset == 0 || sectionOffset > MaxPackBytes)
            {
                return 0;
            }
            return sectionOffset + entrySize * entryCount;
        }
        // PE32 / PE32+ executable (DOS header starts with "MZ")
        if(header[0] == 'M' && header[1] == 'Z')
        {
            return getPeProgramEnd(stream, fileSize, header);
        }
        return 0;
    }
}
