#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/filesource.h"

// The pack ".msimpak": the files of an exported scene in one file - an index of names with offsets, sizes and
// checksums, then the files' bytes. docs/pack-format.md describes it. A pack is a file of its own or the tail of an
// exported program, where a trailer of 32 bytes at the file's end says where it starts.
namespace mse
{
    // The version written. A reader refuses a newer one.
    inline constexpr uint32_t PackFormatVersion = 1;
    inline constexpr uint64_t PackHeaderBytes = 40;
    inline constexpr uint64_t PackTrailerBytes = 32;
    // Bounds a reader checks before it allocates anything, and a writer refuses to exceed.
    // Entries: far more files than a scene has.
    inline constexpr uint32_t MaxPackEntries = 65536;
    // The index: MaxPackEntries records with names of some hundred bytes.
    inline constexpr uint64_t MaxPackIndexBytes = 16ull * 1024 * 1024;
    inline constexpr uint32_t MaxPackNameBytes = 1024;
    // One entry: 4 GiB, above the largest file any reader of the engine accepts (256 MiB).
    inline constexpr uint64_t MaxPackEntryBytes = 4ull * 1024 * 1024 * 1024;
    // The whole pack.
    inline constexpr uint64_t MaxPackBytes = 64ull * 1024 * 1024 * 1024;
    // The fixed part of an index record (everything but the name) in bytes.
    inline constexpr uint64_t PackRecordFixedBytes = 26;

    // The entries a pack always has, and the prefix no other entry may use.
    inline constexpr std::string_view PackReservedPrefix = ".msimpak/";
    inline constexpr std::string_view PackSceneName = ".msimpak/scene.msimb";
    inline constexpr std::string_view PackInfoName = ".msimpak/info.json";
    inline constexpr std::string_view PackNoticesName = ".msimpak/notices.txt";

    // What an entry is. Informational: a reader finds entries by name.
    enum class PackEntryKind : uint8_t
    {
        // a file of the project: an asset, a script
        FILE,
        // the compiled model
        SCENE,
        // the pack's description (JSON)
        INFO,
        // the third-party notices
        NOTICES
    };

    // Every kind, in the order of the enumeration: a reader refuses a kind byte that is no index of this table.
    std::span<const PackEntryKind> getPackEntryKinds();
    // "file", "scene", "info", "notices"
    std::string_view getPackEntryKindName(PackEntryKind kind);

    struct PackEntryData
    {
        std::string Name;
        PackEntryKind Kind = PackEntryKind::FILE;
        std::vector<uint8_t> Data;
    };

    // The pack of these entries as bytes: the same entries give the same bytes, in whatever order they are given
    // (they are written sorted by name; there is no time stamp and no padding). Returns false with `error` for a
    // name that is not in normalized form (normalizeFileName) or longer than MaxPackNameBytes, a name given
    // twice, or more entries or bytes than the bounds above.
    bool buildPack(std::vector<PackEntryData> entries, std::vector<uint8_t>& pack, std::string& error);

    struct PackEntry
    {
        std::string Name;
        PackEntryKind Kind = PackEntryKind::FILE;
        // From the pack's first byte.
        uint64_t Offset = 0;
        uint64_t Size = 0;
        uint32_t Crc = 0;
    };

    // Why a pack was refused. The exported program's exit status follows it (docs/pack-format.md).
    enum class PackError : uint8_t
    {
        NONE,
        // there is no such file
        MISSING,
        // the file ends before the pack does
        TRUNCATED,
        // the data does not start with the pack's signature
        NOT_A_PACK,
        // a newer format version
        VERSION,
        // a checksum or the structure is wrong: the file is damaged
        CORRUPT,
        // a count or a size beyond the bounds
        LIMIT,
        // the file cannot be read
        IO
    };

    // "none", "missing", "truncated", "not_a_pack", "version", "corrupt", "limit", "io"
    std::string_view getPackErrorName(PackError error);

    // A pack that is open for reading. Open reads and checks the header and the index only - both checksums, every
    // count and size against the bounds and against the file before anything is allocated, and that the entries
    // lie one after the other from the index to the pack's end, so that none overlaps another or leaves the pack.
    // An entry's bytes are read from the file when asked for, and checked against its checksum then.
    // Not thread safe: one reader is used from one thread.
    class PackReader
    {
        public:
        // The pack that starts at byte `offset` of the file and is `size` bytes long; 0 and 0: the whole file is
        // the pack. nullptr with `kind` and `error` (one line that names the file and what is wrong) otherwise.
        static std::shared_ptr<PackReader> Open(const std::filesystem::path& file, uint64_t offset, uint64_t size, PackError& kind, std::string& error);
        // The same for a pack held in memory; `name` stands for the file in messages.
        static std::shared_ptr<PackReader> OpenMemory(std::vector<uint8_t> data, std::string_view name, PackError& kind, std::string& error);
        ~PackReader();
        PackReader(const PackReader&) = delete;
        PackReader& operator=(const PackReader&) = delete;

        // Sorted by name.
        std::span<const PackEntry> GetEntries() const;
        // nullptr if there is no entry of that name (the name is compared as given: normalize it first).
        const PackEntry* Find(std::string_view name) const;
        // The entry's bytes. False with `error` if the entry is larger than `maxBytes`, cannot be read, or does not
        // have its checksum.
        bool Read(const PackEntry& entry, uint64_t maxBytes, std::vector<uint8_t>& data, std::string& error) const;
        // Reads every entry in pieces of at most 1 MiB and compares its checksum. False with the first that fails.
        bool VerifyAll(std::string& error) const;
        // SHA-256 of the pack's bytes as 64 hexadecimal digits; empty with `error` if the file cannot be read.
        std::string ComputeSha256(std::string& error) const;

        // What the pack was opened from, for messages.
        const std::string& GetName() const;
        uint64_t GetPackSize() const;
        uint32_t GetFormatVersion() const;

        private:
        struct Impl;
        PackReader();

        std::unique_ptr<Impl> mImpl;
    };

    // The files of a pack as a file source. A name is looked up in normalized form.
    class PackFileSource : public FileSource
    {
        public:
        explicit PackFileSource(std::shared_ptr<const PackReader> pack);

        FileSourceKind GetKind() const override;
        FileStat Stat(std::string_view name) const override;
        std::optional<std::vector<uint8_t>> Read(std::string_view name, uint64_t maxBytes, std::string& error) const override;
        std::string Describe() const override;

        const PackReader& GetPack() const;

        private:
        std::shared_ptr<const PackReader> mPack;
    };

    // --- a pack at the end of a program ---

    // The 32 bytes that end an exported program: where its pack starts and how long it is.
    std::array<uint8_t, PackTrailerBytes> makePackTrailer(uint64_t offset, uint64_t size);

    enum class TrailerStatus : uint8_t
    {
        // the file does not end with a trailer: a program without a pack, or any other file
        NONE,
        // offset and size are set
        FOUND,
        // the file ends with the trailer's signature, but its checksum, its version or its numbers are wrong
        DAMAGED,
        // the file cannot be read
        IO
    };

    // Looks for the trailer at the end of a file. `error` is set for DAMAGED and IO.
    TrailerStatus findAppendedPack(const std::filesystem::path& file, uint64_t& offset, uint64_t& size, std::string& error);

    // Where an ELF or PE32/PE32+ program file ends by its own headers (the end of an ELF file's section header table,
    // or the end of a PE file's sections and optional certificate table), so that bytes after it can be told from the
    // program: 0 if the file is neither a 64-bit little-endian ELF file nor a valid PE32/PE32+ file, or cannot be read.
    // A program whose file is longer than this and has no trailer lost the end of what was appended to it.
    uint64_t getProgramEnd(const std::filesystem::path& file);
}
