#include "filesource.h"

#include <algorithm>
#include <fstream>
#include <system_error>

namespace mse
{
    std::optional<std::string> normalizeFileName(std::string_view name)
    {
        if(name.empty())
        {
            return std::nullopt;
        }
        for(char c : name)
        {
            if(static_cast<uint8_t>(c) < 0x20)
            {
                return std::nullopt;
            }
        }
        std::string normalized = std::filesystem::path(name).lexically_normal().generic_string();
        if(normalized.empty() || normalized == ".")
        {
            return std::nullopt;
        }
        return normalized;
    }

    std::span<const FileSourceKind> getFileSourceKinds()
    {
        static constexpr FileSourceKind Kinds[] = {FileSourceKind::DIRECTORY, FileSourceKind::PACK, FileSourceKind::RECORDING};
        return Kinds;
    }

    std::string_view getFileSourceKindName(FileSourceKind kind)
    {
        switch(kind)
        {
        case FileSourceKind::DIRECTORY:
            return "directory";
        case FileSourceKind::PACK:
            return "pack";
        case FileSourceKind::RECORDING:
            return "recording";
        }
        return "directory";
    }

    bool FileSource::IsPack() const
    {
        return GetKind() == FileSourceKind::PACK;
    }

    FileSourceKind DirectoryFileSource::GetKind() const
    {
        return FileSourceKind::DIRECTORY;
    }

    FileSourceKind RecordingFileSource::GetKind() const
    {
        return FileSourceKind::RECORDING;
    }

    bool isPathInside(const std::filesystem::path& path, const std::filesystem::path& directory)
    {
        std::error_code code;
        const std::filesystem::path absolute = std::filesystem::absolute(path, code);
        if(code)
        {
            return false;
        }
        //".." after a part that does not exist: refused (see the header)
        std::filesystem::path prefix;
        bool missing = false;
        for(const std::filesystem::path& part : absolute)
        {
            if(missing && part == "..")
            {
                return false;
            }
            prefix /= part;
            missing = missing || !std::filesystem::exists(std::filesystem::symlink_status(prefix, code));
        }
        //links are resolved as far as the path exists; what does not exist yet is taken as written
        const std::filesystem::path resolved = std::filesystem::weakly_canonical(absolute, code);
        if(code)
        {
            return false;
        }
        std::filesystem::path::const_iterator at = resolved.begin();
        for(const std::filesystem::path& expected : directory)
        {
            if(at == resolved.end() || *at != expected)
            {
                return false;
            }
            ++at;
        }
        return true;
    }

    DirectoryFileSource::DirectoryFileSource(const std::filesystem::path& root, bool confined, const std::filesystem::path& fence)
        : mRoot(root), mFence(fence), mConfined(confined)
    {
        if(mConfined)
        {
            std::error_code code;
            mRoot = std::filesystem::canonical(root, code);
            if(code || !std::filesystem::is_directory(mRoot, code))
            {
                mRoot = root;
                mValid = false;
            }
        }
    }

    const std::filesystem::path& DirectoryFileSource::GetRoot() const
    {
        return mRoot;
    }

    bool DirectoryFileSource::IsConfined() const
    {
        return mConfined;
    }

    bool DirectoryFileSource::IsValid() const
    {
        return mValid;
    }

    std::string DirectoryFileSource::Describe() const
    {
        return "the directory '" + mRoot.generic_string() + "'";
    }

    bool DirectoryFileSource::Resolve(std::string_view name, std::filesystem::path& file, FileStat& stat) const
    {
        stat = FileStat();
        if(name.empty() || !mValid)
        {
            stat.Status = FileStatus::MISSING;
            return false;
        }
        std::error_code code;
        if(mConfined)
        {
            file = std::filesystem::weakly_canonical(mRoot / std::filesystem::path(name), code);
            if(code)
            {
                stat.Status = FileStatus::UNREADABLE;
                stat.Detail = code.message();
                return false;
            }
            //inside the root: its components are the first components of the file's path
            const auto ends = std::mismatch(mRoot.begin(), mRoot.end(), file.begin(), file.end());
            if(ends.first != mRoot.end() || ends.second == file.end())
            {
                stat.Status = FileStatus::OUTSIDE;
                return false;
            }
        }
        else
        {
            const std::filesystem::path relative(name);
            file = relative.is_absolute() ? relative : mRoot / relative;
        }
        if(!mFence.empty() && !isPathInside(file, mFence))
        {
            stat.Status = FileStatus::OUTSIDE;
            return false;
        }
        const std::filesystem::file_status status = std::filesystem::status(file, code);
        if(code || !std::filesystem::exists(status))
        {
            stat.Status = FileStatus::MISSING;
            return false;
        }
        if(!std::filesystem::is_regular_file(status))
        {
            stat.Status = FileStatus::NOT_A_FILE;
            return false;
        }
        stat.Size = std::filesystem::file_size(file, code);
        if(code)
        {
            stat.Status = FileStatus::UNREADABLE;
            stat.Detail = code.message();
            return false;
        }
        stat.Status = FileStatus::OK;
        stat.Name = mConfined ? file.lexically_relative(mRoot).generic_string() : normalizeFileName(name).value_or(std::string(name));
        return true;
    }

    FileStat DirectoryFileSource::Stat(std::string_view name) const
    {
        std::filesystem::path file;
        FileStat stat;
        Resolve(name, file, stat);
        return stat;
    }

    std::optional<std::vector<uint8_t>> DirectoryFileSource::Read(std::string_view name, uint64_t maxBytes, std::string& error) const
    {
        std::filesystem::path file;
        FileStat stat;
        if(!Resolve(name, file, stat))
        {
            switch(stat.Status)
            {
            case FileStatus::OUTSIDE:
                error = "'" + std::string(name) + "' is outside " + (mFence.empty() ? Describe() : "the sandbox directory '" + mFence.generic_string() + "'");
                break;
            case FileStatus::NOT_A_FILE:
                error = "'" + std::string(name) + "' is not a file";
                break;
            case FileStatus::UNREADABLE:
                error = "'" + std::string(name) + "' cannot be read: " + stat.Detail;
                break;
            default:
                error = "the file '" + std::string(name) + "' does not exist";
                break;
            }
            return std::nullopt;
        }
        if(stat.Size > maxBytes)
        {
            error = "the file '" + std::string(name) + "' is larger than " + std::to_string(maxBytes) + " bytes";
            return std::nullopt;
        }
        std::ifstream stream(file, std::ios::in | std::ios::binary);
        std::vector<uint8_t> data(stat.Size);
        bool ok = stream.is_open();
        if(ok && stat.Size > 0)
        {
            stream.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(stat.Size));  // bytes as characters
            ok = stream.good() && static_cast<uint64_t>(stream.gcount()) == stat.Size;
        }
        if(!ok)
        {
            error = "the file '" + std::string(name) + "' cannot be read";
            return std::nullopt;
        }
        return data;
    }

    RecordingFileSource::RecordingFileSource(std::shared_ptr<const FileSource> inner, uint32_t maxFiles, uint64_t maxBytes)
        : mInner(std::move(inner)), mMaxFiles(maxFiles), mMaxBytes(maxBytes)
    {
    }

    FileStat RecordingFileSource::Stat(std::string_view name) const
    {
        return mInner->Stat(name);
    }

    std::optional<std::vector<uint8_t>> RecordingFileSource::Read(std::string_view name, uint64_t maxBytes, std::string& error) const
    {
        std::optional<std::vector<uint8_t>> data = mInner->Read(name, maxBytes, error);
        const std::optional<std::string> key = normalizeFileName(name);
        if(data.has_value() && key.has_value() && !mFiles.contains(*key))
        {
            if(mFiles.size() >= mMaxFiles || data->size() > mMaxBytes - mBytes)
            {
                mOverflowed = true;
            }
            else
            {
                mBytes += data->size();
                mFiles.emplace(*key, *data);
            }
        }
        return data;
    }

    std::string RecordingFileSource::Describe() const
    {
        return mInner->Describe();
    }

    const std::map<std::string, std::vector<uint8_t>>& RecordingFileSource::GetFiles() const
    {
        return mFiles;
    }

    uint64_t RecordingFileSource::GetBytes() const
    {
        return mBytes;
    }

    bool RecordingFileSource::IsOverflowed() const
    {
        return mOverflowed;
    }
}
