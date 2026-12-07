#include "fileio.h"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <system_error>

#ifdef _WIN32
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
    #include <process.h>
    #include <windows.h>
    #undef ERROR
    #undef DELETE
#else
    #include <unistd.h>
#endif

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        template <typename Container>
        bool readFile(const std::filesystem::path& path, Container& data)
        {
            std::error_code error;
            if(!std::filesystem::is_regular_file(path, error))
            {
                logError("fileio", "cannot read '{}': not a file", path.string());
                return false;
            }
            std::ifstream stream(path, std::ios::in | std::ios::binary);
            if(!stream.is_open())
            {
                logError("fileio", "cannot open '{}' for reading", path.string());
                return false;
            }
            stream.seekg(0, std::ios::end);
            const std::streamoff size = stream.tellg();
            stream.seekg(0, std::ios::beg);
            if(size < 0)
            {
                logError("fileio", "cannot determine the size of '{}'", path.string());
                return false;
            }
            data.resize(static_cast<uint64_t>(size));
            if(size > 0)
            {
                stream.read(reinterpret_cast<char*>(data.data()), size);  // bytes as characters
            }
            if(!stream.good() || stream.gcount() != size)
            {
                logError("fileio", "reading '{}' failed", path.string());
                return false;
            }
            return true;
        }

        // Most temporary names tried beside one target before a write gives up (each one is taken by a file).
        constexpr uint32_t MaxTemporaryNames = 1000;
    }

    bool writeFileParts(const std::filesystem::path& path, std::span<const std::span<const uint8_t>> parts, std::filesystem::perms permissions, std::string& error)
    {
        std::error_code code;
        const std::filesystem::path directory = path.parent_path();
        if(!directory.empty())
        {
            std::filesystem::create_directories(directory, code);
            if(code)
            {
                error = "cannot create the directory '" + directory.string() + "': " + code.message();
                return false;
            }
        }
        //a name beside the target that no file has, created exclusively ("x"): a file of the user's of any name is
        //never written over or removed (the program's process number and a counter keep two writers apart)
        static uint64_t counter = 0;
        std::filesystem::path temporary;
        std::FILE* file = nullptr;
#ifdef _WIN32
        const int64_t processNumber = static_cast<int64_t>(_getpid());
#else
        const int64_t processNumber = static_cast<int64_t>(getpid());
#endif
        for(uint32_t attempt = 0; attempt < MaxTemporaryNames && file == nullptr; ++attempt)
        {
            temporary = path;
            temporary += "." + std::to_string(processNumber) + "-" + std::to_string(counter++) + ".part";
#ifdef _WIN32
            file = _wfopen(temporary.c_str(), L"wbx");
#else
            file = std::fopen(temporary.c_str(), "wbx");
#endif
            if(file == nullptr && errno != EEXIST)
            {
                break;
            }
        }
        if(file == nullptr)
        {
            error = "cannot create a file beside '" + path.string() + "': " + std::strerror(errno);
            return false;
        }
        bool written = true;
        for(const std::span<const uint8_t> part : parts)
        {
            written = written && (part.empty() || std::fwrite(part.data(), 1, part.size(), file) == part.size());
        }
        written = std::fflush(file) == 0 && written;
        written = std::fclose(file) == 0 && written;
        if(!written)
        {
            //a full disk, a quota, a device error: nothing is left behind
            error = "writing '" + path.string() + "' failed (the disk may be full)";
            std::filesystem::remove(temporary, code);
            return false;
        }
        if(permissions != std::filesystem::perms::unknown)
        {
            std::filesystem::permissions(temporary, permissions, code);
        }
        if(!code)
        {
#ifdef _WIN32
            if(MoveFileExW(temporary.c_str(), path.c_str(), MOVEFILE_REPLACE_EXISTING) == 0)
            {
                code = std::error_code(static_cast<int32_t>(GetLastError()), std::system_category());
            }
#else
            std::filesystem::rename(temporary, path, code);
#endif
        }
        if(code)
        {
            error = "cannot replace '" + path.string() + "': " + code.message();
            std::error_code ignored;
#ifdef _WIN32
            const DWORD attributes = GetFileAttributesW(temporary.c_str());
            if(attributes != INVALID_FILE_ATTRIBUTES && (attributes & FILE_ATTRIBUTE_READONLY) != 0)
            {
                SetFileAttributesW(temporary.c_str(), attributes & ~FILE_ATTRIBUTE_READONLY);
            }
#endif
            std::filesystem::remove(temporary, ignored);
            return false;
        }
        return true;
    }

    std::optional<std::string> readTextFile(const std::filesystem::path& path)
    {
        std::string text;
        if(!readFile(path, text))
        {
            return std::nullopt;
        }
        return text;
    }

    std::optional<std::vector<uint8_t>> readBinaryFile(const std::filesystem::path& path)
    {
        std::vector<uint8_t> data;
        if(!readFile(path, data))
        {
            return std::nullopt;
        }
        return data;
    }

    bool writeTextFile(const std::filesystem::path& path, std::string_view text)
    {
        const std::span<const uint8_t> part(reinterpret_cast<const uint8_t*>(text.data()), text.size());  // characters as bytes
        return writeBinaryFile(path, part);
    }

    bool writeBinaryFile(const std::filesystem::path& path, std::span<const uint8_t> data)
    {
        const std::span<const uint8_t> parts[1] = {data};
        std::string error;
        if(!writeFileParts(path, parts, std::filesystem::perms::unknown, error))
        {
            logError("fileio", "{}", error);
            return false;
        }
        return true;
    }
}
