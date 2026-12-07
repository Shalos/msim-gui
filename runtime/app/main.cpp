#include <cstdint>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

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
    #include <windows.h>
    #undef ERROR
    #undef DELETE
#endif

#include "mse/runtime/runtimeapp.h"

#ifdef _WIN32
namespace
{
    std::filesystem::path getSelfExecutablePath(const char* fallback)
    {
        std::wstring buffer(260, L'\0');
        for(uint32_t attempt = 0; attempt < 8; ++attempt)
        {
            const DWORD length = GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
            if(length == 0)
            {
                break;
            }
            if(length < buffer.size())
            {
                buffer.resize(length);
                return std::filesystem::path(buffer);
            }
            buffer.resize(buffer.size() * 2, L'\0');
        }
        return fallback != nullptr ? std::filesystem::path(fallback) : std::filesystem::path();
    }
}
#endif

// msim-runtime. Everything is in mse_runtimelib (mse::runtime::runtimeMain), so tests can run the same code.
int main(int argc, char** argv)
{
    std::vector<std::string> arguments;
    for(int32_t i = 1; i < argc; ++i)
    {
        arguments.emplace_back(argv[i]);
    }
    // The project's code throws no exceptions; this catches what the standard library or third-party code may throw
    // (out of memory, for example), so the program ends with a message and a failure status instead of aborting.
    try
    {
        // The program's own file, whatever name or link it was started by: it may carry the scene.
#ifdef _WIN32
        return mse::runtime::runtimeMain(arguments, getSelfExecutablePath(argc > 0 ? argv[0] : nullptr));
#else
        return mse::runtime::runtimeMain(arguments, "/proc/self/exe");
#endif
    }
    catch(const std::exception& exception)
    {
        std::cerr << "msim-runtime: unexpected error: " << exception.what() << std::endl;
    }
    catch(...)
    {
        std::cerr << "msim-runtime: unexpected error" << std::endl;
    }
    return 1;
}
