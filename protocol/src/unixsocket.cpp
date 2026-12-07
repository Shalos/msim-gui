#include "unixsocket.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <vector>

#ifdef _WIN32
    #include <cwchar>
    #include <filesystem>
    #include <system_error>

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
    #include <winsock2.h>
    #include <afunix.h>
    #include <windows.h>
    #include <aclapi.h>
    #undef ERROR
    #undef DELETE

    #ifndef SIO_AF_UNIX_GETPEERPID
        #define SIO_AF_UNIX_GETPEERPID _WSAIOR(IOC_VENDOR, 256)
    #endif
    #ifndef IO_REPARSE_TAG_AF_UNIX
        #define IO_REPARSE_TAG_AF_UNIX 0x80000023u
    #endif
#else
    #include <cerrno>
    #include <csignal>

    #include <fcntl.h>
    #include <poll.h>
    #include <sys/socket.h>
    #include <sys/stat.h>
    #include <sys/types.h>
    #include <sys/un.h>
    #include <unistd.h>
#endif

namespace mse::protocol
{
    namespace
    {
        // Connections that may wait to be accepted; more are refused by the system until the editor accepts.
        constexpr int32_t ListenBacklog = 16;

        double secondsSince(std::chrono::steady_clock::time_point start)
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        }

        // Waits until the descriptor can be read or written, at most until `timeoutSeconds` after `start`.
        bool waitFor(SocketHandle descriptor, uint16_t events, std::chrono::steady_clock::time_point start, double timeoutSeconds)
        {
            while(true)
            {
                const double left = timeoutSeconds - secondsSince(start);
                SocketPollEntry entry = {descriptor, events, 0};
                const int32_t milliseconds = left <= 0.0 ? 0 : static_cast<int32_t>(std::min(left * 1000.0 + 1.0, 60000.0));
                const int32_t ready = pollSockets(&entry, 1, milliseconds);
                if(ready > 0)
                {
                    return true;
                }
                if(ready < 0)
                {
                    return false;
                }
                if(left <= 0.0)
                {
                    return false;
                }
            }
        }

#ifdef _WIN32
        // Win32 DELETE standard access right (captured numerically after #undef DELETE).
        constexpr uint32_t WinDeleteAccess = 0x00010000u;
        constexpr uint32_t DangerousDirectoryAccess = FILE_WRITE_DATA | FILE_APPEND_DATA | FILE_ADD_SUBDIRECTORY | WinDeleteAccess | FILE_DELETE_CHILD | WRITE_DAC | WRITE_OWNER | GENERIC_WRITE | GENERIC_ALL;

        std::wstring utf8ToWide(std::string_view text)
        {
            if(text.empty())
            {
                return {};
            }
            const int length = static_cast<int>(text.size());
            int32_t needed = static_cast<int32_t>(::MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text.data(), length, nullptr, 0));
            uint32_t codePage = CP_UTF8;
            uint32_t flags = MB_ERR_INVALID_CHARS;
            if(needed <= 0 && ::GetLastError() == ERROR_NO_UNICODE_TRANSLATION)
            {
                // Fall back to CP_ACP only if a caller passed legacy ANSI bytes.
                codePage = CP_ACP;
                flags = 0;
                needed = static_cast<int32_t>(::MultiByteToWideChar(codePage, flags, text.data(), length, nullptr, 0));
            }
            if(needed <= 0)
            {
                return {};
            }
            std::wstring wide(static_cast<uint64_t>(needed), L'\0');
            if(::MultiByteToWideChar(codePage, flags, text.data(), length, wide.data(), needed) <= 0)
            {
                return {};
            }
            return wide;
        }

        std::string wideToUtf8(std::wstring_view wide)
        {
            if(wide.empty())
            {
                return {};
            }
            const int length = static_cast<int>(wide.size());
            const int32_t needed = static_cast<int32_t>(::WideCharToMultiByte(CP_UTF8, 0, wide.data(), length, nullptr, 0, nullptr, nullptr));
            if(needed <= 0)
            {
                return {};
            }
            std::string utf8(static_cast<uint64_t>(needed), '\0');
            if(::WideCharToMultiByte(CP_UTF8, 0, wide.data(), length, utf8.data(), needed, nullptr, nullptr) <= 0)
            {
                return {};
            }
            return utf8;
        }

        std::filesystem::path pathFromUtf8(std::string_view text)
        {
            return std::filesystem::path(utf8ToWide(text));
        }

        std::string describeWinError(uint32_t code)
        {
            char* message = nullptr;
            const DWORD length = ::FormatMessageA(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr, static_cast<DWORD>(code), 0, reinterpret_cast<LPSTR>(&message), 0, nullptr);
            std::string text;
            if(length > 0 && message != nullptr)
            {
                text.assign(message, length);
                while(!text.empty() && (text.back() == '\r' || text.back() == '\n' || text.back() == ' '))
                {
                    text.pop_back();
                }
            }
            else
            {
                text = "Windows error " + std::to_string(code);
            }
            if(message != nullptr)
            {
                ::LocalFree(message);
            }
            return text;
        }

        bool ensureWinsock(std::string& error)
        {
            static const int32_t initResult = []() -> int32_t
            {
                WSADATA data = {};
                return static_cast<int32_t>(::WSAStartup(MAKEWORD(2, 2), &data));
            }();
            if(initResult != 0)
            {
                error = "Windows Sockets cannot be started: " + describeWinError(static_cast<uint32_t>(initResult));
                return false;
            }
            return true;
        }

        bool setNonBlocking(SOCKET socket)
        {
            u_long mode = 1;
            return ::ioctlsocket(socket, FIONBIO, &mode) == 0;
        }

        bool queryTokenUser(HANDLE token, std::vector<uint8_t>& buffer)
        {
            DWORD needed = 0;
            ::GetTokenInformation(token, TokenUser, nullptr, 0, &needed);
            if(::GetLastError() != ERROR_INSUFFICIENT_BUFFER || needed < sizeof(TOKEN_USER))
            {
                return false;
            }
            buffer.resize(needed);
            if(::GetTokenInformation(token, TokenUser, buffer.data(), needed, &needed) == 0 || needed < sizeof(TOKEN_USER))
            {
                buffer.clear();
                return false;
            }
            const TOKEN_USER* user = reinterpret_cast<const TOKEN_USER*>(buffer.data());
            if(user->User.Sid == nullptr || ::IsValidSid(user->User.Sid) == 0)
            {
                buffer.clear();
                return false;
            }
            return true;
        }

        bool queryCurrentUser(std::vector<uint8_t>& buffer, PSID& sid)
        {
            sid = nullptr;
            HANDLE selfToken = nullptr;
            if(::OpenProcessToken(::GetCurrentProcess(), TOKEN_QUERY, &selfToken) == 0)
            {
                return false;
            }
            const bool ok = queryTokenUser(selfToken, buffer);
            ::CloseHandle(selfToken);
            if(!ok)
            {
                return false;
            }
            sid = reinterpret_cast<const TOKEN_USER*>(buffer.data())->User.Sid;
            return sid != nullptr && ::IsValidSid(sid) != 0;
        }

        bool makeWellKnownSid(WELL_KNOWN_SID_TYPE type, std::vector<uint8_t>& buffer)
        {
            DWORD size = SECURITY_MAX_SID_SIZE;
            buffer.resize(size);
            if(::CreateWellKnownSid(type, nullptr, buffer.data(), &size) == 0)
            {
                buffer.clear();
                return false;
            }
            buffer.resize(size);
            return ::IsValidSid(buffer.data()) != 0;
        }

        bool isSameUserProcess(DWORD peerPid)
        {
            std::vector<uint8_t> selfBuffer;
            PSID selfSid = nullptr;
            if(!queryCurrentUser(selfBuffer, selfSid))
            {
                return false;
            }

            HANDLE peerProcess = ::OpenProcess(PROCESS_QUERY_LIMITED_INFORMATION, FALSE, peerPid);
            if(peerProcess == nullptr)
            {
                return false;
            }
            HANDLE peerToken = nullptr;
            const bool openedPeer = ::OpenProcessToken(peerProcess, TOKEN_QUERY, &peerToken) != 0;
            ::CloseHandle(peerProcess);
            if(!openedPeer)
            {
                return false;
            }
            std::vector<uint8_t> peerBuffer;
            const bool gotPeer = queryTokenUser(peerToken, peerBuffer);
            ::CloseHandle(peerToken);
            if(!gotPeer)
            {
                return false;
            }

            const PSID peerSid = reinterpret_cast<const TOKEN_USER*>(peerBuffer.data())->User.Sid;
            return peerSid != nullptr && ::IsValidSid(peerSid) != 0 && ::EqualSid(selfSid, peerSid) != 0;
        }

        bool isSocketPeerSameUser(SOCKET socket)
        {
            ULONG peerPid = 0;
            DWORD bytesReturned = 0;
            if(::WSAIoctl(socket, SIO_AF_UNIX_GETPEERPID, nullptr, 0, &peerPid, sizeof(peerPid), &bytesReturned, nullptr, nullptr) != 0 || (bytesReturned != 0 && bytesReturned != sizeof(peerPid)) || peerPid == 0)
            {
                return false;
            }
            return isSameUserProcess(static_cast<DWORD>(peerPid));
        }

        // Validates that the directory belongs to the current user (or Administrators/SYSTEM) and does not grant
        // write/delete/modify permissions to Everyone, Builtin Users, or Authenticated Users.
        bool checkDirectorySecurity(const std::filesystem::path& directory, std::string& error)
        {
            const std::wstring wideDir = directory.wstring();
            const std::string dirUtf8 = wideToUtf8(wideDir);

            std::vector<uint8_t> selfBuffer;
            PSID selfSid = nullptr;
            std::vector<uint8_t> adminSid;
            std::vector<uint8_t> systemSid;
            std::vector<uint8_t> worldSid;
            std::vector<uint8_t> usersSid;
            std::vector<uint8_t> authUsersSid;
            if(!queryCurrentUser(selfBuffer, selfSid) || !makeWellKnownSid(WinBuiltinAdministratorsSid, adminSid) || !makeWellKnownSid(WinLocalSystemSid, systemSid) || !makeWellKnownSid(WinWorldSid, worldSid) || !makeWellKnownSid(WinBuiltinUsersSid, usersSid)
               || !makeWellKnownSid(WinAuthenticatedUserSid, authUsersSid))
            {
                error = "the security of the directory '" + dirUtf8 + "' of the socket cannot be verified";
                return false;
            }

            PSID ownerSid = nullptr;
            PACL dacl = nullptr;
            PSECURITY_DESCRIPTOR sd = nullptr;
            const DWORD secResult = ::GetNamedSecurityInfoW(wideDir.c_str(), SE_FILE_OBJECT, OWNER_SECURITY_INFORMATION | DACL_SECURITY_INFORMATION, &ownerSid, nullptr, &dacl, nullptr, &sd);
            if(secResult != ERROR_SUCCESS)
            {
                error = "the directory '" + dirUtf8 + "' of the socket cannot be read: " + describeWinError(static_cast<uint32_t>(secResult));
                return false;
            }
            struct LocalFreeGuard
            {
                HLOCAL Handle = nullptr;
                ~LocalFreeGuard()
                {
                    if(Handle != nullptr)
                    {
                        ::LocalFree(Handle);
                    }
                }
            } sdGuard{sd};

            if(ownerSid == nullptr || ::IsValidSid(ownerSid) == 0 || (::EqualSid(ownerSid, selfSid) == 0 && ::EqualSid(ownerSid, adminSid.data()) == 0 && ::EqualSid(ownerSid, systemSid.data()) == 0))
            {
                error = "the directory '" + dirUtf8 + "' of the socket belongs to another user";
                return false;
            }

            if(dacl == nullptr)
            {
                // A NULL DACL grants unrestricted access to Everyone.
                error = "the directory '" + dirUtf8 + "' of the socket can be written by other users: use a directory of your own";
                return false;
            }

            for(uint32_t i = 0; i < static_cast<uint32_t>(dacl->AceCount); ++i)
            {
                void* acePtr = nullptr;
                if(::GetAce(dacl, static_cast<DWORD>(i), &acePtr) == 0 || acePtr == nullptr)
                {
                    error = "the directory '" + dirUtf8 + "' of the socket has an unreadable ACL";
                    return false;
                }
                const ACE_HEADER* header = reinterpret_cast<const ACE_HEADER*>(acePtr);
                if(header->AceType != ACCESS_ALLOWED_ACE_TYPE)
                {
                    continue;
                }
                const ACCESS_ALLOWED_ACE* allowed = reinterpret_cast<const ACCESS_ALLOWED_ACE*>(acePtr);
                if((allowed->Mask & DangerousDirectoryAccess) == 0)
                {
                    continue;
                }
                const PSID aceSid = const_cast<PSID>(reinterpret_cast<const void*>(&allowed->SidStart));
                if(::IsValidSid(aceSid) != 0 && (::EqualSid(aceSid, worldSid.data()) != 0 || ::EqualSid(aceSid, usersSid.data()) != 0 || ::EqualSid(aceSid, authUsersSid.data()) != 0))
                {
                    error = "the directory '" + dirUtf8 + "' of the socket can be written by other users: use a directory of your own";
                    return false;
                }
            }
            return true;
        }

        // Creates `directory` with a protected DACL granting access only to the current user, SYSTEM, and Administrators.
        bool createUserOnlyDirectory(const std::filesystem::path& directory, std::string& error)
        {
            const std::wstring wideDir = directory.wstring();
            const std::string dirUtf8 = wideToUtf8(wideDir);

            std::error_code ec;
            const std::filesystem::path parent = directory.parent_path();
            if(!parent.empty())
            {
                std::filesystem::create_directories(parent, ec);
                if(ec)
                {
                    error = "the directory '" + dirUtf8 + "' for the socket cannot be made: " + ec.message();
                    return false;
                }
            }

            std::vector<uint8_t> selfBuffer;
            PSID selfSid = nullptr;
            std::vector<uint8_t> systemSid;
            std::vector<uint8_t> adminSid;
            if(!queryCurrentUser(selfBuffer, selfSid) || !makeWellKnownSid(WinLocalSystemSid, systemSid) || !makeWellKnownSid(WinBuiltinAdministratorsSid, adminSid))
            {
                error = "the directory '" + dirUtf8 + "' for the socket cannot be secured";
                return false;
            }

            EXPLICIT_ACCESSW entries[3] = {};
            const PSID sids[3] = {selfSid, systemSid.data(), adminSid.data()};
            for(uint32_t i = 0; i < 3; ++i)
            {
                entries[i].grfAccessPermissions = FILE_ALL_ACCESS;
                entries[i].grfAccessMode = SET_ACCESS;
                entries[i].grfInheritance = SUB_CONTAINERS_AND_OBJECTS_INHERIT;
                entries[i].Trustee.TrusteeForm = TRUSTEE_IS_SID;
                entries[i].Trustee.TrusteeType = i == 0 ? TRUSTEE_IS_USER : TRUSTEE_IS_WELL_KNOWN_GROUP;
                entries[i].Trustee.ptstrName = reinterpret_cast<LPWSTR>(sids[i]);
            }

            PACL acl = nullptr;
            const DWORD aclResult = ::SetEntriesInAclW(3, entries, nullptr, &acl);
            if(aclResult != ERROR_SUCCESS || acl == nullptr)
            {
                error = "the directory '" + dirUtf8 + "' for the socket cannot be secured: " + describeWinError(static_cast<uint32_t>(aclResult));
                return false;
            }
            struct AclGuard
            {
                PACL Acl = nullptr;
                ~AclGuard()
                {
                    if(Acl != nullptr)
                    {
                        ::LocalFree(Acl);
                    }
                }
            } aclGuard{acl};

            SECURITY_DESCRIPTOR sd = {};
            if(::InitializeSecurityDescriptor(&sd, SECURITY_DESCRIPTOR_REVISION) == 0 || ::SetSecurityDescriptorDacl(&sd, TRUE, acl, FALSE) == 0 || ::SetSecurityDescriptorControl(&sd, SE_DACL_PROTECTED, SE_DACL_PROTECTED) == 0)
            {
                error = "the directory '" + dirUtf8 + "' for the socket cannot be secured: " + describeWinError(static_cast<uint32_t>(::GetLastError()));
                return false;
            }

            SECURITY_ATTRIBUTES sa = {};
            sa.nLength = sizeof(sa);
            sa.lpSecurityDescriptor = &sd;
            sa.bInheritHandle = FALSE;

            if(::CreateDirectoryW(wideDir.c_str(), &sa) == 0)
            {
                const DWORD err = ::GetLastError();
                if(err != ERROR_ALREADY_EXISTS)
                {
                    error = "the directory '" + dirUtf8 + "' for the socket cannot be made: " + describeWinError(static_cast<uint32_t>(err));
                    return false;
                }
            }
            return true;
        }

        enum class FileProbe : uint8_t
        {
            MISSING,
            SOCKET,
            OTHER,
            FAILED
        };

        // Probes `path` without traversing reparse points, and if it is an AF_UNIX socket records its volume serial
        // and file index so closeListenSocket only unlinks the exact file it created.
        FileProbe inspectPath(const std::string& path, uint64_t& device, uint64_t& inode, uint32_t& winError)
        {
            device = 0;
            inode = 0;
            winError = 0;
            const std::wstring wide = utf8ToWide(path);
            if(wide.empty())
            {
                winError = ERROR_INVALID_NAME;
                return FileProbe::FAILED;
            }
            const HANDLE handle = ::CreateFileW(wide.c_str(), FILE_READ_ATTRIBUTES, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT | FILE_FLAG_BACKUP_SEMANTICS, nullptr);
            if(handle == INVALID_HANDLE_VALUE)
            {
                winError = static_cast<uint32_t>(::GetLastError());
                if(winError == ERROR_FILE_NOT_FOUND || winError == ERROR_PATH_NOT_FOUND)
                {
                    return FileProbe::MISSING;
                }
                return FileProbe::FAILED;
            }
            BY_HANDLE_FILE_INFORMATION info = {};
            const bool gotInfo = ::GetFileInformationByHandle(handle, &info) != 0;
            FILE_ATTRIBUTE_TAG_INFO tagInfo = {};
            const bool gotTag = ::GetFileInformationByHandleEx(handle, FileAttributeTagInfo, &tagInfo, sizeof(tagInfo)) != 0;
            if(!gotInfo)
            {
                winError = static_cast<uint32_t>(::GetLastError());
            }
            ::CloseHandle(handle);
            if(!gotInfo)
            {
                return FileProbe::FAILED;
            }
            device = static_cast<uint64_t>(info.dwVolumeSerialNumber);
            inode = (static_cast<uint64_t>(info.nFileIndexHigh) << 32) | static_cast<uint64_t>(info.nFileIndexLow);
            if(gotTag && (tagInfo.FileAttributes & FILE_ATTRIBUTE_REPARSE_POINT) != 0 && tagInfo.ReparseTag == IO_REPARSE_TAG_AF_UNIX)
            {
                return FileProbe::SOCKET;
            }
            return FileProbe::OTHER;
        }

        bool makeAddress(const std::string& path, SOCKADDR_UN& address, std::string& error)
        {
            address = {};
            address.sun_family = AF_UNIX;
            const std::wstring widePath = utf8ToWide(path);
            if(widePath.empty())
            {
                error = "the name of the socket file is invalid";
                return false;
            }
            std::string usable = wideToUtf8(widePath);
            if(usable.size() >= sizeof(address.sun_path))
            {
                // Try shortening the parent directory with Windows 8.3 names when available.
                const std::filesystem::path fsPath(widePath);
                const std::filesystem::path parent = fsPath.parent_path();
                const std::wstring name = fsPath.filename().wstring();
                if(!parent.empty())
                {
                    const std::wstring wideParent = parent.wstring();
                    const DWORD needed = ::GetShortPathNameW(wideParent.c_str(), nullptr, 0);
                    if(needed > 0)
                    {
                        std::wstring shortParent(needed, L'\0');
                        const DWORD written = ::GetShortPathNameW(wideParent.c_str(), shortParent.data(), needed);
                        if(written > 0 && written < needed)
                        {
                            shortParent.resize(written);
                            usable = wideToUtf8((std::filesystem::path(shortParent) / name).wstring());
                        }
                    }
                }
                if(usable.size() >= sizeof(address.sun_path))
                {
                    error = "the name of the socket file is too long (" + std::to_string(usable.size()) + " bytes)";
                    return false;
                }
            }
            std::memcpy(address.sun_path, usable.c_str(), usable.size() + 1);
            return true;
        }

        // 0: connected (the descriptor, non-blocking, is returned in `connected`); otherwise the Win32/WSA error code.
        int32_t tryConnect(const std::string& path, SocketHandle& connected, std::string& error, double seconds)
        {
            connected = InvalidSocket;
            if(!ensureWinsock(error))
            {
                return WSASYSNOTREADY;
            }
            SOCKADDR_UN address{};
            if(!makeAddress(path, address, error))
            {
                return WSAENAMETOOLONG;
            }
            uint64_t device = 0;
            uint64_t inode = 0;
            uint32_t probeError = 0;
            if(inspectPath(path, device, inode, probeError) == FileProbe::MISSING)
            {
                return ERROR_FILE_NOT_FOUND;
            }

            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            int32_t code = 0;
            while(true)
            {
                const SOCKET descriptor = ::socket(AF_UNIX, SOCK_STREAM, 0);
                if(descriptor == INVALID_SOCKET)
                {
                    code = static_cast<int32_t>(::WSAGetLastError());
                    error = "a socket cannot be created: " + describeWinError(static_cast<uint32_t>(code));
                    return code;
                }
                if(!setNonBlocking(descriptor))
                {
                    code = static_cast<int32_t>(::WSAGetLastError());
                    error = "a socket cannot be made non-blocking: " + describeWinError(static_cast<uint32_t>(code));
                    ::closesocket(descriptor);
                    return code;
                }

                code = 0;
                const int32_t result = static_cast<int32_t>(::connect(descriptor, reinterpret_cast<const sockaddr*>(&address), static_cast<int>(sizeof(address))));
                if(result != 0)
                {
                    code = static_cast<int32_t>(::WSAGetLastError());
                    if(code == WSAEWOULDBLOCK || code == WSAEINPROGRESS)
                    {
                        while(true)
                        {
                            const double left = seconds - secondsSince(start);
                            const int32_t waitMs = left <= 0.0 ? 0 : static_cast<int32_t>(std::min(left * 1000.0 + 1.0, 60000.0));
                            WSAPOLLFD entry = {};
                            entry.fd = descriptor;
                            entry.events = POLLWRNORM;
                            const int32_t ready = static_cast<int32_t>(::WSAPoll(&entry, 1, waitMs));
                            if(ready > 0)
                            {
                                int32_t soError = 0;
                                int optLen = static_cast<int>(sizeof(soError));
                                if(::getsockopt(descriptor, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&soError), &optLen) != 0)
                                {
                                    code = static_cast<int32_t>(::WSAGetLastError());
                                }
                                else if(soError != 0)
                                {
                                    code = soError;
                                }
                                else if((entry.revents & (POLLERR | POLLHUP)) != 0)
                                {
                                    code = WSAECONNREFUSED;
                                }
                                else
                                {
                                    code = 0;
                                }
                                break;
                            }
                            if(ready < 0)
                            {
                                code = static_cast<int32_t>(::WSAGetLastError());
                                break;
                            }
                            if(left <= 0.0)
                            {
                                code = WSAETIMEDOUT;
                                break;
                            }
                        }
                    }
                }
                if(code == 0)
                {
                    connected = static_cast<SocketHandle>(descriptor);
                    return 0;
                }
                ::closesocket(descriptor);
                // Windows AF_UNIX answers WSAENOBUFS while the listener's backlog queue is full.
                if(code != WSAENOBUFS)
                {
                    return code;
                }
                if(secondsSince(start) >= seconds)
                {
                    return WSAETIMEDOUT;
                }
                ::Sleep(10);
            }
        }
#else
        std::string describeError(int32_t code)
        {
            return std::strerror(code);
        }

        std::string directoryOf(const std::string& path)
        {
            const uint64_t slash = path.find_last_of('/');
            if(slash == std::string::npos)
            {
                return ".";
            }
            return slash == 0 ? "/" : path.substr(0, slash);
        }

        std::string nameOf(const std::string& path)
        {
            const uint64_t slash = path.find_last_of('/');
            return slash == std::string::npos ? path : path.substr(slash + 1);
        }

        // The directory must be the user's and closed to group and others: whoever can write to it could replace
        // the socket file by one of their own.
        bool checkDirectory(const std::string& directory, std::string& error)
        {
            struct stat info = {};
            if(::stat(directory.c_str(), &info) != 0)
            {
                error = "the directory '" + directory + "' of the socket cannot be read: " + describeError(errno);
                return false;
            }
            if(!S_ISDIR(info.st_mode))
            {
                error = "'" + directory + "' is not a directory";
                return false;
            }
            if(info.st_uid != ::geteuid())
            {
                error = "the directory '" + directory + "' of the socket belongs to another user";
                return false;
            }
            if((info.st_mode & (S_IWGRP | S_IWOTH)) != 0)
            {
                error = "the directory '" + directory + "' of the socket can be written by other users: use a directory of your own (mode 0700 or 0755)";
                return false;
            }
            return true;
        }

        // Fills the address for a path. A path longer than the address takes is reached through the directory's
        // descriptor ("/proc/self/fd/<n>/<name>"); `directory` is then that descriptor, to be closed by the caller
        // after the call that uses the address.
        bool makeAddress(const std::string& path, sockaddr_un& address, int32_t& directory, std::string& error)
        {
            directory = -1;
            address = {};
            address.sun_family = AF_UNIX;
            std::string usable = path;
            if(usable.size() >= sizeof(address.sun_path))
            {
                directory = ::open(directoryOf(path).c_str(), O_PATH | O_DIRECTORY | O_CLOEXEC);
                if(directory < 0)
                {
                    error = "the directory of the socket '" + path + "' cannot be opened: " + describeError(errno);
                    return false;
                }
                usable = "/proc/self/fd/" + std::to_string(directory) + "/" + nameOf(path);
                if(usable.size() >= sizeof(address.sun_path))
                {
                    ::close(directory);
                    directory = -1;
                    error = "the name of the socket file is too long (" + std::to_string(nameOf(path).size()) + " bytes)";
                    return false;
                }
            }
            std::memcpy(address.sun_path, usable.c_str(), usable.size() + 1);
            return true;
        }

        void closeIfOpen(int32_t descriptor)
        {
            if(descriptor >= 0)
            {
                ::close(descriptor);
            }
        }

        // 0: connected (the descriptor, blocking, is returned in `connected`); otherwise the errno of connect, or
        // ETIMEDOUT. A listener whose queue of waiting connections is full makes a blocking connect wait until it
        // accepts: the connect is made without blocking and tried again until `seconds` have passed.
        int32_t tryConnect(const std::string& path, SocketHandle& connected, std::string& error, double seconds)
        {
            connected = InvalidSocket;
            sockaddr_un address{};
            int32_t directory = -1;
            if(!makeAddress(path, address, directory, error))
            {
                return ENAMETOOLONG;
            }
            const int32_t descriptor = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);
            if(descriptor < 0)
            {
                const int32_t code = errno;
                closeIfOpen(directory);
                error = "a socket cannot be created: " + describeError(code);
                return code;
            }
            const int32_t flags = ::fcntl(descriptor, F_GETFL);
            ::fcntl(descriptor, F_SETFL, flags | O_NONBLOCK);
            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            int32_t code = 0;
            while(true)
            {
                const int32_t result = ::connect(descriptor, reinterpret_cast<const sockaddr*>(&address), sizeof(address));  // the POSIX socket address types
                code = result == 0 ? 0 : errno;
                if(code == EINTR)
                {
                    continue;
                }
                // a Unix domain socket answers EAGAIN while the listener's queue is full
                if(code != EAGAIN && code != EINPROGRESS)
                {
                    break;
                }
                if(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= seconds)
                {
                    code = ETIMEDOUT;
                    break;
                }
                ::poll(nullptr, 0, 10);
            }
            ::fcntl(descriptor, F_SETFL, flags);
            closeIfOpen(directory);
            if(code != 0)
            {
                ::close(descriptor);
                return code;
            }
            connected = static_cast<SocketHandle>(descriptor);
            return 0;
        }
#endif
    }

#ifdef _WIN32
    bool getDefaultSocketPath(bool create, std::string& path, std::string& error)
    {
        std::filesystem::path base;
        if(const wchar_t* localAppData = ::_wgetenv(L"LOCALAPPDATA"); localAppData != nullptr && localAppData[0] != L'\0')
        {
            base = std::filesystem::path(localAppData);
        }
        else if(const wchar_t* temp = ::_wgetenv(L"TEMP"); temp != nullptr && temp[0] != L'\0')
        {
            base = std::filesystem::path(temp);
        }
        else if(const wchar_t* tmp = ::_wgetenv(L"TMP"); tmp != nullptr && tmp[0] != L'\0')
        {
            base = std::filesystem::path(tmp);
        }
        else
        {
            std::error_code ec;
            base = std::filesystem::temp_directory_path(ec);
            if(ec || base.empty())
            {
                error = "no local application data or temporary directory is set for the socket";
                return false;
            }
        }
        const std::filesystem::path directory = base / L"msim-editor";
        path = wideToUtf8((directory / L"editor.sock").wstring());
        if(create && !createUserOnlyDirectory(directory, error))
        {
            return false;
        }
        std::error_code ec;
        const std::filesystem::file_status status = std::filesystem::status(directory, ec);
        if(ec || !std::filesystem::exists(status))
        {
            if(!create)
            {
                // nobody listens there; the caller's connect says so
                return true;
            }
            error = "the directory '" + wideToUtf8(directory.wstring()) + "' of the socket cannot be read: " + ec.message();
            return false;
        }
        if(!std::filesystem::is_directory(status))
        {
            error = "'" + wideToUtf8(directory.wstring()) + "' is not a directory";
            return false;
        }
        return checkDirectorySecurity(directory, error);
    }

    bool listenUnixSocket(const std::string& path, ListenSocket& socket, std::string& error)
    {
        socket = ListenSocket();
        if(path.empty())
        {
            error = "the name of the socket file is empty";
            return false;
        }
        if(!ensureWinsock(error))
        {
            return false;
        }
        const std::filesystem::path fsPath = pathFromUtf8(path);
        const std::filesystem::path directory = fsPath.parent_path().empty() ? std::filesystem::path(L".") : fsPath.parent_path();
        std::error_code ec;
        const std::filesystem::file_status dirStatus = std::filesystem::status(directory, ec);
        if(ec || !std::filesystem::exists(dirStatus))
        {
            error = "the directory '" + wideToUtf8(directory.wstring()) + "' of the socket cannot be read: " + (ec ? ec.message() : "no such directory");
            return false;
        }
        if(!std::filesystem::is_directory(dirStatus))
        {
            error = "'" + wideToUtf8(directory.wstring()) + "' is not a directory";
            return false;
        }
        if(!checkDirectorySecurity(directory, error))
        {
            return false;
        }

        uint64_t existingDevice = 0;
        uint64_t existingInode = 0;
        uint32_t probeError = 0;
        const FileProbe existing = inspectPath(path, existingDevice, existingInode, probeError);
        if(existing == FileProbe::OTHER)
        {
            error = "'" + path + "' exists and is not a socket; it is not replaced";
            return false;
        }
        if(existing == FileProbe::FAILED)
        {
            error = "'" + path + "' cannot be examined: " + describeWinError(probeError);
            return false;
        }
        if(existing == FileProbe::SOCKET)
        {
            SocketHandle probe = InvalidSocket;
            std::string ignored;
            const int32_t code = tryConnect(path, probe, ignored, 1.0);
            if(code == 0 || code == WSAETIMEDOUT)
            {
                closeDescriptor(probe);
                error = "another program listens on '" + path + "' already";
                return false;
            }
            if(code != WSAECONNREFUSED)
            {
                error = "the socket file '" + path + "' exists and cannot be examined: " + describeWinError(static_cast<uint32_t>(code));
                return false;
            }
            // left behind by a program that is gone
            const std::wstring widePath = utf8ToWide(path);
            if(::DeleteFileW(widePath.c_str()) == 0)
            {
                error = "the stale socket file '" + path + "' cannot be removed: " + describeWinError(static_cast<uint32_t>(::GetLastError()));
                return false;
            }
        }

        SOCKADDR_UN address{};
        if(!makeAddress(path, address, error))
        {
            return false;
        }
        const SOCKET descriptor = ::socket(AF_UNIX, SOCK_STREAM, 0);
        if(descriptor == INVALID_SOCKET)
        {
            error = "a socket cannot be created: " + describeWinError(static_cast<uint32_t>(::WSAGetLastError()));
            return false;
        }
        if(!setNonBlocking(descriptor))
        {
            error = "a socket cannot be made non-blocking: " + describeWinError(static_cast<uint32_t>(::WSAGetLastError()));
            ::closesocket(descriptor);
            return false;
        }
        if(::bind(descriptor, reinterpret_cast<const sockaddr*>(&address), static_cast<int>(sizeof(address))) != 0)
        {
            error = "the socket file '" + path + "' cannot be made: " + describeWinError(static_cast<uint32_t>(::WSAGetLastError()));
            ::closesocket(descriptor);
            return false;
        }
        uint64_t device = 0;
        uint64_t inode = 0;
        uint32_t idError = 0;
        const FileProbe boundProbe = inspectPath(path, device, inode, idError);
        if(boundProbe != FileProbe::SOCKET)
        {
            const std::string reason = idError != 0 ? describeWinError(idError) : "bound path is not an AF_UNIX socket";
            error = "the socket '" + path + "' cannot be used: " + reason;
            ::closesocket(descriptor);
            return false;
        }
        if(::listen(descriptor, ListenBacklog) != 0)
        {
            error = "the socket '" + path + "' cannot be used: " + describeWinError(static_cast<uint32_t>(::WSAGetLastError()));
            ::closesocket(descriptor);
            ::DeleteFileW(utf8ToWide(path).c_str());
            return false;
        }
        socket.Descriptor = static_cast<SocketHandle>(descriptor);
        socket.Path = path;
        socket.Device = device;
        socket.Inode = inode;
        return true;
    }

    void closeListenSocket(ListenSocket& socket)
    {
        if(socket.Descriptor == InvalidSocket)
        {
            return;
        }
        uint64_t device = 0;
        uint64_t inode = 0;
        uint32_t ignored = 0;
        const bool ownFile = inspectPath(socket.Path, device, inode, ignored) == FileProbe::SOCKET && device == socket.Device && inode == socket.Inode;
        ::closesocket(static_cast<SOCKET>(socket.Descriptor));
        if(ownFile)
        {
            ::DeleteFileW(utf8ToWide(socket.Path).c_str());
        }
        socket = ListenSocket();
    }

    SocketHandle acceptUnixClient(const ListenSocket& socket, bool& sameUser)
    {
        sameUser = false;
        if(socket.Descriptor == InvalidSocket)
        {
            return InvalidSocket;
        }
        const SOCKET client = ::accept(static_cast<SOCKET>(socket.Descriptor), nullptr, nullptr);
        if(client == INVALID_SOCKET)
        {
            return InvalidSocket;
        }
        if(!setNonBlocking(client))
        {
            ::closesocket(client);
            return InvalidSocket;
        }
        sameUser = isSocketPeerSameUser(client);
        return static_cast<SocketHandle>(client);
    }

    SocketHandle connectUnixSocket(const std::string& path, std::string& error, double seconds, bool* timedOut)
    {
        SocketHandle descriptor = InvalidSocket;
        const int32_t code = tryConnect(path, descriptor, error, seconds);
        if(timedOut != nullptr)
        {
            *timedOut = code == WSAETIMEDOUT;
        }
        if(code == 0)
        {
            if(!isSocketPeerSameUser(static_cast<SOCKET>(descriptor)))
            {
                closeDescriptor(descriptor);
                error = "the socket '" + path + "' belongs to another user";
                return InvalidSocket;
            }
            return descriptor;
        }
        if(code == WSAETIMEDOUT)
        {
            error = "the editor on the socket '" + path + "' accepted no connection within " + std::to_string(seconds) + " s: it is busy with other clients' commands";
            return InvalidSocket;
        }
        if(code == ERROR_FILE_NOT_FOUND || code == ERROR_PATH_NOT_FOUND)
        {
            error = "there is no socket '" + path + "': no editor listens there (msim-editor --listen)";
        }
        else if(code == WSAECONNREFUSED)
        {
            error = "nobody listens on the socket '" + path + "': the editor that made it is gone";
        }
        else if(code != WSAENAMETOOLONG || error.empty())
        {
            error = "cannot connect to the socket '" + path + "': " + describeWinError(static_cast<uint32_t>(code));
        }
        return InvalidSocket;
    }

    bool isUnixSocketFile(const std::string& path)
    {
        uint64_t device = 0;
        uint64_t inode = 0;
        uint32_t ignored = 0;
        return inspectPath(path, device, inode, ignored) == FileProbe::SOCKET;
    }

    void ignoreBrokenPipes()
    {
        // Windows has no SIGPIPE; failed socket writes report WSAECONNRESET / WSAECONNABORTED.
    }

    void closeDescriptor(SocketHandle& descriptor)
    {
        if(descriptor != InvalidSocket)
        {
            const SOCKET socket = static_cast<SOCKET>(descriptor);
            // Send FIN and drain any immediately buffered unread bytes (non-blocking, bounded) so Windows does not
            // emit a hard RST that discards an already-queued final response (such as too_many_clients).
            ::shutdown(socket, SD_SEND);
            if(setNonBlocking(socket))
            {
                char discard[4096];
                for(uint32_t i = 0; i < 16; ++i)
                {
                    const int32_t got = static_cast<int32_t>(::recv(socket, discard, static_cast<int>(sizeof(discard)), 0));
                    if(got <= 0)
                    {
                        break;
                    }
                }
            }
            ::closesocket(socket);
            descriptor = InvalidSocket;
        }
    }

    SocketIoResult readSocket(SocketHandle descriptor, char* buffer, uint64_t size, uint64_t& transferred)
    {
        transferred = 0;
        if(descriptor == InvalidSocket)
        {
            return SocketIoResult::CLOSED;
        }
        const int32_t chunk = static_cast<int32_t>(std::min<uint64_t>(size, 0x7fffffffu));
        const int32_t received = static_cast<int32_t>(::recv(static_cast<SOCKET>(descriptor), buffer, static_cast<int>(chunk), 0));
        if(received > 0)
        {
            transferred = static_cast<uint64_t>(received);
            return SocketIoResult::OK;
        }
        if(received == 0)
        {
            return SocketIoResult::CLOSED;
        }
        const int32_t err = static_cast<int32_t>(::WSAGetLastError());
        if(err == WSAEWOULDBLOCK || err == WSAEINTR)
        {
            return SocketIoResult::WOULD_BLOCK;
        }
        if(err == WSAECONNRESET || err == WSAECONNABORTED || err == WSAESHUTDOWN)
        {
            return SocketIoResult::CLOSED;
        }
        return SocketIoResult::FAILED;
    }

    SocketIoResult writeSocket(SocketHandle descriptor, const char* data, uint64_t size, uint64_t& transferred)
    {
        transferred = 0;
        if(descriptor == InvalidSocket)
        {
            return SocketIoResult::CLOSED;
        }
        const int32_t chunk = static_cast<int32_t>(std::min<uint64_t>(size, 0x7fffffffu));
        const int32_t written = static_cast<int32_t>(::send(static_cast<SOCKET>(descriptor), data, static_cast<int>(chunk), 0));
        if(written > 0)
        {
            transferred = static_cast<uint64_t>(written);
            return SocketIoResult::OK;
        }
        if(written == 0)
        {
            return SocketIoResult::CLOSED;
        }
        const int32_t err = static_cast<int32_t>(::WSAGetLastError());
        if(err == WSAEWOULDBLOCK || err == WSAEINTR)
        {
            return SocketIoResult::WOULD_BLOCK;
        }
        if(err == WSAECONNRESET || err == WSAECONNABORTED || err == WSAESHUTDOWN)
        {
            return SocketIoResult::CLOSED;
        }
        return SocketIoResult::FAILED;
    }

    int32_t pollSockets(SocketPollEntry* entries, uint64_t count, int32_t timeoutMilliseconds)
    {
        if(count == 0 || entries == nullptr)
        {
            if(timeoutMilliseconds > 0)
            {
                ::Sleep(static_cast<DWORD>(timeoutMilliseconds));
            }
            return 0;
        }
        std::vector<WSAPOLLFD> fds(count);
        for(uint64_t i = 0; i < count; ++i)
        {
            fds[i].fd = static_cast<SOCKET>(entries[i].Descriptor);
            fds[i].events = static_cast<SHORT>(((entries[i].Events & PollRead) != 0 ? POLLRDNORM : 0) | ((entries[i].Events & PollWrite) != 0 ? POLLWRNORM : 0));
            fds[i].revents = 0;
        }
        const int32_t ready = static_cast<int32_t>(::WSAPoll(fds.data(), static_cast<ULONG>(count), std::max(timeoutMilliseconds, 0)));
        if(ready > 0)
        {
            for(uint64_t i = 0; i < count; ++i)
            {
                uint16_t revents = 0;
                if((fds[i].revents & (POLLRDNORM | POLLIN)) != 0)
                {
                    revents |= PollRead;
                }
                if((fds[i].revents & (POLLWRNORM | POLLOUT)) != 0)
                {
                    revents |= PollWrite;
                }
                if((fds[i].revents & (POLLERR | POLLNVAL)) != 0)
                {
                    revents |= PollError;
                }
                if((fds[i].revents & POLLHUP) != 0)
                {
                    revents |= PollHangup;
                }
                entries[i].Revents = revents;
            }
        }
        else
        {
            for(uint64_t i = 0; i < count; ++i)
            {
                entries[i].Revents = 0;
            }
        }
        return ready;
    }
#else
    bool getDefaultSocketPath(bool create, std::string& path, std::string& error)
    {
        std::string directory;
        const char* runtime = std::getenv("XDG_RUNTIME_DIR");
        if(runtime != nullptr && runtime[0] == '/')
        {
            directory = std::string(runtime) + "/msim-editor";
        }
        else
        {
            //no per-user runtime directory: a directory of the user's own under /tmp, never /tmp itself
            directory = "/tmp/msim-editor-" + std::to_string(::geteuid());
        }
        path = directory + "/editor.sock";
        if(create && ::mkdir(directory.c_str(), 0700) != 0 && errno != EEXIST)
        {
            error = "the directory '" + directory + "' for the socket cannot be made: " + describeError(errno);
            return false;
        }
        struct stat info = {};
        if(::lstat(directory.c_str(), &info) != 0)
        {
            if(!create && errno == ENOENT)
            {
                //nobody listens there; the caller's connect says so
                return true;
            }
            error = "the directory '" + directory + "' of the socket cannot be read: " + describeError(errno);
            return false;
        }
        if(!S_ISDIR(info.st_mode) || info.st_uid != ::geteuid() || (info.st_mode & (S_IRWXG | S_IRWXO)) != 0)
        {
            error = "'" + directory + "' must be a directory of this user with mode 0700; it is not, so no socket is used there";
            return false;
        }
        return true;
    }

    bool listenUnixSocket(const std::string& path, ListenSocket& socket, std::string& error)
    {
        socket = ListenSocket();
        if(path.empty())
        {
            error = "the name of the socket file is empty";
            return false;
        }
        if(!checkDirectory(directoryOf(path), error))
        {
            return false;
        }
        struct stat info = {};
        if(::lstat(path.c_str(), &info) == 0)
        {
            if(!S_ISSOCK(info.st_mode))
            {
                error = "'" + path + "' exists and is not a socket; it is not replaced";
                return false;
            }
            //a socket file: does a program answer on it?
            SocketHandle probe = InvalidSocket;
            std::string ignored;
            const int32_t code = tryConnect(path, probe, ignored, 1.0);
            if(code == 0 || code == ETIMEDOUT)
            {
                closeDescriptor(probe);
                error = "another program listens on '" + path + "' already";
                return false;
            }
            if(code != ECONNREFUSED)
            {
                error = "the socket file '" + path + "' exists and cannot be examined: " + describeError(code);
                return false;
            }
            //left behind by a program that is gone
            if(::unlink(path.c_str()) != 0)
            {
                error = "the stale socket file '" + path + "' cannot be removed: " + describeError(errno);
                return false;
            }
        }
        else if(errno != ENOENT)
        {
            error = "'" + path + "' cannot be examined: " + describeError(errno);
            return false;
        }

        sockaddr_un address{};
        int32_t directory = -1;
        if(!makeAddress(path, address, directory, error))
        {
            return false;
        }
        const int32_t descriptor = ::socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if(descriptor < 0)
        {
            error = "a socket cannot be created: " + describeError(errno);
            closeIfOpen(directory);
            return false;
        }
        //the file is made with mode 0600 from the start: no moment in which others could connect
        const mode_t previous = ::umask(0177);
        const int32_t bound = ::bind(descriptor, reinterpret_cast<const sockaddr*>(&address), sizeof(address));  // the POSIX socket address types
        const int32_t bindError = errno;
        ::umask(previous);
        closeIfOpen(directory);
        if(bound != 0)
        {
            error = "the socket file '" + path + "' cannot be made: " + describeError(bindError);
            ::close(descriptor);
            return false;
        }
        if(::chmod(path.c_str(), 0600) != 0 || ::lstat(path.c_str(), &info) != 0 || ::listen(descriptor, ListenBacklog) != 0)
        {
            error = "the socket '" + path + "' cannot be used: " + describeError(errno);
            ::unlink(path.c_str());
            ::close(descriptor);
            return false;
        }
        socket.Descriptor = static_cast<SocketHandle>(descriptor);
        socket.Path = path;
        socket.Device = static_cast<uint64_t>(info.st_dev);
        socket.Inode = static_cast<uint64_t>(info.st_ino);
        return true;
    }

    void closeListenSocket(ListenSocket& socket)
    {
        if(socket.Descriptor == InvalidSocket)
        {
            return;
        }
        struct stat info = {};
        if(::lstat(socket.Path.c_str(), &info) == 0 && S_ISSOCK(info.st_mode) && static_cast<uint64_t>(info.st_dev) == socket.Device && static_cast<uint64_t>(info.st_ino) == socket.Inode)
        {
            ::unlink(socket.Path.c_str());
        }
        ::close(static_cast<int32_t>(socket.Descriptor));
        socket = ListenSocket();
    }

    SocketHandle acceptUnixClient(const ListenSocket& socket, bool& sameUser)
    {
        sameUser = false;
        if(socket.Descriptor == InvalidSocket)
        {
            return InvalidSocket;
        }
        int32_t descriptor = -1;
        do
        {
            descriptor = ::accept4(static_cast<int32_t>(socket.Descriptor), nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        } while(descriptor < 0 && errno == EINTR);
        if(descriptor < 0)
        {
            return InvalidSocket;
        }
        ucred credentials = {};
        socklen_t length = sizeof(credentials);
        sameUser = ::getsockopt(descriptor, SOL_SOCKET, SO_PEERCRED, &credentials, &length) == 0 && length == sizeof(credentials) && credentials.uid == ::geteuid();
        return static_cast<SocketHandle>(descriptor);
    }

    SocketHandle connectUnixSocket(const std::string& path, std::string& error, double seconds, bool* timedOut)
    {
        SocketHandle descriptor = InvalidSocket;
        const int32_t code = tryConnect(path, descriptor, error, seconds);
        if(timedOut != nullptr)
        {
            *timedOut = code == ETIMEDOUT;
        }
        if(code == 0)
        {
            return descriptor;
        }
        if(code == ETIMEDOUT)
        {
            error = "the editor on the socket '" + path + "' accepted no connection within " + std::to_string(seconds) + " s: it is busy with other clients' commands";
            return InvalidSocket;
        }
        if(code == ENOENT)
        {
            error = "there is no socket '" + path + "': no editor listens there (msim-editor --listen)";
        }
        else if(code == ECONNREFUSED)
        {
            error = "nobody listens on the socket '" + path + "': the editor that made it is gone";
        }
        else if(code != ENAMETOOLONG || error.empty())
        {
            error = "cannot connect to the socket '" + path + "': " + describeError(code);
        }
        return InvalidSocket;
    }

    bool isUnixSocketFile(const std::string& path)
    {
        struct stat info = {};
        return ::lstat(path.c_str(), &info) == 0 && S_ISSOCK(info.st_mode);
    }

    void ignoreBrokenPipes()
    {
        std::signal(SIGPIPE, SIG_IGN);
    }

    void closeDescriptor(SocketHandle& descriptor)
    {
        if(descriptor != InvalidSocket)
        {
            ::close(static_cast<int32_t>(descriptor));
            descriptor = InvalidSocket;
        }
    }

    SocketIoResult readSocket(SocketHandle descriptor, char* buffer, uint64_t size, uint64_t& transferred)
    {
        transferred = 0;
        if(descriptor == InvalidSocket)
        {
            return SocketIoResult::CLOSED;
        }
        int64_t received = 0;
        do
        {
            received = ::recv(static_cast<int32_t>(descriptor), buffer, size, MSG_DONTWAIT);
        } while(received < 0 && errno == EINTR);
        if(received > 0)
        {
            transferred = static_cast<uint64_t>(received);
            return SocketIoResult::OK;
        }
        if(received == 0 || errno == ECONNRESET || errno == EPIPE)
        {
            return SocketIoResult::CLOSED;
        }
        if(errno == EAGAIN || errno == EWOULDBLOCK)
        {
            return SocketIoResult::WOULD_BLOCK;
        }
        return SocketIoResult::FAILED;
    }

    SocketIoResult writeSocket(SocketHandle descriptor, const char* data, uint64_t size, uint64_t& transferred)
    {
        transferred = 0;
        if(descriptor == InvalidSocket)
        {
            return SocketIoResult::CLOSED;
        }
        int64_t written = 0;
        do
        {
            written = ::send(static_cast<int32_t>(descriptor), data, size, MSG_NOSIGNAL | MSG_DONTWAIT);
        } while(written < 0 && errno == EINTR);
        if(written > 0)
        {
            transferred = static_cast<uint64_t>(written);
            return SocketIoResult::OK;
        }
        if(written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            return SocketIoResult::WOULD_BLOCK;
        }
        if(written == 0 || errno == ECONNRESET || errno == EPIPE)
        {
            return SocketIoResult::CLOSED;
        }
        return SocketIoResult::FAILED;
    }

    int32_t pollSockets(SocketPollEntry* entries, uint64_t count, int32_t timeoutMilliseconds)
    {
        if(count == 0 || entries == nullptr)
        {
            return ::poll(nullptr, 0, std::max(timeoutMilliseconds, 0));
        }
        std::vector<pollfd> fds(count);
        for(uint64_t i = 0; i < count; ++i)
        {
            fds[i].fd = static_cast<int32_t>(entries[i].Descriptor);
            fds[i].events = static_cast<int16_t>(((entries[i].Events & PollRead) != 0 ? POLLIN : 0) | ((entries[i].Events & PollWrite) != 0 ? POLLOUT : 0));
            fds[i].revents = 0;
        }
        int32_t ready = 0;
        do
        {
            ready = ::poll(fds.data(), count, std::max(timeoutMilliseconds, 0));
        } while(ready < 0 && errno == EINTR);
        if(ready > 0)
        {
            for(uint64_t i = 0; i < count; ++i)
            {
                uint16_t revents = 0;
                if((fds[i].revents & POLLIN) != 0)
                {
                    revents |= PollRead;
                }
                if((fds[i].revents & POLLOUT) != 0)
                {
                    revents |= PollWrite;
                }
                if((fds[i].revents & (POLLERR | POLLNVAL)) != 0)
                {
                    revents |= PollError;
                }
                if((fds[i].revents & POLLHUP) != 0)
                {
                    revents |= PollHangup;
                }
                entries[i].Revents = revents;
            }
        }
        else
        {
            for(uint64_t i = 0; i < count; ++i)
            {
                entries[i].Revents = 0;
            }
        }
        return ready;
    }
#endif

    LineClient::LineClient(uint64_t maxLineBytes)
        : mFramer(maxLineBytes)
    {
    }

    LineClient::~LineClient()
    {
        Close();
    }

    bool LineClient::Connect(const std::string& path, std::string& error, double seconds, bool* timedOut)
    {
        Close();
        mDescriptor = connectUnixSocket(path, error, seconds, timedOut);
        mEnded = false;
        return mDescriptor != InvalidSocket;
    }

    void LineClient::Attach(SocketHandle descriptor)
    {
        Close();
        mDescriptor = descriptor;
        mEnded = false;
    }

    bool LineClient::IsConnected() const
    {
        return mDescriptor != InvalidSocket;
    }

    void LineClient::Close()
    {
        closeDescriptor(mDescriptor);
    }

    bool LineClient::SendLine(std::string_view line, double timeoutSeconds)
    {
        std::string bytes(line);
        bytes += '\n';
        return SendBytes(bytes, timeoutSeconds);
    }

    bool LineClient::SendBytes(std::string_view bytes, double timeoutSeconds)
    {
        if(mDescriptor == InvalidSocket)
        {
            return false;
        }
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        uint64_t sent = 0;
        while(sent < bytes.size())
        {
            if(!waitFor(mDescriptor, PollWrite, start, timeoutSeconds))
            {
                return false;
            }
            uint64_t written = 0;
            const SocketIoResult status = writeSocket(mDescriptor, bytes.data() + sent, bytes.size() - sent, written);
            if(status == SocketIoResult::OK)
            {
                sent += written;
            }
            else if(status != SocketIoResult::WOULD_BLOCK)
            {
                return false;
            }
        }
        return true;
    }

    ReceiveStatus LineClient::ReceiveLine(std::string& line, double timeoutSeconds)
    {
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        // Bytes taken per read: a response of many megabytes arrives in a few hundred reads.
        char chunk[65536];
        while(true)
        {
            bool tooLong = false;
            if(mFramer.Next(line, tooLong))
            {
                return tooLong ? ReceiveStatus::TOO_LONG : ReceiveStatus::LINE;
            }
            if(mEnded || mDescriptor == InvalidSocket)
            {
                return ReceiveStatus::CLOSED;
            }
            if(!waitFor(mDescriptor, PollRead, start, timeoutSeconds))
            {
                return ReceiveStatus::TIMEOUT;
            }
            uint64_t received = 0;
            const SocketIoResult status = readSocket(mDescriptor, chunk, sizeof(chunk), received);
            if(status == SocketIoResult::OK)
            {
                mFramer.Feed(std::string_view(chunk, received));
            }
            else if(status == SocketIoResult::CLOSED)
            {
                mEnded = true;
                mFramer.Finish();
            }
            else if(status != SocketIoResult::WOULD_BLOCK)
            {
                return ReceiveStatus::FAILED;
            }
        }
    }

    SocketHandle LineClient::GetDescriptor() const
    {
        return mDescriptor;
    }
}
