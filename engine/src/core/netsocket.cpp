#include "netsocket.h"

#include <chrono>
#include <cstring>
#include <mutex>

#ifdef _WIN32
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <winsock2.h>
    #include <ws2tcpip.h>
#else
    #include <cerrno>
    #include <fcntl.h>
    #include <netdb.h>
    #include <netinet/in.h>
    #include <netinet/tcp.h>
    #include <sys/select.h>
    #include <sys/socket.h>
    #include <sys/types.h>
    #include <unistd.h>
#endif

namespace mse
{
    namespace
    {
#ifdef _WIN32
        using NativeSocket = SOCKET;
        constexpr NativeSocket NativeInvalid = INVALID_SOCKET;

        bool ensureSocketsInit(std::string& error)
        {
            static std::once_flag once;
            static int wsaResult = 0;
            std::call_once(once, []()
                           {
                               WSADATA data{};
                               wsaResult = WSAStartup(MAKEWORD(2, 2), &data);
                           });
            if(wsaResult != 0)
            {
                error = "WSAStartup failed with code " + std::to_string(wsaResult);
                return false;
            }
            return true;
        }

        int lastSocketError()
        {
            return WSAGetLastError();
        }

        bool isWouldBlock(int code)
        {
            return code == WSAEWOULDBLOCK;
        }

        bool isInProgress(int code)
        {
            return code == WSAEWOULDBLOCK || code == WSAEINPROGRESS;
        }

        std::string formatSocketError(int code)
        {
            return "socket error " + std::to_string(code);
        }

        bool setNonBlocking(NativeSocket sock)
        {
            u_long mode = 1;
            return ioctlsocket(sock, FIONBIO, &mode) == 0;
        }

        void closeNative(NativeSocket sock)
        {
            closesocket(sock);
        }

        constexpr int SendFlags = 0;
#else
        using NativeSocket = int;
        constexpr NativeSocket NativeInvalid = -1;

        bool ensureSocketsInit(std::string&)
        {
            return true;
        }

        int lastSocketError()
        {
            return errno;
        }

        bool isWouldBlock(int code)
        {
            return code == EAGAIN || code == EWOULDBLOCK;
        }

        bool isInProgress(int code)
        {
            return code == EINPROGRESS || code == EAGAIN || code == EWOULDBLOCK;
        }

        std::string formatSocketError(int code)
        {
            return std::string(std::strerror(code)) + " (" + std::to_string(code) + ")";
        }

        bool setNonBlocking(NativeSocket sock)
        {
            const int flags = fcntl(sock, F_GETFL, 0);
            return flags >= 0 && fcntl(sock, F_SETFL, flags | O_NONBLOCK) == 0;
        }

        void closeNative(NativeSocket sock)
        {
            close(sock);
        }

    #ifdef MSG_NOSIGNAL
        constexpr int SendFlags = MSG_NOSIGNAL;
    #else
        constexpr int SendFlags = 0;
    #endif
#endif

        NativeSocket toNative(uintptr_t handle)
        {
            return static_cast<NativeSocket>(handle);
        }

        uintptr_t fromNative(NativeSocket sock)
        {
            return static_cast<uintptr_t>(sock);
        }

        bool isBroadcastHost(std::string_view host)
        {
            if(host == "255.255.255.255")
            {
                return true;
            }
            return host.size() > 4 && host.substr(host.size() - 4) == ".255";
        }

        void suppressSigpipe(NativeSocket sock)
        {
#if defined(SO_NOSIGPIPE) && !defined(_WIN32)
            const int yes = 1;
            setsockopt(sock, SOL_SOCKET, SO_NOSIGPIPE, &yes, sizeof(yes));
#else
            (void)sock;
#endif
        }

        bool waitConnectReady(NativeSocket sock, uint32_t timeoutMs, int& outSoError)
        {
            outSoError = 0;
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
            for(;;)
            {
                const auto now = std::chrono::steady_clock::now();
                const int64_t remainingUs = std::chrono::duration_cast<std::chrono::microseconds>(deadline - now).count();
                const int64_t clampedUs = remainingUs > 0 ? remainingUs : 0;
                timeval tv{};
                tv.tv_sec = static_cast<long>(clampedUs / 1000000);
                tv.tv_usec = static_cast<long>(clampedUs % 1000000);

                fd_set writeSet;
                fd_set exceptSet;
                FD_ZERO(&writeSet);
                FD_ZERO(&exceptSet);
                FD_SET(sock, &writeSet);
                FD_SET(sock, &exceptSet);

#ifdef _WIN32
                const int nfds = 0;
#else
                const int nfds = sock + 1;
#endif
                const int ready = select(nfds, nullptr, &writeSet, &exceptSet, &tv);
                if(ready < 0)
                {
#ifndef _WIN32
                    if(errno == EINTR && remainingUs > 0)
                    {
                        continue;
                    }
#endif
                    outSoError = lastSocketError();
                    return false;
                }
                if(ready == 0)
                {
                    return false;
                }
                int soErr = 0;
                socklen_t len = sizeof(soErr);
                if(getsockopt(sock, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&soErr), &len) != 0)
                {
                    outSoError = lastSocketError();
                    return false;
                }
                if(soErr != 0)
                {
                    outSoError = soErr;
                    return false;
                }
                if(FD_ISSET(sock, &writeSet))
                {
                    return true;
                }
                return false;
            }
        }

        bool waitWritable(NativeSocket sock, uint32_t timeoutMs)
        {
            timeval tv{};
            tv.tv_sec = static_cast<long>(timeoutMs / 1000u);
            tv.tv_usec = static_cast<long>((timeoutMs % 1000u) * 1000u);
            fd_set writeSet;
            FD_ZERO(&writeSet);
            FD_SET(sock, &writeSet);
#ifdef _WIN32
            const int nfds = 0;
#else
            const int nfds = sock + 1;
#endif
            return select(nfds, nullptr, &writeSet, nullptr, &tv) > 0 && FD_ISSET(sock, &writeSet);
        }
    }

    NetSocket::~NetSocket()
    {
        Close();
    }

    NetSocket::NetSocket(NetSocket&& other) noexcept
        : mHandle(other.mHandle), mIsUdp(other.mIsUdp)
    {
        other.mHandle = InvalidHandle;
        other.mIsUdp = false;
    }

    NetSocket& NetSocket::operator=(NetSocket&& other) noexcept
    {
        if(this != &other)
        {
            Close();
            mHandle = other.mHandle;
            mIsUdp = other.mIsUdp;
            other.mHandle = InvalidHandle;
            other.mIsUdp = false;
        }
        return *this;
    }

    bool NetSocket::OpenUdp(std::string_view host, uint16_t port, std::string& error)
    {
        Close();
        if(!ensureSocketsInit(error))
        {
            return false;
        }
        if(host.empty())
        {
            error = "host is empty";
            return false;
        }
        const std::string hostStr(host);
        const std::string portStr = std::to_string(port);
        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_DGRAM;
        hints.ai_protocol = IPPROTO_UDP;

        addrinfo* list = nullptr;
        const int gai = getaddrinfo(hostStr.c_str(), portStr.c_str(), &hints, &list);
        if(gai != 0 || list == nullptr)
        {
            error = "cannot resolve '" + hostStr + ":" + portStr + "'";
            return false;
        }

        const bool broadcast = isBroadcastHost(host);
        int lastErr = 0;
        for(const addrinfo* ai = list; ai != nullptr; ai = ai->ai_next)
        {
            const NativeSocket sock = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
            if(sock == NativeInvalid)
            {
                lastErr = lastSocketError();
                continue;
            }
            suppressSigpipe(sock);
            if(broadcast && ai->ai_family == AF_INET)
            {
                const int yes = 1;
                setsockopt(sock, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char*>(&yes), sizeof(yes));
            }
            if(!setNonBlocking(sock))
            {
                lastErr = lastSocketError();
                closeNative(sock);
                continue;
            }
            if(connect(sock, ai->ai_addr, static_cast<int>(ai->ai_addrlen)) != 0)
            {
                lastErr = lastSocketError();
                closeNative(sock);
                continue;
            }
            mHandle = fromNative(sock);
            mIsUdp = true;
            freeaddrinfo(list);
            return true;
        }
        freeaddrinfo(list);
        error = "UDP open failed for '" + hostStr + ":" + portStr + "': " + formatSocketError(lastErr);
        return false;
    }

    bool NetSocket::ConnectTcp(std::string_view host, uint16_t port, uint32_t timeoutMs, std::string& error)
    {
        Close();
        if(!ensureSocketsInit(error))
        {
            return false;
        }
        if(host.empty())
        {
            error = "host is empty";
            return false;
        }
        const std::string hostStr(host);
        const std::string portStr = std::to_string(port);
        addrinfo hints{};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;

        addrinfo* list = nullptr;
        const int gai = getaddrinfo(hostStr.c_str(), portStr.c_str(), &hints, &list);
        if(gai != 0 || list == nullptr)
        {
            error = "cannot resolve '" + hostStr + ":" + portStr + "'";
            return false;
        }

        int lastErr = 0;
        bool timedOut = false;
        for(const addrinfo* ai = list; ai != nullptr; ai = ai->ai_next)
        {
            const NativeSocket sock = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
            if(sock == NativeInvalid)
            {
                lastErr = lastSocketError();
                continue;
            }
            suppressSigpipe(sock);
            const int yes = 1;
            setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&yes), sizeof(yes));
            if(!setNonBlocking(sock))
            {
                lastErr = lastSocketError();
                closeNative(sock);
                continue;
            }
            const int rc = connect(sock, ai->ai_addr, static_cast<int>(ai->ai_addrlen));
            if(rc == 0)
            {
                mHandle = fromNative(sock);
                mIsUdp = false;
                freeaddrinfo(list);
                return true;
            }
            const int err = lastSocketError();
            if(isInProgress(err))
            {
                int soErr = 0;
                if(waitConnectReady(sock, timeoutMs, soErr))
                {
                    mHandle = fromNative(sock);
                    mIsUdp = false;
                    freeaddrinfo(list);
                    return true;
                }
                if(soErr == 0)
                {
                    timedOut = true;
                }
                else
                {
                    lastErr = soErr;
                }
            }
            else
            {
                lastErr = err;
            }
            closeNative(sock);
        }
        freeaddrinfo(list);
        if(lastErr != 0)
        {
            error = "TCP connect failed for '" + hostStr + ":" + portStr + "': " + formatSocketError(lastErr);
        }
        else if(timedOut)
        {
            error = "TCP connect timed out for '" + hostStr + ":" + portStr + "'";
        }
        else
        {
            error = "TCP connect failed for '" + hostStr + ":" + portStr + "'";
        }
        return false;
    }

    bool NetSocket::SendUdp(const void* data, uint64_t size, std::string& error)
    {
        if(!IsOpen() || !mIsUdp)
        {
            error = "UDP socket is not open";
            return false;
        }
        if(size > MaxUdpDatagramBytes)
        {
            error = "UDP datagram exceeds 65000 byte limit";
            return false;
        }
        const NativeSocket sock = toNative(mHandle);
        const auto sent = send(sock, static_cast<const char*>(data), static_cast<int>(size), SendFlags);
        if(sent < 0 || static_cast<uint64_t>(sent) != size)
        {
            const int err = lastSocketError();
            error = isWouldBlock(err) ? std::string("UDP send buffer full") : ("UDP send failed: " + formatSocketError(err));
            return false;
        }
        return true;
    }

    bool NetSocket::SendTcpNonBlocking(const void* data, uint64_t size, uint32_t pollTimeoutMs, std::string& error)
    {
        if(!IsOpen() || mIsUdp)
        {
            error = "TCP socket is not open";
            return false;
        }
        const NativeSocket sock = toNative(mHandle);
        const char* ptr = static_cast<const char*>(data);
        uint64_t remaining = size;
        while(remaining > 0)
        {
            const int chunk = remaining > 65536u ? 65536 : static_cast<int>(remaining);
            const auto sent = send(sock, ptr, chunk, SendFlags);
            if(sent > 0)
            {
                ptr += sent;
                remaining -= static_cast<uint64_t>(sent);
                continue;
            }
            const int err = lastSocketError();
#ifndef _WIN32
            if(sent < 0 && err == EINTR)
            {
                continue;
            }
#endif
            if(sent < 0 && isWouldBlock(err))
            {
                if(pollTimeoutMs > 0 && waitWritable(sock, pollTimeoutMs))
                {
                    continue;
                }
                error = "TCP send would block";
                return false;
            }
            error = "TCP send failed: " + formatSocketError(err);
            return false;
        }
        return true;
    }

    bool NetSocket::RecvNonBlocking(void* buffer, uint64_t maxBytes, uint64_t& outRead, bool& peerClosed, std::string& error)
    {
        outRead = 0;
        peerClosed = false;
        if(!IsOpen())
        {
            error = "socket is not open";
            return false;
        }
        if(maxBytes == 0)
        {
            return true;
        }
        const NativeSocket sock = toNative(mHandle);
        const int cap = maxBytes > 65536u ? 65536 : static_cast<int>(maxBytes);
        const auto got = recv(sock, static_cast<char*>(buffer), cap, 0);
        if(got > 0)
        {
            outRead = static_cast<uint64_t>(got);
            return true;
        }
        if(got == 0)
        {
            peerClosed = true;
            return true;
        }
        const int err = lastSocketError();
        if(isWouldBlock(err))
        {
            return true;
        }
        error = "socket recv failed: " + formatSocketError(err);
        return false;
    }

    bool NetSocket::WaitReadable(uint32_t timeoutMs)
    {
        if(!IsOpen())
        {
            return false;
        }
        const NativeSocket sock = toNative(mHandle);
        timeval tv{};
        tv.tv_sec = static_cast<long>(timeoutMs / 1000u);
        tv.tv_usec = static_cast<long>((timeoutMs % 1000u) * 1000u);
        fd_set readSet;
        FD_ZERO(&readSet);
        FD_SET(sock, &readSet);
#ifdef _WIN32
        const int nfds = 0;
#else
        const int nfds = sock + 1;
#endif
        return select(nfds, &readSet, nullptr, nullptr, &tv) > 0 && FD_ISSET(sock, &readSet);
    }

    void NetSocket::Close()
    {
        if(mHandle != InvalidHandle)
        {
            const NativeSocket sock = toNative(mHandle);
            if(!mIsUdp)
            {
#ifdef _WIN32
                shutdown(sock, SD_SEND);
#else
                shutdown(sock, SHUT_WR);
#endif
                // Drain any already-buffered incoming bytes non-blockingly so closesocket() sends a graceful FIN
                // instead of a TCP RST (RFC 1122 §4.2.2.13) that could discard queued outgoing disconnect frames.
                char drain[256];
                for(int i = 0; i < 8; ++i)
                {
                    if(recv(sock, drain, sizeof(drain), 0) <= 0)
                    {
                        break;
                    }
                }
            }
            closeNative(sock);
            mHandle = InvalidHandle;
        }
        mIsUdp = false;
    }

    bool NetSocket::IsOpen() const
    {
        return mHandle != InvalidHandle;
    }

    bool NetSocket::IsUdp() const
    {
        return mIsUdp;
    }
}
