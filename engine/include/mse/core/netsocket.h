#pragma once

#include <cstdint>
#include <string>
#include <string_view>

// Cross-platform non-blocking UDP / TCP client socket wrapper (WinSock2 on Windows, BSD sockets on POSIX).
// Zero background threads, no exceptions, no OS socket headers leaked to callers, and zero heap allocations
// on successful hot-path send/recv calls.
namespace mse
{
    // Safe maximum single UDP datagram payload size (below IPv4 65507-byte limit).
    inline constexpr uint64_t MaxUdpDatagramBytes = 65000;

    class NetSocket
    {
        public:
        NetSocket() = default;
        ~NetSocket();
        NetSocket(NetSocket&& other) noexcept;
        NetSocket& operator=(NetSocket&& other) noexcept;
        NetSocket(const NetSocket&) = delete;
        NetSocket& operator=(const NetSocket&) = delete;

        // Resolves `host:port`, opens a non-blocking UDP socket (enabling SO_BROADCAST for broadcast addresses),
        // and associates it with the remote peer via connect() so SendUdp needs zero per-step address lookups.
        bool OpenUdp(std::string_view host, uint16_t port, std::string& error);

        // Resolves `host:port` and connects a non-blocking TCP socket (TCP_NODELAY enabled, SIGPIPE suppressed)
        // with a strictly bounded select() timeout of `timeoutMs` milliseconds.
        bool ConnectTcp(std::string_view host, uint16_t port, uint32_t timeoutMs, std::string& error);

        // Sends a single non-blocking UDP datagram (refuses payloads larger than MaxUdpDatagramBytes).
        // Allocates nothing on success.
        bool SendUdp(const void* data, uint64_t size, std::string& error);

        // Sends `size` bytes over TCP without stalling the simulation step. When `pollTimeoutMs == 0`, returns
        // false immediately if the OS send buffer cannot accept the frame. Allocates nothing on success.
        bool SendTcpNonBlocking(const void* data, uint64_t size, uint32_t pollTimeoutMs, std::string& error);

        // Non-blocking receive. On EAGAIN/WSAEWOULDBLOCK returns true with outRead == 0 && !peerClosed.
        // On graceful peer EOF returns true with outRead == 0 && peerClosed == true.
        bool RecvNonBlocking(void* buffer, uint64_t maxBytes, uint64_t& outRead, bool& peerClosed, std::string& error);

        // Waits up to `timeoutMs` milliseconds for readability (useful for bounded handshakes).
        bool WaitReadable(uint32_t timeoutMs);

        void Close();
        bool IsOpen() const;
        bool IsUdp() const;

        private:
        static constexpr uintptr_t InvalidHandle = ~static_cast<uintptr_t>(0);

        uintptr_t mHandle = InvalidHandle;
        bool mIsUdp = false;
    };
}
