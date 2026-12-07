#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "mse/protocol/lineframer.h"

// Unix domain sockets for the agent protocol: the editor listens on a socket file (msim-editor --listen), msimctl and
// other clients connect to it. There is no network listener of any kind: a socket file is reached only through the
// file system of the machine, and its mode and directory decide who may connect.
namespace mse::protocol
{
    // Platform-safe socket handle: POSIX file descriptor on Linux/macOS, WinSock SOCKET on Windows.
    using SocketHandle = intptr_t;
    inline constexpr SocketHandle InvalidSocket = -1;

    // The socket a program uses when none is named: "<XDG_RUNTIME_DIR>/msim-editor/editor.sock", or without that
    // variable "/tmp/msim-editor-<user number>/editor.sock" on POSIX; "%LOCALAPPDATA%\msim-editor\editor.sock"
    // (fallback "%TEMP%\msim-editor\editor.sock") on Windows. `create`: make the directory if it is missing (the
    // listening side). Returns false with the reason if the directory cannot be made, is not a directory, belongs
    // to another user or is open to others.
    bool getDefaultSocketPath(bool create, std::string& path, std::string& error);

    // A listening socket and the file it made.
    struct ListenSocket
    {
        // InvalidSocket: none.
        SocketHandle Descriptor = InvalidSocket;
        std::string Path;
        // The file's identity, so that only the file this socket made is removed at the end.
        uint64_t Device = 0;
        uint64_t Inode = 0;
    };

    // Creates the socket file `path` with mode 0600 (POSIX) and listens on it (non-blocking accept). Checks first:
    // the directory exists, belongs to the user and cannot be written by group or others (POSIX); the name is not
    // taken by anything but a socket; a socket file that nobody listens on (left by a program that died) is
    // replaced, one that answers is refused. Returns false with the reason.
    bool listenUnixSocket(const std::string& path, ListenSocket& socket, std::string& error);
    // Closes the socket and removes its file - if the file is still the one it made.
    void closeListenSocket(ListenSocket& socket);

    // The next waiting connection as a non-blocking descriptor, or InvalidSocket if none waits. `sameUser`: the
    // peer is a process of this program's user (SO_PEERCRED on Linux, SIO_AF_UNIX_GETPEERPID + token SID check on
    // Windows); false also where the platform cannot tell. The caller closes a connection it does not want.
    SocketHandle acceptUnixClient(const ListenSocket& socket, bool& sameUser);

    // Connects to a socket file. Returns a socket handle, or InvalidSocket with the reason: no such file, nobody
    // listening, not permitted, or - `timedOut` set - no connection within `seconds` (a listener that does not
    // accept while its queue of waiting connections is full).
    SocketHandle connectUnixSocket(const std::string& path, std::string& error, double seconds = 10.0, bool* timedOut = nullptr);

    // True if `path` exists and is a Unix domain socket file.
    bool isUnixSocketFile(const std::string& path);

    // Never: the process is not ended by a write to a connection whose reader is gone (SIGPIPE ignored on POSIX).
    void ignoreBrokenPipes();

    void closeDescriptor(SocketHandle& descriptor);

    enum class SocketIoResult : uint8_t
    {
        OK,
        WOULD_BLOCK,
        CLOSED,
        FAILED
    };

    // Non-blocking read and write on a connected socket handle. `transferred` is set when returning OK.
    SocketIoResult readSocket(SocketHandle descriptor, char* buffer, uint64_t size, uint64_t& transferred);
    SocketIoResult writeSocket(SocketHandle descriptor, const char* data, uint64_t size, uint64_t& transferred);

    inline constexpr uint16_t PollRead = 1u;
    inline constexpr uint16_t PollWrite = 2u;
    inline constexpr uint16_t PollError = 4u;
    inline constexpr uint16_t PollHangup = 8u;

    struct SocketPollEntry
    {
        SocketHandle Descriptor = InvalidSocket;
        uint16_t Events = 0;
        uint16_t Revents = 0;
    };

    // Polls socket handles. Returns > 0 if any handle has events, 0 on timeout, < 0 on error.
    int32_t pollSockets(SocketPollEntry* entries, uint64_t count, int32_t timeoutMilliseconds);

    enum class ReceiveStatus : uint8_t
    {
        LINE,
        // Nothing complete arrived in the time given.
        TIMEOUT,
        // The other side closed the connection (and no complete line is left).
        CLOSED,
        // A line longer than the limit arrived and was dropped.
        TOO_LONG,
        FAILED
    };

    // The client side of the line protocol on one connection: msimctl and the tests use it.
    class LineClient
    {
        public:
        // Longest response line a client takes by default: twice the server's request limit of 16 MiB, since a
        // response can be larger than a request.
        static constexpr uint64_t DefaultMaxLineBytes = 32ull * 1024 * 1024;

        explicit LineClient(uint64_t maxLineBytes = DefaultMaxLineBytes);
        ~LineClient();
        LineClient(const LineClient&) = delete;
        LineClient& operator=(const LineClient&) = delete;

        // connectUnixSocket's bound and timeout
        bool Connect(const std::string& path, std::string& error, double seconds = 10.0, bool* timedOut = nullptr);
        // Takes over a connected descriptor (a socket pair of a test).
        void Attach(SocketHandle descriptor);
        bool IsConnected() const;
        void Close();
        // Sends the bytes and a line end; waits at most `timeoutSeconds` for the other side to take them. Returns
        // false if it did not, or the connection is gone.
        bool SendLine(std::string_view line, double timeoutSeconds);
        // The same without the line end: for tests that send a message in pieces.
        bool SendBytes(std::string_view bytes, double timeoutSeconds);
        // The next line, waiting at most `timeoutSeconds` (0: only what is there already).
        ReceiveStatus ReceiveLine(std::string& line, double timeoutSeconds);
        SocketHandle GetDescriptor() const;

        private:
        SocketHandle mDescriptor = InvalidSocket;
        LineFramer mFramer;
        bool mEnded = false;
    };
}
