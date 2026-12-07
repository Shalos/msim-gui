#pragma once

#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "mse/protocol/lineframer.h"
#include "mse/protocol/unixsocket.h"

// The transports of the agent protocol: where messages come from and where the responses go. One hub serves all of
// them - the program's standard input and output (--stdio, --mcp) and the clients of a Unix domain socket
// (--listen) - and hands every complete message to a handler on the thread that calls Pump: the main thread,
// between two frames. There is no other thread: Pump reads what has arrived, executes, and writes what can be
// written, without ever waiting for a client.
//
// What a client can rely on:
//   - its messages are executed in the order it sent them, and its responses come in that order;
//   - messages of all connections are executed one at a time, in the order in which the hub read them complete; a
//     batch is executed as a whole, nothing of another connection in between;
//   - all connections work on the one document of the program: there is no isolation between clients;
//   - a message it sent in full is executed even if it disconnects before the response.
// What the hub guards against:
//   - a line longer than MaxLineBytes is answered with an error and never stored;
//   - a connection with MaxPendingMessages messages waiting is not read until some were executed (the sender blocks;
//     the one read that reached the bound may add the lines of its chunk, ReadChunkBytes at most);
//   - a socket client that does not read its responses is dropped when more than MaxOutputBytes wait for it; the
//     standard streams, which cannot be dropped, are neither read nor have their messages executed while more than
//     MaxOutputBytes of their responses wait (the program waits for its reader; other clients are served);
//   - more than MaxClients socket clients: the next one gets an error line and is closed;
//   - a peer of another user is closed at once (SO_PEERCRED).
namespace mse::editor
{
    struct TransportLimits
    {
        // Longest message line (16 MiB, as serveLines).
        uint64_t MaxLineBytes = 16ull * 1024 * 1024;
        // Socket clients at one time. Agents work one or two at a time; eight leaves room for tools next to them.
        uint32_t MaxClients = 8;
        // Complete messages of one connection that wait to be executed before the hub stops reading from it.
        uint32_t MaxPendingMessages = 64;
        // Response bytes that wait for one connection to take them (64 MiB: four of the largest responses); a
        // socket client beyond that is dropped.
        uint64_t MaxOutputBytes = 64ull * 1024 * 1024;
        // Bytes taken from one connection per round (64 KiB), so that one busy client does not starve the others.
        uint32_t ReadChunkBytes = 65536;
    };

    // Turns one message into its response line (empty: nothing is sent). RpcServer::HandleMessage and
    // McpServer::HandleMessage are such functions.
    using MessageHandler = std::function<std::string(std::string_view)>;

    struct TransportStats
    {
        uint64_t MessagesHandled = 0;
        uint64_t ClientsAccepted = 0;
        // Refused because MaxClients were connected.
        uint64_t ClientsRefused = 0;
        // Closed because the peer was another user's process.
        uint64_t ForeignPeers = 0;
        // Dropped because they did not read their responses.
        uint64_t ClientsDropped = 0;
        uint64_t OversizedLines = 0;
    };

    // Platform-safe stream handle: POSIX file descriptor on Linux/macOS, Win32 HANDLE on Windows.
    using StreamHandle = intptr_t;
    inline constexpr StreamHandle InvalidStream = -1;

    StreamHandle getStandardInputStream();
    StreamHandle getStandardOutputStream();

    class TransportHub
    {
        public:
        explicit TransportHub(TransportLimits limits = {});
        ~TransportHub();
        TransportHub(const TransportHub&) = delete;
        TransportHub& operator=(const TransportHub&) = delete;

        // Serves a pair of descriptors that the program was given (standard input and output): messages are read
        // from `input` until it ends, responses written to `output`. The descriptors are not closed and not made
        // non-blocking (they may be shared with the program that started this one). At most one stream.
        void AddStream(StreamHandle input, StreamHandle output, MessageHandler handler);
        // Listens on a socket file (mse/protocol/unixsocket.h says what is checked). Returns false with the reason.
        bool Listen(const std::string& path, MessageHandler handler, std::string& error);
        bool IsListening() const;
        const std::string& GetSocketPath() const;

        // One round: waits at most `waitMilliseconds` for something to arrive if no message is waiting, reads what
        // every connection has (one chunk each), executes waiting messages in arrival order - at least one if any
        // waits, more until `budgetSeconds` have passed or `stop` returns true (checked after every message: the
        // request to quit) - and writes what the connections take. Returns the number of messages executed.
        // Not re-entrant: a call from inside a handler returns 0.
        uint32_t Pump(int32_t waitMilliseconds, double budgetSeconds, const std::function<bool()>& stop = {});

        // True while the stream can still bring a message: its input has not ended, or messages of it wait.
        bool IsStreamActive() const;
        // Messages read and not yet executed, over all connections.
        uint32_t GetPendingCount() const;
        uint32_t GetClientCount() const;
        const TransportStats& GetStats() const;

        // Writes what waits for the stream's output, waiting at most `timeoutSeconds` for the reader. For the end
        // of a program whose responses must not be cut off. Returns false if something is left.
        bool FlushStream(double timeoutSeconds);
        // Closes the socket (its file is removed) and every client. The stream stays.
        void CloseSocket();

        private:
        struct Connection;
        struct Pending
        {
            uint64_t Connection = 0;
            std::string Text;
            bool TooLong = false;
        };

        Connection* Find(uint64_t id);
        void Accept();
        void Read(Connection& connection);
        void Write(Connection& connection);
        void Queue(Connection& connection, const std::string& response);
        void Drop(Connection& connection, const char* reason);
        void RemoveClosed();

        TransportLimits mLimits;
        std::vector<std::unique_ptr<Connection>> mConnections;
        std::deque<Pending> mPending;
        protocol::ListenSocket mSocket;
        MessageHandler mSocketHandler;
        uint64_t mNextId = 1;
        // Where the next round begins to read, so that no connection is always first.
        uint64_t mRotation = 0;
        bool mPumping = false;
        TransportStats mStats;
    };

    // Set by SIGINT and SIGTERM once installTerminationFlag was called: a program that only listens ends on them
    // as on app.quit, and removes its socket file.
    void installTerminationFlag();
    bool isTerminationRequested();
}
