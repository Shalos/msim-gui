#include "transport.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstring>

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
#else
    #include <cerrno>

    #include <poll.h>
    #include <sys/socket.h>
    #include <unistd.h>
#endif

#include "mse/core/log.h"
#include "mse/editor/rpcserver.h"

namespace mse::editor
{
    namespace
    {
        // Bytes written to a stream per call: a pipe that poll reports writable takes this much without blocking
        // (PIPE_BUF on Linux), and the stream's descriptor is never made non-blocking.
        constexpr uint64_t StreamWriteBytes = 4096;

        std::atomic<bool> TerminationRequested{false};

        void onTerminationSignal(int)
        {
            TerminationRequested.store(true);
        }

        double secondsSince(std::chrono::steady_clock::time_point start)
        {
            return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        }

        bool isValidStreamHandle(StreamHandle handle)
        {
#ifdef _WIN32
            return handle != InvalidStream && handle != 0;
#else
            return handle >= 0;
#endif
        }

#ifdef _WIN32
        // Bounded poll slice (ms) when multiplexing sockets alongside pipe/console streams on Windows (Rule 24: no threads).
        constexpr int32_t WinMixedWaitSliceMs = 5;

        constexpr uint32_t FilePipeLocalInformationClass = 24u;
        constexpr uint32_t FilePipeConnectedState = 3u;

        // NTSTATUS codes indicating a broken/closed pipe or invalid handle.
        constexpr uint32_t NtStatusInvalidHandle = 0xC0000008u;
        constexpr uint32_t NtStatusEndOfFile = 0xC0000011u;
        constexpr uint32_t NtStatusPipeDisconnected = 0xC00000B0u;
        constexpr uint32_t NtStatusPipeClosing = 0xC00000B1u;
        constexpr uint32_t NtStatusPipeBroken = 0xC000014Bu;

        struct WinIoStatusBlock
        {
            union
            {
                int32_t Status;
                void* Pointer;
            };
            uintptr_t Information;
        };

        struct WinFilePipeLocalInformation
        {
            uint32_t NamedPipeType;
            uint32_t NamedPipeConfiguration;
            uint32_t MaximumInstances;
            uint32_t CurrentInstances;
            uint32_t InboundQuota;
            uint32_t ReadDataAvailable;
            uint32_t OutboundQuota;
            uint32_t WriteQuotaAvailable;
            uint32_t NamedPipeState;
            uint32_t NamedPipeEnd;
        };

        using NtQueryInformationFileFn = int32_t(NTAPI*)(HANDLE, WinIoStatusBlock*, void*, uint32_t, uint32_t);

        enum class PipeQueryStatus : uint8_t
        {
            OK,
            BROKEN,
            UNAVAILABLE
        };

        bool isBrokenNtStatus(uint32_t status)
        {
            return status == NtStatusPipeBroken || status == NtStatusPipeClosing || status == NtStatusPipeDisconnected || status == NtStatusInvalidHandle || status == NtStatusEndOfFile;
        }

        bool isBrokenPipeWinError(DWORD error)
        {
            return error == ERROR_BROKEN_PIPE || error == ERROR_NO_DATA || error == ERROR_PIPE_NOT_CONNECTED || error == ERROR_INVALID_HANDLE;
        }

        PipeQueryStatus queryPipeLocalInfo(HANDLE handle, WinFilePipeLocalInformation& info)
        {
            static const NtQueryInformationFileFn fn = []() -> NtQueryInformationFileFn
            {
                const HMODULE ntdll = ::GetModuleHandleW(L"ntdll.dll");
                if(ntdll == nullptr)
                {
                    return nullptr;
                }
                const FARPROC symbol = ::GetProcAddress(ntdll, "NtQueryInformationFile");
                if(symbol == nullptr)
                {
                    return nullptr;
                }
                NtQueryInformationFileFn typed = nullptr;
                static_assert(sizeof(typed) == sizeof(symbol));
                std::memcpy(&typed, &symbol, sizeof(typed));
                return typed;
            }();
            if(fn == nullptr)
            {
                return PipeQueryStatus::UNAVAILABLE;
            }
            WinIoStatusBlock statusBlock = {};
            const int32_t status = fn(handle, &statusBlock, &info, static_cast<uint32_t>(sizeof(info)), FilePipeLocalInformationClass);
            if(status >= 0 && statusBlock.Status >= 0)
            {
                return PipeQueryStatus::OK;
            }
            const uint32_t failedCode = status < 0 ? static_cast<uint32_t>(status) : static_cast<uint32_t>(statusBlock.Status);
            return isBrokenNtStatus(failedCode) ? PipeQueryStatus::BROKEN : PipeQueryStatus::UNAVAILABLE;
        }

        bool isConsoleInputReady(HANDLE handle)
        {
            DWORD mode = 0;
            if(::GetConsoleMode(handle, &mode) == 0)
            {
                // Non-console character device (e.g. NUL): ReadFile returns immediately (0 = EOF).
                return true;
            }
            const bool lineInput = (mode & ENABLE_LINE_INPUT) != 0;

            // Boundedly discard leading non-key events (mouse/focus/resize) so they cannot starve key events past
            // the peek window, without ever discarding queued KEY_EVENT records or blocking.
            for(uint32_t round = 0; round < 64; ++round)
            {
                DWORD count = 0;
                if(::GetNumberOfConsoleInputEvents(handle, &count) == 0 || count == 0)
                {
                    return false;
                }
                INPUT_RECORD batch[64];
                DWORD peeked = 0;
                const DWORD toPeek = std::min<DWORD>(count, 64);
                if(::PeekConsoleInputW(handle, batch, toPeek, &peeked) == 0 || peeked == 0)
                {
                    return false;
                }
                DWORD leadingNonKey = 0;
                while(leadingNonKey < peeked && batch[leadingNonKey].EventType != KEY_EVENT)
                {
                    ++leadingNonKey;
                }
                if(leadingNonKey == 0)
                {
                    break;
                }
                DWORD discarded = 0;
                if(::ReadConsoleInputW(handle, batch, leadingNonKey, &discarded) == 0 || discarded == 0)
                {
                    break;
                }
            }

            DWORD count = 0;
            if(::GetNumberOfConsoleInputEvents(handle, &count) == 0 || count == 0)
            {
                return false;
            }
            std::vector<INPUT_RECORD> records(std::min<DWORD>(count, 4096));
            DWORD read = 0;
            if(::PeekConsoleInputW(handle, records.data(), static_cast<DWORD>(records.size()), &read) == 0)
            {
                return false;
            }
            for(DWORD i = 0; i < read; ++i)
            {
                if(records[i].EventType == KEY_EVENT && records[i].Event.KeyEvent.bKeyDown != 0)
                {
                    const wchar_t ch = records[i].Event.KeyEvent.uChar.UnicodeChar;
                    if(lineInput)
                    {
                        if(ch == L'\r' || ch == L'\n' || ch == 0x1A)
                        {
                            return true;
                        }
                    }
                    else if(ch != 0)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        bool isStreamInputReady(StreamHandle handle)
        {
            if(!isValidStreamHandle(handle))
            {
                return true;
            }
            const HANDLE h = reinterpret_cast<HANDLE>(handle);
            const DWORD type = ::GetFileType(h);
            if(type == FILE_TYPE_DISK)
            {
                return true;
            }
            if(type == FILE_TYPE_PIPE)
            {
                DWORD available = 0;
                if(::PeekNamedPipe(h, nullptr, 0, nullptr, &available, nullptr) == 0)
                {
                    // Broken pipe / EOF: ready for Read() to finish the framer.
                    return true;
                }
                return available > 0;
            }
            if(type == FILE_TYPE_CHAR)
            {
                return isConsoleInputReady(h);
            }
            return true;
        }

        bool isStreamOutputReady(StreamHandle handle)
        {
            if(!isValidStreamHandle(handle))
            {
                return false;
            }
            const HANDLE h = reinterpret_cast<HANDLE>(handle);
            if(::GetFileType(h) == FILE_TYPE_PIPE)
            {
                WinFilePipeLocalInformation info = {};
                const PipeQueryStatus status = queryPipeLocalInfo(h, info);
                if(status == PipeQueryStatus::BROKEN)
                {
                    return true;
                }
                if(status != PipeQueryStatus::OK)
                {
                    return false;
                }
                return info.NamedPipeState != FilePipeConnectedState || info.WriteQuotaAvailable > 0;
            }
            return true;
        }

        BOOL WINAPI onConsoleCtrl(DWORD ctrlType)
        {
            switch(ctrlType)
            {
            case CTRL_C_EVENT:
            case CTRL_BREAK_EVENT:
            case CTRL_CLOSE_EVENT:
            case CTRL_SHUTDOWN_EVENT:
                TerminationRequested.store(true);
                return TRUE;
            default:
                return FALSE;
            }
        }
#endif
    }

    StreamHandle getStandardInputStream()
    {
#ifdef _WIN32
        const HANDLE handle = ::GetStdHandle(STD_INPUT_HANDLE);
        return handle == nullptr ? InvalidStream : reinterpret_cast<StreamHandle>(handle);
#else
        return static_cast<StreamHandle>(STDIN_FILENO);
#endif
    }

    StreamHandle getStandardOutputStream()
    {
#ifdef _WIN32
        const HANDLE handle = ::GetStdHandle(STD_OUTPUT_HANDLE);
        return handle == nullptr ? InvalidStream : reinterpret_cast<StreamHandle>(handle);
#else
        return static_cast<StreamHandle>(STDOUT_FILENO);
#endif
    }

    struct TransportHub::Connection
    {
        uint64_t Id = 0;
        // The descriptors: the same one for a socket client. InvalidStream once closed.
        StreamHandle Input = InvalidStream;
        StreamHandle Output = InvalidStream;
        bool IsStream = false;
        MessageHandler Handler;
        protocol::LineFramer Framer;
        // The input has ended (or failed): nothing more is read.
        bool InputEnded = false;
        // To be closed once its output is written (a refused client).
        bool CloseAfterOutput = false;
        // Closed: removed at the end of the round.
        bool Closed = false;
        // Messages of this connection in the hub's queue.
        uint32_t PendingMessages = 0;
        // Response bytes not yet taken; OutputStart is where the unwritten part begins.
        std::string Outgoing;
        uint64_t OutputStart = 0;

        explicit Connection(uint64_t maxLineBytes)
            : Framer(maxLineBytes)
        {
        }
    };

    TransportHub::TransportHub(TransportLimits limits)
        : mLimits(limits)
    {
        //a client that disappears must not end the program
        protocol::ignoreBrokenPipes();
    }

    TransportHub::~TransportHub()
    {
        CloseSocket();
    }

    void TransportHub::AddStream(StreamHandle input, StreamHandle output, MessageHandler handler)
    {
        std::unique_ptr<Connection> connection = std::make_unique<Connection>(mLimits.MaxLineBytes);
        connection->Id = mNextId++;
        connection->Input = input;
        connection->Output = output;
        connection->IsStream = true;
        connection->Handler = std::move(handler);
        mConnections.push_back(std::move(connection));
    }

    bool TransportHub::Listen(const std::string& path, MessageHandler handler, std::string& error)
    {
        CloseSocket();
        if(!protocol::listenUnixSocket(path, mSocket, error))
        {
            return false;
        }
        mSocketHandler = std::move(handler);
        return true;
    }

    bool TransportHub::IsListening() const
    {
        return mSocket.Descriptor != protocol::InvalidSocket;
    }

    const std::string& TransportHub::GetSocketPath() const
    {
        return mSocket.Path;
    }

    TransportHub::Connection* TransportHub::Find(uint64_t id)
    {
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            if(connection->Id == id)
            {
                return connection.get();
            }
        }
        return nullptr;
    }

    void TransportHub::Drop(Connection& connection, const char* reason)
    {
        if(connection.Closed)
        {
            return;
        }
        if(reason != nullptr)
        {
            logWarn("transport", "client {} dropped: {}", connection.Id, reason);
        }
        connection.Closed = true;
        connection.InputEnded = true;
        connection.Outgoing.clear();
        connection.OutputStart = 0;
        if(!connection.IsStream)
        {
            protocol::SocketHandle socket = connection.Input;
            protocol::closeDescriptor(socket);
        }
        connection.Input = InvalidStream;
        connection.Output = InvalidStream;
    }

    void TransportHub::Accept()
    {
        //at most a backlog's worth per round
        for(uint32_t i = 0; i < 16; ++i)
        {
            bool sameUser = false;
            protocol::SocketHandle descriptor = protocol::acceptUnixClient(mSocket, sameUser);
            if(descriptor == protocol::InvalidSocket)
            {
                return;
            }
            if(!sameUser)
            {
                mStats.ForeignPeers++;
                logWarn("transport", "a connection of another user was refused");
                protocol::closeDescriptor(descriptor);
                continue;
            }
            std::unique_ptr<Connection> connection = std::make_unique<Connection>(mLimits.MaxLineBytes);
            connection->Id = mNextId++;
            connection->Input = descriptor;
            connection->Output = descriptor;
            connection->Handler = mSocketHandler;
            if(GetClientCount() >= mLimits.MaxClients)
            {
                //told why, then closed; nothing is read from it
                mStats.ClientsRefused++;
                connection->InputEnded = true;
                connection->CloseAfterOutput = true;
                connection->Outgoing = makeRpcError(RpcServerBusy, "the editor has its " + std::to_string(mLimits.MaxClients) + " clients: try again when one has disconnected", ErrorTooManyClients) + "\n";
                logWarn("transport", "a connection was refused: {} clients are connected", mLimits.MaxClients);
            }
            else
            {
                mStats.ClientsAccepted++;
            }
            mConnections.push_back(std::move(connection));
        }
    }

    void TransportHub::Read(Connection& connection)
    {
        std::string chunk(mLimits.ReadChunkBytes, '\0');
        if(connection.IsStream)
        {
#ifdef _WIN32
            if(!isValidStreamHandle(connection.Input))
            {
                connection.InputEnded = true;
                connection.Framer.Finish();
            }
            else
            {
                const HANDLE handle = reinterpret_cast<HANDLE>(connection.Input);
                const DWORD type = ::GetFileType(handle);
                if(type == FILE_TYPE_PIPE)
                {
                    DWORD available = 0;
                    if(::PeekNamedPipe(handle, nullptr, 0, nullptr, &available, nullptr) == 0)
                    {
                        connection.InputEnded = true;
                        connection.Framer.Finish();
                    }
                    else if(available > 0)
                    {
                        const DWORD toRead = static_cast<DWORD>(std::min<uint64_t>(available, chunk.size()));
                        DWORD got = 0;
                        const BOOL readOk = ::ReadFile(handle, chunk.data(), toRead, &got, nullptr);
                        const DWORD readError = readOk != 0 ? ERROR_SUCCESS : ::GetLastError();
                        if((readOk != 0 || readError == ERROR_MORE_DATA) && got > 0)
                        {
                            connection.Framer.Feed(std::string_view(chunk.data(), static_cast<uint64_t>(got)));
                        }
                        else
                        {
                            connection.InputEnded = true;
                            connection.Framer.Finish();
                        }
                    }
                }
                else if(type == FILE_TYPE_DISK || type == FILE_TYPE_CHAR)
                {
                    if(type != FILE_TYPE_CHAR || isConsoleInputReady(handle))
                    {
                        DWORD got = 0;
                        if(::ReadFile(handle, chunk.data(), static_cast<DWORD>(chunk.size()), &got, nullptr) != 0 && got > 0)
                        {
                            connection.Framer.Feed(std::string_view(chunk.data(), static_cast<uint64_t>(got)));
                        }
                        else
                        {
                            connection.InputEnded = true;
                            connection.Framer.Finish();
                        }
                    }
                }
                else
                {
                    connection.InputEnded = true;
                    connection.Framer.Finish();
                }
            }
#else
            int64_t received = 0;
            do
            {
                received = ::read(static_cast<int32_t>(connection.Input), chunk.data(), chunk.size());
            } while(received < 0 && errno == EINTR);
            if(received > 0)
            {
                connection.Framer.Feed(std::string_view(chunk.data(), static_cast<uint64_t>(received)));
            }
            else if(received == 0 || (errno != EAGAIN && errno != EWOULDBLOCK))
            {
                connection.InputEnded = true;
                connection.Framer.Finish();
            }
#endif
        }
        else
        {
            uint64_t received = 0;
            const protocol::SocketIoResult status = protocol::readSocket(connection.Input, chunk.data(), chunk.size(), received);
            if(status == protocol::SocketIoResult::OK)
            {
                connection.Framer.Feed(std::string_view(chunk.data(), received));
            }
            else if(status != protocol::SocketIoResult::WOULD_BLOCK)
            {
                //the end of the input, or a connection that broke: what was sent complete is still executed
                connection.InputEnded = true;
                connection.Framer.Finish();
            }
        }
        std::string line;
        bool tooLong = false;
        while(connection.Framer.Next(line, tooLong))
        {
            if(!tooLong && line.find_first_not_of(" \t") == std::string::npos)
            {
                continue;
            }
            Pending pending;
            pending.Connection = connection.Id;
            pending.Text = std::move(line);
            pending.TooLong = tooLong;
            mPending.push_back(std::move(pending));
            connection.PendingMessages++;
        }
    }

    void TransportHub::Write(Connection& connection)
    {
        while(connection.OutputStart < connection.Outgoing.size())
        {
            const uint64_t left = connection.Outgoing.size() - connection.OutputStart;
            if(connection.IsStream)
            {
                if(!isValidStreamHandle(connection.Output))
                {
                    connection.Outgoing.clear();
                    connection.OutputStart = 0;
                    return;
                }
#ifdef _WIN32
                const HANDLE handle = reinterpret_cast<HANDLE>(connection.Output);
                uint64_t toWrite = std::min(left, StreamWriteBytes);
                bool usedNoWait = false;
                DWORD savedMode = PIPE_WAIT;
                DWORD readMode = 0;
                if(::GetFileType(handle) == FILE_TYPE_PIPE)
                {
                    WinFilePipeLocalInformation info = {};
                    const PipeQueryStatus status = queryPipeLocalInfo(handle, info);
                    if(status == PipeQueryStatus::BROKEN || (status == PipeQueryStatus::OK && info.NamedPipeState != FilePipeConnectedState))
                    {
                        //the reader is gone: nothing more can be said on this output; requests are still executed
                        connection.Outgoing.clear();
                        connection.OutputStart = 0;
                        connection.Output = InvalidStream;
                        return;
                    }
                    if(status == PipeQueryStatus::OK && info.WriteQuotaAvailable > 0)
                    {
                        toWrite = std::min(toWrite, static_cast<uint64_t>(info.WriteQuotaAvailable));
                    }
                    else
                    {
                        // Windows npfs.sys reports WriteQuotaAvailable == 0 both when a pipe is full and when
                        // a reader has a pending ReadFile IRP (the common case for MCP clients and subprocess pipes).
                        // Switch briefly to PIPE_NOWAIT so WriteFile satisfies a pending reader immediately and
                        // returns written == 0 without blocking when the pipe is genuinely full.
                        if(::GetNamedPipeHandleStateW(handle, &savedMode, nullptr, nullptr, nullptr, nullptr, 0) == 0)
                        {
                            if(isBrokenPipeWinError(::GetLastError()))
                            {
                                connection.Outgoing.clear();
                                connection.OutputStart = 0;
                                connection.Output = InvalidStream;
                            }
                            return;
                        }
                        readMode = savedMode & PIPE_READMODE_MESSAGE;
                        DWORD noWaitMode = readMode | PIPE_NOWAIT;
                        if(::SetNamedPipeHandleState(handle, &noWaitMode, nullptr, nullptr) == 0)
                        {
                            if(isBrokenPipeWinError(::GetLastError()))
                            {
                                connection.Outgoing.clear();
                                connection.OutputStart = 0;
                                connection.Output = InvalidStream;
                            }
                            return;
                        }
                        usedNoWait = true;
                    }
                }
                DWORD written = 0;
                const BOOL ok = ::WriteFile(handle, connection.Outgoing.data() + connection.OutputStart, static_cast<DWORD>(toWrite), &written, nullptr);
                if(usedNoWait)
                {
                    DWORD restoreMode = readMode | ((savedMode & PIPE_NOWAIT) != 0 ? PIPE_NOWAIT : PIPE_WAIT);
                    ::SetNamedPipeHandleState(handle, &restoreMode, nullptr, nullptr);
                }
                if(ok != 0 && written > 0)
                {
                    connection.OutputStart += static_cast<uint64_t>(written);
                    continue;
                }
                if(ok != 0 && written == 0 && usedNoWait)
                {
                    return;
                }
                connection.Outgoing.clear();
                connection.OutputStart = 0;
                connection.Output = InvalidStream;
                return;
#else
                //only as much as a writable pipe takes without blocking, and only if it is writable
                pollfd entry = {static_cast<int32_t>(connection.Output), POLLOUT, 0};
                if(::poll(&entry, 1, 0) <= 0 || (entry.revents & (POLLOUT | POLLERR | POLLHUP)) == 0)
                {
                    return;
                }
                const int64_t written = ::write(static_cast<int32_t>(connection.Output), connection.Outgoing.data() + connection.OutputStart, std::min(left, StreamWriteBytes));
                if(written > 0)
                {
                    connection.OutputStart += static_cast<uint64_t>(written);
                    continue;
                }
                if(written < 0 && errno == EINTR)
                {
                    continue;
                }
                if(written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
                {
                    return;
                }
                //the reader is gone: nothing more can be said on this output; requests are still executed
                connection.Outgoing.clear();
                connection.OutputStart = 0;
                connection.Output = InvalidStream;
                return;
#endif
            }
            uint64_t written = 0;
            const protocol::SocketIoResult status = protocol::writeSocket(connection.Output, connection.Outgoing.data() + connection.OutputStart, left, written);
            if(status == protocol::SocketIoResult::OK)
            {
                connection.OutputStart += written;
                continue;
            }
            if(status == protocol::SocketIoResult::WOULD_BLOCK)
            {
                return;
            }
            Drop(connection, nullptr);
            return;
        }
        connection.Outgoing.clear();
        connection.OutputStart = 0;
        if(connection.CloseAfterOutput)
        {
            Drop(connection, nullptr);
        }
    }

    void TransportHub::Queue(Connection& connection, const std::string& response)
    {
        if(connection.Closed || !isValidStreamHandle(connection.Output) || response.empty())
        {
            return;
        }
        if(connection.OutputStart > 0 && connection.OutputStart == connection.Outgoing.size())
        {
            connection.Outgoing.clear();
            connection.OutputStart = 0;
        }
        const uint64_t waiting = connection.Outgoing.size() - connection.OutputStart;
        if(!connection.IsStream && waiting + response.size() + 1 > mLimits.MaxOutputBytes && waiting > 0)
        {
            //it does not read what it asked for
            mStats.ClientsDropped++;
            Drop(connection, "it does not read its responses");
            return;
        }
        if(connection.OutputStart > 0)
        {
            connection.Outgoing.erase(0, connection.OutputStart);
            connection.OutputStart = 0;
        }
        connection.Outgoing += response;
        connection.Outgoing += '\n';
        Write(connection);
        if(!connection.Closed && !connection.IsStream && connection.Outgoing.size() - connection.OutputStart > mLimits.MaxOutputBytes)
        {
            mStats.ClientsDropped++;
            Drop(connection, "it does not read its responses");
        }
    }

    void TransportHub::RemoveClosed()
    {
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            //a socket client whose input ended, with nothing left to execute or to send, is done
            if(!connection->IsStream && !connection->Closed && connection->InputEnded && connection->PendingMessages == 0 && connection->OutputStart == connection->Outgoing.size())
            {
                Drop(*connection, nullptr);
            }
        }
        std::erase_if(mConnections, [](const std::unique_ptr<Connection>& connection)
                      {
                          return connection->Closed && !connection->IsStream && connection->PendingMessages == 0;
                      });
    }

    uint32_t TransportHub::Pump(int32_t waitMilliseconds, double budgetSeconds, const std::function<bool()>& stop)
    {
        if(mPumping)
        {
            return 0;
        }
        mPumping = true;
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();

        //a message waits for execution unless its stream's responses are not read (then only its output can move on)
        const bool runnable = std::any_of(mPending.begin(), mPending.end(), [this](const Pending& pending)
                                          {
                                              const Connection* owner = Find(pending.Connection);
                                              return owner == nullptr || !owner->IsStream || owner->Outgoing.size() - owner->OutputStart <= mLimits.MaxOutputBytes;
                                          });
        const int32_t totalWait = runnable ? 0 : std::max(waitMilliseconds, 0);

#ifdef _WIN32
        std::vector<protocol::SocketPollEntry> socketEntries;
        std::vector<Connection*> socketOwners;
        struct StreamPoll
        {
            Connection* Owner = nullptr;
            bool WantsInput = false;
            bool WantsOutput = false;
            bool InputReady = false;
            bool OutputReady = false;
        };
        std::vector<StreamPoll> streamEntries;

        if(mSocket.Descriptor != protocol::InvalidSocket)
        {
            socketEntries.push_back({mSocket.Descriptor, protocol::PollRead, 0});
            socketOwners.push_back(nullptr);
        }
        for(uint64_t i = 0; i < mConnections.size(); ++i)
        {
            Connection& connection = *mConnections[(i + mRotation) % mConnections.size()];
            if(connection.Closed)
            {
                continue;
            }
            const bool outputFull = connection.Outgoing.size() - connection.OutputStart > mLimits.MaxOutputBytes;
            const bool wantsInput = !connection.InputEnded && connection.PendingMessages < mLimits.MaxPendingMessages && !(connection.IsStream && outputFull);
            const bool wantsOutput = connection.OutputStart < connection.Outgoing.size() && isValidStreamHandle(connection.Output);
            if(connection.IsStream)
            {
                if(wantsInput || wantsOutput)
                {
                    streamEntries.push_back({&connection, wantsInput, wantsOutput, false, false});
                }
            }
            else if(wantsInput || wantsOutput)
            {
                socketEntries.push_back({connection.Input, static_cast<uint16_t>((wantsInput ? protocol::PollRead : 0u) | (wantsOutput ? protocol::PollWrite : 0u)), 0});
                socketOwners.push_back(&connection);
            }
        }
        mRotation++;

        const auto checkStreams = [&]() -> bool
        {
            bool anyReady = false;
            for(StreamPoll& entry : streamEntries)
            {
                entry.InputReady = entry.WantsInput && isStreamInputReady(entry.Owner->Input);
                entry.OutputReady = entry.WantsOutput && isStreamOutputReady(entry.Owner->Output);
                if(entry.WantsOutput && !entry.OutputReady && !entry.Owner->Closed)
                {
                    // A pipe with WriteQuotaAvailable == 0 may have a pending reader IRP: try a non-blocking
                    // write directly; only treat it as blocked if no progress was made.
                    const uint64_t remainingBefore = entry.Owner->Outgoing.size() - entry.Owner->OutputStart;
                    const StreamHandle outputBefore = entry.Owner->Output;
                    Write(*entry.Owner);
                    const uint64_t remainingAfter = entry.Owner->Outgoing.size() - entry.Owner->OutputStart;
                    if(remainingAfter < remainingBefore || entry.Owner->Output != outputBefore)
                    {
                        anyReady = true;
                        entry.WantsOutput = entry.Owner->OutputStart < entry.Owner->Outgoing.size() && isValidStreamHandle(entry.Owner->Output);
                    }
                }
                anyReady = anyReady || entry.InputReady || entry.OutputReady;
            }
            return anyReady;
        };

        int32_t socketsReady = 0;
        const bool streamReadyNow = checkStreams();
        if(streamReadyNow || totalWait == 0)
        {
            if(!socketEntries.empty())
            {
                socketsReady = protocol::pollSockets(socketEntries.data(), socketEntries.size(), 0);
            }
        }
        else
        {
            const std::chrono::steady_clock::time_point deadline = start + std::chrono::milliseconds(totalWait);
            while(!isTerminationRequested())
            {
                const int64_t remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
                const int32_t remainingMs = remaining <= 0 ? 0 : static_cast<int32_t>(std::min<int64_t>(remaining, totalWait));
                const int32_t sliceMs = streamEntries.empty() ? remainingMs : std::min(remainingMs, WinMixedWaitSliceMs);
                if(!socketEntries.empty())
                {
                    socketsReady = protocol::pollSockets(socketEntries.data(), socketEntries.size(), sliceMs);
                    if(socketsReady != 0)
                    {
                        break;
                    }
                }
                else if(sliceMs > 0)
                {
                    ::Sleep(static_cast<DWORD>(sliceMs));
                }
                if(checkStreams() || remainingMs <= sliceMs)
                {
                    break;
                }
            }
        }

        if(socketsReady > 0)
        {
            for(uint64_t i = 0; i < socketEntries.size(); ++i)
            {
                if(socketEntries[i].Revents == 0)
                {
                    continue;
                }
                Connection* connection = socketOwners[i];
                if(connection == nullptr)
                {
                    Accept();
                    continue;
                }
                if(connection->Closed)
                {
                    continue;
                }
                if((socketEntries[i].Events & protocol::PollWrite) != 0 && (socketEntries[i].Revents & (protocol::PollWrite | protocol::PollError | protocol::PollHangup)) != 0)
                {
                    Write(*connection);
                }
                if(!connection->Closed && (socketEntries[i].Events & protocol::PollRead) != 0 && (socketEntries[i].Revents & (protocol::PollRead | protocol::PollError | protocol::PollHangup)) != 0 && !connection->InputEnded)
                {
                    Read(*connection);
                }
            }
        }
        for(const StreamPoll& entry : streamEntries)
        {
            if(entry.Owner->Closed)
            {
                continue;
            }
            if(entry.OutputReady)
            {
                Write(*entry.Owner);
            }
            if(!entry.Owner->Closed && entry.InputReady && !entry.Owner->InputEnded)
            {
                Read(*entry.Owner);
            }
        }
#else
        //what can be read or written now; wait only if there is nothing to execute
        std::vector<pollfd> entries;
        std::vector<Connection*> owners;
        if(mSocket.Descriptor != protocol::InvalidSocket)
        {
            entries.push_back({static_cast<int32_t>(mSocket.Descriptor), POLLIN, 0});
            owners.push_back(nullptr);
        }
        for(uint64_t i = 0; i < mConnections.size(); ++i)
        {
            Connection& connection = *mConnections[(i + mRotation) % mConnections.size()];
            if(connection.Closed)
            {
                continue;
            }
            //the standard streams too stop reading while more than MaxOutputBytes of their responses wait: a reader
            //that does not read its answers holds its own requests back, not the editor's memory without bound
            const bool outputFull = connection.Outgoing.size() - connection.OutputStart > mLimits.MaxOutputBytes;
            const bool wantsInput = !connection.InputEnded && connection.PendingMessages < mLimits.MaxPendingMessages && !(connection.IsStream && outputFull);
            const bool wantsOutput = connection.OutputStart < connection.Outgoing.size() && isValidStreamHandle(connection.Output);
            if(connection.IsStream)
            {
                //two descriptors
                if(wantsInput)
                {
                    entries.push_back({static_cast<int32_t>(connection.Input), POLLIN, 0});
                    owners.push_back(&connection);
                }
                if(wantsOutput)
                {
                    entries.push_back({static_cast<int32_t>(connection.Output), POLLOUT, 0});
                    owners.push_back(&connection);
                }
            }
            else if(wantsInput || wantsOutput)
            {
                entries.push_back({static_cast<int32_t>(connection.Input), static_cast<int16_t>((wantsInput ? POLLIN : 0) | (wantsOutput ? POLLOUT : 0)), 0});
                owners.push_back(&connection);
            }
        }
        mRotation++;
        int32_t ready = 0;
        if(!entries.empty())
        {
            ready = ::poll(entries.data(), entries.size(), totalWait);
        }
        else if(!runnable && waitMilliseconds > 0)
        {
            //nothing to wait on: the caller's loop must not spin
            ::poll(nullptr, 0, waitMilliseconds);
        }
        if(ready > 0)
        {
            for(uint64_t i = 0; i < entries.size(); ++i)
            {
                if(entries[i].revents == 0)
                {
                    continue;
                }
                Connection* connection = owners[i];
                if(connection == nullptr)
                {
                    Accept();
                    continue;
                }
                if(connection->Closed)
                {
                    continue;
                }
                if((entries[i].events & POLLOUT) != 0 && (entries[i].revents & (POLLOUT | POLLERR | POLLHUP)) != 0)
                {
                    Write(*connection);
                }
                if(!connection->Closed && (entries[i].events & POLLIN) != 0 && (entries[i].revents & (POLLIN | POLLERR | POLLHUP)) != 0 && !connection->InputEnded)
                {
                    Read(*connection);
                }
            }
        }
#endif

        uint32_t executed = 0;
        //every message that waited when the loop began is looked at once: one of a stream whose responses are not
        //read waits at the end (its connection is not read either), the others are executed
        uint64_t left = mPending.size();
        while(!mPending.empty() && left > 0)
        {
            left--;
            Pending pending = std::move(mPending.front());
            mPending.pop_front();
            Connection* connection = Find(pending.Connection);
            if(connection == nullptr)
            {
                continue;
            }
            if(connection->IsStream && !connection->Closed && connection->Outgoing.size() - connection->OutputStart > mLimits.MaxOutputBytes)
            {
                mPending.push_back(std::move(pending));
                continue;
            }
            connection->PendingMessages--;
            std::string response;
            if(pending.TooLong)
            {
                mStats.OversizedLines++;
                response = makeRpcError(RpcInvalidRequest, "the line is longer than " + std::to_string(mLimits.MaxLineBytes) + " bytes", ErrorMessageTooLarge);
            }
            else
            {
                //the handler may draw frames and take long; it never calls Pump (mPumping)
                response = connection->Handler(pending.Text);
            }
            mStats.MessagesHandled++;
            executed++;
            Queue(*connection, response);
            if((stop && stop()) || secondsSince(start) >= budgetSeconds)
            {
                break;
            }
        }
        RemoveClosed();
        mPumping = false;
        return executed;
    }

    bool TransportHub::IsStreamActive() const
    {
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            if(connection->IsStream && (!connection->InputEnded || connection->PendingMessages > 0))
            {
                return true;
            }
        }
        return false;
    }

    uint32_t TransportHub::GetPendingCount() const
    {
        return static_cast<uint32_t>(mPending.size());
    }

    uint32_t TransportHub::GetClientCount() const
    {
        uint32_t count = 0;
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            count += !connection->IsStream && !connection->Closed && !connection->CloseAfterOutput ? 1 : 0;
        }
        return count;
    }

    const TransportStats& TransportHub::GetStats() const
    {
        return mStats;
    }

    bool TransportHub::FlushStream(double timeoutSeconds)
    {
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            if(!connection->IsStream)
            {
                continue;
            }
            while(connection->OutputStart < connection->Outgoing.size() && isValidStreamHandle(connection->Output))
            {
                const double left = timeoutSeconds - secondsSince(start);
                if(left <= 0.0)
                {
                    return false;
                }
#ifdef _WIN32
                const uint64_t remainingBefore = connection->Outgoing.size() - connection->OutputStart;
                const StreamHandle outputBefore = connection->Output;
                Write(*connection);
                const uint64_t remainingAfter = connection->Outgoing.size() - connection->OutputStart;
                if(remainingAfter < remainingBefore || connection->Output != outputBefore)
                {
                    continue;
                }
                const DWORD sleepMs = static_cast<DWORD>(std::min(left * 1000.0, static_cast<double>(WinMixedWaitSliceMs)));
                ::Sleep(std::max<DWORD>(sleepMs, 1));
#else
                pollfd entry = {static_cast<int32_t>(connection->Output), POLLOUT, 0};
                ::poll(&entry, 1, static_cast<int32_t>(std::min(left * 1000.0 + 1.0, 1000.0)));
                Write(*connection);
#endif
            }
        }
        return true;
    }

    void TransportHub::CloseSocket()
    {
        for(const std::unique_ptr<Connection>& connection : mConnections)
        {
            if(!connection->IsStream)
            {
                Drop(*connection, nullptr);
            }
        }
        std::erase_if(mConnections, [](const std::unique_ptr<Connection>& connection)
                      {
                          return !connection->IsStream;
                      });
        std::erase_if(mPending, [this](const Pending& pending)
                      {
                          return Find(pending.Connection) == nullptr;
                      });
        protocol::closeListenSocket(mSocket);
    }

    void installTerminationFlag()
    {
        std::signal(SIGINT, onTerminationSignal);
        std::signal(SIGTERM, onTerminationSignal);
#ifdef _WIN32
        static std::atomic<bool> installed{false};
        if(!installed.exchange(true))
        {
            ::SetConsoleCtrlHandler(onConsoleCtrl, TRUE);
        }
#endif
    }

    bool isTerminationRequested()
    {
        return TerminationRequested.load();
    }
}
