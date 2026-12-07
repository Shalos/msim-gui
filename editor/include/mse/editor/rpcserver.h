#pragma once

#include <cstdint>
#include <iosfwd>
#include <string>
#include <string_view>
#include <vector>

#include "mse/editor/commandregistry.h"

// The agent protocol: JSON-RPC 2.0, one message per line. A request's "method" is a command name and its "params"
// the command's parameter object. RpcServer turns one message into one response and knows nothing about where the
// message came from; serveLines is the transport over a pair of streams (standard input and output for
// "msim-editor --headless --stdio"). Other transports (a socket, MCP) reuse RpcServer.
namespace mse::editor
{
    // JSON-RPC error codes. The first five are the standard's; CommandFailed is the application's.
    inline constexpr int32_t RpcParseError = -32700;
    inline constexpr int32_t RpcInvalidRequest = -32600;
    inline constexpr int32_t RpcMethodNotFound = -32601;
    inline constexpr int32_t RpcInvalidParams = -32602;
    inline constexpr int32_t RpcInternalError = -32603;
    // The command ran and could not do what was asked ("data" names the command). The document is unchanged.
    inline constexpr int32_t RpcCommandFailed = -32000;

    // The socket has all the clients it takes (transport.h); the connection is closed after the response.
    inline constexpr int32_t RpcServerBusy = -32001;

    // Codes of errors that no command produces (the others are in commandregistry.h).
    inline constexpr std::string_view ErrorMessageTooLarge = "message_too_large";
    inline constexpr std::string_view ErrorTooManyClients = "too_many_clients";

    // One row of the table of error codes: every error response carries "data": {"code": <Code>, ...} next to the
    // JSON-RPC number, and docs/commands.md prints this table.
    struct ErrorCodeInfo
    {
        std::string_view Code;
        int32_t RpcCode;
        std::string_view Meaning;
    };
    const std::vector<ErrorCodeInfo>& getErrorCodeTable();

    // The "data" member of the error response for a command's outcome that is not OK: {"command", "code"} and, where
    // the outcome has them, "path", "expected" and "given". Transports that answer in another shape (MCP) use it too.
    Json makeErrorData(std::string_view command, const CommandOutcome& outcome);

    // Most requests in one batch (a JSON array of requests).
    inline constexpr uint32_t MaxRpcBatch = 1000;
    // Longest line serveLines accepts (16 MiB): a model's worth of parameters fits; a longer line is answered with
    // an error and skipped without being stored.
    inline constexpr uint64_t DefaultMaxLineBytes = 16ull * 1024 * 1024;

    class RpcServer
    {
        public:
        // Both must outlive the server.
        RpcServer(const CommandRegistry& registry, EditorSession& session);

        // Handles one message: a request object, or a batch (a non-empty array of at most MaxRpcBatch requests,
        // executed in order). Returns the response as one line of JSON without a line end: an object, or for a batch
        // an array with one response per request that has an "id". Returns an empty string if nothing is to be
        // sent (a notification - a request without "id" - or a batch of notifications).
        // Errors are responses, never failures of this function:
        //   -32700 the text is not JSON (id null);  -32600 not a request object: "jsonrpc" is not "2.0", "method" is
        //   not a string, "id" is not a string, number or null, "params" is not an object;  -32601 no such command;
        //   -32602 the parameters do not fit the command;  -32000 the command failed;  -32603 a fault inside the
        //   program. Every error has "data": {"code": one of getErrorCodeTable's, "command" if a command was named,
        //   "path", "expected", "given" where a parameter or a member of the request is at fault}.
        std::string HandleMessage(std::string_view message);

        private:
        // The response to one request, or null if it is a notification.
        Json HandleRequest(const Json& request);

        const CommandRegistry& mRegistry;
        EditorSession& mSession;
    };

    // The response to a message that could not be read at all (id null): for transports.
    std::string makeRpcError(int32_t code, std::string_view message, std::string_view errorCode);

    // Reads messages line by line from `input`, executes them in order and writes one response line per message
    // that needs one to `output`, flushed after each. Empty lines are skipped; a line longer than `maxLineBytes` is
    // answered with -32600 and skipped. Returns when the input ends or after the response to a request that made
    // the session ask to quit (app.quit). Returns the number of messages handled.
    uint64_t serveLines(RpcServer& server, const EditorSession& session, std::istream& input, std::ostream& output, uint64_t maxLineBytes = DefaultMaxLineBytes);
}
