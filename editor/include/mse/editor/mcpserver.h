#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mse/editor/commandregistry.h"

// The Model Context Protocol endpoint (msim-editor --mcp): the stable core of the protocol over standard input and
// output - JSON-RPC 2.0 messages, one per line. Everything the protocol says is in this header and mcpserver.cpp;
// the transport (transport.h), the registry and the commands know nothing of it.
//
// Implemented, protocol version McpProtocolVersion (older versions in McpAcceptedVersions are answered as asked):
//   initialize / notifications/initialized, ping, tools/list, tools/call, resources/list, resources/read,
//   resources/templates/list (empty). Capabilities announced: tools and resources, neither with listChanged or
//   subscribe. Not implemented (answered with -32601 as unknown methods): prompts, completion, logging/setLevel,
//   sampling, elicitation, roots, subscriptions, progress and cancellation (a request is executed when it is
//   read; a cancellation that arrives later finds nothing to cancel and is ignored).
//
// Tools: a small fixed set (McpToolMode::COMPACT, the default) - list_commands, describe_command, call, batch,
// describe_scene, describe_results, screenshot, run_script - plus the commands of the table in mcpserver.cpp as
// tools of their own, with the command's parameter schema as input schema. McpToolMode::ALL lists every command as
// a tool instead ("entity.create" as "entity_create"). A command that fails is a tool result with isError, never a
// protocol error.
namespace mse::editor
{
    // The version this server speaks, and the earlier ones a client may ask for.
    inline constexpr std::string_view McpProtocolVersion = "2025-06-18";
    inline constexpr std::string_view McpAcceptedVersions[] = {"2025-06-18", "2025-03-26", "2024-11-05"};

    // Error codes of the protocol beyond JSON-RPC's.
    inline constexpr int32_t McpResourceNotFound = -32002;

    // Longest text content of a tool result (256 KiB). A larger result is in structuredContent only, and the text
    // says so: a client's context is finite.
    inline constexpr uint64_t MaxMcpTextBytes = 256ull * 1024;
    // Most commands of one "batch" tool call.
    inline constexpr uint32_t MaxMcpBatch = 200;
    // Width of a screenshot tool's picture unless the call says otherwise.
    inline constexpr uint32_t DefaultMcpPictureWidth = 1024;

    enum class McpToolMode : uint8_t
    {
        COMPACT,
        ALL
    };

    class McpServer
    {
        public:
        // Both must outlive the server.
        McpServer(const CommandRegistry& registry, EditorSession& session, McpToolMode mode = McpToolMode::COMPACT);

        // Handles one line: a request, a notification, a response (ignored: this server asks nothing) or a batch
        // of them. Returns the response line, or an empty string if nothing is to be sent.
        std::string HandleMessage(std::string_view message);

        // True once the client has sent initialize.
        bool IsInitialized() const;
        // The version agreed in initialize (McpProtocolVersion before).
        const std::string& GetNegotiatedVersion() const;

        // The result of tools/list for a mode: for the tests and for measuring.
        Json ListTools(McpToolMode mode) const;

        private:
        Json HandleOne(const Json& message);
        Json Dispatch(const std::string& method, const Json& params, int32_t& code, std::string& error, Json& data);
        Json Initialize(const Json& params);
        Json CallTool(const Json& params, int32_t& code, std::string& error, Json& data);
        Json ReadResource(const Json& params, int32_t& code, std::string& error, Json& data);

        const CommandRegistry& mRegistry;
        EditorSession& mSession;
        McpToolMode mMode;
        bool mInitialized = false;
        std::string mVersion;
    };
}
