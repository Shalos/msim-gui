#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace mse::editor
{
    // Exit statuses of msim-editor.
    inline constexpr int32_t ExitOk = 0;
    // The window, the device or a frame failed, or the screenshot could not be written.
    inline constexpr int32_t ExitFailure = 1;
    // The command line was wrong.
    inline constexpr int32_t ExitUsage = 2;
    // (--script: the script failed.)
    // The run itself worked, but Vulkan validation (or nvrhi's) reported at least one message.
    inline constexpr int32_t ExitValidation = 3;

    // Background of the editor where no panel is: (26, 28, 33) of 255, exact in 8 bits.
    inline constexpr std::array<float, 4> EditorClearColor = {26.0f / 255.0f, 28.0f / 255.0f, 33.0f / 255.0f, 1.0f};

    struct EditorOptions
    {
        // --headless: no window; frames are rendered offscreen. Needs something that ends the run: --frames, --stdio,
        // --mcp, --listen or --script.
        bool Headless = false;
        // --stdio: read JSON-RPC requests (one per line) from standard input, execute them as commands and write the
        // responses to standard output, until the input ends or app.quit arrives. A request that needs frames
        // (injected input, a screenshot) draws them and is answered after them; in a headless program the graphics
        // device is created when the first such request arrives, so requests that need none run without one, and
        // with --frames N, N more frames follow after the input has ended. With a window the requests are executed
        // between the window's frames as they arrive, and the window stays when the input ends.
        bool Stdio = false;
        // --listen PATH: the same requests from the clients of a Unix domain socket (mse/editor/transport.h), with
        // or without a window. "default": the per-user socket (mse/protocol/unixsocket.h). A headless program
        // that only listens runs until app.quit, SIGINT or SIGTERM.
        std::string Listen;
        // --mcp: the Model Context Protocol on standard input and output (mse/editor/mcpserver.h). Excludes --stdio.
        bool Mcp = false;
        // --mcp-all-tools: every command as a tool of its own (McpToolMode::ALL). Needs --mcp.
        bool McpAllTools = false;
        // --sandbox-dir DIR: every file a command names must lie inside DIR (EditorSession::SetSandboxDirectory).
        std::string SandboxDir;
        // --script FILE: run a Lua script that drives the editor (the command script.run with this file) and exit:
        // status 0 and what the script returned as one line of JSON on standard output (nothing for nil), or
        // status 1 and the error line "msim-editor: file:line: message ..." on standard error. Needs --headless and
        // excludes --stdio. With --frames N, N frames follow a script that succeeded (--screenshot shows what it
        // built). The file is read from the document's directory: the working directory, or the directory of the
        // --open file; a relative FILE is relative to the working directory.
        std::string Script;
        // Everything after "--" (and every argument that is no option): what editor.args() returns to the script.
        std::vector<std::string> ScriptArgs;
        // --script-instructions N: the script's instruction budget (default 1,000,000,000; at least 1000).
        uint64_t ScriptInstructions = 1000000000;
        // --script-seconds S: the script's time limit in seconds (default 600; 1 to 3600).
        uint32_t ScriptSeconds = 600;
        // --uuid-seed N (N > 0): seed the generator of entity identifiers, so that the same commands give the same
        // identifiers, and so the same model file, again. 0: not given; identifiers are random.
        uint32_t UuidSeed = 0;
        // --fixed-log-clock: every log line's time is its number in thousandths of a second instead of the seconds
        // since the start (Log::SetFixedClock), so that a picture of the console is the same on every run (the
        // documentation's pictures: tools/make_doc_images.sh). Nothing else changes.
        bool FixedLogClock = false;
        // --print-docs NAME: print a generated reference document ("commands", "components" or "lua-api") and exit.
        std::string PrintDocs;
        // --open FILE: start with a file: a model file (.msim, .msimb) becomes the document; a glTF file (.gltf,
        // .glb) is imported into an empty document (asset.import). Any other name is a usage error.
        std::string Open;
        // --frames N: exit after N frames. 0: run until the window is closed.
        uint32_t Frames = 0;
        // --screenshot FILE: write the last frame as PNG. Needs --frames.
        std::string Screenshot;
        // --width, --height: window size, or the size of the offscreen frame.
        uint32_t Width = 1600;
        uint32_t Height = 900;
        // --config-dir DIR: the directory of the preferences (recent files, layout, viewport settings). Not given: the
        // environment's MSE_CONFIG_DIR, else the user's configuration directory - and none at all for a headless run.
        std::string ConfigDir;
        // --no-config: no preferences are read or written.
        bool NoConfig = false;
        // --validation: ask for Vulkan validation (MSE_VK_VALIDATION=0/1 overrides).
        bool Validation = false;
        bool ShowVersion = false;
        bool ShowHelp = false;
    };

    // Reads the command line (without the program name). Returns false and sets `message` to the reason if it is
    // wrong. With ShowHelp set, `message` is the usage text.
    bool parseEditorOptions(const std::vector<std::string>& arguments, EditorOptions& options, std::string& message);

    // The version of the msim-core the program was built with: "0.7.0".
    std::string getMsimCoreVersion();

    // "msim-editor <version> (msim-core v<version of the msim-core the program was built with>)"
    std::string getVersionLine();

    // Runs the editor and returns its exit status.
    int32_t runEditor(const EditorOptions& options);

    // The program: parses the command line, prints the version, the help or the error, or runs the editor.
    int32_t editorMain(const std::vector<std::string>& arguments);
}
