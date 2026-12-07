#include "editorapp.h"

#include <charconv>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>

#ifdef _WIN32
    #include <cstdio>
    #include <fcntl.h>
    #include <io.h>
#endif

#include "mse/app/application.h"
#include "mse/core/args.h"
#include "mse/core/log.h"
#include "mse/core/uuid.h"
#include "mse/core/version.h"
#include "mse/editor/commandregistry.h"
#include "mse/editor/docgen.h"
#include "mse/editor/editorhost.h"
#include "mse/editor/editorlayer.h"
#include "mse/editor/mcpserver.h"
#include "mse/editor/rpcserver.h"
#include "mse/editor/session.h"
#include "mse/editor/transport.h"
#include "mse/render/image.h"
#include "mse/script/scriptapi.h"
#include "mse/script/scripthost.h"
#include "scriptbridge.h"

namespace mse::editor
{
    namespace
    {
        // Longest --script-seconds: what script.run takes.
        constexpr uint32_t MaxScriptSeconds = 3600;

        // Limits of --width and --height: enough for the user interface to lay out, and inside what devices allow.
        constexpr uint32_t MinSize = 64;
        constexpr uint32_t MaxSize = 16384;

        void setBinaryStdio()
        {
#ifdef _WIN32
            ::_setmode(::_fileno(stdin), _O_BINARY);
            ::_setmode(::_fileno(stdout), _O_BINARY);
#endif
        }

        std::string lowerExtension(const std::string& file)
        {
            std::string extension = std::filesystem::path(file).extension().string();
            for(char& c : extension)
            {
                c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            }
            return extension;
        }

        bool isModelFile(const std::string& file)
        {
            const std::string extension = lowerExtension(file);
            return extension == ".msim" || extension == ".msimb";
        }

        bool isGltfFile(const std::string& file)
        {
            const std::string extension = lowerExtension(file);
            return extension == ".gltf" || extension == ".glb";
        }

        // --open: through the commands a user or an agent would execute. Returns false after logging the reason.
        bool openFile(const CommandRegistry& registry, EditorSession& session, const std::string& file)
        {
            Json params = Json::object();
            params[isModelFile(file) ? "path" : "asset"] = file;
            const CommandOutcome outcome = registry.Execute(session, isModelFile(file) ? "file.open" : "asset.import", params);
            if(outcome.Status != CommandStatus::OK)
            {
                logError("editor", "cannot open '{}': {}", file, outcome.Error);
                return false;
            }
            const Json* warnings = jsonFind(outcome.Result, "warnings");
            if(warnings != nullptr && warnings->is_array())
            {
                for(const Json& warning : *warnings)
                {
                    std::string text;
                    if(jsonToString(warning, text))
                    {
                        logWarn("editor", "{}: {}", file, text);
                    }
                }
            }
            logInfo("editor", "opened {}: {} entities", file, session.GetScene().GetEntityCount());
            return true;
        }

        // The frames of a program that may never draw one: the editor's host is created when the first command
        // asks for a frame (or when the program's own frames begin), so that "--headless --stdio" needs no
        // graphics device for requests that need none.
        class LazyFrameHost : public FrameHost
        {
            public:
            LazyFrameHost(const EditorOptions& options, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log, std::string layout)
                : mOptions(options), mSession(session), mRegistry(registry), mLog(std::move(log)), mLayout(std::move(layout))
            {
            }

            // The host, created on first use; nullptr (once reported) if it cannot be created.
            EditorHost* Get(std::string& error)
            {
                if(mHost == nullptr && !mFailed)
                {
                    EditorHostDesc desc;
                    desc.Headless = mOptions.Headless;
                    desc.Width = mOptions.Width;
                    desc.Height = mOptions.Height;
                    desc.Validation = mOptions.Validation;
                    desc.Layout = mLayout;
                    mHost = EditorHost::Create(desc, mSession, mRegistry, mLog);
                    mFailed = mHost == nullptr;
                }
                if(mHost == nullptr)
                {
                    error = "this command needs frames, and the graphics device could not be created (the log says why)";
                }
                return mHost.get();
            }

            EditorHost* GetExisting()
            {
                return mHost.get();
            }

            bool RunFrames(uint32_t count, std::string& error) override
            {
                EditorHost* host = Get(error);
                return host != nullptr && host->RunFrames(count, error);
            }

            void PostEvent(const Event& event) override
            {
                std::string ignored;
                if(EditorHost* host = Get(ignored))
                {
                    host->PostEvent(event);
                }
            }

            bool CaptureFrame(Image& image, std::string& error) override
            {
                EditorHost* host = Get(error);
                return host != nullptr && host->CaptureFrame(image, error);
            }

            bool CaptureViewport(Image& image, std::string& error) override
            {
                EditorHost* host = Get(error);
                return host != nullptr && host->CaptureViewport(image, error);
            }

            bool Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error) override
            {
                EditorHost* host = Get(error);
                return host != nullptr && host->Pick(x, y, result, error);
            }

            std::string GetLayout() override
            {
                //without frames the layout is what the preferences held
                return mHost != nullptr ? mHost->GetLayout() : mLayout;
            }

            const Input* GetInput() override
            {
                //a run that starts before the first frame has no input: the device is not created for it
                return mHost != nullptr ? mHost->GetInput() : nullptr;
            }

            bool DrawsOwnFrames() const override
            {
                return !mOptions.Headless;
            }

            uint32_t GetSampleCounts() const override
            {
                //no device before the first command that draws
                return mHost != nullptr ? mHost->GetSampleCounts() : 0u;
            }

            private:
            const EditorOptions& mOptions;
            EditorSession& mSession;
            const CommandRegistry& mRegistry;
            std::shared_ptr<MemoryLogSink> mLog;
            std::string mLayout;
            std::unique_ptr<EditorHost> mHost;
            bool mFailed = false;
        };

        // --script: the command script.run with the file, as a user or an agent would execute it. Prints what the
        // script returned as one line of JSON on standard output, or the error line on standard error. Returns
        // the exit status.
        int32_t runScript(const EditorOptions& options, const CommandRegistry& registry, EditorSession& session)
        {
            std::error_code code;
            Json params = Json::object();
            //the shell's view of the file; script.run refuses one outside the document's directory
            const std::filesystem::path file = std::filesystem::absolute(options.Script, code);
            params["path"] = code ? options.Script : file.string();
            params["instructions"] = options.ScriptInstructions;
            params["seconds"] = options.ScriptSeconds;
            Json args = Json::array();
            for(const std::string& argument : options.ScriptArgs)
            {
                args.push_back(argument);
            }
            params["args"] = std::move(args);
            const CommandOutcome outcome = registry.Execute(session, "script.run", params);
            if(outcome.Status != CommandStatus::OK)
            {
                std::cerr << "msim-editor: " << outcome.Error << std::endl;
                return ExitFailure;
            }
            const Json* result = jsonFind(outcome.Result, "result");
            if(result != nullptr && !result->is_null())
            {
                //a number that is not finite is written as null: the line is JSON either way
                std::string text;
                formatJson(*result, JsonStyle::COMPACT, text);
                std::cout << text << std::endl;
            }
            return ExitOk;
        }

        // The program's own frames: until the window is closed (or app.quit), or for --frames N frames.
        // Most time the requests of the transports take between two frames of a window (seconds): half a frame at
        // 60 Hz. One request is always executed, however long it takes; then the next frame is drawn.
        constexpr double RequestSecondsPerFrame = 0.008;
        // How long the headless program sleeps in one round when no request has arrived (milliseconds): the delay
        // with which it notices a signal to end.
        constexpr int32_t IdleWaitMilliseconds = 50;
        // Longest wait for the reader of standard output at the end of the program (seconds).
        constexpr double FinalFlushSeconds = 30.0;

        int32_t runFrames(const EditorOptions& options, LazyFrameHost& frames, const EditorSession& session, TransportHub& hub)
        {
            std::string error;
            EditorHost* host = frames.Get(error);
            if(host == nullptr)
            {
                return ExitFailure;
            }
            Application& application = host->GetApplication();
            // Frames that commands asked for earlier do not count: N more are drawn.
            const uint64_t first = application.GetFrameCount();
            const std::function<bool()> quit = [&session]()
            {
                return session.IsQuitRequested();
            };
            while(!host->IsCloseRequested() && !session.IsQuitRequested() && !isTerminationRequested() && (options.Frames == 0 || application.GetFrameCount() - first < options.Frames))
            {
                // Requests are executed here, between two frames. A command that draws frames itself (ui.frames, a
                // screenshot, sim.wait) draws them from inside this call; they count as frames of the program.
                hub.Pump(0, RequestSecondsPerFrame, quit);
                if(session.IsQuitRequested() || (options.Frames != 0 && application.GetFrameCount() - first >= options.Frames))
                {
                    break;
                }
                // The screenshot is the last frame: by then ImGui has laid out its windows.
                if(!options.Screenshot.empty() && application.GetFrameCount() - first + 1 == options.Frames)
                {
                    application.RequestCapture();
                }
                if(!host->RunFrame())
                {
                    return ExitFailure;
                }
            }

            int32_t status = ExitOk;
            if(!options.Screenshot.empty())
            {
                const Image* capture = application.GetCapture();
                if(capture == nullptr)
                {
                    logError("editor", "no frame was captured for the screenshot (the window was closed before frame {})", options.Frames);
                    status = ExitFailure;
                }
                else if(!writePng(options.Screenshot, *capture))
                {
                    status = ExitFailure;
                }
                else
                {
                    logInfo("editor", "screenshot written: {} ({}x{})", options.Screenshot, capture->Width, capture->Height);
                }
            }
            return status;
        }
    }

    bool parseEditorOptions(const std::vector<std::string>& arguments, EditorOptions& options, std::string& message)
    {
        ArgParser parser("msim-editor", "Editor for msim multibody simulations.");
        parser.AddFlag("headless", "run without a window (needs --frames, --stdio, --mcp, --listen or --script)", options.Headless);
        parser.AddFlag("stdio", "execute JSON-RPC requests from standard input, one per line; a headless program ends when the input ends, a window stays", options.Stdio);
        parser.AddString("listen", "PATH", "execute JSON-RPC requests of the clients of a Unix domain socket: PATH is the socket file (mode 0600, in a directory of your own), 'default' the per-user one that msimctl uses", options.Listen);
        parser.AddFlag("mcp", "serve the Model Context Protocol on standard input and output (excludes --stdio)", options.Mcp);
        parser.AddFlag("mcp-all-tools", "with --mcp: list every command as a tool of its own instead of the compact set", options.McpAllTools);
        parser.AddString("sandbox-dir", "DIR", "refuse every file a command names outside DIR", options.SandboxDir);
        const uint64_t defaultInstructions = options.ScriptInstructions;
        std::string instructions;
        const uint32_t defaultSeconds = options.ScriptSeconds;
        parser.AddString("script", "FILE", "run a Lua script that drives the editor and exit: status 0 and the script's result as JSON on standard output, or status 1 and 'file:line: message' on standard error (needs --headless; arguments after -- go to the script)", options.Script);
        parser.AddString("script-instructions", "N", "instruction budget of the script (default 1000000000, from 1000 to 1099511627776)", instructions);
        parser.AddUint("script-seconds", "S", "time limit of the script in seconds (default 600, from 1 to 3600)", options.ScriptSeconds);
        parser.AddUint("uuid-seed", "N", "seed the entity identifiers (N > 0), so that a run can be repeated exactly", options.UuidSeed);
        parser.AddFlag("fixed-log-clock", "log times are the lines' numbers in thousandths of a second, not the seconds since the start (pictures that are the same on every run)", options.FixedLogClock);
        parser.AddString("print-docs", "NAME", "print the generated document 'commands', 'components' or 'lua-api' and exit", options.PrintDocs);
        parser.AddString("open", "FILE", "start with a model file (.msim, .msimb) or with a glTF file (.gltf, .glb) imported into an empty document", options.Open);
        parser.AddUint("frames", "N", "exit after N frames", options.Frames);
        parser.AddString("screenshot", "FILE", "write the last frame as a PNG file (needs --frames)", options.Screenshot);
        parser.AddUint("width", "PIXELS", "width of the window or of the offscreen frame (default 1600)", options.Width);
        parser.AddUint("height", "PIXELS", "height of the window or of the offscreen frame (default 900)", options.Height);
        parser.AddString("config-dir", "DIR", "directory of the preferences (recent files, layout, viewport settings); default: MSE_CONFIG_DIR, else the user's configuration directory - and none for a headless run", options.ConfigDir);
        parser.AddFlag("no-config", "read and write no preferences", options.NoConfig);
        parser.AddFlag("validation", "ask for Vulkan validation; the exit status is 3 if it reports anything", options.Validation);
        parser.AddFlag("version", "print the version and exit", options.ShowVersion);
        parser.AddFlag("help", "print this text and exit", options.ShowHelp);

        message.clear();
        if(!parser.Parse(arguments))
        {
            message = parser.GetError();
            return false;
        }
        if(options.ShowHelp)
        {
            message = parser.GetHelp();
            return true;
        }
        if(options.ShowVersion)
        {
            return true;
        }
        if(!parser.GetPositional().empty() && options.Script.empty())
        {
            message = "unexpected argument '" + parser.GetPositional().front() + "'";
            return false;
        }
        if(!options.PrintDocs.empty())
        {
            if(options.PrintDocs != "commands" && options.PrintDocs != "components" && options.PrintDocs != "lua-api")
            {
                message = "--print-docs takes 'commands', 'components' or 'lua-api'";
                return false;
            }
            return true;
        }
        if(!options.Open.empty() && !isModelFile(options.Open) && !isGltfFile(options.Open))
        {
            message = "--open takes a model file (.msim, .msimb) or a glTF file (.gltf, .glb)";
            return false;
        }
        if(options.McpAllTools && !options.Mcp)
        {
            message = "--mcp-all-tools needs --mcp";
            return false;
        }
        if(options.Stdio && options.Mcp)
        {
            message = "--stdio and --mcp exclude each other: standard input and output carry one protocol";
            return false;
        }
        if(!instructions.empty())
        {
            //up to the bound of the command script.run (2^40; it was the 32 bits of the argument parser)
            uint64_t value = 0;
            const std::from_chars_result read = std::from_chars(instructions.data(), instructions.data() + instructions.size(), value);
            if(read.ec != std::errc() || read.ptr != instructions.data() + instructions.size() || value > MaxScriptCallInstructions)
            {
                message = "--script-instructions must be a whole number from " + std::to_string(MinScriptCallInstructions) + " to " + std::to_string(MaxScriptCallInstructions);
                return false;
            }
            options.ScriptInstructions = value;
        }
        if(options.Script.empty() && (options.ScriptInstructions != defaultInstructions || options.ScriptSeconds != defaultSeconds))
        {
            message = "--script-instructions and --script-seconds need --script FILE";
            return false;
        }
        if(!options.Script.empty())
        {
            if(!options.Headless)
            {
                message = "--script needs --headless: the script runs and the program ends";
                return false;
            }
            if(options.Stdio)
            {
                message = "--script and --stdio exclude each other: the editor is driven by the script or by requests";
                return false;
            }
            if(options.Mcp || !options.Listen.empty())
            {
                message = "--script excludes --mcp and --listen: the editor is driven by the script or by requests";
                return false;
            }
            if(options.ScriptInstructions < MinScriptCallInstructions)
            {
                message = "--script-instructions must be at least " + std::to_string(MinScriptCallInstructions);
                return false;
            }
            if(options.ScriptSeconds < 1 || options.ScriptSeconds > MaxScriptSeconds)
            {
                message = "--script-seconds must be between 1 and " + std::to_string(MaxScriptSeconds);
                return false;
            }
            if(parser.GetPositional().size() > MaxScriptArgs)
            {
                message = "--script takes at most " + std::to_string(MaxScriptArgs) + " arguments";
                return false;
            }
            for(const std::string& argument : parser.GetPositional())
            {
                if(argument.size() > MaxScriptArgBytes)
                {
                    message = "an argument of the script is longer than " + std::to_string(MaxScriptArgBytes) + " bytes";
                    return false;
                }
            }
            options.ScriptArgs = parser.GetPositional();
        }
        if(options.Headless && options.Frames == 0 && !options.Stdio && !options.Mcp && options.Listen.empty() && options.Script.empty())
        {
            message = "--headless needs --frames N (N > 0), --stdio, --mcp, --listen PATH or --script FILE: without a window nothing else ends the run";
            return false;
        }
        if(!options.Screenshot.empty() && options.Frames == 0)
        {
            message = "--screenshot needs --frames N (N > 0): the screenshot is the last frame";
            return false;
        }
        if(options.Width < MinSize || options.Width > MaxSize || options.Height < MinSize || options.Height > MaxSize)
        {
            message = "--width and --height must be between " + std::to_string(MinSize) + " and " + std::to_string(MaxSize);
            return false;
        }
        return true;
    }

    std::string getMsimCoreVersion()
    {
        return mse::getMsimCoreVersion();
    }

    std::string getVersionLine()
    {
        return "msim-editor " + getVersion() + " (msim-core v" + getMsimCoreVersion() + ")";
    }

    int32_t runEditor(const EditorOptions& options)
    {
        // The log goes to standard error and into memory for the log panel.
        Log::SetFixedClock(options.FixedLogClock);
        std::shared_ptr<ConsoleLogSink> consoleSink = std::make_shared<ConsoleLogSink>();
        std::shared_ptr<MemoryLogSink> memorySink = std::make_shared<MemoryLogSink>();
        Log::AddSink(consoleSink);
        Log::AddSink(memorySink);
        logInfo("editor", "{}", getVersionLine());

        //The document and the commands that change it. The scene is drawn behind the user interface; there are no
        //panels for it yet, the agent protocol reaches it.
        if(options.UuidSeed != 0)
        {
            Uuid::SetSeed(options.UuidSeed);
        }
        EditorSession session;
        CommandRegistry registry;
        registerCommands(registry);
        //log lines are events for clients that poll (events.poll)
        std::shared_ptr<EventLogSink> eventSink = std::make_shared<EventLogSink>(session.GetEvents());
        Log::AddSink(eventSink);
        if(!options.SandboxDir.empty() && !session.SetSandboxDirectory(options.SandboxDir))
        {
            logError("editor", "--sandbox-dir: '{}' is not a directory", options.SandboxDir);
            Log::RemoveSink(eventSink);
            Log::RemoveSink(memorySink);
            Log::RemoveSink(consoleSink);
            return ExitFailure;
        }
        //the preferences: none for a headless run unless a directory is named
        session.SetConfigDirectory(resolveConfigDirectory(options.ConfigDir, options.NoConfig, options.Headless));
        std::string layout;
        std::vector<std::string> preferenceWarnings;
        std::vector<std::string> preferenceNotes;
        loadPreferences(session.GetConfigDirectory(), session.GetUi(), layout, preferenceWarnings, &preferenceNotes);
        for(const std::string& warning : preferenceWarnings)
        {
            logWarn("editor", "preferences: {}", warning);
        }
        for(const std::string& note : preferenceNotes)
        {
            logInfo("editor", "preferences: {}", note);
        }
        bool opened = true;
        if(!options.Open.empty())
        {
            opened = openFile(registry, session, options.Open);
        }
        int32_t status = opened ? ExitOk : ExitFailure;
        {
            //Requests and frames interleave: a request is executed between frames, and a command that needs
            //frames draws them through the session's frame host and is answered after them.
            LazyFrameHost frames(options, session, registry, memorySink, layout);
            session.SetFrameHost(&frames);
            //The transports: standard input and output, and the clients of a socket, all served by one hub on
            //this thread. Declared after the frame host: a request may draw frames until the hub is gone.
            RpcServer server(registry, session);
            TransportHub hub;
            const MessageHandler rpc = [&server](std::string_view message)
            {
                return server.HandleMessage(message);
            };
            McpServer mcp(registry, session, options.McpAllTools ? McpToolMode::ALL : McpToolMode::COMPACT);
            if(opened && options.Stdio)
            {
                setBinaryStdio();
                hub.AddStream(getStandardInputStream(), getStandardOutputStream(), rpc);
            }
            if(opened && options.Mcp)
            {
                //the Model Context Protocol on the standard streams; the log stays on standard error
                setBinaryStdio();
                hub.AddStream(getStandardInputStream(), getStandardOutputStream(), [&mcp](std::string_view message)
                              {
                                  return mcp.HandleMessage(message);
                              });
            }
            if(opened && !options.Listen.empty())
            {
                std::string path = options.Listen;
                std::string error;
                if((options.Listen == "default" && !protocol::getDefaultSocketPath(true, path, error)) || !hub.Listen(path, rpc, error))
                {
                    logError("editor", "--listen: {}", error);
                    opened = false;
                    status = ExitFailure;
                }
                else
                {
                    installTerminationFlag();
                    logInfo("editor", "listening on {}", hub.GetSocketPath());
                }
            }
            const bool hasStream = options.Stdio || options.Mcp;
            if(opened && options.Headless && (hasStream || hub.IsListening()))
            {
                //D24: until the input ends, app.quit arrives or - for a program that only listens - it is told to end
                const std::function<bool()> quit = [&session]()
                {
                    return session.IsQuitRequested();
                };
                while(!session.IsQuitRequested() && !isTerminationRequested() && (hasStream ? hub.IsStreamActive() : hub.IsListening()))
                {
                    hub.Pump(IdleWaitMilliseconds, std::numeric_limits<double>::infinity(), quit);
                }
                logInfo("editor", "{} messages handled", hub.GetStats().MessagesHandled);
            }
            if(opened && !options.Script.empty())
            {
                setBinaryStdio();
                status = runScript(options, registry, session);
            }
            //the program's own frames: always with a window; without one only if asked for, and not after a
            //request to quit or a script that failed
            if(opened && status == ExitOk && (!options.Headless || (options.Frames > 0 && !session.IsQuitRequested())))
            {
                status = runFrames(options, frames, session, hub);
            }
            hub.FlushStream(FinalFlushSeconds);
            hub.CloseSocket();
            if(!session.GetConfigDirectory().empty())
            {
                std::string error;
                if(!savePreferences(session.GetConfigDirectory(), session.GetUi(), frames.GetLayout(), error))
                {
                    logWarn("editor", "preferences: {}", error);
                }
            }
            if(EditorHost* host = frames.GetExisting())
            {
                DeviceManager& devices = host->GetApplication().GetDeviceManager();
                devices.WaitIdle();
                const uint64_t validationMessages = devices.GetValidationMessageCount();
                if(validationMessages != 0)
                {
                    logError("editor", "{} validation messages during the run", validationMessages);
                    if(status == ExitOk)
                    {
                        status = ExitValidation;
                    }
                }
            }
            session.SetFrameHost(nullptr);
        }

        Log::RemoveSink(eventSink);
        Log::RemoveSink(memorySink);
        Log::RemoveSink(consoleSink);
        return status;
    }

    int32_t editorMain(const std::vector<std::string>& arguments)
    {
        EditorOptions options;
        std::string message;
        if(!parseEditorOptions(arguments, options, message))
        {
            std::cerr << "msim-editor: " << message << std::endl;
            std::cerr << "Try 'msim-editor --help'." << std::endl;
            return ExitUsage;
        }
        if(options.ShowHelp)
        {
            std::cout << message;
            return ExitOk;
        }
        if(options.ShowVersion)
        {
            std::cout << getVersionLine() << std::endl;
            return ExitOk;
        }
        if(!options.PrintDocs.empty())
        {
            setBinaryStdio();
            if(options.PrintDocs == "lua-api")
            {
                std::cout << generateScriptApiDocs();
                return ExitOk;
            }
            CommandRegistry registry;
            registerCommands(registry);
            std::cout << (options.PrintDocs == "commands" ? generateCommandDocs(registry) : generateComponentDocs());
            return ExitOk;
        }
        return runEditor(options);
    }
}
