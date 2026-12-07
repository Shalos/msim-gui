#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "mse/core/log.h"
#include "mse/script/scriptapi.h"
#include "mse/script/scriptcheck.h"
#include "mse/script/scripthost.h"
#include "scriptbridge.h"

// The commands of scripts: script.run (a Lua script that drives the editor through editor.exec), script.validate
// (what can be said about a script without running a simulation) and script.api (the script API as data).
//
// Bounds: a script of script.run ends at its instruction budget, its memory limit or its time; its text is at most
// MaxScriptFileBytes long; the log lines it returns are at most MaxLogLines; script.validate returns at most
// MaxScriptIssues issues.
namespace mse::editor
{
    namespace
    {
        // checkScriptFile for a file of the project, read as a script state reads it: through the project directory
        // confined to itself (no "../", no link out of it) and to the sandbox directory if there is one. Lua's
        // syntax error quotes a token of the text: a file outside was shown in part (it was read by its path).
        bool checkProjectScript(const EditorSession& session, const std::filesystem::path& project, const std::string& name, ScriptContext scriptContext, std::vector<ScriptIssue>& issues)
        {
            const DirectoryFileSource files(project, true, session.GetSandboxDirectory());
            std::string error;
            const std::optional<std::vector<uint8_t>> data = files.Read(name, MaxScriptFileBytes, error);
            const std::string shown = std::filesystem::path(name).filename().generic_string();
            if(!data.has_value())
            {
                issues.push_back({shown, 0, error.empty() ? "the script file cannot be read" : error});
                return false;
            }
            const std::string_view text(reinterpret_cast<const char*>(data->data()), data->size());  // bytes as characters
            return checkScript(text, shown, scriptContext, issues);
        }

        // The bounds of script.run unless the request gives others, and the longest time a request may ask for.
        constexpr int64_t DefaultInstructions = 100000000;
        constexpr double DefaultSeconds = 60.0;
        constexpr double MaxSeconds = 3600.0;
        constexpr double DefaultMemoryMb = 64.0;
        // Most log lines script.run returns: what one call from the host into Lua may write (scripthost.h), and
        // the line that says the rest was dropped.
        constexpr uint32_t MaxLogLines = MaxScriptLogLinesPerCall + 1;
        constexpr const char* DefaultChunkName = "script.run";

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        // Keeps the lines of category "script" written while it is a sink of the log: what the script printed.
        class ScriptLogSink : public LogSink
        {
            public:
            void Write(const LogMessage& message) override
            {
                if(message.Category != "script")
                {
                    return;
                }
                const std::lock_guard<std::mutex> lock(mMutex);
                if(mLines.size() < MaxLogLines)
                {
                    mLines.push_back(std::string(getLogLevelName(message.Level)) + ": " + message.Text);
                }
                else
                {
                    ++mDropped;
                }
            }

            Json TakeLines()
            {
                const std::lock_guard<std::mutex> lock(mMutex);
                Json lines = Json::array();
                for(std::string& line : mLines)
                {
                    lines.push_back(std::move(line));
                }
                mLines.clear();
                return lines;
            }

            uint64_t GetDropped()
            {
                const std::lock_guard<std::mutex> lock(mMutex);
                return mDropped;
            }

            private:
            std::mutex mMutex;
            std::vector<std::string> mLines;  // bounded by MaxLogLines
            uint64_t mDropped = 0;
        };

        // The path of a script file relative to the project directory, as the script module takes it. A relative
        // path is taken as it is; an absolute one must lie inside the project directory.
        bool relativeScriptPath(CommandContext& context, const std::string& given, const std::filesystem::path& project, std::filesystem::path& relative)
        {
            if(given.empty())
            {
                return context.FailParam("path", "is empty");
            }
            if(given.size() > MaxScriptArgBytes)
            {
                return context.FailParam("path", "is longer than " + std::to_string(MaxScriptArgBytes) + " bytes");
            }
            relative = std::filesystem::path(given);
            if(!relative.is_absolute())
            {
                return true;
            }
            std::error_code code;
            const std::filesystem::path file = std::filesystem::weakly_canonical(relative, code);
            const std::filesystem::path base = code ? std::filesystem::path() : std::filesystem::weakly_canonical(project, code);
            relative = code ? std::filesystem::path() : file.lexically_relative(base);
            if(relative.empty() || *relative.begin() == "..")
            {
                return context.FailParam("path", "the file is outside the project directory '" + project.generic_string() + "': a script is read from the directory of the document (the working directory while the document has no file)");
            }
            return true;
        }

        bool scriptRun(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const bool hasPath = context.Find("path") != nullptr;
            const bool hasText = context.Find("text") != nullptr;
            if(hasPath == hasText)
            {
                return context.FailParam(hasPath ? "text" : "path", "give either path or text");
            }
            if(session.IsScriptRunning())
            {
                return context.Fail("a script is running already: a script cannot start another script");
            }
            const std::string text = context.GetString("text");
            if(text.size() > MaxScriptFileBytes)
            {
                return context.FailParam("text", "is longer than " + std::to_string(MaxScriptFileBytes) + " bytes");
            }
            const std::string chunkName = context.GetString("name", DefaultChunkName);
            if(chunkName.empty() || chunkName.size() > 128)
            {
                return context.FailParam("name", "must have 1 to 128 bytes");
            }
            ScriptHostOptions options;
            options.Context = ScriptContext::EDITOR;
            options.ProjectDirectory = session.GetProjectDirectory();
            if(!session.GetSandboxDirectory().empty())
            {
                //a script reads nothing outside the sandbox, through a link or a "../" of a require
                options.Files = std::make_shared<DirectoryFileSource>(options.ProjectDirectory, true, session.GetSandboxDirectory());
            }
            options.NullForUnconvertibleResult = true;
            const int64_t instructions = context.GetInteger("instructions", DefaultInstructions);
            if(instructions < static_cast<int64_t>(MinScriptCallInstructions) || instructions > static_cast<int64_t>(MaxScriptCallInstructions))
            {
                return context.FailParam("instructions", "must be between " + std::to_string(MinScriptCallInstructions) + " and " + std::to_string(MaxScriptCallInstructions));
            }
            options.Limits.CallInstructions = static_cast<uint64_t>(instructions);
            const double megabytes = context.GetNumber("memory_mb", DefaultMemoryMb);
            const double lowest = static_cast<double>(MinScriptMemoryBytes) / (1024.0 * 1024.0);
            const double highest = static_cast<double>(MaxScriptMemoryBytes) / (1024.0 * 1024.0);
            if(!(megabytes >= lowest && megabytes <= highest))
            {
                return context.FailParam("memory_mb", "must be between " + formatDouble(lowest) + " and " + formatDouble(highest));
            }
            options.Limits.MemoryBytes = static_cast<uint64_t>(megabytes * 1024.0 * 1024.0);
            const double seconds = context.GetNumber("seconds", DefaultSeconds);
            if(!(seconds > 0.0 && seconds <= MaxSeconds))
            {
                return context.FailParam("seconds", "must be greater than 0 and at most " + formatDouble(MaxSeconds));
            }
            options.Limits.WallSeconds = seconds;
            std::vector<std::string> args;
            if(const Json* list = context.Find("args"))
            {
                if(list->size() > MaxScriptArgs)
                {
                    return context.FailParam("args", "has more than " + std::to_string(MaxScriptArgs) + " entries");
                }
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    std::string argument;
                    if(!jsonToString((*list)[i], argument) || argument.size() > MaxScriptArgBytes)
                    {
                        return context.FailParam("args[" + std::to_string(i) + "]", "must be a string of at most " + std::to_string(MaxScriptArgBytes) + " bytes");
                    }
                    args.push_back(std::move(argument));
                }
            }
            std::filesystem::path relative;
            if(hasPath && !relativeScriptPath(context, context.GetString("path"), options.ProjectDirectory, relative))
            {
                return false;
            }

            ScriptBridge bridge(context.GetRegistry(), session, std::move(args));
            options.Editor = &bridge;
            const std::unique_ptr<ScriptHost> host = ScriptHost::Create(options);
            if(host == nullptr)
            {
                return context.Fail("the script state could not be created (the log says why)");
            }
            ScriptEnvironment environment;
            bridge.Refresh(environment);
            host->SetEnvironment(environment);

            const std::shared_ptr<ScriptLogSink> sink = std::make_shared<ScriptLogSink>();
            Log::AddSink(sink);
            session.SetScriptRunning(true);
            session.SetScriptError(ScriptError());
            Json value;
            ScriptError error;
            const bool ok = hasPath ? host->RunFile(relative, &value, error) : host->RunText(text, chunkName, &value, error);
            session.SetScriptRunning(false);
            Log::RemoveSink(sink);
            if(!ok)
            {
                const std::string line = formatScriptError(error);
                //the console shows it; what the script changed through editor.exec stays, each command a step of undo
                logError("script", "{}", line);
                session.SetScriptError(std::move(error));
                return context.Fail(line);
            }
            const ScriptStats& stats = host->GetStats();
            Json& result = context.Result();
            result["result"] = std::move(value);
            result["instructions"] = stats.TotalInstructions;
            result["memory_bytes"] = stats.MemoryPeak;
            result["commands"] = bridge.GetExecCount();
            result["log"] = sink->TakeLines();
            result["log_dropped"] = sink->GetDropped();
            return true;
        }

        Json issueJson(const std::string& file, uint32_t line, const std::string& message, const Json& entity, const Json& name, bool isError)
        {
            Json json = Json::object();
            json["severity"] = isError ? "error" : "warning";
            json["file"] = file;
            json["line"] = line;
            json["message"] = message;
            json["entity"] = entity;
            json["name"] = name;
            return json;
        }

        bool scriptValidate(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const bool hasPath = context.Find("path") != nullptr;
            const bool hasText = context.Find("text") != nullptr;
            if(hasPath && hasText)
            {
                return context.FailParam("text", "give path or text, or neither for the Script components of the scene");
            }
            const std::string contextName = context.GetString("context", "run");
            const ScriptContext scriptContext = contextName == "editor" ? ScriptContext::EDITOR : ScriptContext::RUN;
            const std::filesystem::path project = session.GetProjectDirectory();
            Json issues = Json::array();
            Json properties = Json::array();
            Json callbacks = Json::array();
            uint32_t errors = 0;
            const auto addScriptIssues = [&issues, &errors](const std::vector<ScriptIssue>& found)
            {
                for(const ScriptIssue& issue : found)
                {
                    if(issues.size() < MaxScriptIssues)
                    {
                        issues.push_back(issueJson(issue.File, issue.Line, issue.Message, nullptr, nullptr, true));
                    }
                    ++errors;
                }
            };
            const auto addDescription = [&properties, &callbacks](const ScriptDescription& description)
            {
                for(const ScriptProperty& property : description.Properties)
                {
                    Json json = Json::object();
                    json["name"] = property.Name;
                    json["kind"] = std::string(getScriptPropertyKindName(property.Kind));
                    json["default"] = property.Default;
                    properties.push_back(std::move(json));
                }
                for(const std::string& callback : description.Callbacks)
                {
                    callbacks.push_back(callback);
                }
            };
            if(hasText)
            {
                const std::string text = context.GetString("text");
                if(text.size() > MaxScriptFileBytes)
                {
                    return context.FailParam("text", "is longer than " + std::to_string(MaxScriptFileBytes) + " bytes");
                }
                std::vector<ScriptIssue> found;
                checkScript(text, context.GetString("name", "script.validate"), scriptContext, found);
                addScriptIssues(found);
            }
            else if(hasPath)
            {
                std::filesystem::path relative;
                if(!relativeScriptPath(context, context.GetString("path"), project, relative))
                {
                    return false;
                }
                std::vector<ScriptIssue> found;
                const bool clean = checkProjectScript(session, project, relative.generic_string(), scriptContext, found);
                //the names are the project's: the directory is not part of what a script is called
                for(ScriptIssue& issue : found)
                {
                    issue.File = relative.generic_string();
                }
                addScriptIssues(found);
                // What the class of a Script component declares: only a file that is one can say (a script of the
                // editor context returns what it likes).
                if(clean && scriptContext == ScriptContext::RUN)
                {
                    ScriptDescription description;
                    ScriptError error;
                    if(describeScript(relative, project, ScriptLimits(), description, error, session.GetSandboxDirectory()))
                    {
                        addDescription(description);
                    }
                    else
                    {
                        issues.push_back(issueJson(error.File.empty() ? relative.generic_string() : error.File, error.Line, error.Message, nullptr, nullptr, true));
                        ++errors;
                    }
                }
            }
            else
            {
                //every Script component: the file, that it loads, and the fields against what it declares
                const Scene& scene = context.GetScene();
                for(const SceneIssue& issue : checkSceneScripts(scene, project, ScriptLimits(), session.GetSandboxDirectory()))
                {
                    const Entity entity = scene.FindEntity(issue.Entity);
                    const ScriptComponent* script = entity != NullEntity ? scene.TryGet<ScriptComponent>(entity) : nullptr;
                    const bool isError = issue.Severity == IssueSeverity::ERROR;
                    if(issues.size() < MaxScriptIssues)
                    {
                        issues.push_back(issueJson(script != nullptr ? script->Asset : std::string(), 0, issue.Message, issue.Entity.IsNil() ? Json(nullptr) : Json(issue.Entity.ToString()), entity != NullEntity ? Json(scene.GetName(entity)) : Json(nullptr), isError));
                    }
                    errors += isError ? 1 : 0;
                }
                //and the API names each file uses, once per file
                std::vector<std::string> checked;
                for(const Entity entity : scene.GetEntitiesInOrder())
                {
                    const ScriptComponent* script = scene.TryGet<ScriptComponent>(entity);
                    if(script == nullptr || !script->Enabled || script->Asset.empty() || std::find(checked.begin(), checked.end(), script->Asset) != checked.end())
                    {
                        continue;
                    }
                    checked.push_back(script->Asset);
                    std::error_code code;
                    if(!std::filesystem::is_regular_file(project / script->Asset, code))
                    {
                        //checkSceneScripts said so already
                        continue;
                    }
                    std::vector<ScriptIssue> found;
                    checkProjectScript(session, project, script->Asset, ScriptContext::RUN, found);
                    for(ScriptIssue& issue : found)
                    {
                        issue.File = script->Asset;
                    }
                    addScriptIssues(found);
                }
            }
            Json& result = context.Result();
            result["valid"] = errors == 0;
            result["issues"] = std::move(issues);
            result["properties"] = std::move(properties);
            result["callbacks"] = std::move(callbacks);
            return true;
        }

        bool scriptApi(CommandContext& context)
        {
            const std::string name = context.GetString("name");
            Json functions = Json::array();
            if(context.Find("name") != nullptr)
            {
                if(findScriptApiFunction(name) == nullptr)
                {
                    return context.FailParam("name", "there is no function '" + name.substr(0, 64) + "' in the script API (script.api without a name lists all)");
                }
                functions.push_back(scriptApiToJson(name));
            }
            else
            {
                functions = scriptApiToJson();
            }
            context.Result()["count"] = functions.size();
            context.Result()["functions"] = std::move(functions);
            return true;
        }
    }

    void registerScriptCommands(CommandRegistry& registry)
    {
        registry.Register({"script.run",
                           "Runs a Lua script that drives the editor: a file, or text. The script runs in the editor context of the script API (docs/lua-api.md): it reads the document (scene.*), the run (sim.*) and the results (results.*), and changes things only "
                           "through editor.exec, which executes a command as any other caller does - each call is its own step of undo, and what a script changed before it failed stays. script.run and app.quit are refused from a script. The script is bounded "
                           "by its instructions, its memory and its time; a script that fails - an error, a bound - fails this command with one line: file:line: message [script ..., chunk]. Script files and the modules they require are read from the "
                           "document's directory (the working directory while the document has no file); nothing outside it is read.",
                           objectSchema({{"path", projectPathSchema("The script file: a path relative to the document's directory, or an absolute path inside it. Either this or text."), false},
                                         {"text", stringSchema("Lua text to run (at most 1048576 bytes). Either this or path."), false},
                                         {"name", stringSchema("What the positions of messages call the text (default script.run)."), false},
                                         {"args", arraySchema(stringSchema("Argument."), "What editor.args() returns to the script: at most 64 strings of at most 4096 bytes."), false},
                                         {"instructions", integerSchema("Most instructions of the Lua virtual machine the script may execute (default 100000000, from 1000 to 1099511627776)."), false},
                                         {"memory_mb", numberSchema("Memory the script's Lua state may use, in MiB (default 64, from 1 to 1024)."), false},
                                         {"seconds", numberSchema("Most time the script may take, in seconds (default 60, at most 3600). It is looked at between instructions of the script: a command the script executes runs to its own bounds."), false}}),
                           objectSchema({{"result", anySchema("What the script returned (its first value) as JSON: nil is null, a table of plain data an array or an object, a Vec3 an array of three numbers, a Quat of four (w, x, y, z), an entity its identifier; null for a value without a JSON form (a function).")},
                                         {"instructions", integerSchema("Instructions of the Lua virtual machine the script executed, counted in steps of 1000.")},
                                         {"memory_bytes", integerSchema("Most memory the script's Lua state used.")},
                                         {"commands", integerSchema("Commands the script executed through editor.exec.")},
                                         {"log", arraySchema(stringSchema("'<level>: <text>'."), "The log lines of category script written while the script ran - what it printed (print, log.*), each with the file and line that wrote it, and what scripts of a run it started printed -, at most 1001.")},
                                         {"log_dropped", integerSchema("Log lines beyond those returned.")}}),
                           CommandEffect::SESSION,
                           example(R"json({"text": "local crank = scene.find(\"crank\")\nreturn {name = crank:name(), mass = crank:get(\"Body\", \"mass\"), entities = #scene.entities()}"})json"),
                           scriptRun});
        registry.Register({"script.validate",
                           "Checks scripts without running a simulation. With text or path: the text is compiled (a syntax error is an issue with its line) and its uses of the script API are looked up - a function that does not exist, or that does not exist "
                           "in the context, is an issue with its line; a file checked for the run context is also loaded in a state of its own to read the properties and callbacks its class declares. Without either: every enabled Script component of "
                           "the scene - its file is found and loads, its fields have the kinds the script declares - and the API uses of each file.",
                           objectSchema({{"path", projectPathSchema("A script file: a path relative to the document's directory, or an absolute path inside it."), false},
                                         {"text", stringSchema("Lua text to check (at most 1048576 bytes)."), false},
                                         {"name", stringSchema("What the issues call the text (default script.validate)."), false},
                                         {"context", enumSchema({"run", "editor"}, "What the script is for: run - the class of a Script component (default) - or editor - a script for script.run or --script."), false}}),
                           objectSchema({{"valid", booleanSchema("True if there is no error (warnings allowed).")},
                                         {"issues", arraySchema(objectSchema({{"severity", enumSchema({"error", "warning"}, "Kind of issue.")},
                                                                              {"file", stringSchema("The script file or the text's name; may be empty.")},
                                                                              {"line", integerSchema("The line, or 0 for the file as a whole.")},
                                                                              {"message", stringSchema("What is wrong.")},
                                                                              {"entity", entityOrNullSchema("Identifier of the entity whose Script component the issue is about, or null.")},
                                                                              {"name", anySchema("Name of that entity, or null.")}}),
                                                                "The issues, at most 1000.")},
                                         {"properties", arraySchema(objectSchema({{"name", stringSchema("Name of the property.")}, {"kind", enumSchema({"boolean", "number", "string"}, "Its kind.")}, {"default", anySchema("Its default value.")}}),
                                                                    "What the class of a file checked for the run context declares in its properties table, by name; empty otherwise.")},
                                         {"callbacks", arraySchema(stringSchema("Name."), "The callbacks that class defines, in the order of the lifecycle; empty otherwise.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"json({"text": "local Spinner = {properties = {speed = 1.0}}\nfunction Spinner:on_fixed_update(dt)\n    sim.add_torque(self.entity, vec3(0, 0, self.speed))\nend\nreturn Spinner"})json"),
                           scriptValidate});
        registry.Register({"script.api",
                           "Returns the script API as data: every function, method and metamethod a Lua script can call, as docs/lua-api.md lists them.",
                           objectSchema({{"name", stringSchema("One function ('sim.time', 'Entity:get', 'Vec3.__add'); all if not given."), false}}),
                           objectSchema({{"count", integerSchema("Number of functions returned.")},
                                         {"functions", arraySchema(objectSchema({{"name", stringSchema("Name: 'table.function', 'Type:method', 'Type.__metamethod' or a global function.")},
                                                                                 {"signature", stringSchema("Name, parameters and returned values in one line.")},
                                                                                 {"doc", stringSchema("What it does.")},
                                                                                 {"params", arraySchema(anySchema("Parameter: name, types, doc, optional."), "The parameters.")},
                                                                                 {"returns", arraySchema(anySchema("Returned value: name, types, doc."), "The returned values.")},
                                                                                 {"variadic", booleanSchema("True if it takes any number of further values of its last parameter's types.")},
                                                                                 {"contexts", arraySchema(stringSchema("run, editor or runtime."), "Where the function exists.")},
                                                                                 {"example", stringSchema("Lua text that uses it.")}}),
                                                                   "The functions in the order of the documentation.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"name": "sim.add_torque"})"),
                           scriptApi});
    }
}
