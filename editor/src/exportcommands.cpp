#include "commandsets.h"

#include <algorithm>

#include "mse/core/fileio.h"
#include "mse/editor/exporter.h"
#include "mse/script/scripthost.h"

// The commands of the export: export.pack (the scene as a pack file), export.runtime (the scene as a program: the
// runtime program with the pack appended), export.inspect (what an exported file holds, every checksum compared).
// What is packed and how is exporter.h; docs/pack-format.md describes the files.
//
// The two writers change nothing of the document or the session: they are session commands because they write
// files. Both refuse a scene that sim.validate calls invalid and a file that exists, unless told otherwise.
namespace mse::editor
{
    namespace
    {
        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        bool getFlag(const CommandContext& context, std::string_view key, bool defaultValue)
        {
            bool value = defaultValue;
            if(const Json* flag = context.Find(key))
            {
                jsonToBool(*flag, value);
            }
            return value;
        }

        // A file the command would write exists and the caller did not say "overwrite".
        bool refuseExisting(CommandContext& context, const std::filesystem::path& file)
        {
            std::error_code code;
            if(getFlag(context, "overwrite", false) || !std::filesystem::exists(std::filesystem::symlink_status(file, code)))
            {
                return false;
            }
            context.FailAt("path", ErrorFile, "the file '" + file.string() + "' exists: pass \"overwrite\": true to replace it");
            return true;
        }

        // The scene must be one sim.validate accepts, unless the caller says "validate": false.
        bool checkValid(CommandContext& context)
        {
            if(!getFlag(context, "validate", true))
            {
                return true;
            }
            const CommandOutcome validated = context.GetRegistry().Execute(context.GetSession(), "sim.validate", Json::object());
            if(validated.Status != CommandStatus::OK)
            {
                return context.Fail("the scene could not be validated: " + validated.Error);
            }
            bool valid = false;
            if(const Json* member = jsonFind(validated.Result, "valid"))
            {
                jsonToBool(*member, valid);
            }
            if(valid)
            {
                return true;
            }
            int64_t errors = 0;
            if(const Json* member = jsonFind(validated.Result, "errors"))
            {
                jsonToInt(*member, errors);
            }
            // the first error, so that the refusal says something without a second request
            std::string first;
            if(const Json* issues = jsonFind(validated.Result, "issues"); issues != nullptr && issues->is_array())
            {
                for(const Json& issue : *issues)
                {
                    std::string severity;
                    const Json* kind = jsonFind(issue, "severity");
                    const Json* message = jsonFind(issue, "message");
                    if(kind != nullptr && jsonToString(*kind, severity) && severity == "error" && message != nullptr && jsonToString(*message, first))
                    {
                        break;
                    }
                }
            }
            return context.Fail("the scene is not a model that can be simulated (" + std::to_string(errors) + " errors" + (first.empty() ? std::string() : "; the first: " + first.substr(0, 300))
                                + "): sim.validate lists them, and \"validate\": false exports the scene as it is");
        }

        // The options the parameters give. False after FailParam.
        bool readOptions(CommandContext& context, ExportOptions& options)
        {
            options.Name = context.GetString("name");
            options.Title = context.GetString("title");
            options.Name = getExportName(options, context.GetSession().GetPath());
            for(const char* key : {"name", "title"})
            {
                const std::string text = context.GetString(key);
                if(text.size() > MaxExportNameBytes || std::any_of(text.begin(), text.end(), [](char c)
                                                                   {
                                                                       return static_cast<uint8_t>(c) < 0x20 || c == 0x7f;
                                                                   }))
                {
                    return context.FailParam(key, "text of at most " + std::to_string(MaxExportNameBytes) + " bytes without control characters");
                }
            }
            for(const char* key : {"width", "height"})
            {
                const int64_t size = context.GetInteger(key, std::string_view(key) == "width" ? options.Width : options.Height);
                if(size < MinExportWindowSize || size > MaxExportWindowSize)
                {
                    return context.FailParam(key, "an integer between " + std::to_string(MinExportWindowSize) + " and " + std::to_string(MaxExportWindowSize));
                }
                (std::string_view(key) == "width" ? options.Width : options.Height) = static_cast<uint32_t>(size);
            }
            options.Hud = getFlag(context, "hud", true);
            options.Visualization = getFlag(context, "visualization", true);
            options.Controls = getFlag(context, "controls", false);
            options.Loop = getFlag(context, "loop", false);
            options.StartPaused = getFlag(context, "start_paused", false);
            if(context.Find("speed") != nullptr)
            {
                const double speed = context.GetNumber("speed");
                if(!(speed >= 0.01 && speed <= 100.0))
                {
                    return context.FailParam("speed", "must be between 0.01 and 100");
                }
                options.Speed = speed;
            }
            options.AllowExternalOutputs = getFlag(context, "allow_external_outputs", false);
            options.AllowCameraControl = getFlag(context, "allow_camera_control", true);
            options.Fullscreen = getFlag(context, "fullscreen", false);
            options.VSync = getFlag(context, "vsync", true);
            options.Infinite = getFlag(context, "infinite", false);
            options.Record = getFlag(context, "record", true);
            // the schema's enumeration has refused every other text
            parseMechanismMode(context.GetString("mechanism", std::string(getMechanismModeName(options.Mechanism))), options.Mechanism);
            parseQualityPreset(context.GetString("quality", std::string(getQualityPresetName(options.Quality))), options.Quality);
            options.AllowMissing = getFlag(context, "allow_missing", false);
            // with --sandbox-dir nothing outside it goes into a pack, whatever the scene's fields name
            options.Fence = context.GetSession().GetSandboxDirectory();
            // the script limits of the exported program's run, as sim.start takes them (so that a run the editor
            // made with other limits can be exported as it is)
            if(context.Find("script_instructions") != nullptr)
            {
                const int64_t instructions = context.GetInteger("script_instructions");
                if(instructions < static_cast<int64_t>(MinScriptCallInstructions) || instructions > static_cast<int64_t>(MaxScriptCallInstructions))
                {
                    return context.FailParam("script_instructions", "must be between " + std::to_string(MinScriptCallInstructions) + " and " + std::to_string(MaxScriptCallInstructions));
                }
                options.ScriptInstructions = static_cast<uint64_t>(instructions);
            }
            if(context.Find("script_memory_mb") != nullptr)
            {
                const double megabytes = context.GetNumber("script_memory_mb");
                const double lowest = static_cast<double>(MinScriptMemoryBytes) / (1024.0 * 1024.0);
                const double highest = static_cast<double>(MaxScriptMemoryBytes) / (1024.0 * 1024.0);
                if(!(megabytes >= lowest && megabytes <= highest))
                {
                    return context.FailParam("script_memory_mb", "must be between " + formatDouble(lowest) + " and " + formatDouble(highest));
                }
                options.ScriptMemoryMb = megabytes;
            }
            if(const Json* include = context.Find("include"))
            {
                if(include->size() > MaxExportIncludedFiles)
                {
                    return context.FailParam("include", "at most " + std::to_string(MaxExportIncludedFiles) + " names");
                }
                for(const Json& name : *include)
                {
                    std::string text;
                    jsonToString(name, text);
                    options.Include.push_back(std::move(text));
                }
            }
            return true;
        }

        // Cooks the document's pack. False after the context was failed.
        bool cook(CommandContext& context, const ExportOptions& options, std::vector<uint8_t>& pack, ExportReport& report)
        {
            std::string error;
            if(cookPack(context.GetScene(), context.GetSession().GetProjectDirectory(), options, pack, report, error))
            {
                return true;
            }
            // the exporter's lines about the include list start with the word
            if(error.rfind("include ", 0) == 0)
            {
                return context.FailParam("include", error);
            }
            return context.Fail(error);
        }

        void fillResult(CommandContext& context, const std::filesystem::path& path, const ExportReport& report)
        {
            Json& result = context.Result();
            result["path"] = path.string();
            const Json json = report.ToJson();
            for(auto member = json.begin(); member != json.end(); ++member)
            {
                result[member.key()] = member.value();
            }
        }

        bool exportPack(CommandContext& context)
        {
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            ExportOptions options;
            if(!readOptions(context, options) || refuseExisting(context, path) || !checkValid(context))
            {
                return false;
            }
            std::vector<uint8_t> pack;
            ExportReport report;
            if(!cook(context, options, pack, report))
            {
                return false;
            }
            if(!writeBinaryFile(path, pack))
            {
                return context.FailAt("path", ErrorFile, "cannot write the file '" + path.string() + "'");
            }
            fillResult(context, path, report);
            return true;
        }

        bool exportRuntime(CommandContext& context)
        {
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            const bool writeManifest = getFlag(context, "manifest", true);
            const bool writeNotices = getFlag(context, "notices", true);
            std::filesystem::path manifestPath = path;
            manifestPath += ".manifest.json";
            std::filesystem::path noticesPath = path;
            noticesPath += ".NOTICES.txt";
            ExportOptions options;
            if(!readOptions(context, options) || refuseExisting(context, path) || (writeManifest && refuseExisting(context, manifestPath)) || (writeNotices && refuseExisting(context, noticesPath)))
            {
                return false;
            }
            // the runtime program: the one that is named, else the one that is found
            const bool named = context.Find("runtime") != nullptr;
            std::filesystem::path runtime = context.GetString("runtime");
            if(named && runtime.empty())
            {
                return context.FailParam("runtime", "must not be empty");
            }
            std::string error;
            if(!named)
            {
                runtime = findRuntimeProgram(error);
                if(runtime.empty())
                {
                    return context.FailCode(ErrorFile, error);
                }
            }
            if(!checkValid(context))
            {
                return false;
            }
            std::vector<uint8_t> pack;
            ExportReport report;
            if(!cook(context, options, pack, report))
            {
                return false;
            }
            uint64_t runtimeBytes = 0;
            if(!writeExportedProgram(runtime, pack, path, runtimeBytes, error))
            {
                // the exporter's lines about the output start with these words; the others are about the runtime
                if(error.rfind("cannot write the file", 0) == 0)
                {
                    return context.FailAt("path", ErrorFile, error);
                }
                return named ? context.FailAt("runtime", ErrorFile, error) : context.FailCode(ErrorFile, error);
            }
            if(writeNotices && !writeTextFile(noticesPath, getThirdPartyNotices()))
            {
                return context.FailAt("path", ErrorFile, "cannot write the file '" + noticesPath.string() + "'");
            }
            if(writeManifest)
            {
                std::string text;
                formatJson(makeManifest(options, report, runtimeBytes, writeNotices ? noticesPath.filename().string() : std::string()), JsonStyle::PRETTY, text);
                if(!writeTextFile(manifestPath, text))
                {
                    return context.FailAt("path", ErrorFile, "cannot write the file '" + manifestPath.string() + "'");
                }
            }
            fillResult(context, path, report);
            Json& result = context.Result();
            result["runtime"] = runtime.string();
            result["runtime_bytes"] = runtimeBytes;
            result["total_bytes"] = runtimeBytes + report.PackBytes + PackTrailerBytes;
            result["manifest"] = writeManifest ? Json(manifestPath.string()) : Json(nullptr);
            result["notices"] = writeNotices ? Json(noticesPath.string()) : Json(nullptr);
            return true;
        }

        bool exportInspect(CommandContext& context)
        {
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            std::string error;
            Json result;
            if(!inspectExport(path, result, error))
            {
                return context.FailAt("path", ErrorFile, error);
            }
            context.Result() = std::move(result);
            return true;
        }

        bool exportLibraryCommand(CommandContext& context)
        {
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            LibraryExportOptions options;
            if(!readOptions(context, options.Pack))
            {
                return false;
            }
            options.Identifier = context.GetString("identifier");
            if(options.Identifier.size() > MaxExportNameBytes)
            {
                return context.FailParam("identifier", "text of at most " + std::to_string(MaxExportNameBytes) + " bytes");
            }
            parseLibraryLinkage(context.GetString("linkage", "static"), options.Linkage);
            options.CxxStandard = context.GetString("cxx_standard", "20");
            options.EmbedPack = getFlag(context, "embed_pack", true);
            options.GenerateCmake = getFlag(context, "generate_cmake", true);
            options.GenerateCppWrapper = getFlag(context, "generate_cpp_wrapper", true);
            options.GenerateExample = getFlag(context, "generate_example", true);
            options.BundleSdk = getFlag(context, "bundle_sdk", true);
            options.Overwrite = getFlag(context, "overwrite", false);
            if(context.Find("sdk_dir") != nullptr)
            {
                options.SdkDir = context.GetString("sdk_dir");
                if(options.SdkDir.empty())
                {
                    return context.FailParam("sdk_dir", "must not be empty");
                }
            }
            if(!checkValid(context))
            {
                return false;
            }
            LibraryExportResult exported;
            std::string error;
            if(!exportLibrary(context.GetScene(), context.GetSession().GetProjectDirectory(), path, options, exported, error))
            {
                if(error.rfind("include ", 0) == 0)
                {
                    return context.FailParam("include", error);
                }
                if(error.rfind("the SDK directory", 0) == 0 || error.rfind("the msim_sdk directory", 0) == 0)
                {
                    return context.Find("sdk_dir") != nullptr ? context.FailAt("sdk_dir", ErrorFile, error) : context.FailCode(ErrorFile, error);
                }
                if(error.rfind("the output ", 0) == 0 || error.rfind("cannot write", 0) == 0 || error.rfind("cannot create", 0) == 0)
                {
                    return context.FailAt("path", ErrorFile, error);
                }
                return context.Fail(error);
            }
            Json& res = context.Result();
            res["path"] = path.string();
            res["identifier"] = exported.Identifier;
            res["linkage"] = std::string(getLibraryLinkageName(options.Linkage));
            res["embed_pack"] = options.EmbedPack;
            res["sdk_bundled"] = exported.SdkBundled;
            Json files = Json::array();
            for(const std::string& file : exported.Files)
            {
                files.push_back(file);
            }
            res["files"] = std::move(files);
            res["total_bytes"] = exported.TotalBytes;
            res["report"] = exported.Report.ToJson();
            return true;
        }
    }

    void registerExportCommands(CommandRegistry& registry)
    {
        const Json entry = objectSchema({{"name", stringSchema("The entry's name: the path of a project file relative to the model's directory, or one of the pack's own entries ('.msimpak/...').")},
                                         {"kind", enumSchema({"file", "scene", "info", "notices"}, "What the entry is.")},
                                         {"bytes", integerSchema("Its size.")},
                                         {"crc32", integerSchema("The CRC-32 of its bytes.")}});
        const Json leftOut = objectSchema({{"reference", stringSchema("The reference as the component holds it, or the module name of a require.")},
                                           {"entity", stringSchema("Name of the entity; empty for a module that a script file requires.")},
                                           {"field", stringSchema("The component and the field, '<Component>.<field>'; empty for a module.")},
                                           {"reason", stringSchema("Why it could not be packed.")}});
        const Json dynamicRequire = objectSchema({{"file", stringSchema("The script file.")}, {"line", integerSchema("The line of the call.")}, {"text", stringSchema("The source line.")}});

        const std::initializer_list<SchemaProperty> common = {
            {"include", arraySchema(projectPathSchema("A file or a directory, relative to the model's directory and inside it."), "Files that are packed although nothing names them: what a script requires under a computed name. A directory adds every file below it (at most 4096)."), false},
            {"allow_missing", booleanSchema("True: an asset or a required module that cannot be loaded is listed under left_out instead of failing the export (default false)."), false},
            {"overwrite", booleanSchema("True: a file that exists is replaced (default false: the command fails with file_error)."), false},
            {"validate", booleanSchema("False: the scene is exported although sim.validate calls it invalid (default true)."), false},
            {"name", stringSchema("The scene's name in the pack and the manifest (default: the name of the document's file without its extension, or 'scene')."), false},
            {"title", stringSchema("The title of the program's window (default: the name)."), false},
            {"width", integerSchema("Width of the program's window at its start, 16 to 16384 (default 1280)."), false},
            {"height", integerSchema("Height of the program's window, 16 to 16384 (default 720)."), false},
            {"hud", booleanSchema("False: the program starts without its status window (default true; the key H shows and hides it)."), false},
            {"visualization", booleanSchema("False: the exported program runs headless in real time without creating a window or graphics device (default true; overridden by --window / --no-window)."), false},
            {"controls", booleanSchema("True: the windowed program shows an interactive bottom playback controls bar with play/pause, step, restart, loop, speed and timeline scrubber (default false; overridden by --controls / --no-controls)."), false},
            {"loop", booleanSchema("True: the simulation automatically restarts when it reaches end_time (default false; overridden by --loop / --no-loop; always false under --verify)."), false},
            {"start_paused", booleanSchema("True: the windowed program starts paused at t = 0 (default false; ignored in non-interactive headless real-time mode)."), false},
            {"speed", numberSchema("Real-time playback speed multiplier at start, 0.01 to 100 (default 1.0)."), false},
            {"allow_external_outputs", booleanSchema("True: external signal output blocks (file/socket/MQTT/ROS 2) are enabled by default in the exported program (default false; --no-external-outputs disables; always false under --verify)."), false},
            {"allow_camera_control", booleanSchema("False: disables interactive mouse orbit/pan/zoom and camera framing in the windowed program (default true)."), false},
            {"fullscreen", booleanSchema("True: the windowed program starts borderless fullscreen on the primary monitor (default false; --fullscreen also enables)."), false},
            {"vsync", booleanSchema("False: disables vertical sync in the windowed program (default true; --no-vsync also disables)."), false},
            {"infinite", booleanSchema("True: runs continuously without stopping at end_time (default false; overridden by --infinite / --no-infinite; always false under --verify)."), false},
            {"record", booleanSchema("False: disables SimRecording frame and contact log appends for O(1) memory while physics, blocks and external outputs keep running (default true; overridden by --record / --no-record; always true under --verify)."), false},
            {"script_instructions", integerSchema("Most instructions of the Lua virtual machine one callback of a script may execute in the program's run (default 10000000, from 1000 to 1099511627776): what sim.start was given for the run to reproduce."), false},
            {"script_memory_mb", numberSchema("Memory the program's Lua state may use, in MiB (default 64, from 1 to 1024): what sim.start was given for the run to reproduce."), false},
            {"quality", enumSchema({"low", "medium", "high", "ultra"}, "The graphics quality the program draws with (default high; the presets of view.set_quality: shadows, ambient occlusion, anti-aliasing, resolution scale, frame cap, vsync). The program's --quality overrides it."), false},
            {"mechanism", enumSchema({"auto", "off", "meshes", "shapes", "wires", "both", "on"}, "How the program draws the model's mechanism, as the viewport does in the same mode: 'meshes' - full body meshes with lit simplified shapes for bodies without a mesh and for joints, spring-dampers and points of interest; 'shapes' (Simplified) - lit simplified shapes for all bodies (hiding body meshes); 'wires' (Wireframe) - stick-and-glyph mechanism overlay (hiding body meshes); 'both' - simplified shapes and wireframe overlay (hiding body meshes); 'off'; 'auto' (default): 'meshes' if the scene has a body, other than the ground, that shows no mesh, else 'off'. 'on' is 'wires' (its name before the shapes). The bodies' axes and the drivers' glyphs are drawn in every mode but 'off'. The key M steps through meshes, shapes, wires, both and off in the program."), false},
        };
        const std::initializer_list<SchemaProperty> commonResult = {
            {"path", stringSchema("The file that was written.")},
            {"bytes", integerSchema("Size of the pack.")},
            {"sha256", stringSchema("SHA-256 of the pack's bytes, 64 hexadecimal digits: the pack's identity.")},
            {"entries", arraySchema(entry, "What the pack holds, in the order of the names.")},
            {"left_out", arraySchema(leftOut, "References that could not be packed (only with allow_missing).")},
            {"dynamic_requires", arraySchema(dynamicRequire, "Calls of require whose module name is computed: they cannot be followed, and fail in the exported program unless the file is on the include list.")},
            {"dropped", arraySchema(stringSchema("What was left out, in words."), "What the packed scene leaves out of the document: the editor data (plots, the frequency analysis's settings) and the NodeLayout components.")},
            {"warnings", arraySchema(stringSchema("Warning."), "What the caller should look at: calls of require that cannot be followed; a scene of which the exported program draws nothing but its status window - it has no Mesh, and its mechanism is not drawn (mechanism 'off', or no body to show).")},
        };

        std::vector<SchemaProperty> packParams = {{"path", pathSchema("The pack file to write (.msimpak).")}};
        packParams.insert(packParams.end(), common.begin(), common.end());
        std::vector<SchemaProperty> runtimeParams = {{"path", pathSchema("The program file to write.")},
                                                     {"runtime", pathSchema("The runtime program the pack is appended to (default: the file the environment variable MSE_RUNTIME_PATH names, else 'msim-runtime' beside the editor's own program file)."), false},
                                                     {"manifest", booleanSchema("False: no manifest is written (default true)."), false},
                                                     {"notices", booleanSchema("False: the third-party notices are not written beside the program (default true; they are in the pack either way)."), false}};
        runtimeParams.insert(runtimeParams.end(), common.begin(), common.end());
        std::vector<SchemaProperty> runtimeResult(commonResult.begin(), commonResult.end());
        runtimeResult.push_back({"runtime", stringSchema("The runtime program that was used.")});
        runtimeResult.push_back({"runtime_bytes", integerSchema("Size of the runtime program: the pack starts at this byte of the file.")});
        runtimeResult.push_back({"total_bytes", integerSchema("Size of the file that was written: program, pack and the trailer of 32 bytes.")});
        runtimeResult.push_back({"manifest", anySchema("The manifest file that was written ('<path>.manifest.json'), or null.")});
        runtimeResult.push_back({"notices", anySchema("The notices file that was written ('<path>.NOTICES.txt'), or null.")});

        std::vector<SchemaProperty> libraryParams = {
            {"path", pathSchema("The output directory to write the C/C++ library and CMake project into.")},
            {"identifier", stringSchema("C identifier / namespace stem for generated symbols and files (default: sanitized scene name)."), false},
            {"linkage", enumSchema({"static", "shared"}, "Linkage of the generated model wrapper library (default 'static')."), false},
            {"cxx_standard", enumSchema({"17", "20"}, "C++ standard for generated CMakeLists.txt and C++ example (default '20')."), false},
            {"embed_pack", booleanSchema("True: embed the cooked .msimpak bytes in src/<id>_pack_data.c (default true). False: write external data/<id>.msimpak."), false},
            {"generate_cmake", booleanSchema("True: generate a portable Windows/Linux CMakeLists.txt (default true)."), false},
            {"generate_cpp_wrapper", booleanSchema("True: generate the header-only C++ wrapper include/<id>_model.hpp (default true)."), false},
            {"generate_example", booleanSchema("True: generate ready-to-build C99 and C++ example consumers under examples/ (default true)."), false},
            {"bundle_sdk", booleanSchema("True: copy msim_sdk headers and shared/import libraries from the discovered SDK directory into include/ and lib/ (default true)."), false},
            {"sdk_dir", pathSchema("Explicit msim_sdk directory containing include/msim_sdk.h and lib/ (default: MSE_SDK_DIR or sdk/ beside msim-editor)."), false},
        };
        libraryParams.insert(libraryParams.end(), common.begin(), common.end());

        const Json reportSchema = objectSchema({
            {"bytes", integerSchema("Size of the cooked pack in bytes.")},
            {"sha256", stringSchema("SHA-256 of the pack's bytes, 64 hexadecimal digits.")},
            {"entries", arraySchema(entry, "What the pack holds, in the order of the names.")},
            {"left_out", arraySchema(leftOut, "References that could not be packed (only with allow_missing).")},
            {"dynamic_requires", arraySchema(dynamicRequire, "Calls of require whose module name is computed.")},
            {"dropped", arraySchema(stringSchema("What was left out, in words."), "What the packed scene leaves out of the document.")},
            {"warnings", arraySchema(stringSchema("Warning."), "Export warnings.")},
        });
        const std::vector<SchemaProperty> libraryResult = {
            {"path", stringSchema("The output directory that was written.")},
            {"identifier", stringSchema("The sanitized C identifier used for generated filenames and symbols.")},
            {"linkage", enumSchema({"static", "shared"}, "Linkage of the generated model library.")},
            {"embed_pack", booleanSchema("True if the pack bytes were embedded in C source, false if written to data/<id>.msimpak.")},
            {"sdk_bundled", booleanSchema("True if msim_sdk binary libraries were bundled into lib/.")},
            {"files", arraySchema(stringSchema("Relative file path."), "Relative paths of every file written into the output directory.")},
            {"total_bytes", integerSchema("Total size in bytes of all written files.")},
            {"report", reportSchema},
        };

        const auto object = [](const std::vector<SchemaProperty>& properties)
        {
            // objectSchema takes its members as a list written in place: built member by member here
            Json schema = objectSchema({});
            Json required = Json::array();
            for(const SchemaProperty& property : properties)
            {
                schema["properties"][property.Name] = property.Schema;
                if(property.Required)
                {
                    required.push_back(property.Name);
                }
            }
            schema["required"] = std::move(required);
            return schema;
        };

        registry.Register({"export.pack",
                           "Writes the scene as a pack (.msimpak): one file with everything the program msim-runtime needs to play it. The pack holds the compiled model, the files its components refer to (glTF files with their buffers and images, images, "
                           "environment panoramas), its script files with the modules they require, and the third-party notices. What is packed is found by loading every asset reference of the scene and by reading the scripts for require calls with a "
                           "literal name; nothing else of the model's directory is packed. A reference that cannot be loaded, or that is an absolute path, fails the export. The packed scene is the document without its editor data and its NodeLayout "
                           "components: its simulation is the document's, bit for bit. The same scene with the same files gives the same pack, byte for byte. Fails if the scene is not valid (sim.validate) or the file exists, unless told otherwise. "
                           "The document is exported as it is in the editor, saved or not; its files are read from the directory of its model file (the working directory while it has none). docs/pack-format.md describes the format.",
                           object(packParams),
                           objectSchema(commonResult),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank.msimpak", "overwrite": true})"),
                           exportPack});
        registry.Register({"export.runtime",
                           "Writes the scene as a program: the runtime program msim-runtime with the scene's pack (export.pack) appended and a trailer of 32 bytes that says where the pack starts. The file is executable and needs nothing beside it: started, it "
                           "plays the scene. Beside it the command writes '<path>.manifest.json' (sizes, the pack's SHA-256, the entries) and '<path>.NOTICES.txt' (the notices of the third-party code in the program, which must accompany it when it is "
                           "passed on). The runtime program is copied byte for byte and nothing of it is executed by the export: any ELF program file is accepted; one that carries a pack already is refused. Fails if the scene is not valid "
                           "(sim.validate) or one of the files exists, unless told otherwise. Without \"runtime\" the program is the file the environment variable MSE_RUNTIME_PATH names, else msim-runtime beside the editor's own program file; the "
                           "example names a file that stands in for it.",
                           object(runtimeParams),
                           object(runtimeResult),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank_program", "runtime": "runtime_stand_in", "overwrite": true})"),
                           exportRuntime});
        registry.Register({"export.library",
                           "Writes the scene as a portable C99/C++ model library and CMake SDK project wrapping msim_sdk. Generates typed C99 headers (include/<id>_model.h), implementation (src/<id>_model.c), optional embedded pack bytes (src/<id>_pack_data.c) or external data/<id>.msimpak, header-only C++ wrapper (include/<id>_model.hpp), C99 and C++ real-time consumer examples (examples/main.c, examples/main.cpp), portable Windows/Linux CMakeLists.txt, README.md, THIRD-PARTY-NOTICES.txt, and manifest.json. When bundle_sdk is true (default), copies msim_sdk headers and shared/import libraries from sdk/ beside msim-editor (or MSE_SDK_DIR / sdk_dir) into include/ and lib/.",
                           object(libraryParams),
                           object(libraryResult),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank_sdk", "bundle_sdk": false, "overwrite": true})"),
                           exportLibraryCommand});
        registry.Register({"export.inspect",
                           "Checks an exported file - a pack (.msimpak) or an exported program - and says what it holds: the trailer if there is one, the pack's header and index, every entry's checksum. A file that is damaged, cut short or no pack fails "
                           "the command with file_error and a line that names what is wrong.",
                           objectSchema({{"path", pathSchema("The pack file or the exported program.")}}),
                           objectSchema({{"kind", enumSchema({"pack", "executable"}, "A pack file, or a program with a pack appended.")},
                                         {"pack_offset", integerSchema("Where the pack starts in the file (0 for a pack file).")},
                                         {"pack_bytes", integerSchema("Size of the pack.")},
                                         {"sha256", stringSchema("SHA-256 of the pack's bytes.")},
                                         {"info", mapSchema("The pack's description: name, title, window size, status window, mechanism, versions, the scripts' seed and bounds.")},
                                         {"entries", arraySchema(entry, "What the pack holds, in the order of the names.")},
                                         {"verified", booleanSchema("True: every entry has its checksum.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"path": "slider_crank.msimpak"})"),
                           exportInspect});
    }
}
