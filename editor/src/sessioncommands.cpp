#include "commandsets.h"

#include "mse/core/version.h"
#include "mse/editor/diagramgroups.h"
#include "mse/editor/editorapp.h"
#include "mse/scene/scenefile.h"

// The commands about the session: the registry itself, files, templates, the history, the program.
namespace mse::editor
{
    namespace
    {
        Json pathJson(const std::filesystem::path& path)
        {
            return path.empty() ? Json(nullptr) : Json(path.string());
        }

        Json commandSummaryJson(const Command& command)
        {
            Json json = Json::object();
            json["name"] = command.Name;
            json["doc"] = command.Doc;
            json["effect"] = std::string(getCommandEffectName(command.Effect));
            return json;
        }

        bool commandList(CommandContext& context)
        {
            Json list = Json::array();
            for(const Command& command : context.GetRegistry().GetCommands())
            {
                list.push_back(commandSummaryJson(command));
            }
            context.Result()["commands"] = std::move(list);
            return true;
        }

        bool commandDescribe(CommandContext& context)
        {
            const std::string name = context.GetString("name");
            const Command* command = context.GetRegistry().Find(name);
            if(command == nullptr)
            {
                return context.FailParam("name", "there is no command '" + name.substr(0, 64) + "'; command.list names them");
            }
            context.Result() = commandSummaryJson(*command);
            context.Result()["params"] = command->Params;
            context.Result()["result"] = command->Result;
            context.Result()["example"] = command->Example;
            return true;
        }

        // The guard of the commands that replace the document or end the program: with unsaved changes they
        // fail unless told to discard them.
        bool mayDiscard(CommandContext& context)
        {
            bool discard = false;
            if(const Json* flag = context.Find("discard"))
            {
                jsonToBool(*flag, discard);
            }
            if(context.GetSession().IsModified() && !discard)
            {
                return context.FailCode(ErrorUnsavedChanges, "the document has unsaved changes: save it first (file.save), or pass \"discard\": true to lose them");
            }
            return true;
        }

        bool fileNew(CommandContext& context)
        {
            if(!mayDiscard(context))
            {
                return false;
            }
            context.GetSession().ReplaceScene(std::make_unique<Scene>(), {});
            return true;
        }

        // The file part of an asset reference and what follows it ("#texture<N>").
        void splitReference(const std::string& reference, std::string& file, std::string& rest)
        {
            const uint64_t marker = reference.rfind("#texture");
            file = marker == std::string::npos ? reference : reference.substr(0, marker);
            rest = marker == std::string::npos ? std::string() : reference.substr(marker);
        }

        // One asset field whose reference a save into another directory rewrites.
        struct ReferenceChange
        {
            Entity Owner = NullEntity;
            const ComponentInfo* Component = nullptr;
            const FieldInfo* Field = nullptr;
            std::string Before;
            std::string After;
        };

        // The references of the scene that are paths relative to `from`, as paths relative to `to`.
        std::vector<ReferenceChange> collectReferenceChanges(const Scene& scene, const std::filesystem::path& from, const std::filesystem::path& to)
        {
            std::vector<ReferenceChange> changes;
            for(const ComponentInfo& component : getComponentTable())
            {
                if(component.Singleton)
                {
                    continue;
                }
                for(const FieldInfo& field : component.Fields)
                {
                    if(field.Type != FieldType::ASSET)
                    {
                        continue;
                    }
                    for(Entity entity : scene.GetEntitiesInOrder())
                    {
                        const void* data = scene.GetComponent(entity, component);
                        if(data == nullptr)
                        {
                            continue;
                        }
                        const FieldValue value = field.Get(data);
                        const std::string* reference = std::get_if<std::string>(&value);
                        if(reference == nullptr || reference->empty() || reference->rfind("primitive:", 0) == 0)
                        {
                            continue;
                        }
                        std::string file;
                        std::string rest;
                        splitReference(*reference, file, rest);
                        const std::filesystem::path path(file);
                        if(path.is_absolute())
                        {
                            continue;
                        }
                        const std::filesystem::path moved = (from / path).lexically_normal().lexically_relative(to);
                        if(moved.empty())
                        {
                            continue;
                        }
                        const std::string after = moved.generic_string() + rest;
                        if(after != *reference && after.size() <= field.MaxLength)
                        {
                            changes.push_back({entity, &component, &field, *reference, after});
                        }
                    }
                }
            }
            return changes;
        }

        void applyReferenceChanges(Scene& scene, const std::vector<ReferenceChange>& changes, bool forward)
        {
            for(const ReferenceChange& change : changes)
            {
                change.Field->Set(scene.GetComponent(change.Owner, *change.Component), forward ? change.After : change.Before);
            }
        }

        bool templateNew(CommandContext& context)
        {
            if(!mayDiscard(context))
            {
                return false;
            }
            std::unique_ptr<Scene> scene = std::make_unique<Scene>();
            SimSettings& settings = scene->GetSettings();
            const bool spatial = context.GetString("dimension") == "spatial";
            settings.Dimension = spatial ? ModelDimension::SPATIAL : ModelDimension::PLANAR;
            settings.Analysis = context.GetString("analysis") == "kinematic" ? AnalysisType::KINEMATIC : AnalysisType::DYNAMIC;
            //the stabilization gains msim-core uses by default: 10 and 10 in a planar model, 1 and 1 in a spatial one
            settings.Alpha = spatial ? 1.0 : 10.0;
            settings.Beta = spatial ? 1.0 : 10.0;
            const Entity ground = scene->CreateEntity("Ground");
            scene->Add<BodyComponent>(ground).Ground = true;
            context.Result()["ground"] = scene->GetId(ground).ToString();
            context.GetSession().ReplaceScene(std::move(scene), {});
            return true;
        }

        bool fileOpen(CommandContext& context)
        {
            if(!mayDiscard(context))
            {
                return false;
            }
            const std::filesystem::path path = context.GetString("path");
            SceneLoadResult loaded = loadScene(path);
            if(loaded.Loaded == nullptr)
            {
                return context.FailAt("path", ErrorFile, loaded.Error);
            }
            Json warnings = Json::array();
            for(const std::string& warning : loaded.Warnings)
            {
                warnings.push_back(warning);
            }
            context.Result()["entities"] = loaded.Loaded->GetEntityCount();
            context.Result()["format"] = loaded.Binary ? "msimb" : "msim";
            //a compiled model is not what file.save writes: the document then has no file of its own yet
            context.GetSession().ReplaceScene(std::move(loaded.Loaded), loaded.Binary ? std::filesystem::path() : path);
            //its references are relative to its own directory all the same (model-format.md): its assets and scripts
            //are found there, and a save elsewhere rewrites them from there (they resolved against the working
            //directory)
            if(loaded.Binary)
            {
                context.GetSession().GetAssets().SetBaseDirectory(path.parent_path());
            }
            //plots and spectrum settings of the file's editor data that could not be read are left out, and named
            for(const std::string& warning : context.GetSession().GetEditorDataWarnings())
            {
                if(warnings.size() < MaxLoadWarnings + MaxEditorDataWarnings + MaxGroupWarnings)
                {
                    warnings.push_back(warning);
                }
            }
            context.Result()["warnings"] = std::move(warnings);
            addRecentFile(context.GetSession().GetUi(), path.string());
            return true;
        }

        bool fileSave(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                path = session.GetPath();
            }
            if(path.empty())
            {
                return context.FailParam("path", "the document has no file yet: give a path");
            }
            if(path.extension() == ".msimb")
            {
                return context.FailParam("path", "'.msimb' is the compiled model: save the model file as '.msim' and write the compiled model with file.compile");
            }
            //Asset references are paths relative to the document's directory. Saved into another directory they
            //are rewritten to name the same files from there: the model then still finds its assets.
            std::error_code code;
            std::filesystem::path oldDirectory = std::filesystem::absolute(session.GetAssets().GetBaseDirectory().empty() ? std::filesystem::path(".") : session.GetAssets().GetBaseDirectory(), code).lexically_normal();
            std::filesystem::path newDirectory = std::filesystem::absolute(path.parent_path().empty() ? std::filesystem::path(".") : path.parent_path(), code).lexically_normal();
            std::vector<ReferenceChange> changes;
            if(oldDirectory != newDirectory)
            {
                changes = collectReferenceChanges(session.GetScene(), oldDirectory, newDirectory);
                applyReferenceChanges(session.GetScene(), changes, true);
            }
            std::string error;
            if(!saveScene(session.GetScene(), path, false, error))
            {
                applyReferenceChanges(session.GetScene(), changes, false);
                return context.FailAt(context.Find("path") != nullptr ? "path" : "", ErrorFile, error);
            }
            session.SetPath(path);
            //the steps of the history hold references relative to the old directory - also when the scene itself has
            //none left to rewrite (a step may bring one back): they are let go whenever the directory changes
            if(oldDirectory != newDirectory && (!changes.empty() || session.GetUndoStack().GetUndoCount() > 0 || session.GetUndoStack().GetRedoCount() > 0))
            {
                session.GetUndoStack().Clear();
                session.NoteChange();
            }
            session.MarkSaved();
            addRecentFile(session.GetUi(), path.string());
            context.Result()["path"] = path.string();
            context.Result()["rewritten"] = static_cast<uint32_t>(changes.size());
            return true;
        }

        bool fileCompile(CommandContext& context)
        {
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            std::string error;
            if(!saveScene(context.GetSession().GetScene(), path, true, error))
            {
                return context.FailAt("path", ErrorFile, error);
            }
            context.Result()["path"] = path.string();
            return true;
        }

        bool fileInfo(CommandContext& context)
        {
            const EditorSession& session = context.GetSession();
            Json& result = context.Result();
            result["path"] = pathJson(session.GetPath());
            result["modified"] = session.IsModified();
            result["entities"] = session.GetScene().GetEntityCount();
            result["format_version"] = SceneFormatVersion;
            return true;
        }

        bool editUndo(CommandContext& context)
        {
            const UndoRecord* record = context.GetSession().GetUndoStack().PeekUndo();
            const std::string name = record != nullptr ? record->Command : "";
            std::string error;
            if(!undo(context.GetSession(), error))
            {
                return context.Fail(error);
            }
            context.Result()["command"] = name;
            return true;
        }

        bool editRedo(CommandContext& context)
        {
            const UndoRecord* record = context.GetSession().GetUndoStack().PeekRedo();
            const std::string name = record != nullptr ? record->Command : "";
            std::string error;
            if(!redo(context.GetSession(), error))
            {
                return context.Fail(error);
            }
            context.Result()["command"] = name;
            return true;
        }

        bool editHistory(CommandContext& context)
        {
            const UndoStack& stack = context.GetSession().GetUndoStack();
            Json undoNames = Json::array();
            for(const std::string& name : stack.GetUndoNames())
            {
                undoNames.push_back(name);
            }
            Json redoNames = Json::array();
            for(const std::string& name : stack.GetRedoNames())
            {
                redoNames.push_back(name);
            }
            context.Result()["undo"] = std::move(undoNames);
            context.Result()["redo"] = std::move(redoNames);
            context.Result()["modified"] = context.GetSession().IsModified();
            return true;
        }

        bool appQuit(CommandContext& context)
        {
            if(!mayDiscard(context))
            {
                return false;
            }
            context.GetSession().RequestQuit();
            return true;
        }

        bool appVersion(CommandContext& context)
        {
            context.Result()["editor"] = getVersion();
            context.Result()["msim_core"] = getMsimCoreVersion();
            context.Result()["format_version"] = SceneFormatVersion;
            return true;
        }

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }
    }

    void registerCommands(CommandRegistry& registry)
    {
        const Json noResult = objectSchema({});
        const Json discardSchema = booleanSchema("True: unsaved changes of the document are lost.");
        const Json commandSummary = objectSchema({{"name", stringSchema("Command name.")}, {"doc", stringSchema("What it does.")}, {"effect", enumSchema({"read-only", "undoable", "replaces-document", "session"}, "What it changes.")}});

        registry.Register({"command.list", "Lists all commands with their documentation and effect.", objectSchema({}), objectSchema({{"commands", arraySchema(commandSummary, "The commands in registration order.")}}), CommandEffect::READ_ONLY, example("{}"), commandList});
        registry.Register({"command.describe",
                           "Describes one command: documentation, effect, the JSON schemas of its parameters and of its result, and an example.",
                           objectSchema({{"name", stringSchema("Command name.")}}),
                           objectSchema({{"name", stringSchema("Command name.")},
                                         {"doc", stringSchema("What it does.")},
                                         {"effect", enumSchema({"read-only", "undoable", "replaces-document", "session"}, "What it changes.")},
                                         {"params", mapSchema("JSON schema of the parameters.")},
                                         {"result", mapSchema("JSON schema of the result.")},
                                         {"example", mapSchema("Example parameters.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"name": "field.set"})"),
                           commandDescribe});

        registerSceneCommands(registry);
        registerAssetCommands(registry);
        registerSimCommands(registry);
        registerNodeCommands(registry);
        registerGroupCommands(registry);
        registerPlaybackCommands(registry);
        registerPlotCommands(registry);
        registerJacobianCommands(registry);
        registerStateCommands(registry);
        registerPhysicsCommands(registry);
        registerScriptCommands(registry);
        registerAgentCommands(registry);
        registerBindingCommands(registry);

        registry.Register({"file.new", "Replaces the document by an empty scene with default settings. The history is emptied. Fails if the document has unsaved changes, unless told to discard them.", objectSchema({{"discard", discardSchema, false}}), noResult, CommandEffect::REPLACES_DOCUMENT, example(R"({"discard": true})"), fileNew});
        registry.Register({"template.new",
                           "Replaces the document by the template of a model kind: the settings for it (stabilization gains 10 and 10 for a planar model, 1 and 1 for a spatial one) and an entity \"Ground\" with a ground body. The history is emptied. Fails if the document has unsaved changes, unless told to discard them.",
                           objectSchema({{"dimension", enumSchema({"planar", "spatial"}, "Planar (2-D) or spatial (3-D).")}, {"analysis", enumSchema({"kinematic", "dynamic"}, "Kinematic or dynamic analysis.")}, {"discard", discardSchema, false}}),
                           objectSchema({{"ground", stringSchema("Identifier of the ground entity.")}}),
                           CommandEffect::REPLACES_DOCUMENT,
                           example(R"({"dimension": "planar", "analysis": "dynamic", "discard": true})"),
                           templateNew});
        registry.Register({"file.open",
                           "Replaces the document by a model read from a file: a model file (.msim) or a compiled model (.msimb), told apart by content. The history is emptied. Fails if the document has unsaved changes, unless told to discard them. If the file cannot be read the document stays as it is.",
                           objectSchema({{"path", pathSchema("The file; a relative path is relative to the program's working directory.")}, {"discard", discardSchema, false}}),
                           objectSchema({{"entities", integerSchema("Number of entities loaded.")},
                                         {"format", enumSchema({"msim", "msimb"}, "What the file was.")},
                                         {"warnings", arraySchema(stringSchema("Warning."), "What was skipped, and what scene.validate finds in the loaded scene; at most 100.")}}),
                           CommandEffect::REPLACES_DOCUMENT,
                           example(R"({"path": "slider_crank.msim", "discard": true})"),
                           fileOpen});
        registry.Register({"file.save",
                           "Writes the document as a model file (.msim). Without a path it goes to the file the document was opened from or last saved to. The same scene always gives the same bytes. Saved into another directory than the document's, the scene's references to assets (paths relative to the document) are rewritten so that they name the same files from there, and the history is emptied.",
                           objectSchema({{"path", pathSchema("The file to write; becomes the document's file."), false}}),
                           objectSchema({{"path", stringSchema("The file that was written.")}, {"rewritten", integerSchema("Number of asset references that were rewritten for the new directory.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank_copy.msim"})"),
                           fileSave});
        registry.Register({"file.compile",
                           "Writes the document as a compiled model (.msimb): the same content in a binary form with checksums. The document's file and its unsaved state do not change.",
                           objectSchema({{"path", pathSchema("The file to write.")}}),
                           objectSchema({{"path", stringSchema("The file that was written.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank.msimb"})"),
                           fileCompile});
        registry.Register({"file.info",
                           "Returns the document's file, whether it has unsaved changes, and its size.",
                           objectSchema({}),
                           objectSchema({{"path", anySchema("The document's file, or null if it has none yet.")},
                                         {"modified", booleanSchema("True if the document differs from what was last opened or saved.")},
                                         {"entities", integerSchema("Number of entities.")},
                                         {"format_version", integerSchema("Version of the model format this program writes.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           fileInfo});

        registerExportCommands(registry);

        const Json stepResult = objectSchema({{"command", stringSchema("Name of the command that was taken back or applied again.")}});
        registry.Register({"edit.undo", "Takes back the last undoable command. Fails if there is none.", objectSchema({}), stepResult, CommandEffect::SESSION, example("{}"), editUndo});
        registry.Register({"edit.redo", "Applies the command again that edit.undo took back last. Fails if there is none; any new undoable command empties what could be redone.", objectSchema({}), stepResult, CommandEffect::SESSION, example("{}"), editRedo});
        registry.Register({"edit.history",
                           "Returns the history: the commands edit.undo would take back (newest first) and those edit.redo would apply (next first). The history keeps at most 256 steps and 64 MiB; older steps are dropped.",
                           objectSchema({}),
                           objectSchema({{"undo", arraySchema(stringSchema("Command name."), "What can be undone, newest first.")},
                                         {"redo", arraySchema(stringSchema("Command name."), "What can be redone, next first.")},
                                         {"modified", booleanSchema("True if the document has unsaved changes.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           editHistory});

        registry.Register({"app.version",
                           "Returns the versions of the editor, of the msim-core it is built with, and of the model format it writes.",
                           objectSchema({}),
                           objectSchema({{"editor", stringSchema("Editor version.")}, {"msim_core", stringSchema("msim-core version.")}, {"format_version", integerSchema("Model format version.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           appVersion});
        registry.Register({"app.quit", "Asks the program to end. A transport stops reading after it has answered this request. Fails if the document has unsaved changes, unless told to discard them.", objectSchema({{"discard", discardSchema, false}}), noResult, CommandEffect::SESSION, example(R"({"discard": true})"), appQuit});

        registerUiCommands(registry);
    }
}
