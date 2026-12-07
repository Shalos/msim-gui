#include "commandsets.h"

#include <algorithm>
#include <map>
#include <set>

#include "mse/asset/modelinstance.h"
#include "mse/scene/scenefile.h"

// The commands about assets: what the scene refers to by path (models, textures) and how a model becomes entities.
namespace mse::editor
{
    namespace
    {
        // Longest asset reference a command takes.
        constexpr uint64_t MaxReferenceBytes = 4096;

        // The part of an asset reference that names a file or a primitive: without "#texture<N>".
        std::string referenceFile(const std::string& reference)
        {
            const uint64_t marker = reference.rfind(TextureMarker);
            return marker == std::string::npos ? reference : reference.substr(0, marker);
        }

        bool assetImport(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            AssetRegistry& assets = session.GetAssets();
            const std::string given = context.GetString("asset");
            if(given.empty() || given.size() > MaxReferenceBytes)
            {
                return context.FailParam("asset", "must be a path or 'primitive:<name>' of at most " + std::to_string(MaxReferenceBytes) + " bytes");
            }
            // An absolute path becomes relative to the directory the document's references are relative to, where
            // that is possible, so that the document can move together with its assets.
            std::string reference = given;
            const bool primitive = given.substr(0, PrimitivePrefix.size()) == PrimitivePrefix;
            if(!primitive && std::filesystem::path(given).is_absolute())
            {
                std::error_code code;
                std::filesystem::path base = assets.GetBaseDirectory().empty() ? std::filesystem::current_path(code) : std::filesystem::absolute(assets.GetBaseDirectory(), code);
                if(!code)
                {
                    reference = std::filesystem::path(given).lexically_proximate(base).generic_string();
                }
            }
            const std::optional<std::string> normalized = AssetRegistry::Normalize(reference);
            if(!normalized.has_value())
            {
                return context.FailParam("asset", "is not a usable asset reference");
            }
            reference = *normalized;

            // An environment panorama (.hdr) lights the scene: it becomes the panorama of the scene's Environment,
            // or of a new one if the scene has none.
            std::string extension = std::filesystem::path(reference).extension().string();
            for(char& c : extension)
            {
                c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            }
            if(!primitive && extension == ".hdr")
            {
                if(assets.GetHdrImage(reference) == nullptr)
                {
                    const std::string error = assets.GetError(reference);
                    return context.FailAt("asset", ErrorFile, error.empty() ? "'" + reference.substr(0, 256) + "' is not an environment panorama" : error);
                }
                Scene& scene = context.GetScene();
                const ComponentInfo* info = findComponent("Environment");
                const FieldInfo* field = findField(*info, "hdri");
                Uuid target;
                for(Entity entity : scene.GetEntitiesInOrder())
                {
                    if(scene.HasComponent(entity, *info))
                    {
                        //the first Environment in scene order is the one that counts
                        target = scene.GetId(entity);
                        SceneEdit edit;
                        edit.Kind = EditKind::FIELD;
                        edit.Entity = target;
                        edit.Component = info->Name;
                        edit.Field = field->Name;
                        edit.Before = field->Get(scene.GetComponent(entity, *info));
                        edit.After = reference;
                        if(!sameFieldValue(edit.Before, edit.After) && !context.Apply(std::move(edit)))
                        {
                            return false;
                        }
                        break;
                    }
                }
                uint32_t created = 0;
                if(target.IsNil())
                {
                    Scene staging;
                    std::string name = context.GetString("name");
                    const Entity environment = staging.CreateEntity(name.empty() ? "Environment" : name);
                    staging.Add<EnvironmentComponent>(environment).Hdri = reference;
                    target = staging.GetId(environment);
                    SceneEdit edit;
                    edit.Kind = EditKind::ENTITIES;
                    edit.Entity = target;
                    edit.Added = true;
                    edit.Data = Json::array({entityToJson(staging, environment)});
                    edit.IndexAfter = AtEnd;
                    if(!context.Apply(std::move(edit)))
                    {
                        return false;
                    }
                    created = 1;
                }
                Json& result = context.Result();
                result["root"] = target.ToString();
                result["asset"] = reference;
                result["entities"] = created;
                result["warnings"] = Json::array();
                return true;
            }

            const std::shared_ptr<const ModelAsset> model = assets.GetModel(reference);
            if(model == nullptr)
            {
                const std::string error = assets.GetError(reference);
                return context.FailAt("asset", ErrorFile, error.empty() ? "'" + reference.substr(0, 256) + "' is not a model" : error);
            }
            Entity parent = NullEntity;
            const Json* parentParam = context.Find("parent");
            if(parentParam != nullptr && !parentParam->is_null() && !context.ResolveEntity(*parentParam, "parent", parent))
            {
                return false;
            }
            std::string name = context.GetString("name");
            if(name.empty())
            {
                name = primitive ? reference.substr(PrimitivePrefix.size()) : std::filesystem::path(reference).stem().string();
            }

            // The entities are made in a scene of their own through the scene's interface and then handed to the
            // document as one edit, so that the import is one step of undo and a failure leaves nothing behind.
            Scene staging;
            const InstantiateResult instance = instantiateModel(staging, *model, reference, name);
            if(instance.Root == NullEntity)
            {
                return context.Fail(instance.Error);
            }
            Scene& scene = context.GetScene();
            if(static_cast<uint64_t>(scene.GetEntityCount()) + instance.EntityCount > MaxEntities)
            {
                return context.Fail("the scene cannot take the " + std::to_string(instance.EntityCount) + " entities of the model: it would have more than " + std::to_string(MaxEntities));
            }
            Json entities = Json::array();
            for(Entity entity : staging.GetSubtree(instance.Root))
            {
                if(scene.FindEntity(staging.GetId(entity)) != NullEntity)
                {
                    return context.Fail("an identifier of the new entities is in use; try again");
                }
                entities.push_back(entityToJson(staging, entity));
            }
            if(parent != NullEntity)
            {
                //the root goes under the parent the caller named
                entities[0]["components"]["Hierarchy"]["parent"] = scene.GetId(parent).ToString();
            }
            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Entity = staging.GetId(instance.Root);
            edit.Added = true;
            edit.Data = std::move(entities);
            edit.IndexAfter = AtEnd;
            if(!context.Apply(std::move(edit)))
            {
                return false;
            }
            Json warnings = Json::array();
            for(const std::string& warning : model->Warnings)
            {
                warnings.push_back(warning);
            }
            Json& result = context.Result();
            result["root"] = staging.GetId(instance.Root).ToString();
            result["asset"] = reference;
            result["entities"] = instance.EntityCount;
            result["warnings"] = std::move(warnings);
            return true;
        }

        bool assetList(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            AssetRegistry& assets = session.GetAssets();
            const Scene& scene = session.GetScene();
            // Every reference the scene holds, found through the reflection table (fields of type asset), with the
            // number of fields that hold it.
            std::map<std::string, uint32_t> uses;
            // References a Script component holds: script files, which the asset registry does not load; the
            // script cache checks them (what the inspector shows of them).
            std::set<std::string> scripts;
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
                        if(reference != nullptr && !reference->empty())
                        {
                            ++uses[referenceFile(*reference)];
                            if(std::string_view(component.Name) == "Script")
                            {
                                scripts.insert(referenceFile(*reference));
                            }
                        }
                    }
                }
            }
            Json list = Json::array();
            for(const auto& [reference, count] : uses)
            {
                if(scripts.contains(reference))
                {
                    const ScriptInfo& script = session.GetScriptCache().Get(reference, session.GetProjectDirectory());
                    Json item = Json::object();
                    item["asset"] = reference;
                    item["kind"] = script.Loaded ? Json("script") : Json(nullptr);
                    item["loaded"] = script.Loaded;
                    item["error"] = script.Loaded ? Json(nullptr) : Json(script.ErrorLine);
                    item["uses"] = count;
                    item["bytes"] = 0;
                    item["submeshes"] = 0;
                    item["warnings"] = 0;
                    list.push_back(std::move(item));
                    continue;
                }
                // Asking loads what is not loaded yet; a file that is no model is looked at as an image, then as
                // an environment.
                bool loaded = assets.GetModel(reference) != nullptr;
                std::string kind = "model";
                if(!loaded && assets.GetTexture(reference).has_value())
                {
                    loaded = true;
                    kind = "image";
                }
                if(!loaded && assets.GetHdrImage(reference) != nullptr)
                {
                    loaded = true;
                    kind = "hdri";
                }
                Json item = Json::object();
                item["asset"] = reference;
                item["kind"] = loaded ? Json(kind) : Json(nullptr);
                item["loaded"] = loaded;
                item["error"] = loaded ? Json(nullptr) : Json(assets.GetError(reference));
                item["uses"] = count;
                uint64_t bytes = 0;
                uint32_t submeshes = 0;
                uint32_t warnings = 0;
                const std::optional<std::string> key = AssetRegistry::Normalize(reference);
                for(const AssetInfo& info : assets.List())
                {
                    if(key.has_value() && info.Reference == *key)
                    {
                        bytes = info.Bytes;
                        submeshes = info.Submeshes;
                        warnings = info.Warnings;
                    }
                }
                item["bytes"] = bytes;
                item["submeshes"] = submeshes;
                item["warnings"] = warnings;
                list.push_back(std::move(item));
            }
            Json& result = context.Result();
            std::error_code code;
            const std::filesystem::path base = assets.GetBaseDirectory().empty() ? std::filesystem::current_path(code) : assets.GetBaseDirectory();
            result["directory"] = base.generic_string();
            result["assets"] = std::move(list);
            return true;
        }

        bool assetReload(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            AssetRegistry& assets = session.GetAssets();
            const std::string reference = context.GetString("asset");
            if(reference.size() > MaxReferenceBytes)
            {
                return context.FailParam("asset", "is longer than " + std::to_string(MaxReferenceBytes) + " bytes");
            }
            uint32_t count = 0;
            if(reference.empty())
            {
                count = static_cast<uint32_t>(assets.List().size());
                assets.Clear();
            }
            else
            {
                count = assets.Reload(referenceFile(reference)) ? 1 : 0;
            }
            //script files: what they declare is read again now, so that a file that no longer loads is reported once,
            //here, and keeps the properties of its last good version (scriptcache.h)
            ScriptCache& scripts = session.GetScriptCache();
            scripts.Invalidate(reference);
            const uint32_t checked = scripts.Refresh();
            //what shows the scene draws it again with what the files hold now
            session.NoteChange();
            context.Result()["reloaded"] = count;
            context.Result()["scripts"] = checked;
            return true;
        }

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }
    }

    void registerAssetCommands(CommandRegistry& registry)
    {
        registry.Register({"asset.import",
                           "Brings an asset into the scene. An environment panorama (.hdr) becomes the panorama of the scene's Environment (of a new entity with one if the scene has none; 'root' is that entity and 'entities' the number created, 0 or 1). A model creates entities: of a glTF 2.0 file (.gltf, .glb) one entity per node with its transform, a Mesh and a Material where the node has a mesh (a mesh of several parts gives one child entity per part), a Light or a Camera "
                           "where the node has one, all under one new root entity; of a primitive (primitive:sphere, box, cylinder, capsule, plane, arrow, axis_triad, spring_coil) one entity with a Mesh and a Material. The entities refer to the file by its "
                           "path relative to the document's file (to the working directory while the document has no file); nothing is copied into the document. Fails, changing nothing, if the file cannot be read or is not a valid model.",
                           objectSchema({{"asset", projectPathSchema("The glTF file or the .hdr panorama (an absolute path is turned into one relative to the document's directory), or 'primitive:<name>'.")},
                                         {"name", stringSchema("Name of the root entity; default: the file's name without extension, or the primitive's name."), false},
                                         {"parent", entityOrNullSchema("The entity the root goes under; default: the scene's roots."), false}}),
                           objectSchema({{"root", stringSchema("Identifier of the root entity.")},
                                         {"asset", stringSchema("The reference the new entities hold.")},
                                         {"entities", integerSchema("Number of entities created.")},
                                         {"warnings", arraySchema(stringSchema("Warning."), "What the importer skipped or replaced in the file; at most 101.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"asset": "primitive:box", "name": "housing", "parent": "ground"})"),
                           assetImport});
        registry.Register({"asset.list",
                           "Lists the assets the scene refers to (every field of type asset: meshes, textures, and others) with what the asset registry knows about them. Assets that are not loaded yet are loaded for it.",
                           objectSchema({}),
                           objectSchema({{"directory", stringSchema("The directory relative references are resolved against: the document's, or the working directory.")},
                                         {"assets", arraySchema(objectSchema({{"asset", stringSchema("The reference, without the '#texture<N>' part.")},
                                                                              {"kind", anySchema("'model', 'image', 'hdri' or 'script' (a file a Script component names, checked as the inspector checks it); null if it cannot be loaded.")},
                                                                              {"loaded", booleanSchema("Whether the asset could be loaded.")},
                                                                              {"error", anySchema("Why it could not be loaded; null if it is.")},
                                                                              {"uses", integerSchema("Number of fields in the scene that refer to it.")},
                                                                              {"bytes", integerSchema("Size of the loaded data in memory.")},
                                                                              {"submeshes", integerSchema("Parts of a model.")},
                                                                              {"warnings", integerSchema("Warnings of the import.")}}),
                                                                "The assets in order of reference.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           assetList});
        registry.Register({"asset.reload",
                           "Forgets what was loaded of an asset, or of all assets, so that the files are read again when they are next used: after a file changed on disk. The editor's asset browser does this by itself for the files in use. Script files whose properties the editor has read (the inspector shows them) are checked again at once: "
                           "one that no longer loads is logged and keeps the properties of its last version that loaded. A run keeps the code it loaded: a changed script file takes effect when the run is started again or reset.",
                           objectSchema({{"asset", stringSchema("The reference of one asset; all assets if not given."), false}}),
                           objectSchema({{"reloaded", integerSchema("Number of assets forgotten: 0 for a reference the registry did not hold (never loaded, or a file that does not exist).")}, {"scripts", integerSchema("Number of script files checked again.")}}),
                           CommandEffect::SESSION,
                           example(R"({"asset": "primitive:box"})"),
                           assetReload});
    }
}
