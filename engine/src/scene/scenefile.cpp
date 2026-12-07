#include "scenefile.h"

#include <optional>
#include <system_error>
#include <utility>

#include "mse/core/fileio.h"
#include "mse/scene/scenevalidation.h"

namespace mse
{
    namespace
    {
        void warn(std::vector<std::string>& warnings, std::string message)
        {
            if(warnings.size() + 1 < MaxLoadWarnings)
            {
                warnings.push_back(std::move(message));
            }
            else if(warnings.size() + 1 == MaxLoadWarnings)
            {
                warnings.push_back("there are more warnings than the " + std::to_string(MaxLoadWarnings) + " that are reported");
            }
        }

        // Text that came from a file, shortened for a message.
        std::string quote(std::string_view text)
        {
            constexpr uint64_t MaxQuoted = 64;
            return "'" + std::string(text.substr(0, MaxQuoted)) + (text.size() > MaxQuoted ? "...'" : "'");
        }

        // Creates the entity an object describes as a root at the end, with its components. `parent` receives the
        // parent its Hierarchy component names. On an error the entity is removed again.
        Entity readEntity(Scene& scene, const Json& json, Uuid& parent, std::vector<std::string>& warnings, std::string& error)
        {
            if(!json.is_object())
            {
                error = "an entity must be an object, found " + std::string(getJsonTypeName(json));
                return NullEntity;
            }
            std::string idText;
            const Json* idJson = jsonFind(json, "id");
            const std::optional<Uuid> id = idJson != nullptr && jsonToString(*idJson, idText) ? Uuid::Parse(idText) : std::nullopt;
            if(!id || id->IsNil())
            {
                error = "an entity has no valid \"id\" (xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx, not all zero)";
                return NullEntity;
            }
            const std::string where = "entity " + id->ToString();
            if(scene.FindEntity(*id) != NullEntity)
            {
                error = where + ": the identifier is used by another entity";
                return NullEntity;
            }
            const Entity entity = scene.CreateEntity("", *id);
            if(entity == NullEntity)
            {
                error = where + ": the scene cannot hold more than " + std::to_string(MaxEntities) + " entities";
                return NullEntity;
            }
            parent = Uuid();
            for(auto member = json.begin(); member != json.end(); ++member)
            {
                if(member.key() != "id" && member.key() != "components")
                {
                    warn(warnings, where + ": unknown key " + quote(member.key()) + " skipped");
                }
            }
            const Json* components = jsonFind(json, "components");
            if(components == nullptr)
            {
                return entity;
            }
            if(!components->is_object())
            {
                error = where + ": \"components\" must be an object";
                scene.DestroyEntity(entity);
                return NullEntity;
            }
            for(auto member = components->begin(); member != components->end(); ++member)
            {
                const ComponentInfo* info = findComponent(member.key());
                if(info == nullptr || info->Singleton || info->Key)
                {
                    warn(warnings, where + ": unknown component " + quote(member.key()) + " skipped");
                    continue;
                }
                std::vector<std::string> unknownKeys;
                std::string reason;
                bool ok = false;
                if(std::string_view(info->Name) == "Hierarchy")
                {
                    //only the parent is read here; the scene keeps the links itself
                    HierarchyComponent links;
                    ok = componentFromJson(*info, member.value(), &links, unknownKeys, reason);
                    parent = links.Parent;
                }
                else
                {
                    ok = componentFromJson(*info, member.value(), scene.AddComponent(entity, *info), unknownKeys, reason);
                }
                if(!ok)
                {
                    error = where + ": " + info->Name + "." + reason;
                    scene.DestroyEntity(entity);
                    return NullEntity;
                }
                for(const std::string& key : unknownKeys)
                {
                    warn(warnings, where + ": unknown field " + quote(key) + " of " + info->Name + " skipped");
                }
            }
            return entity;
        }

        SceneLoadResult fail(std::string error)
        {
            SceneLoadResult result;
            result.Error = std::move(error);
            return result;
        }

        std::string describeIssue(const Scene& scene, const SceneIssue& issue)
        {
            std::string text;
            if(!issue.Entity.IsNil())
            {
                const Entity entity = scene.FindEntity(issue.Entity);
                text = "entity " + issue.Entity.ToString() + (entity != NullEntity ? " ('" + scene.GetName(entity) + "')" : "") + ": ";
            }
            if(!issue.Component.empty())
            {
                text += issue.Component + (issue.Field.empty() ? "" : "." + issue.Field) + ": ";
            }
            return text + issue.Message;
        }
    }

    Json entityToJson(const Scene& scene, Entity entity)
    {
        Json object = Json::object();
        object["id"] = scene.GetId(entity).ToString();
        Json components = Json::object();
        for(const ComponentInfo& info : getComponentTable())
        {
            if(info.Singleton || info.Key)
            {
                continue;
            }
            const void* instance = scene.GetComponent(entity, info);
            if(instance != nullptr)
            {
                Json fields = componentToJson(info, instance);
                //a field that a model need not use is left out while it holds its default: a scene without it is
                //the file it was before the field existed
                for(const FieldInfo& field : info.Fields)
                {
                    if(field.OmittedAtDefault && sameFieldValue(field.Get(instance), field.Default))
                    {
                        fields.erase(field.Name);
                    }
                }
                components[info.Name] = std::move(fields);
            }
        }
        object["components"] = std::move(components);
        return object;
    }

    Entity entityFromJson(Scene& scene, const Json& json, uint32_t index, std::vector<std::string>& warnings, std::string& error)
    {
        Uuid parentId;
        const Entity entity = readEntity(scene, json, parentId, warnings, error);
        if(entity == NullEntity)
        {
            return NullEntity;
        }
        const Entity parent = parentId.IsNil() ? NullEntity : scene.FindEntity(parentId);
        if((!parentId.IsNil() && parent == NullEntity) || !scene.SetParent(entity, parent, index))
        {
            error = "entity " + scene.GetId(entity).ToString() + ": the parent " + parentId.ToString() + " does not exist or cannot take the entity";
            scene.DestroyEntity(entity);
            return NullEntity;
        }
        return entity;
    }

    Json sceneToJson(const Scene& scene)
    {
        Json document = Json::object();
        document["format"] = "msim";
        document["format_version"] = SceneFormatVersion;
        document["settings"] = componentToJson(getSettingsInfo(), &scene.GetSettings());
        Json entities = Json::array();
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            entities.push_back(entityToJson(scene, entity));
        }
        document["entities"] = std::move(entities);
        //states only when there are snapshots or a non-nil start state: a model without any is byte-identical
        if(!scene.GetSceneStates().IsEmpty())
        {
            document["states"] = sceneStatesToJson(scene.GetSceneStates());
        }
        //editor data only when there is some: a model without any is the file it always was
        if(!scene.GetEditorData().empty())
        {
            document["editor"] = scene.GetEditorData();
        }
        return document;
    }

    SceneLoadResult sceneFromJson(const Json& document)
    {
        if(!document.is_object())
        {
            return fail("a model must be a JSON object, found " + std::string(getJsonTypeName(document)));
        }
        std::string format;
        const Json* formatJson = jsonFind(document, "format");
        if(formatJson == nullptr || !jsonToString(*formatJson, format) || format != "msim")
        {
            return fail("not a model: \"format\" is not \"msim\"");
        }
        int64_t version = 0;
        const Json* versionJson = jsonFind(document, "format_version");
        if(versionJson == nullptr || !jsonToInt(*versionJson, version) || version < 1)
        {
            return fail("\"format_version\" is missing or not a positive integer");
        }
        if(version > SceneFormatVersion)
        {
            return fail("the model has format version " + std::to_string(version) + "; this program reads up to version " + std::to_string(SceneFormatVersion));
        }

        SceneLoadResult result;
        std::unique_ptr<Scene> scene = std::make_unique<Scene>();
        for(auto member = document.begin(); member != document.end(); ++member)
        {
            const std::string& key = member.key();
            if(key != "format" && key != "format_version" && key != "settings" && key != "entities" && key != "states" && key != "editor")
            {
                warn(result.Warnings, "unknown key " + quote(key) + " skipped");
            }
        }
        if(const Json* settings = jsonFind(document, "settings"))
        {
            std::vector<std::string> unknownKeys;
            std::string reason;
            if(!componentFromJson(getSettingsInfo(), *settings, &scene->GetSettings(), unknownKeys, reason))
            {
                return fail("settings." + reason);
            }
            for(const std::string& key : unknownKeys)
            {
                warn(result.Warnings, "unknown field " + quote(key) + " of the settings skipped");
            }
        }
        if(const Json* editor = jsonFind(document, "editor"))
        {
            //Kept as it is: the simulation does not read it, and what an editor makes of it is the editor's matter.
            //A value that is no object cannot be editor data; the model is loaded without it.
            if(editor->is_object())
            {
                scene->SetEditorData(*editor);
            }
            else
            {
                warn(result.Warnings, "\"editor\" is not an object and was skipped");
            }
        }
        if(const Json* entities = jsonFind(document, "entities"))
        {
            if(!entities->is_array())
            {
                return fail("\"entities\" must be an array");
            }
            //every entity first, as a root in file order; then the parents, so a child may stand before its parent
            std::vector<std::pair<Entity, Uuid>> parents;
            for(const Json& entityJson : *entities)
            {
                Uuid parent;
                std::string error;
                const Entity entity = readEntity(*scene, entityJson, parent, result.Warnings, error);
                if(entity == NullEntity)
                {
                    return fail(std::move(error));
                }
                if(!parent.IsNil())
                {
                    parents.emplace_back(entity, parent);
                }
            }
            for(const auto& [entity, parentId] : parents)
            {
                const Entity parent = scene->FindEntity(parentId);
                if(parent == NullEntity)
                {
                    return fail("entity " + scene->GetId(entity).ToString() + ": its parent " + parentId.ToString() + " does not exist");
                }
                if(!scene->SetParent(entity, parent, AtEnd))
                {
                    return fail("entity " + scene->GetId(entity).ToString() + ": its parent " + parentId.ToString() + " is the entity itself or one of its descendants, or the hierarchy is deeper than " + std::to_string(MaxHierarchyDepth) + " levels");
                }
            }
        }
        if(const Json* statesJson = jsonFind(document, "states"))
        {
            SceneStates states;
            std::string statesError;
            if(!sceneStatesFromJson(*statesJson, states, statesError))
            {
                return fail("states: " + statesError);
            }
            scene->SetSceneStates(std::move(states));
        }
        for(const SceneIssue& issue : validateScene(*scene))
        {
            warn(result.Warnings, describeIssue(*scene, issue));
        }
        result.Loaded = std::move(scene);
        return result;
    }

    bool writeSceneText(const Scene& scene, std::string& text, std::string& error)
    {
        if(!formatJson(sceneToJson(scene), JsonStyle::PRETTY, text))
        {
            text.clear();
            error = "the scene holds a value that a model file cannot carry: a number that is not finite or text that is not valid UTF-8";
            return false;
        }
        //the readers refuse a longer text: a file this program writes is one it can open again
        if(text.size() > MaxSceneFileBytes)
        {
            error = "the model's text would be " + std::to_string(text.size()) + " bytes, more than the " + std::to_string(MaxSceneFileBytes) + " a model file may have: save it as a compiled model (.msimb)";
            text.clear();
            return false;
        }
        return true;
    }

    SceneLoadResult readSceneText(std::string_view text)
    {
        if(text.size() > MaxSceneFileBytes)
        {
            return fail("the model is larger than " + std::to_string(MaxSceneFileBytes) + " bytes");
        }
        std::string error;
        const std::optional<Json> document = parseJson(text, error);
        if(!document)
        {
            return fail(std::move(error));
        }
        return sceneFromJson(*document);
    }

    bool saveScene(const Scene& scene, const std::filesystem::path& path, bool binary, std::string& error)
    {
        bool written = false;
        if(binary)
        {
            std::vector<uint8_t> data;
            if(!writeSceneBinary(scene, data, error))
            {
                return false;
            }
            written = writeBinaryFile(path, data);
        }
        else
        {
            std::string text;
            if(!writeSceneText(scene, text, error))
            {
                return false;
            }
            written = writeTextFile(path, text);
        }
        if(!written)
        {
            error = "cannot write the file '" + path.string() + "'";
        }
        return written;
    }

    SceneLoadResult loadScene(const std::filesystem::path& path)
    {
        std::error_code code;
        const uint64_t size = std::filesystem::file_size(path, code);
        if(code)
        {
            return fail("cannot read the file '" + path.string() + "': " + code.message());
        }
        if(size > MaxSceneFileBytes)
        {
            return fail("the file '" + path.string() + "' is larger than " + std::to_string(MaxSceneFileBytes) + " bytes");
        }
        const std::optional<std::vector<uint8_t>> data = readBinaryFile(path);
        if(!data)
        {
            return fail("cannot read the file '" + path.string() + "'");
        }
        if(isSceneBinary(*data))
        {
            return readSceneBinary(*data);
        }
        return readSceneText(std::string_view(reinterpret_cast<const char*>(data->data()), data->size()));  // bytes as characters
    }

    SceneLoadResult loadSceneFrom(const FileSource& files, std::string_view name)
    {
        std::string error;
        const std::optional<std::vector<uint8_t>> data = files.Read(name, MaxSceneFileBytes, error);
        if(!data)
        {
            return fail("cannot read the model '" + std::string(name) + "' of " + files.Describe() + ": " + error);
        }
        if(isSceneBinary(*data))
        {
            return readSceneBinary(*data);
        }
        return readSceneText(std::string_view(reinterpret_cast<const char*>(data->data()), data->size()));  // bytes as characters
    }
}
