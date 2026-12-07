#include <cmath>
#include <string>

#include <glm/gtc/quaternion.hpp>

#include "mse/scene/reflection.h"
#include "mse/scene/scene.h"

#include "binding.h"
#include "luastate.h"
#include "runstate.h"

// The scene group of the script API: the entities of the scene a script sees - in a run the run's copy, in the
// editor context the document, which a script reads here and changes only through editor.exec - and the Entity
// type's methods. Field values go through the reflection table, as the commands' do.
//
// The run rule: the model of a run and its collision world are built when the run starts. So in a run the
// components they were built from (isScriptModelComponent) can be read and nothing else; the Transform of an
// entity with a Body belongs to the simulation; an entity that carries a model component, or has a descendant
// that does, is neither destroyed nor moved in the hierarchy. Everything else may change: it changes the run's
// copy and is gone when the run ends.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        constexpr const char* ModelRule = "is part of the model of the run, which is fixed when it starts; use sim.* or change the document";

        const char* nameOf(ScriptCall& call)
        {
            return call.GetFunction().Name;
        }

        // "a Body", "an AttachmentPoint": a component's name with its article.
        std::string withArticle(std::string_view name)
        {
            const bool vowel = !name.empty() && std::string_view("AEIOU").find(name[0]) != std::string_view::npos;
            return std::string(vowel ? "an " : "a ") + std::string(name);
        }

        // The entity or one of its descendants carries a component the model was built from.
        bool carriesModel(const Scene& scene, Entity entity, bool withDescendants, std::string& which)
        {
            const std::vector<Entity> members = withDescendants ? scene.GetSubtree(entity) : std::vector<Entity>{entity};
            for(const Entity member : members)
            {
                for(const ComponentInfo& info : getComponentTable())
                {
                    if(!info.Singleton && isScriptModelComponent(info.Name) && scene.HasComponent(member, info))
                    {
                        which = member == entity ? "it has " + withArticle(info.Name) : std::format("its descendant '{}' has {}", scene.GetName(member), withArticle(info.Name));
                        return true;
                    }
                }
            }
            return false;
        }

        // Appends the entities that are alive for scripts. False (after Fail) beyond the bound of a list.
        bool returnEntities(ScriptCall& call, const Scene& scene, const std::vector<Entity>& entities)
        {
            std::vector<Uuid>& list = call.ReturnEntityList();
            chargeScriptInstructions(call.GetHost(), entities.size());
            for(const Entity entity : entities)
            {
                const Uuid& id = scene.GetId(entity);
                if(!isScriptEntityAlive(call, scene, id))
                {
                    continue;
                }
                if(list.size() >= MaxScriptListValues)
                {
                    return call.Fail("{}: more than {} entities", nameOf(call), MaxScriptListValues);
                }
                list.push_back(id);
            }
            return true;
        }

        // A field's value as the script sees it.
        void returnFieldValue(ScriptCall& call, const FieldInfo& field, const FieldValue& value)
        {
            switch(field.Type)
            {
            case FieldType::BOOL:
                call.ReturnBoolean(std::get<bool>(value));
                break;
            case FieldType::INT:
                call.ReturnInteger(std::get<int64_t>(value));
                break;
            case FieldType::DOUBLE:
                call.ReturnNumber(std::get<double>(value));
                break;
            case FieldType::VEC3:
                call.ReturnVec3(std::get<Vec3>(value));
                break;
            case FieldType::VEC4:
            {
                const Vec4& vector = std::get<Vec4>(value);
                call.ReturnNumberArray() = {vector.x, vector.y, vector.z, vector.w};
                break;
            }
            case FieldType::QUAT:
                call.ReturnQuat(std::get<Quat>(value));
                break;
            case FieldType::STRING:
            case FieldType::ASSET:
            case FieldType::EXPRESSION:
                call.ReturnString(std::get<std::string>(value));
                break;
            case FieldType::ENUM:
            {
                const int64_t index = std::get<int64_t>(value);
                call.ReturnString(index >= 0 && static_cast<uint64_t>(index) < field.EnumValues.size() ? field.EnumValues[static_cast<uint64_t>(index)].Name : "");
                break;
            }
            case FieldType::UUID:
                call.ReturnString(std::get<Uuid>(value).ToString());
                break;
            case FieldType::ENTITY:
                call.ReturnEntity(std::get<Uuid>(value));
                break;
            case FieldType::PROPERTIES:
                // an object of booleans, numbers and strings
                call.ReturnJson() = fieldValueToJson(field, value);
                break;
            case FieldType::ENTITIES:
                // a list of entities
                call.ReturnEntityList() = std::get<EntityList>(value);
                break;
            }
        }

        // The argument as the JSON form of a field value (reflection.h, fieldValueToJson).
        Json argumentToJson(ScriptCall& call, uint32_t index)
        {
            switch(call.GetType(index))
            {
            case T::BOOLEAN:
                return call.GetBoolean(index);
            case T::INTEGER:
                return call.GetInteger(index);
            case T::NUMBER:
                return call.GetNumber(index);
            case T::STRING:
                return std::string(call.GetString(index));
            case T::VEC3:
            {
                const Vec3 vector = call.GetVec3(index);
                return Json::array({vector.x, vector.y, vector.z});
            }
            case T::QUAT:
            {
                const Quat rotation = call.GetQuat(index);
                return Json::array({rotation.w, rotation.x, rotation.y, rotation.z});
            }
            case T::ENTITY:
                return call.GetEntity(index).ToString();
            case T::TABLE:
                return call.GetTable(index);
            default:
                return nullptr;
            }
        }

        // The component a name means, for an entity's functions. False after Fail.
        bool findEntityComponent(ScriptCall& call, uint32_t index, const ComponentInfo*& info)
        {
            const std::string_view name = call.GetString(index);
            info = findComponent(name);
            if(info == nullptr)
            {
                return call.Fail("{}: there is no component '{}'", nameOf(call), name.substr(0, 64));
            }
            if(info->Singleton)
            {
                return call.Fail("{}: SimSettings belongs to the scene, not to an entity: use scene.settings", nameOf(call));
            }
            return true;
        }

        bool runSceneFind(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            if(!getScriptScene(call, scene))
            {
                return false;
            }
            const std::vector<Entity> found = scene->FindEntitiesByName(call.GetString(0));
            chargeScriptInstructions(call.GetHost(), scene->GetEntityCount());
            for(const Entity entity : found)
            {
                if(isScriptEntityAlive(call, *scene, scene->GetId(entity)))
                {
                    call.ReturnEntity(scene->GetId(entity));
                    return true;
                }
            }
            call.ReturnNil();
            return true;
        }

        bool runSceneFindAll(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            if(!getScriptScene(call, scene))
            {
                return false;
            }
            chargeScriptInstructions(call.GetHost(), scene->GetEntityCount());
            return returnEntities(call, *scene, scene->FindEntitiesByName(call.GetString(0)));
        }

        bool runSceneGet(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            if(!getScriptScene(call, scene))
            {
                return false;
            }
            const std::optional<Uuid> id = Uuid::Parse(call.GetString(0));
            if(!id.has_value())
            {
                return call.Fail("scene.get: '{}' is not an identifier (the text Entity:id returns)", call.GetString(0).substr(0, 64));
            }
            call.ReturnEntity(isScriptEntityAlive(call, *scene, *id) ? *id : Uuid());
            return true;
        }

        bool runSceneEntities(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            return getScriptScene(call, scene) && returnEntities(call, *scene, scene->GetEntitiesInOrder());
        }

        bool runSceneRoots(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            return getScriptScene(call, scene) && returnEntities(call, *scene, scene->GetRoots());
        }

        bool runSceneSettings(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            if(!getScriptScene(call, scene))
            {
                return false;
            }
            const ComponentInfo& info = getSettingsInfo();
            const FieldInfo* field = findField(info, call.GetString(0));
            if(field == nullptr)
            {
                return call.Fail("scene.settings: SimSettings has no field '{}'", call.GetString(0).substr(0, 64));
            }
            returnFieldValue(call, *field, field->Get(&scene->GetSettings()));
            return true;
        }

        // The name of an entity as the Name component takes it.
        bool checkName(ScriptCall& call, uint32_t index)
        {
            const ComponentInfo* info = findComponent("Name");
            const FieldInfo* field = info != nullptr ? findField(*info, "name") : nullptr;
            std::string reason;
            if(field != nullptr && !checkFieldValue(*field, FieldValue(std::string(call.GetString(index))), true, reason))
            {
                return call.Fail("{}: the name: {}", nameOf(call), reason);
            }
            return true;
        }

        // The next identifier of a run's own sequence (splitmix64), as a version 4 identifier.
        Uuid nextIdentifier(uint64_t& state)
        {
            uint64_t halves[2];
            for(uint64_t& half : halves)
            {
                state += 0x9e3779b97f4a7c15ull;
                uint64_t z = state;
                z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
                z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
                half = z ^ (z >> 31);
            }
            // RFC 4122: version 4 in the third group, variant 10 in the fourth
            return Uuid((halves[0] & 0xffffffffffff0fffull) | 0x0000000000004000ull, (halves[1] & 0x3fffffffffffffffull) | 0x8000000000000000ull);
        }

        bool runSceneCreate(ScriptCall& call)
        {
            Scene* scene = nullptr;
            if(!getScriptMutableScene(call, scene) || !checkName(call, 0))
            {
                return false;
            }
            Entity parent = NullEntity;
            if(!call.IsNil(1) && !getScriptEntity(call, *scene, 1, parent))
            {
                return false;
            }
            Uuid id;
            if(ScriptRunState* run = call.GetHost().Run)
            {
                // bounded: an identifier in use is as likely as two equal random identifiers
                for(uint32_t attempt = 0; attempt < 16 && (id.IsNil() || scene->FindEntity(id) != NullEntity); attempt++)
                {
                    id = nextIdentifier(run->IdState);
                }
            }
            const Entity created = scene->CreateEntity(call.GetString(0), id, parent);
            if(created == NullEntity)
            {
                return call.Fail("scene.create: the scene is full ({} entities) or the hierarchy would get deeper than {}", MaxEntities, MaxHierarchyDepth);
            }
            call.ReturnEntity(scene->GetId(created));
            return true;
        }

        bool runSceneDestroy(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            std::string which;
            if(carriesModel(*scene, entity, true, which))
            {
                return call.Fail("scene.destroy: '{}' cannot be destroyed during a run: {}, which {}", scene->GetName(entity), which, ModelRule);
            }
            ScriptRunState* run = call.GetHost().Run;
            if(run == nullptr)
            {
                // no run of scripts whose callbacks could be iterating: destroyed at once
                scene->DestroyEntity(entity);
                return true;
            }
            // marked: no further callbacks, not valid for scripts from now on, destroyed at the flush
            const std::vector<Entity> subtree = scene->GetSubtree(entity);
            chargeScriptInstructions(call.GetHost(), subtree.size());
            for(const Entity member : subtree)
            {
                const Uuid& id = scene->GetId(member);
                if(run->MarkedSet.insert(id).second)
                {
                    run->Marked.push_back(id);
                    const auto instance = run->InstanceOf.find(id);
                    if(instance != run->InstanceOf.end())
                    {
                        run->Instances[instance->second].Marked = true;
                    }
                }
            }
            return true;
        }

        bool runEntityId(ScriptCall& call)
        {
            call.ReturnString(call.GetEntity(0).ToString());
            return true;
        }

        bool runEntityName(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            call.ReturnString(scene->GetName(entity));
            return true;
        }

        bool runEntitySetName(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !checkName(call, 1))
            {
                return false;
            }
            scene->SetName(entity, call.GetString(1));
            return true;
        }

        bool runEntityIsValid(ScriptCall& call)
        {
            const Scene* scene = call.GetEnvironment().ReadScene;
            if(call.GetHost().Run != nullptr && call.GetEnvironment().Runner != nullptr)
            {
                scene = call.GetEnvironment().Runner->GetMutableScene();
            }
            call.ReturnBoolean(scene != nullptr && isScriptEntityAlive(call, *scene, call.GetEntity(0)));
            return true;
        }

        bool runEntityParent(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            const Entity parent = scene->GetParent(entity);
            call.ReturnEntity(parent != NullEntity ? scene->GetId(parent) : Uuid());
            return true;
        }

        bool runEntityChildren(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            return getScriptScene(call, scene) && getScriptEntity(call, *scene, 0, entity) && returnEntities(call, *scene, scene->GetChildren(entity));
        }

        bool runEntitySetParent(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            Entity parent = NullEntity;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || (!call.IsNil(1) && !getScriptEntity(call, *scene, 1, parent)))
            {
                return false;
            }
            std::string which;
            if(carriesModel(*scene, entity, true, which))
            {
                return call.Fail("Entity:set_parent: '{}' cannot be moved in the hierarchy during a run: {}, which {}", scene->GetName(entity), which, ModelRule);
            }
            chargeScriptInstructions(call.GetHost(), MaxHierarchyDepth);
            if(!scene->SetParent(entity, parent))
            {
                return call.Fail("Entity:set_parent: '{}' cannot become a child of '{}': that is the entity itself or one of its descendants, or the hierarchy would get deeper than {}", scene->GetName(entity), parent != NullEntity ? scene->GetName(parent) : std::string(), MaxHierarchyDepth);
            }
            if(ScriptRunState* run = call.GetHost().Run)
            {
                // the order of the entities, and with it the order of the callbacks, has changed
                run->ScriptsChanged = true;
            }
            return true;
        }

        bool runEntityHas(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !findEntityComponent(call, 1, info))
            {
                return false;
            }
            call.ReturnBoolean(scene->HasComponent(entity, *info));
            return true;
        }

        bool runEntityComponents(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            std::vector<std::string>& names = call.ReturnStringArray();
            for(const ComponentInfo& info : getComponentTable())
            {
                if(!info.Singleton && scene->HasComponent(entity, info))
                {
                    names.emplace_back(info.Name);
                }
            }
            return true;
        }

        bool findEntityField(ScriptCall& call, const ComponentInfo& info, uint32_t index, const FieldInfo*& field)
        {
            field = findField(info, call.GetString(index));
            if(field == nullptr)
            {
                return call.Fail("{}: {} has no field '{}'", nameOf(call), info.Name, call.GetString(index).substr(0, 64));
            }
            return true;
        }

        bool runEntityGet(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const FieldInfo* field = nullptr;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !findEntityComponent(call, 1, info) || !findEntityField(call, *info, 2, field))
            {
                return false;
            }
            const void* component = scene->GetComponent(entity, *info);
            if(component == nullptr)
            {
                return call.Fail("Entity:get: '{}' has no {}", scene->GetName(entity), info->Name);
            }
            returnFieldValue(call, *field, field->Get(component));
            return true;
        }

        // What the run rule says about a change of a component of an entity. False after Fail.
        bool allowChange(ScriptCall& call, const Scene& scene, Entity entity, const ComponentInfo& info)
        {
            if(isScriptModelComponent(info.Name))
            {
                return call.Fail("{}: {} {}", nameOf(call), info.Name, ModelRule);
            }
            if(std::string_view(info.Name) == "Transform" && scene.TryGet<BodyComponent>(entity) != nullptr)
            {
                return call.Fail("{}: the simulation moves this entity ('{}' has a Body): its Transform cannot be changed; use sim.add_force", nameOf(call), scene.GetName(entity));
            }
            // where a collider stands, and where a body under this entity started, is what the collision world and
            // the model were built from: neither follows a transform that changes during the run
            std::string which;
            if(std::string_view(info.Name) == "Transform" && carriesModel(scene, entity, true, which))
            {
                return call.Fail("{}: the Transform of '{}' cannot be changed during a run: {}, which {}", nameOf(call), scene.GetName(entity), which, ModelRule);
            }
            return true;
        }

        void noteScriptChange(ScriptCall& call, const ComponentInfo& info)
        {
            ScriptRunState* run = call.GetHost().Run;
            if(run != nullptr && std::string_view(info.Name) == "Script")
            {
                run->ScriptsChanged = true;
            }
        }

        bool runEntitySet(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const FieldInfo* field = nullptr;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !findEntityComponent(call, 1, info) || !findEntityField(call, *info, 2, field) || !allowChange(call, *scene, entity, *info))
            {
                return false;
            }
            if(field->ReadOnly)
            {
                return call.Fail("Entity:set: {}.{} cannot be set{}", info->Name, field->Name, std::string_view(info->Name) == "Hierarchy" ? "; use Entity:set_parent" : "");
            }
            void* component = scene->GetComponent(entity, *info);
            if(component == nullptr)
            {
                return call.Fail("Entity:set: '{}' has no {}; add it with Entity:add", scene->GetName(entity), info->Name);
            }
            FieldValue value;
            std::string reason;
            if(!fieldValueFromJson(*field, argumentToJson(call, 3), value, reason) || !checkFieldValue(*field, value, true, reason))
            {
                return call.Fail("Entity:set: {}.{}: {}", info->Name, field->Name, reason);
            }
            if(field->Type == FieldType::ENTITY && !std::get<Uuid>(value).IsNil() && !isScriptEntityAlive(call, *scene, std::get<Uuid>(value)))
            {
                return call.Fail("Entity:set: {}.{}: the entity {} does not exist", info->Name, field->Name, std::get<Uuid>(value).ToString());
            }
            if(const EntityList* list = std::get_if<EntityList>(&value))
            {
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    if(!isScriptEntityAlive(call, *scene, (*list)[i]))
                    {
                        return call.Fail("Entity:set: {}.{}: element {} is the entity {}, which does not exist", info->Name, field->Name, i + 1, (*list)[i].ToString());
                    }
                }
            }
            if(!field->Set(component, value))
            {
                return call.Fail("Entity:set: {}.{}: the value cannot be stored", info->Name, field->Name);
            }
            noteScriptChange(call, *info);
            return true;
        }

        bool runEntityAdd(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !findEntityComponent(call, 1, info) || !allowChange(call, *scene, entity, *info))
            {
                return false;
            }
            if(!scene->HasComponent(entity, *info))
            {
                scene->AddComponent(entity, *info);
                noteScriptChange(call, *info);
            }
            return true;
        }

        bool runEntityRemove(ScriptCall& call)
        {
            Scene* scene = nullptr;
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            if(!getScriptMutableScene(call, scene) || !getScriptEntity(call, *scene, 0, entity) || !findEntityComponent(call, 1, info))
            {
                return false;
            }
            if(info->Required)
            {
                return call.Fail("Entity:remove: every entity has {}: it cannot be removed", withArticle(info->Name));
            }
            if(!allowChange(call, *scene, entity, *info))
            {
                return false;
            }
            if(!scene->RemoveComponent(entity, *info))
            {
                return call.Fail("Entity:remove: '{}' has no {}", scene->GetName(entity), info->Name);
            }
            noteScriptChange(call, *info);
            return true;
        }

        bool runEntityPosition(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            chargeScriptInstructions(call.GetHost(), MaxHierarchyDepth);
            call.ReturnVec3(Vec3(scene->GetWorldMatrix(entity)[3]));
            return true;
        }

        bool runEntityRotation(ScriptCall& call)
        {
            const Scene* scene = nullptr;
            Entity entity = NullEntity;
            if(!getScriptScene(call, scene) || !getScriptEntity(call, *scene, 0, entity))
            {
                return false;
            }
            chargeScriptInstructions(call.GetHost(), MaxHierarchyDepth);
            // the axes of the world matrix without their scale; an axis of length 0 (a scale of 0) leaves no rotation
            const Mat4 world = scene->GetWorldMatrix(entity);
            glm::dmat3 axes(1.0);
            for(int32_t column = 0; column < 3; column++)
            {
                const Vec3 axis(world[column]);
                const double length = glm::length(axis);
                if(!(length > 0.0) || !std::isfinite(length))
                {
                    call.ReturnQuat(Quat(1.0, 0.0, 0.0, 0.0));
                    return true;
                }
                axes[column] = axis / length;
            }
            call.ReturnQuat(glm::normalize(glm::quat_cast(axes)));
            return true;
        }

        bool runEntityScript(ScriptCall& call)
        {
            const ScriptRunState* run = call.GetHost().Run;
            if(run != nullptr)
            {
                const auto found = run->InstanceOf.find(call.GetEntity(0));
                if(found != run->InstanceOf.end() && !run->Instances[found->second].Marked)
                {
                    call.ReturnRef(run->Instances[found->second].Table);
                    return true;
                }
            }
            call.ReturnNil();
            return true;
        }

        constexpr uint8_t InRuns = ScriptInRun | ScriptInRuntime;
    }

    void registerScriptSceneApi(std::vector<ScriptApiFunction>& api)
    {
        const ScriptApiParam self = {"self", T::ENTITY, "the entity"};
        api.push_back({.Name = "scene.find",
                       .Doc = "The first entity, in scene order, with the name; nil if there is none. The scene is the run's copy in a run and the document in the editor context. Scene order is the order of the hierarchy panel: every root in order, each followed by its descendants.",
                       .Params = {{"name", T::STRING, "the entity's name"}},
                       .Returns = {{"entity", T::ENTITY | T::NIL, "the entity, or nil"}},
                       .Example = "local crank = scene.find(\"crank\")\nif crank then print(crank:name()) end",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneFind});
        api.push_back({.Name = "scene.find_all",
                       .Doc = "Every entity with the name, in scene order.",
                       .Params = {{"name", T::STRING, "the name"}},
                       .Returns = {{"entities", T::TABLE, "an array of entities"}},
                       .Example = "for _, wheel in ipairs(scene.find_all(\"wheel\")) do\n    print(wheel:id())\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneFindAll});
        api.push_back({.Name = "scene.get",
                       .Doc = "The entity with the identifier; nil if the scene has none. A text that is no identifier is an error.",
                       .Params = {{"id", T::STRING, "the identifier as `Entity:id` returns it"}},
                       .Returns = {{"entity", T::ENTITY | T::NIL, "the entity, or nil"}},
                       .Example = "local crank = scene.find(\"crank\")\nassert(scene.get(crank:id()) == crank)",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneGet});
        api.push_back({.Name = "scene.entities",
                       .Doc = "All entities in scene order (at most 100000: a larger scene is an error).",
                       .Params = {},
                       .Returns = {{"entities", T::TABLE, "an array of entities"}},
                       .Example = "print(#scene.entities(), \"entities\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneEntities});
        api.push_back({.Name = "scene.roots",
                       .Doc = "The entities without a parent, in order.",
                       .Params = {},
                       .Returns = {{"entities", T::TABLE, "an array of entities"}},
                       .Example = "for _, root in ipairs(scene.roots()) do\n    print(root:name(), #root:children())\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneRoots});
        api.push_back({.Name = "scene.settings",
                       .Doc = "The value of a field of the scene's simulation settings (`SimSettings` in docs/components.md), as `Entity:get` returns field values. The settings cannot be changed by a script: a run reads them when it starts.",
                       .Params = {{"field", T::STRING, "the field's name, for example `step_size` or `gravity`"}},
                       .Returns = {{"value", T::ANY, "the value"}},
                       .Example = "local g = scene.settings(\"gravity\")\nprint(g.y, scene.settings(\"step_size\"), scene.settings(\"dimension\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSceneSettings});
        api.push_back({.Name = "scene.create",
                       .Doc = "Creates an entity in the run's copy of the scene, as the last child of `parent` or as the last root. It exists at once (it is in `scene.entities()`), has a Name and a Transform, and may get every component that is not part of the model (`Mesh`, `Material`, `Light`, `Script`, ...). A `Script` added to it gets its instance at the next flush: after the current round of callbacks. The entity is gone when the run ends or is reset. The identifiers of created entities are the same in every run of the same scene.",
                       .Params = {{"name", T::STRING, "the name"}, {"parent", T::ENTITY, "the parent; nil for a root", true}},
                       .Returns = {{"entity", T::ENTITY, "the new entity"}},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:set(\"Transform\", \"position\", vec3(0, 1, 0))\nmarker:add(\"Mesh\")",
                       .Contexts = InRuns,
                       .Run = runSceneCreate});
        api.push_back({.Name = "scene.destroy",
                       .Doc = "Destroys an entity of the run's copy of the scene with its descendants. From this call on they are not valid (`Entity:is_valid` is false) and their scripts get no further callbacks; at the flush after the current round of callbacks their `on_destroy` is called and they are removed. An entity that carries a component of the model (`Body`, `Joint`, `Driver`, `SpringDamper`, `PointOfInterest`, `AttachmentPoint`, `Bindings`, `Block`, `Collider`), or has a descendant that does, cannot be destroyed: the model of a run is fixed when it starts.",
                       .Params = {{"entity", T::ENTITY, "the entity"}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nscene.destroy(marker)\nassert(not marker:is_valid())",
                       .Contexts = InRuns,
                       .Run = runSceneDestroy});

        api.push_back({.Name = "Entity:id",
                       .Doc = "The entity's identifier as text. Use it as a table key: two handles of one entity are equal (`==`) but are different keys.",
                       .Params = {self},
                       .Returns = {{"id", T::STRING, "36 characters"}},
                       .Example = "local seen = {}\nseen[scene.find(\"crank\"):id()] = true",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityId});
        api.push_back({.Name = "Entity:name",
                       .Doc = "The entity's name.",
                       .Params = {self},
                       .Returns = {{"name", T::STRING, "the name"}},
                       .Example = "print(scene.find(\"crank\"):name())",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityName});
        api.push_back({.Name = "Entity:set_name",
                       .Doc = "Renames the entity in the run's copy of the scene.",
                       .Params = {self, {"name", T::STRING, "the new name (at most 256 bytes)"}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:set_name(\"marker 1\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntitySetName});
        api.push_back({.Name = "Entity:is_valid",
                       .Doc = "Whether the entity exists. False from the moment `scene.destroy` was called for it. Every other method of a handle whose entity does not exist is an error that names the entity.",
                       .Params = {self},
                       .Returns = {{"valid", T::BOOLEAN, "true while the entity exists"}},
                       .Example = "local crank = scene.find(\"crank\")\nif crank and crank:is_valid() then print(\"there\") end",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityIsValid});
        api.push_back({.Name = "Entity:parent",
                       .Doc = "The parent entity; nil for a root.",
                       .Params = {self},
                       .Returns = {{"parent", T::ENTITY | T::NIL, "the parent, or nil"}},
                       .Example = "local parent = scene.find(\"crank\"):parent()\nprint(parent and parent:name() or \"a root\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityParent});
        api.push_back({.Name = "Entity:children",
                       .Doc = "The entity's children, in order.",
                       .Params = {self},
                       .Returns = {{"children", T::TABLE, "an array of entities"}},
                       .Example = "for _, child in ipairs(scene.find(\"crank\"):children()) do\n    print(child:name())\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityChildren});
        api.push_back({.Name = "Entity:set_parent",
                       .Doc = "Makes the entity the last child of `parent`, or the last root. Refused for an entity that carries a component of the model or has a descendant that does, for a parent that is the entity itself or one of its descendants, and in the editor context. The order of the scene changes with it, and so the order in which callbacks are called, from the next round on.",
                       .Params = {self, {"parent", T::ENTITY, "the new parent; nil for a root", true}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:set_parent(scene.find(\"crank\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntitySetParent});
        api.push_back({.Name = "Entity:has",
                       .Doc = "Whether the entity has the component.",
                       .Params = {self, {"component", T::STRING, "a component's name (docs/components.md): `Body`, `Mesh`, ..."}},
                       .Returns = {{"has", T::BOOLEAN, "true if it has"}},
                       .Example = "assert(scene.find(\"crank\"):has(\"Body\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityHas});
        api.push_back({.Name = "Entity:components",
                       .Doc = "The names of the entity's components, in the order of docs/components.md.",
                       .Params = {self},
                       .Returns = {{"names", T::TABLE, "an array of strings"}},
                       .Example = "print(table.concat(scene.find(\"crank\"):components(), \", \"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityComponents});
        api.push_back({.Name = "Entity:get",
                       .Doc = "The value of a field of a component (docs/components.md names them). By the field's type: bool a boolean; int an integer; double a number; vec3 a Vec3; vec4 an array of four numbers; quat a Quat; string, asset and expression a string; enum the value's name; uuid a string; entity an Entity or nil; properties a table of names with booleans, numbers and strings; entities a list of Entity values. In a run the fields of the model's components show what the run was started with, and a body's `Transform` follows the simulation.",
                       .Params = {self, {"component", T::STRING, "the component's name"}, {"field", T::STRING, "the field's name"}},
                       .Returns = {{"value", T::ANY, "the value"}},
                       .Example = "local crank = scene.find(\"crank\")\nprint(crank:get(\"Body\", \"mass\"), crank:get(\"Transform\", \"position\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityGet});
        api.push_back({.Name = "Entity:set",
                       .Doc = "Sets a field of a component in the run's copy of the scene; the value has the form `Entity:get` returns (an entity field also takes an identifier as text, a Vec3 or Quat field also an array of numbers) and is checked as a command checks it: its type, its range. Refused: in the editor context (the document is changed through `editor.exec`); a read-only field; a component of the model (`Body`, `Joint`, `Driver`, `SpringDamper`, `PointOfInterest`, `AttachmentPoint`, `Bindings`, `Block`, `Collider`: the model of a run is fixed when it starts - use `sim.*`); the `Transform` of an entity with a `Body` (the simulation moves it) and of an entity that carries another component of the model or has a descendant that does (the model and the collision world were built from where it stood). A change of `Script.asset` or `Script.enabled` takes effect at the next flush; a change of `Script.fields` does not reach an instance that exists.",
                       .Params = {self, {"component", T::STRING, "the component's name"}, {"field", T::STRING, "the field's name"}, {"value", T::NIL | T::BOOLEAN | T::NUMBER | T::INTEGER | T::STRING | T::TABLE | T::VEC3 | T::QUAT | T::ENTITY, "the new value"}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:set(\"Transform\", \"position\", vec3(1, 2, 0))\nmarker:add(\"Material\")\nmarker:set(\"Material\", \"base_color\", {1, 0, 0, 1})",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntitySet});
        api.push_back({.Name = "Entity:add",
                       .Doc = "Adds a component with its default values to the entity in the run's copy of the scene; nothing happens if it has one. The components of the model cannot be added during a run. A `Script` that is added gets its instance, `on_create` and `on_start` at the next flush, once its `asset` is set.",
                       .Params = {self, {"component", T::STRING, "the component's name"}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:add(\"Light\")\nmarker:set(\"Light\", \"intensity\", 2.5)",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityAdd});
        api.push_back({.Name = "Entity:remove",
                       .Doc = "Removes a component from the entity in the run's copy of the scene. An error if the entity has none, for the components every entity has, and for the components of the model. A `Script` that is removed gets its `on_destroy` at the next flush.",
                       .Params = {self, {"component", T::STRING, "the component's name"}},
                       .Returns = {},
                       .Example = "local marker = scene.create(\"marker\")\nmarker:add(\"Light\")\nmarker:remove(\"Light\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityRemove});
        api.push_back({.Name = "Entity:position",
                       .Doc = "The entity's position in the world: its own transform under those of its ancestors. For a body of a run this is where the simulation has it at the current state.",
                       .Params = {self},
                       .Returns = {{"position", T::VEC3, "world coordinates"}},
                       .Example = "local p = scene.find(\"crank\"):position()\nprint(p.x, p.y, p.z)",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityPosition});
        api.push_back({.Name = "Entity:rotation",
                       .Doc = "The entity's rotation in the world, a unit quaternion (the scale of the entity and its ancestors is left out).",
                       .Params = {self},
                       .Returns = {{"rotation", T::QUAT, "world rotation"}},
                       .Example = "local forward = scene.find(\"crank\"):rotation() * vec3(1, 0, 0)",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityRotation});
        api.push_back({.Name = "Entity:script",
                       .Doc = "The instance table of the entity's script - the `self` of its callbacks -, through which scripts reach each other's values and functions. nil if the entity has no script instance (no `Script`, one that is not yet started by the flush, a destroyed entity) and outside a run.",
                       .Params = {self},
                       .Returns = {{"instance", T::TABLE | T::NIL, "the instance table, or nil"}},
                       .Example = "local other = scene.find(\"crank\"):script()\nif other and other.reset then other:reset() end",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityScript});
    }
}
