#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <unordered_set>

#include "mse/core/expression.h"
#include "mse/scene/attachment.h"
#include "mse/scene/scenefile.h"
#include "mse/scene/scenevalidation.h"

// The commands that read and change the scene. Every change is made of SceneEdits applied through
// CommandContext::Apply: that is what makes each of them one step of undo.
namespace mse::editor
{
    namespace
    {
        Json idJson(const Uuid& id)
        {
            return id.IsNil() ? Json(nullptr) : Json(id.ToString());
        }

        Json idListJson(const Scene& scene, const std::vector<Entity>& entities)
        {
            Json list = Json::array();
            for(Entity entity : entities)
            {
                list.push_back(scene.GetId(entity).ToString());
            }
            return list;
        }

        // The component the parameter "component" names. SimSettings is not an entity's component.
        bool findComponentParam(CommandContext& context, const ComponentInfo*& info)
        {
            const std::string name = context.GetString("component");
            info = findComponent(name);
            if(info == nullptr)
            {
                return context.FailParam("component", "there is no component '" + name.substr(0, 64) + "'; component.list names them");
            }
            if(info->Singleton)
            {
                return context.FailParam("component", "SimSettings belongs to the scene, not to an entity: use settings.get and settings.set");
            }
            return true;
        }

        bool findFieldParam(CommandContext& context, const ComponentInfo& info, const FieldInfo*& field)
        {
            const std::string name = context.GetString("field");
            field = findField(info, name);
            if(field == nullptr)
            {
                return context.FailParam("field", std::string(info.Name) + " has no field '" + name.substr(0, 64) + "'; component.describe lists its fields");
            }
            return true;
        }

        // Reads a field value given by a caller: the JSON form of the field (an entity may also be given by its
        // name), inside the field's range, an expression that parses. A read-only field is refused.
        bool fieldValueFromParam(CommandContext& context, const ComponentInfo& info, const FieldInfo& field, const Json& json, const std::string& path, FieldValue& value)
        {
            if(field.ReadOnly)
            {
                return context.FailParam(path, std::string(info.Name) + "." + field.Name + " cannot be set" + (std::string_view(info.Name) == "Hierarchy" ? "; use hierarchy.reparent" : ""));
            }
            std::string text;
            std::string error;
            if(field.Type == FieldType::ENTITY && jsonToString(json, text) && !Uuid::Parse(text).has_value())
            {
                Entity entity = NullEntity;
                if(!context.ResolveEntity(json, path, entity))
                {
                    return false;
                }
                value = context.GetScene().GetId(entity);
            }
            else if(field.Type == FieldType::ENTITIES && json.is_array() && json.size() <= field.MaxLength)
            {
                //each element by identifier or by name, as a single reference
                Json identifiers = Json::array();
                for(uint64_t i = 0; i < json.size(); ++i)
                {
                    if(jsonToString(json[i], text) && !Uuid::Parse(text).has_value())
                    {
                        Entity entity = NullEntity;
                        if(!context.ResolveEntity(json[i], path + "[" + std::to_string(i) + "]", entity))
                        {
                            return false;
                        }
                        identifiers.push_back(context.GetScene().GetId(entity).ToString());
                    }
                    else
                    {
                        identifiers.push_back(json[i]);
                    }
                }
                if(!fieldValueFromJson(field, identifiers, value, error))
                {
                    return context.FailParam(path, error);
                }
            }
            else if(!fieldValueFromJson(field, json, value, error))
            {
                return context.FailParam(path, error);
            }
            if(!checkFieldValue(field, value, true, error))
            {
                return context.FailParam(path, error);
            }
            if(field.Type == FieldType::EXPRESSION)
            {
                ExpressionError expressionError;
                const std::vector<ExpressionParameter> parameters = getExpressionParameters(context.GetScene().GetSettings());
                if(!Expression::Parse(std::get<std::string>(value), parameters, expressionError).has_value())
                {
                    return context.FailParam(path, "not an expression: position " + std::to_string(expressionError.Position) + ": " + expressionError.Message);
                }
            }
            return true;
        }

        // The JSON of a component with default values, with the fields a caller gave (an object, or nullptr) on top.
        bool componentJsonFromParams(CommandContext& context, const ComponentInfo& info, const Json* fields, const std::string& path, Json& json)
        {
            json = Json::object();
            for(const FieldInfo& field : info.Fields)
            {
                json[field.Name] = fieldValueToJson(field, field.Default);
            }
            if(fields == nullptr)
            {
                return true;
            }
            if(!fields->is_object())
            {
                return context.FailParam(path, "expected an object of field values");
            }
            for(auto member = fields->begin(); member != fields->end(); ++member)
            {
                const std::string fieldPath = path + "." + member.key().substr(0, 64);
                const FieldInfo* field = findField(info, member.key());
                if(field == nullptr)
                {
                    return context.FailParam(fieldPath, std::string(info.Name) + " has no such field");
                }
                FieldValue value;
                if(!fieldValueFromParam(context, info, *field, member.value(), fieldPath, value))
                {
                    return false;
                }
                json[field->Name] = fieldValueToJson(*field, value);
            }
            return true;
        }

        // Applies a FIELD edit unless the value is what the field holds already. `changed` says which.
        // A reference field of an entity's component goes through applyFieldEdit (the rule of attachment points).
        bool setField(CommandContext& context, const Uuid& entity, const ComponentInfo& info, const FieldInfo& field, const void* instance, FieldValue value, bool& changed)
        {
            if(field.Type == FieldType::ENTITY && !info.Singleton)
            {
                return applyFieldEdit(context, entity, info, field, std::move(value), changed);
            }
            SceneEdit edit;
            edit.Kind = EditKind::FIELD;
            edit.Entity = entity;
            edit.Component = info.Name;
            edit.Field = field.Name;
            edit.Before = field.Get(instance);
            edit.After = std::move(value);
            changed = !sameFieldValue(edit.Before, edit.After);
            return !changed || context.Apply(std::move(edit));
        }

        // Applies a SELECTION edit unless the selection is that already. `selecting`: the command is a selecting one
        // (selection.*, a command that creates and selects): once it succeeded it counts, whether or not the selection
        // changed (EditorSession::NoteSelection: Properties returns to the entities' page). entity.destroy, which only
        // takes the destroyed entities out of the selection, does not count.
        bool setSelection(CommandContext& context, std::vector<Uuid> selection, bool selecting = true)
        {
            if(selection != context.GetSession().GetSelection())
            {
                SceneEdit edit;
                edit.Kind = EditKind::SELECTION;
                edit.SelectionBefore = context.GetSession().GetSelection();
                edit.SelectionAfter = std::move(selection);
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            if(selecting)
            {
                context.GetSession().NoteSelection();
            }
            return true;
        }

        // The optional parameter "select" of the commands that create entities: the new entity becomes the
        // selection, in the same step of undo.
        bool wantsSelection(const CommandContext& context)
        {
            bool select = false;
            if(const Json* flag = context.Find("select"))
            {
                jsonToBool(*flag, select);
            }
            return select;
        }

        Json selectionJson(const EditorSession& session)
        {
            Json list = Json::array();
            for(const Uuid& id : session.GetSelection())
            {
                list.push_back(id.ToString());
            }
            return list;
        }

        // The entities the array parameter "entities" names, without repetitions, in the order given.
        bool resolveEntityList(CommandContext& context, std::vector<Uuid>& ids)
        {
            const Json* list = context.Find("entities");
            if(list == nullptr || !list->is_array())
            {
                return context.FailParam("entities", "is required");
            }
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                Entity entity = NullEntity;
                if(!context.ResolveEntity((*list)[i], "entities[" + std::to_string(i) + "]", entity))
                {
                    return false;
                }
                const Uuid& id = context.GetScene().GetId(entity);
                if(std::find(ids.begin(), ids.end(), id) == ids.end())
                {
                    ids.push_back(id);
                }
            }
            return true;
        }

        // Which fields of a component mean something in the scene's model kind.
        Json enabledJson(const ComponentInfo& info, const void* instance, ModeMask mode)
        {
            Json enabled = Json::object();
            for(const FieldInfo& field : info.Fields)
            {
                enabled[field.Name] = isFieldEnabled(info, field, instance, mode);
            }
            return enabled;
        }

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        // --- entity ---

        bool entityCreate(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Uuid id;
            if(const Json* given = context.Find("id"))
            {
                std::string text;
                jsonToString(*given, text);
                const std::optional<Uuid> parsed = Uuid::Parse(text);
                if(!parsed || parsed->IsNil())
                {
                    return context.FailParam("id", "expected an identifier (xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx), not all zero");
                }
                if(scene.FindEntity(*parsed) != NullEntity)
                {
                    return context.FailParam("id", "an entity with this identifier exists");
                }
                id = *parsed;
            }
            else
            {
                do
                {
                    id = Uuid::Generate();
                } while(scene.FindEntity(id) != NullEntity);
            }
            Entity parent = NullEntity;
            const Json* parentParam = context.Find("parent");
            if(parentParam != nullptr && !parentParam->is_null() && !context.ResolveEntity(*parentParam, "parent", parent))
            {
                return false;
            }
            const int64_t index = context.GetInteger("index", -1);

            const ComponentInfo& nameInfo = *findComponent("Name");
            const FieldInfo& nameField = *findField(nameInfo, "name");
            FieldValue name;
            if(!fieldValueFromParam(context, nameInfo, nameField, Json(context.GetString("name", "Entity")), "name", name))
            {
                return false;
            }
            Json components = Json::object();
            Json nameJson = Json::object();
            nameJson["name"] = fieldValueToJson(nameField, name);
            components["Name"] = std::move(nameJson);
            Json hierarchyJson = Json::object();
            hierarchyJson["parent"] = parent == NullEntity ? Json(nullptr) : Json(scene.GetId(parent).ToString());
            components["Hierarchy"] = std::move(hierarchyJson);
            if(const Json* given = context.Find("components"))
            {
                for(auto member = given->begin(); member != given->end(); ++member)
                {
                    const std::string path = "components." + member.key().substr(0, 64);
                    const ComponentInfo* info = findComponent(member.key());
                    if(info == nullptr || info->Singleton || info->Key || std::string_view(info->Name) == "Hierarchy")
                    {
                        return context.FailParam(path, info == nullptr ? "there is no such component" : "this component cannot be given here");
                    }
                    Json componentJson;
                    if(!componentJsonFromParams(context, *info, &member.value(), path, componentJson))
                    {
                        return false;
                    }
                    components[info->Name] = std::move(componentJson);
                }
            }
            Json entityJson = Json::object();
            entityJson["id"] = id.ToString();
            entityJson["components"] = std::move(components);

            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Entity = id;
            edit.Added = true;
            edit.Data = Json::array({std::move(entityJson)});
            edit.IndexAfter = index < 0 ? AtEnd : static_cast<uint32_t>(std::min<int64_t>(index, AtEnd));
            if(!context.Apply(std::move(edit)) || (wantsSelection(context) && !setSelection(context, {id})))
            {
                return false;
            }
            context.Result()["id"] = id.ToString();
            return true;
        }

        // point.add: an attachment point as a new child of a body's entity, in one step of undo.
        bool pointAdd(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity body = NullEntity;
            if(!context.ResolveEntity("body", body))
            {
                return false;
            }
            if(scene.TryGet<BodyComponent>(body) == nullptr)
            {
                return context.FailParam("body", "'" + scene.GetName(body).substr(0, 64) + "' has no Body component: an attachment point is a place on a body");
            }
            const ComponentInfo& nameInfo = *findComponent("Name");
            const ComponentInfo& transformInfo = *findComponent("Transform");
            const ComponentInfo& pointInfo = *findComponent("AttachmentPoint");
            FieldValue name;
            if(!fieldValueFromParam(context, nameInfo, *findField(nameInfo, "name"), Json(context.GetString("name", "point")), "name", name))
            {
                return false;
            }
            Json transform;
            Json point;
            if(!componentJsonFromParams(context, transformInfo, nullptr, "position", transform) || !componentJsonFromParams(context, pointInfo, nullptr, "axis", point))
            {
                return false;
            }
            const auto take = [&](const ComponentInfo& info, const char* fieldName, Json& json)
            {
                const Json* given = context.Find(fieldName);
                if(given == nullptr)
                {
                    return true;
                }
                const FieldInfo& field = *findField(info, fieldName);
                FieldValue value;
                if(!fieldValueFromParam(context, info, field, *given, fieldName, value))
                {
                    return false;
                }
                json[field.Name] = fieldValueToJson(field, value);
                return true;
            };
            if(!take(transformInfo, "position", transform) || !take(pointInfo, "axis", point))
            {
                return false;
            }
            Uuid id;
            do
            {
                id = Uuid::Generate();
            } while(scene.FindEntity(id) != NullEntity);
            Json components = Json::object();
            Json nameJson = Json::object();
            nameJson["name"] = fieldValueToJson(*findField(nameInfo, "name"), name);
            components["Name"] = std::move(nameJson);
            Json hierarchyJson = Json::object();
            hierarchyJson["parent"] = scene.GetId(body).ToString();
            components["Hierarchy"] = std::move(hierarchyJson);
            components["Transform"] = std::move(transform);
            components["AttachmentPoint"] = std::move(point);
            Json entityJson = Json::object();
            entityJson["id"] = id.ToString();
            entityJson["components"] = std::move(components);
            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Entity = id;
            edit.Added = true;
            edit.Data = Json::array({std::move(entityJson)});
            edit.IndexAfter = AtEnd;
            if(!context.Apply(std::move(edit)) || (wantsSelection(context) && !setSelection(context, {id})))
            {
                return false;
            }
            context.Result()["id"] = id.ToString();
            return true;
        }

        bool entityDestroy(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            // "entities": more in the same step; one that is given twice or lies below another given one counts once
            std::vector<Entity> given = {entity};
            if(const Json* list = context.Find("entities"))
            {
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    Entity other = NullEntity;
                    if(!context.ResolveEntity((*list)[i], "entities[" + std::to_string(i) + "]", other))
                    {
                        return false;
                    }
                    given.push_back(other);
                }
            }
            // the given ones by identifier, each once: a walk up from each looks them up in constant time
            std::unordered_set<Uuid> givenIds;
            for(const Entity candidate : given)
            {
                givenIds.insert(scene.GetId(candidate));
            }
            std::vector<Entity> roots;
            std::unordered_set<Uuid> rootIds;
            std::vector<Entity> subtree;
            for(const Entity candidate : given)
            {
                bool below = false;
                for(Entity up = scene.GetParent(candidate); up != NullEntity && !below; up = scene.GetParent(up))
                {
                    below = givenIds.contains(scene.GetId(up));
                }
                if(!below && rootIds.insert(scene.GetId(candidate)).second)
                {
                    roots.push_back(candidate);
                    for(Entity member : scene.GetSubtree(candidate))
                    {
                        subtree.push_back(member);
                    }
                }
            }
            // the folded sources the destroyed blocks read, found while they are folded (docs/architecture.md, "Signal
            // ports and folded sources"): removed after the destroy when nothing else names them
            const std::vector<Uuid> read = findFoldedInputs(scene, subtree);
            //the destroyed entities leave the selection
            std::vector<Uuid> selection = context.GetSession().GetSelection();
            for(Entity member : subtree)
            {
                selection.erase(std::remove(selection.begin(), selection.end(), scene.GetId(member)), selection.end());
            }
            if(!setSelection(context, std::move(selection), false))
            {
                return false;
            }
            std::vector<Uuid> gone;
            gone.reserve(subtree.size());
            for(Entity member : subtree)
            {
                gone.push_back(scene.GetId(member));
            }
            std::vector<Uuid> rootOrder;
            rootOrder.reserve(roots.size());
            for(const Entity root : roots)
            {
                rootOrder.push_back(scene.GetId(root));
            }
            for(const Uuid& root : rootOrder)
            {
                const Entity top = scene.FindEntity(root);
                SceneEdit edit;
                edit.Kind = EditKind::ENTITIES;
                edit.Entity = root;
                edit.Added = false;
                edit.IndexAfter = scene.GetSiblingIndex(top);
                edit.Data = Json::array();
                for(Entity member : scene.GetSubtree(top))
                {
                    edit.Data.push_back(entityToJson(scene, member));
                }
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            Json removed = Json::array();
            if(!removeUnreadSources(context, read, removed))
            {
                return false;
            }
            for(const Json& id : removed)
            {
                if(const std::optional<Uuid> parsed = Uuid::Parse(id.get_ref<const std::string&>()))
                {
                    gone.push_back(*parsed);
                }
            }
            //the diagram's groups lose them in the same step (docs/architecture.md, "Groups")
            if(!keepGroupsAfterDestroy(context, gone))
            {
                return false;
            }
            context.Result()["destroyed"] = static_cast<uint64_t>(subtree.size());
            if(!removed.empty())
            {
                context.Result()["removed"] = std::move(removed);
            }
            return true;
        }

        bool entityDuplicate(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            //Make the copy, record it as it stands, remove it, and create it again as an edit: redo then runs the
            //same code as do.
            const Entity copy = scene.DuplicateEntity(entity);
            if(copy == NullEntity)
            {
                return context.Fail("the scene cannot hold more than " + std::to_string(MaxEntities) + " entities");
            }
            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Entity = scene.GetId(copy);
            edit.Added = true;
            edit.IndexAfter = scene.GetSiblingIndex(copy);
            edit.Data = Json::array();
            Json ids = Json::array();
            //each copy with its original, for the diagram's groups (the subtrees list them in the same order)
            const std::vector<Entity> originals = scene.GetSubtree(entity);
            std::vector<std::pair<Uuid, Uuid>> copies;
            for(Entity member : scene.GetSubtree(copy))
            {
                edit.Data.push_back(entityToJson(scene, member));
                ids.push_back(scene.GetId(member).ToString());
                if(copies.size() < originals.size())
                {
                    copies.push_back({scene.GetId(originals[copies.size()]), scene.GetId(member)});
                }
            }
            const Uuid copyId = scene.GetId(copy);
            scene.DestroyEntity(copy);
            if(!context.Apply(std::move(edit)) || !keepGroupsAfterDuplicate(context, copies) || (wantsSelection(context) && !setSelection(context, {copyId})))
            {
                return false;
            }
            context.Result()["id"] = copyId.ToString();
            context.Result()["ids"] = std::move(ids);
            return true;
        }

        bool entityRename(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const ComponentInfo& info = *findComponent("Name");
            const FieldInfo& field = *findField(info, "name");
            FieldValue value;
            if(!fieldValueFromParam(context, info, field, *context.Find("name"), "name", value))
            {
                return false;
            }
            bool changed = false;
            if(!setField(context, context.GetScene().GetId(entity), info, field, context.GetScene().GetComponent(entity, info), std::move(value), changed))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        Json componentNamesJson(const Scene& scene, Entity entity)
        {
            Json names = Json::array();
            for(const ComponentInfo& info : getComponentTable())
            {
                if(!info.Singleton && !info.Required && scene.HasComponent(entity, info))
                {
                    names.push_back(info.Name);
                }
            }
            return names;
        }

        bool entityList(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Json list = Json::array();
            for(Entity entity : scene.GetEntitiesInOrder())
            {
                Json item = Json::object();
                item["id"] = scene.GetId(entity).ToString();
                item["name"] = scene.GetName(entity);
                const Entity parent = scene.GetParent(entity);
                item["parent"] = parent == NullEntity ? Json(nullptr) : Json(scene.GetId(parent).ToString());
                item["components"] = componentNamesJson(scene, entity);
                list.push_back(std::move(item));
            }
            context.Result()["entities"] = std::move(list);
            return true;
        }

        bool entityGet(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            Json& result = context.Result();
            result["id"] = scene.GetId(entity).ToString();
            result["name"] = scene.GetName(entity);
            const Entity parent = scene.GetParent(entity);
            result["parent"] = parent == NullEntity ? Json(nullptr) : Json(scene.GetId(parent).ToString());
            result["index"] = scene.GetSiblingIndex(entity);
            result["children"] = idListJson(scene, scene.GetChildren(entity));
            result["components"] = *jsonFind(entityToJson(scene, entity), "components");
            return true;
        }

        bool entityFind(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            context.Result()["ids"] = idListJson(scene, scene.FindEntitiesByName(context.GetString("name")));
            return true;
        }

        // --- hierarchy ---

        bool moveEntity(CommandContext& context, Entity entity, Entity parent, int64_t index)
        {
            Scene& scene = context.GetScene();
            const Entity oldParent = scene.GetParent(entity);
            //the position the entity will have: the index counts the new siblings without the entity itself
            const uint64_t siblings = (parent == NullEntity ? scene.GetRoots().size() : scene.GetChildren(parent).size()) - (parent == oldParent ? 1 : 0);
            SceneEdit edit;
            edit.Kind = EditKind::MOVE;
            edit.Entity = scene.GetId(entity);
            edit.ParentBefore = oldParent == NullEntity ? Uuid() : scene.GetId(oldParent);
            edit.IndexBefore = scene.GetSiblingIndex(entity);
            edit.ParentAfter = parent == NullEntity ? Uuid() : scene.GetId(parent);
            edit.IndexAfter = static_cast<uint32_t>(index < 0 ? siblings : std::min<uint64_t>(static_cast<uint64_t>(index), siblings));
            context.Result()["index"] = edit.IndexAfter;
            if(parent == oldParent && edit.IndexAfter == edit.IndexBefore)
            {
                //nothing moves: no step of undo
                return true;
            }
            return context.Apply(std::move(edit));
        }

        bool hierarchyReparent(CommandContext& context)
        {
            Entity entity = NullEntity;
            Entity parent = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const Json* parentParam = context.Find("parent");
            if(parentParam != nullptr && !parentParam->is_null() && !context.ResolveEntity(*parentParam, "parent", parent))
            {
                return false;
            }
            return moveEntity(context, entity, parent, context.GetInteger("index", -1));
        }

        bool hierarchyReorder(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const int64_t index = context.GetInteger("index", 0);
            if(index < 0)
            {
                return context.FailParam("index", "must not be negative");
            }
            return moveEntity(context, entity, context.GetScene().GetParent(entity), index);
        }

        bool hierarchyWorldTransform(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const Mat4 world = context.GetScene().GetWorldMatrix(entity);
            Json matrix = Json::array();
            for(int32_t column = 0; column < 4; ++column)
            {
                for(int32_t row = 0; row < 4; ++row)
                {
                    matrix.push_back(numberOrNull(world[column][row]));
                }
            }
            context.Result()["matrix"] = std::move(matrix);
            context.Result()["position"] = Json::array({numberOrNull(world[3][0]), numberOrNull(world[3][1]), numberOrNull(world[3][2])});
            return true;
        }

        // --- component ---

        Json modeNamesJson(ModeMask modes)
        {
            Json names = Json::array();
            const std::pair<ModeMask, const char*> all[] = {{ModePlanarKinematic, "planar_kinematic"}, {ModePlanarDynamic, "planar_dynamic"}, {ModeSpatialKinematic, "spatial_kinematic"}, {ModeSpatialDynamic, "spatial_dynamic"}};
            for(const auto& [mode, name] : all)
            {
                if((modes & mode) != 0)
                {
                    names.push_back(name);
                }
            }
            return names;
        }

        Json fieldInfoJson(const ComponentInfo& component, const FieldInfo& field)
        {
            Json json = Json::object();
            json["name"] = field.Name;
            json["label"] = field.Label;
            json["group"] = field.Group != nullptr ? Json(field.Group) : Json(nullptr);
            json["type"] = std::string(getFieldTypeName(field.Type));
            json["doc"] = field.Doc;
            json["unit"] = std::string(getUnitKindName(field.Unit));
            json["default"] = fieldValueToJson(field, field.Default);
            const bool numeric = field.Type == FieldType::DOUBLE || field.Type == FieldType::INT || field.Type == FieldType::VEC3 || field.Type == FieldType::VEC4;
            if(numeric && std::isfinite(field.Min))
            {
                json["min"] = field.Min;
                json["min_exclusive"] = field.ExclusiveMin;
            }
            if(numeric && std::isfinite(field.Max))
            {
                json["max"] = field.Max;
                json["max_exclusive"] = field.ExclusiveMax;
            }
            if(field.MaxLength > 0)
            {
                json["max_length"] = field.MaxLength;
            }
            if(!field.EnumValues.empty())
            {
                Json values = Json::array();
                for(const EnumValueInfo& value : field.EnumValues)
                {
                    Json item = Json::object();
                    item["name"] = value.Name;
                    item["label"] = getEnumValueLabel(value);
                    item["modes"] = modeNamesJson(value.Modes);
                    values.push_back(std::move(item));
                }
                json["values"] = std::move(values);
            }
            json["modes"] = modeNamesJson(field.Modes);
            if(field.Type == FieldType::VEC3)
            {
                json["planar"] = field.Planar == PlanarUse::ALL ? "xyz" : (field.Planar == PlanarUse::XY ? "xy" : "z");
            }
            if(field.EnableField != nullptr)
            {
                //the values of the controlling field (a boolean or an enumeration) for which this field is used
                const FieldInfo* controller = findField(component, field.EnableField);
                Json values = Json::array();
                for(uint32_t bit = 0; bit < 64; ++bit)
                {
                    if((field.EnableMask & (1ull << bit)) == 0 || controller == nullptr)
                    {
                        continue;
                    }
                    if(controller->Type == FieldType::BOOL)
                    {
                        values.push_back(bit == 1);
                    }
                    else if(bit < controller->EnumValues.size())
                    {
                        values.push_back(controller->EnumValues[bit].Name);
                    }
                }
                Json when = Json::object();
                when["field"] = field.EnableField;
                when["values"] = std::move(values);
                json["enabled_when"] = std::move(when);
            }
            if(field.UnlessSet != nullptr)
            {
                json["unless_set"] = field.UnlessSet;
            }
            json["read_only"] = field.ReadOnly;
            if(field.Type == FieldType::ENTITY || field.Type == FieldType::ENTITIES)
            {
                json["required"] = field.Required;
                json["refers_to"] = field.RequiredComponent != nullptr ? Json(field.RequiredComponent) : Json(nullptr);
            }
            if(field.BodyField != nullptr)
            {
                json["fixes"] = field.BodyField;
            }
            if(field.OmittedAtDefault)
            {
                json["omitted_at_default"] = true;
            }
            if(field.Binding != FieldBinding::NONE)
            {
                json["binding"] = getFieldBindingName(field.Binding);
            }
            return json;
        }

        bool componentList(CommandContext& context)
        {
            Json list = Json::array();
            for(const ComponentInfo& info : getComponentTable())
            {
                Json item = Json::object();
                item["name"] = info.Name;
                item["doc"] = info.Doc;
                item["required"] = info.Required;
                item["singleton"] = info.Singleton;
                Json fields = Json::array();
                for(const FieldInfo& field : info.Fields)
                {
                    fields.push_back(field.Name);
                }
                item["fields"] = std::move(fields);
                list.push_back(std::move(item));
            }
            context.Result()["components"] = std::move(list);
            return true;
        }

        bool componentDescribe(CommandContext& context)
        {
            const std::string name = context.GetString("component");
            const ComponentInfo* info = findComponent(name);
            if(info == nullptr)
            {
                return context.FailParam("component", "there is no component '" + name.substr(0, 64) + "'; component.list names them");
            }
            Json& result = context.Result();
            result["name"] = info->Name;
            result["label"] = info->Label;
            Json groups = Json::array();
            for(const char* group : info->Groups)
            {
                groups.push_back(group);
            }
            result["groups"] = std::move(groups);
            result["doc"] = info->Doc;
            result["required"] = info->Required;
            result["singleton"] = info->Singleton;
            Json fields = Json::array();
            for(const FieldInfo& field : info->Fields)
            {
                fields.push_back(fieldInfoJson(*info, field));
            }
            result["fields"] = std::move(fields);
            return true;
        }

        bool componentAdd(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            if(!context.ResolveEntity("entity", entity) || !findComponentParam(context, info))
            {
                return false;
            }
            if(scene.HasComponent(entity, *info))
            {
                return context.FailAt("component", ErrorCommandFailed, "the entity '" + scene.GetName(entity) + "' already has a " + info->Name + " component");
            }
            SceneEdit edit;
            edit.Kind = EditKind::COMPONENT;
            edit.Entity = scene.GetId(entity);
            edit.Component = info->Name;
            edit.Added = true;
            if(!componentJsonFromParams(context, *info, context.Find("fields"), "fields", edit.Data))
            {
                return false;
            }
            return context.Apply(std::move(edit));
        }

        bool componentRemove(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            if(!context.ResolveEntity("entity", entity) || !findComponentParam(context, info))
            {
                return false;
            }
            if(info->Required)
            {
                return context.FailAt("component", ErrorCommandFailed, std::string("every entity has a ") + info->Name + " component; it cannot be removed");
            }
            const void* instance = scene.GetComponent(entity, *info);
            if(instance == nullptr)
            {
                return context.FailAt("component", ErrorCommandFailed, "the entity '" + scene.GetName(entity) + "' has no " + info->Name + " component");
            }
            SceneEdit edit;
            edit.Kind = EditKind::COMPONENT;
            edit.Entity = scene.GetId(entity);
            edit.Component = info->Name;
            edit.Added = false;
            edit.Data = componentToJson(*info, instance);
            return context.Apply(std::move(edit));
        }

        // The entity, component and instance the parameters "entity" and "component" name.
        bool findInstance(CommandContext& context, Entity& entity, const ComponentInfo*& info, const void*& instance)
        {
            if(!context.ResolveEntity("entity", entity) || !findComponentParam(context, info))
            {
                return false;
            }
            instance = context.GetScene().GetComponent(entity, *info);
            if(instance == nullptr)
            {
                return context.FailAt("component", ErrorCommandFailed, "the entity '" + context.GetScene().GetName(entity) + "' has no " + info->Name + " component");
            }
            return true;
        }

        bool componentGet(CommandContext& context)
        {
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const void* instance = nullptr;
            if(!findInstance(context, entity, info, instance))
            {
                return false;
            }
            context.Result()["fields"] = componentToJson(*info, instance);
            context.Result()["enabled"] = enabledJson(*info, instance, context.GetScene().GetMode());
            return true;
        }

        // --- field ---

        bool fieldGet(CommandContext& context)
        {
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const void* instance = nullptr;
            const FieldInfo* field = nullptr;
            if(!findInstance(context, entity, info, instance) || !findFieldParam(context, *info, field))
            {
                return false;
            }
            context.Result()["value"] = fieldValueToJson(*field, field->Get(instance));
            context.Result()["enabled"] = isFieldEnabled(*info, *field, instance, context.GetScene().GetMode());
            return true;
        }

        bool fieldSet(CommandContext& context)
        {
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const void* instance = nullptr;
            const FieldInfo* field = nullptr;
            FieldValue value;
            if(!findInstance(context, entity, info, instance) || !findFieldParam(context, *info, field) || !fieldValueFromParam(context, *info, *field, *context.Find("value"), "value", value))
            {
                return false;
            }
            const Uuid id = context.GetScene().GetId(entity);
            context.SetMergeTarget(id.ToString() + "." + info->Name + "." + field->Name);
            bool changed = false;
            if(!setField(context, id, *info, *field, instance, std::move(value), changed))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        // One field on every selected entity that has the component: one step of undo for a multi-selection.
        bool selectionSetField(CommandContext& context)
        {
            const ComponentInfo* info = nullptr;
            const FieldInfo* field = nullptr;
            FieldValue value;
            if(!findComponentParam(context, info) || !findFieldParam(context, *info, field))
            {
                return false;
            }
            if(info->Singleton)
            {
                return context.FailParam("component", "the settings are not on an entity: use settings.set");
            }
            if(!fieldValueFromParam(context, *info, *field, *context.Find("value"), "value", value))
            {
                return false;
            }
            const Scene& scene = context.GetScene();
            std::string target = std::string(info->Name) + "." + field->Name;
            std::vector<Uuid> entities;
            for(const Uuid& id : context.GetSession().GetSelection())
            {
                const Entity entity = scene.FindEntity(id);
                if(entity != NullEntity && scene.HasComponent(entity, *info))
                {
                    entities.push_back(id);
                    target += "." + id.ToString();
                }
            }
            if(entities.empty())
            {
                return context.FailAt("component", ErrorCommandFailed, std::string("no selected entity has a ") + info->Name + " component");
            }
            context.SetMergeTarget(std::move(target));
            uint32_t changedCount = 0;
            for(const Uuid& id : entities)
            {
                bool changed = false;
                if(!setField(context, id, *info, *field, scene.GetComponent(scene.FindEntity(id), *info), value, changed))
                {
                    return false;
                }
                changedCount += changed ? 1u : 0u;
            }
            context.Result()["entities"] = static_cast<uint32_t>(entities.size());
            context.Result()["changed"] = changedCount;
            //a selection.* command that was executed: Properties shows the entities' page
            context.GetSession().NoteSelection();
            return true;
        }

        // The start angle of a planar body as one number: the transform's rotation and Body.angle together (the
        // rotation alone is rounded and loses whole turns; the angle alone would leave the picture behind).
        bool bodySetAngle(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const Scene& scene = context.GetScene();
            const ComponentInfo* bodyInfo = findComponent("Body");
            const ComponentInfo* transformInfo = findComponent("Transform");
            const void* body = scene.GetComponent(entity, *bodyInfo);
            if(body == nullptr)
            {
                return context.FailParam("entity", "the entity has no Body component");
            }
            const double angle = context.GetNumber("angle", 0.0);
            if(!std::isfinite(angle) || std::fabs(angle) > 1e9)
            {
                return context.FailParam("angle", "must be a finite number of radians (at most 1e9 in size)");
            }
            //the rotation relative to the parent: the body's angle in the world less the parent's
            double parentAngle = 0.0;
            if(const Entity parent = scene.GetParent(entity); parent != NullEntity)
            {
                const Mat4 world = scene.GetWorldMatrix(parent);
                parentAngle = std::atan2(world[0][1], world[0][0]);
            }
            const double local = angle - parentAngle;
            const Quat rotation(std::cos(0.5 * local), 0.0, 0.0, std::sin(0.5 * local));
            const Uuid id = scene.GetId(entity);
            context.SetMergeTarget(id.ToString());
            bool changedRotation = false;
            bool changedAngle = false;
            bool changedUse = false;
            if(!setField(context, id, *transformInfo, *findField(*transformInfo, "rotation"), scene.GetComponent(entity, *transformInfo), rotation, changedRotation)
               || !setField(context, id, *bodyInfo, *findField(*bodyInfo, "angle"), body, angle, changedAngle) || !setField(context, id, *bodyInfo, *findField(*bodyInfo, "use_angle"), body, true, changedUse))
            {
                return false;
            }
            context.Result()["changed"] = changedRotation || changedAngle || changedUse;
            return true;
        }

        bool fieldReset(CommandContext& context)
        {
            Entity entity = NullEntity;
            const ComponentInfo* info = nullptr;
            const void* instance = nullptr;
            if(!findInstance(context, entity, info, instance))
            {
                return false;
            }
            // the one field, or the list (Properties' "Reset to defaults": every field of a component in one step)
            std::vector<const FieldInfo*> fields;
            const Json* list = context.Find("fields");
            if(list != nullptr && context.Find("field") != nullptr)
            {
                return context.FailParam("fields", "give either field or fields, not both");
            }
            if(list != nullptr)
            {
                if(!list->is_array() || list->empty())
                {
                    return context.FailParam("fields", "expected a list of at least one field name");
                }
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    std::string name;
                    const FieldInfo* field = jsonToString((*list)[i], name) ? findField(*info, name) : nullptr;
                    if(field == nullptr)
                    {
                        return context.FailParam("fields[" + std::to_string(i) + "]", std::string(info->Name) + " has no field '" + name.substr(0, 64) + "'; component.describe lists its fields");
                    }
                    if(field->ReadOnly)
                    {
                        return context.FailParam("fields[" + std::to_string(i) + "]", std::string(info->Name) + "." + field->Name + " cannot be set");
                    }
                    if(std::find(fields.begin(), fields.end(), field) == fields.end())
                    {
                        fields.push_back(field);
                    }
                }
            }
            else
            {
                if(context.Find("field") == nullptr)
                {
                    return context.FailParam("field", "is required (or fields, a list)");
                }
                const FieldInfo* field = nullptr;
                if(!findFieldParam(context, *info, field))
                {
                    return false;
                }
                if(field->ReadOnly)
                {
                    return context.FailParam("field", std::string(info->Name) + "." + field->Name + " cannot be set");
                }
                fields.push_back(field);
            }
            bool changed = false;
            for(const FieldInfo* field : fields)
            {
                bool one = false;
                if(!setField(context, context.GetScene().GetId(entity), *info, *field, context.GetScene().GetComponent(entity, *info), field->Default, one))
                {
                    return false;
                }
                changed = changed || one;
            }
            context.Result()["changed"] = changed;
            if(list == nullptr)
            {
                context.Result()["value"] = fieldValueToJson(*fields.front(), fields.front()->Default);
            }
            else
            {
                Json values = Json::object();
                for(const FieldInfo* field : fields)
                {
                    values[field->Name] = fieldValueToJson(*field, field->Default);
                }
                context.Result()["values"] = std::move(values);
            }
            return true;
        }

        // --- selection ---

        bool selectionGet(CommandContext& context)
        {
            context.Result()["entities"] = selectionJson(context.GetSession());
            return true;
        }

        bool selectionSet(CommandContext& context)
        {
            std::vector<Uuid> ids;
            if(!resolveEntityList(context, ids) || !setSelection(context, std::move(ids)))
            {
                return false;
            }
            context.Result()["entities"] = selectionJson(context.GetSession());
            return true;
        }

        bool selectionAdd(CommandContext& context)
        {
            std::vector<Uuid> ids;
            if(!resolveEntityList(context, ids))
            {
                return false;
            }
            std::vector<Uuid> selection = context.GetSession().GetSelection();
            for(const Uuid& id : ids)
            {
                if(std::find(selection.begin(), selection.end(), id) == selection.end())
                {
                    selection.push_back(id);
                }
            }
            if(!setSelection(context, std::move(selection)))
            {
                return false;
            }
            context.Result()["entities"] = selectionJson(context.GetSession());
            return true;
        }

        bool selectionRemove(CommandContext& context)
        {
            std::vector<Uuid> ids;
            if(!resolveEntityList(context, ids))
            {
                return false;
            }
            std::vector<Uuid> selection = context.GetSession().GetSelection();
            for(const Uuid& id : ids)
            {
                selection.erase(std::remove(selection.begin(), selection.end(), id), selection.end());
            }
            if(!setSelection(context, std::move(selection)))
            {
                return false;
            }
            context.Result()["entities"] = selectionJson(context.GetSession());
            return true;
        }

        bool selectionClear(CommandContext& context)
        {
            if(!setSelection(context, {}))
            {
                return false;
            }
            context.Result()["entities"] = selectionJson(context.GetSession());
            return true;
        }

        // --- settings ---

        bool settingsGet(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const ComponentInfo& info = getSettingsInfo();
            context.Result()["settings"] = componentToJson(info, &scene.GetSettings());
            context.Result()["enabled"] = enabledJson(info, &scene.GetSettings(), scene.GetMode());
            return true;
        }

        bool settingsSet(CommandContext& context)
        {
            const ComponentInfo& info = getSettingsInfo();
            const FieldInfo* field = nullptr;
            FieldValue value;
            if(!findFieldParam(context, info, field) || !fieldValueFromParam(context, info, *field, *context.Find("value"), "value", value))
            {
                return false;
            }
            context.SetMergeTarget(field->Name);
            bool changed = false;
            const PropertyList before = context.GetScene().GetSettings().Parameters;
            if(!setField(context, Uuid(), info, *field, &context.GetScene().GetSettings(), std::move(value), changed))
            {
                return false;
            }
            //a parameter that is gone takes its bindings and the actuators' references with it (one step)
            uint32_t removed = 0;
            if(std::string_view(field->Name) == "parameters" && !dropParameterUses(context, before, context.GetScene().GetSettings().Parameters, removed))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            if(removed > 0)
            {
                context.Result()["unbound"] = removed;
            }
            return true;
        }

        bool settingsApplyUnitPreset(CommandContext& context)
        {
            const ComponentInfo& info = getSettingsInfo();
            const FieldInfo& unitsField = *findField(info, "units");
            FieldValue preset;
            std::string error;
            if(!fieldValueFromJson(unitsField, *context.Find("preset"), preset, error))
            {
                return context.FailParam("preset", error);
            }
            UnitPresetValues values;
            if(!getUnitPresetValues(static_cast<UnitPreset>(std::get<int64_t>(preset)), values))
            {
                return context.FailParam("preset", "'custom' has no values to apply; set the unit fields with settings.set");
            }
            const SimSettings& settings = context.GetScene().GetSettings();
            //gravity keeps its direction (down the Y axis if it has none) and gets the preset's magnitude
            const double length = glm::length(settings.Gravity);
            const Vec3 direction = length > 0.0 && std::isfinite(length) ? settings.Gravity / length : Vec3(0.0, -1.0, 0.0);
            const std::pair<const char*, FieldValue> changes[] = {
                {"units", preset},
                {"length_unit", std::string(values.Length)},
                {"time_unit", std::string(values.Time)},
                {"force_unit", std::string(values.Force)},
                {"gravity", direction * values.G},
            };
            bool any = false;
            for(const auto& [name, value] : changes)
            {
                bool changed = false;
                if(!setField(context, Uuid(), info, *findField(info, name), &settings, value, changed))
                {
                    return false;
                }
                any = any || changed;
            }
            // Scale every Gravity force entity to the new preset's gravitational magnitude in the same undo step,
            // preserving each entity's direction (down the Y axis if its acceleration vector is zero).
            const ComponentInfo* forceInfo = findComponent("Force");
            const FieldInfo* accField = forceInfo != nullptr ? findField(*forceInfo, "acceleration") : nullptr;
            if(forceInfo != nullptr && accField != nullptr)
            {
                const Scene& scene = context.GetScene();
                for(const Entity entity : scene.GetEntitiesInOrder())
                {
                    const ForceComponent* force = scene.TryGet<ForceComponent>(entity);
                    if(force == nullptr || force->Type != ForceType::GRAVITY)
                    {
                        continue;
                    }
                    const double mag = glm::length(force->Acceleration);
                    const Vec3 dir = mag > 0.0 && std::isfinite(mag) ? force->Acceleration / mag : Vec3(0.0, -1.0, 0.0);
                    bool changed = false;
                    if(!setField(context, scene.GetId(entity), *forceInfo, *accField, force, FieldValue(dir * values.G), changed))
                    {
                        return false;
                    }
                    any = any || changed;
                }
            }
            context.Result()["changed"] = any;
            context.Result()["settings"] = componentToJson(info, &settings);
            return true;
        }

        // --- scene ---

        bool sceneValidate(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Json issues = Json::array();
            uint32_t errors = 0;
            uint32_t warnings = 0;
            for(const SceneIssue& issue : validateScene(scene))
            {
                Json item = Json::object();
                const bool isError = issue.Severity == IssueSeverity::ERROR;
                (isError ? errors : warnings)++;
                item["severity"] = isError ? "error" : "warning";
                item["entity"] = idJson(issue.Entity);
                const Entity entity = scene.FindEntity(issue.Entity);
                item["name"] = entity != NullEntity ? Json(scene.GetName(entity)) : Json(nullptr);
                item["component"] = issue.Component;
                item["field"] = issue.Field;
                item["message"] = issue.Message;
                issues.push_back(std::move(item));
            }
            context.Result()["valid"] = errors == 0;
            context.Result()["errors"] = errors;
            context.Result()["warnings"] = warnings;
            context.Result()["issues"] = std::move(issues);
            return true;
        }

        // --- expression ---

        bool expressionEvaluate(CommandContext& context)
        {
            std::vector<ExpressionParameter> parameters = getExpressionParameters(context.GetScene().GetSettings());
            if(const Json* given = context.Find("parameters"))
            {
                for(auto member = given->begin(); member != given->end(); ++member)
                {
                    double number = 0.0;
                    if(!jsonToDouble(member.value(), number))
                    {
                        return context.FailParam("parameters." + member.key().substr(0, 64), "expected a number");
                    }
                    //a given parameter replaces the scene's parameter of that name
                    parameters.erase(std::remove_if(parameters.begin(), parameters.end(), [&](const ExpressionParameter& parameter)
                                                    {
                                                        return parameter.Name == member.key();
                                                    }),
                                     parameters.end());
                    parameters.push_back({member.key(), number});
                }
            }
            ExpressionError error;
            const std::optional<Expression> expression = Expression::Parse(context.GetString("expression"), parameters, error);
            if(!expression)
            {
                return context.FailParam("expression", "position " + std::to_string(error.Position) + ": " + error.Message);
            }
            const ExpressionValue value = expression->Evaluate(context.GetNumber("t", 0.0));
            Json& result = context.Result();
            result["value"] = numberOrNull(value.Value);
            result["first"] = numberOrNull(value.First);
            result["second"] = numberOrNull(value.Second);
            result["finite"] = isFinite(value);
            result["depends_on_time"] = expression->DependsOnTime();
            return true;
        }

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        const char* const MergeDoc = "Consecutive executions with the same string on the same field become one step of undo (for a drag).";
    }

    bool applyFieldEdit(CommandContext& context, const Uuid& entity, const ComponentInfo& info, const FieldInfo& field, FieldValue value, bool& changed)
    {
        Scene& scene = context.GetScene();
        const Entity handle = scene.FindEntity(entity);
        const auto apply = [&](const FieldInfo& target, FieldValue after, bool& applied)
        {
            SceneEdit edit;
            edit.Kind = EditKind::FIELD;
            edit.Entity = entity;
            edit.Component = info.Name;
            edit.Field = target.Name;
            edit.Before = target.Get(scene.GetComponent(handle, info));
            edit.After = std::move(after);
            applied = !sameFieldValue(edit.Before, edit.After);
            return !applied || context.Apply(std::move(edit));
        };
        changed = false;
        const Uuid* id = std::get_if<Uuid>(&value);
        const Uuid target = id != nullptr ? *id : Uuid();
        if(!apply(field, std::move(value), changed))
        {
            return false;
        }
        if(field.Type != FieldType::ENTITY)
        {
            return true;
        }
        bool followed = false;
        if(field.BodyField != nullptr)
        {
            //a point that is set decides the body; a point that is cleared leaves the body as it is
            AttachedPoint point;
            if(!target.IsNil() && resolveAttachmentPoint(scene, target, point) == AttachmentStatus::RESOLVED)
            {
                if(!apply(*findField(info, field.BodyField), scene.GetId(point.Body), followed))
                {
                    return false;
                }
            }
        }
        else if(const FieldInfo* pointField = findPointField(info, field.Name))
        {
            //another body: a point on the old one does not go with it
            const Uuid point = std::get<Uuid>(pointField->Get(scene.GetComponent(handle, info)));
            AttachedPoint resolved;
            if(!point.IsNil() && resolveAttachmentPoint(scene, point, resolved) == AttachmentStatus::RESOLVED && scene.GetId(resolved.Body) != target)
            {
                if(!apply(*pointField, Uuid(), followed))
                {
                    return false;
                }
            }
        }
        changed = changed || followed;
        return true;
    }

    void registerSceneCommands(CommandRegistry& registry)
    {
        const Json changedResult = objectSchema({{"changed", booleanSchema("False if the value was that already (then there is no step of undo).")}});
        const Json selectionResult = objectSchema({{"entities", arraySchema(stringSchema("Identifier."), "The selection after the command, in selection order.")}});
        const Json noResult = objectSchema({});

        registry.Register({"entity.create",
                           "Creates an entity. Every entity has the components Name, Hierarchy and Transform; more can be given with their field values.",
                           objectSchema({{"name", stringSchema("Name of the entity. Default \"Entity\"."), false},
                                         {"id", stringSchema("Identifier to give the entity (for scripts that refer to it later). Default: a new random one."), false},
                                         {"parent", entityOrNullSchema("Parent entity; null or absent for a root."), false},
                                         {"index", integerSchema("Position among the siblings; absent or negative: after the last."), false},
                                         {"components", mapSchema("Components to add, as {\"<Component>\": {\"<field>\": value, ...}}. Fields that are not given have their defaults."), false},
                                         {"select", booleanSchema("Make the new entity the selection, in the same step of undo."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the new entity.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"name": "flywheel", "parent": "crank", "components": {"Body": {"mass": 2.5}, "Transform": {"position": [0.1, 0.0, 0.0]}}})"),
                           entityCreate});
        registry.Register({"point.add",
                           "Adds an attachment point to a body: a new child entity of the body's entity with a Transform at the point's place and an AttachmentPoint with its axis. Joints, spring-dampers and points of interest attach to it through their point fields (node.link, field.set), which then give their points in place of the typed vectors.",
                           objectSchema({{"body", entitySchema("The body's entity.")},
                                         {"name", stringSchema("Name of the point (its label on the body's node). Default \"point\"."), false},
                                         {"position", arraySchema(numberSchema("A coordinate."), "The point's position in the body's coordinates (its transform relative to the body): [x, y, z]. Default [0, 0, 0]."), false},
                                         {"axis", arraySchema(numberSchema("A coordinate."), "The axis a joint attached here gets, in the point's frame: [x, y, z], used with its length. Default [0, 0, 1]."), false},
                                         {"select", booleanSchema("Make the new point the selection, in the same step of undo."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the new point's entity.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"body": "rod", "name": "rod_end", "position": [0.15, 0.0, 0.0], "axis": [0.0, 0.0, 1.0]})"),
                           pointAdd});
        registry.Register({"entity.destroy",
                           "Destroys an entity and all its descendants (with entities: several, in the same step of undo). References to them from other entities stay and are reported by scene.validate; undo brings the entities back and the references are whole again. A folded source (a source block the diagram draws in its entity's signal port) that a destroyed block read is destroyed too, in the same step, when no other block input (a scope's, an actuator's) and no plot curve names it any more; a source drawn as a node of its own stays, and scripts are not read.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"entities", arraySchema(entitySchema("An entity."), "More entities destroyed in the same step, each with its descendants; one given twice or below another given one counts once."), false}}),
                           objectSchema({{"destroyed", integerSchema("Number of entities destroyed (those given and their descendants).")}, {"removed", arraySchema(stringSchema("A source block's identifier."), "The folded sources destroyed because no block reads them any more; only when there are some."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "rod"})"),
                           entityDestroy});
        registry.Register({"entity.duplicate",
                           "Copies an entity and its descendants. The copy is the next sibling of the original and its name gets the suffix \" copy\". References between the copied entities point to the copies.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"select", booleanSchema("Make the copy the selection, in the same step of undo."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the copy.")}, {"ids", arraySchema(stringSchema("Identifier."), "Identifiers of the copy and its descendants, depth first.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank"})"),
                           entityDuplicate});
        registry.Register({"entity.rename",
                           "Sets the name of an entity.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"name", stringSchema("The new name.")}}),
                           changedResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "rod", "name": "connecting rod"})"),
                           entityRename});
        registry.Register({"entity.list",
                           "Lists all entities in scene order (depth first), which is also the order of the model file and of the simulation model.",
                           objectSchema({}),
                           objectSchema({{"entities", arraySchema(objectSchema({{"id", stringSchema("Identifier.")},
                                                                                {"name", stringSchema("Name.")},
                                                                                {"parent", entityOrNullSchema("Identifier of the parent, or null.")},
                                                                                {"components", arraySchema(stringSchema("Component name."), "The components besides Name, Hierarchy and Transform.")}}),
                                                                  "The entities.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           entityList});
        registry.Register({"entity.get",
                           "Returns an entity with all its components and field values.",
                           objectSchema({{"entity", entitySchema("The entity.")}}),
                           objectSchema({{"id", stringSchema("Identifier.")},
                                         {"name", stringSchema("Name.")},
                                         {"parent", entityOrNullSchema("Identifier of the parent, or null.")},
                                         {"index", integerSchema("Position among the siblings.")},
                                         {"children", arraySchema(stringSchema("Identifier."), "The children in order.")},
                                         {"components", mapSchema("{\"<Component>\": {\"<field>\": value, ...}} as in a model file.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "crank"})"),
                           entityGet});
        registry.Register({"entity.find",
                           "Returns the identifiers of all entities with a name, in scene order.",
                           objectSchema({{"name", stringSchema("The name, compared exactly.")}}),
                           objectSchema({{"ids", arraySchema(stringSchema("Identifier."), "The entities with that name.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"name": "slider"})"),
                           entityFind});

        const Json moveResult = objectSchema({{"index", integerSchema("Position among the siblings after the command.")}});
        registry.Register({"hierarchy.reparent",
                           "Moves an entity with its descendants under another parent, or makes it a root. Local transforms are kept, so the world transform changes with the new parent. Fails if the parent is the entity or one of its descendants.",
                           objectSchema({{"entity", entitySchema("The entity.")},
                                         {"parent", entityOrNullSchema("The new parent; null for a root.")},
                                         {"index", integerSchema("Position among the new siblings; absent or negative: after the last."), false}}),
                           moveResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "rod_midpoint", "parent": "rod"})"),
                           hierarchyReparent});
        registry.Register({"hierarchy.reorder",
                           "Moves an entity to another position among its siblings. Scene order is the order in which the simulation model is built.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"index", integerSchema("The new position, counted without the entity itself; beyond the end: last.")}}),
                           moveResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "slider", "index": 1})"),
                           hierarchyReorder});
        registry.Register({"hierarchy.world_transform",
                           "Returns the world transform of an entity: the product of the local transforms from its root down.",
                           objectSchema({{"entity", entitySchema("The entity.")}}),
                           objectSchema({{"matrix", arraySchema(anySchema("Number."), "The 4x4 matrix, 16 numbers, column by column.")}, {"position", arraySchema(anySchema("Number."), "The world position [x, y, z].")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "rod"})"),
                           hierarchyWorldTransform});

        registry.Register({"component.list",
                           "Lists the component types with their field names. Includes SimSettings, the settings of the scene.",
                           objectSchema({}),
                           objectSchema({{"components", arraySchema(objectSchema({{"name", stringSchema("Component name.")},
                                                                                  {"doc", stringSchema("What it is.")},
                                                                                  {"required", booleanSchema("Every entity has it.")},
                                                                                  {"singleton", booleanSchema("One per scene, not on an entity.")},
                                                                                  {"fields", arraySchema(stringSchema("Field name."), "Its fields.")}}),
                                                                    "The component types.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           componentList});
        registry.Register({"component.describe",
                           "Describes a component type: what the user interface calls it and its groups of fields, and every field with its label and group, its type, unit kind, default, range, enumeration values, the model kinds in which it is used and its documentation.",
                           objectSchema({{"component", stringSchema("Component name.")}}),
                           objectSchema({{"name", stringSchema("Component name.")},
                                         {"label", stringSchema("What the user interface calls it (\"Spring-damper\", \"Sensor\"); files and commands use the name.")},
                                         {"groups", arraySchema(stringSchema("A group's title."), "The titled groups of its fields in the order the Properties panel shows them, after the untitled first group.")},
                                         {"doc", stringSchema("What it is.")},
                                         {"required", booleanSchema("Every entity has it.")},
                                         {"singleton", booleanSchema("One per scene, not on an entity.")},
                                         {"fields", arraySchema(mapSchema("name, label (what the user interface calls the field), group (its group's title, or null for the untitled first group), type, doc, unit, default, modes, read_only; where they apply: min, min_exclusive, max, max_exclusive, max_length, values (each with its name, label and modes), planar, enabled_when, unless_set (the entity field whose value makes this one unused), required, refers_to, fixes (a point field: the body field it sets), omitted_at_default (left out of model files while it holds its default), binding (start or run: the field can be bound to a parameter, docs/components.md)."), "The fields.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"component": "Joint"})"),
                           componentDescribe});
        registry.Register({"component.add",
                           "Adds a component to an entity, with default values or the given field values. Fails if the entity has one already.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"component", stringSchema("Component name.")}, {"fields", mapSchema("Field values as {\"<field>\": value}."), false}}),
                           noResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "slider", "component": "Collider", "fields": {"shape": "box", "size": [0.05, 0.03, 0.03]}})"),
                           componentAdd});
        registry.Register({"component.remove",
                           "Removes a component from an entity. Name, Hierarchy and Transform cannot be removed.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"component", stringSchema("Component name.")}}),
                           noResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "return_spring", "component": "SpringDamper"})"),
                           componentRemove});
        registry.Register({"component.get",
                           "Returns the field values of one component of an entity, and which of the fields mean something in the scene's model kind.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"component", stringSchema("Component name.")}}),
                           objectSchema({{"fields", mapSchema("{\"<field>\": value}.")}, {"enabled", mapSchema("{\"<field>\": true or false}.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "crank", "component": "Body"})"),
                           componentGet});

        registry.Register({"field.get",
                           "Returns the value of one field.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"component", stringSchema("Component name.")}, {"field", stringSchema("Field name.")}}),
                           objectSchema({{"value", anySchema("The value in the field's JSON form.")}, {"enabled", booleanSchema("Whether the field means something in the scene's model kind.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "crank", "component": "Transform", "field": "position"})"),
                           fieldGet});
        registry.Register({"field.set",
                           "Sets one field. The value has the field's JSON form (component.describe); a reference to an entity may be given by name; numbers must be inside the field's range and an expression must parse.",
                           objectSchema({{"entity", entitySchema("The entity.")},
                                         {"component", stringSchema("Component name.")},
                                         {"field", stringSchema("Field name.")},
                                         {"value", anySchema("The new value.")},
                                         {"merge", stringSchema(MergeDoc), false}}),
                           changedResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank", "component": "Body", "field": "mass", "value": 1.25})"),
                           fieldSet});
        registry.Register({"selection.set_field",
                           "Sets one field on every selected entity that has the component, as one step of undo: what the inspector does for a multi-selection. Fails if no selected entity has the component.",
                           objectSchema({{"component", stringSchema("Component name.")}, {"field", stringSchema("Field name.")}, {"value", anySchema("The new value, in the field's JSON form.")}, {"merge", stringSchema(MergeDoc), false}}),
                           objectSchema({{"entities", integerSchema("Number of selected entities that have the component.")}, {"changed", integerSchema("Number of them whose value changed.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"component": "Body", "field": "mass", "value": 3.5})"),
                           selectionSetField});
        registry.Register({"body.set_angle",
                           "Sets the start angle of a planar body as one number: the entity's rotation becomes the rotation by that angle about Z (relative to its parent), Body.angle the angle itself and Body.use_angle true, in one step of undo. The angle may be more than a turn, and reaches the simulation exactly.",
                           objectSchema({{"entity", entitySchema("An entity with a Body.")}, {"angle", numberSchema("The body's angle about Z in the world, in radians.")}, {"merge", stringSchema(MergeDoc), false}}),
                           changedResult,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank", "angle": 7.5})"),
                           bodySetAngle});
        registry.Register({"field.reset",
                           "Sets one field back to its default value, or several fields of one component in one step of undo (fields: what Properties' \"Reset to defaults\" does with every field of a component).",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"component", stringSchema("Component name.")}, {"field", stringSchema("Field name (or fields)."), false}, {"fields", arraySchema(stringSchema("Field name."), "Several fields of the component, reset together (instead of field)."), false}}),
                           objectSchema({{"changed", booleanSchema("False if every field had its default already.")}, {"value", anySchema("With field: the default value."), false}, {"values", mapSchema("With fields: {\"<field>\": default}."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "return_spring", "component": "SpringDamper", "field": "stiffness"})"),
                           fieldReset});

        const Json entityList = objectSchema({{"entities", arraySchema(entitySchema("An entity."), "The entities.")}});
        registry.Register({"selection.get", "Returns the selected entities in the order they were selected.", objectSchema({}), selectionResult, CommandEffect::READ_ONLY, example("{}"), selectionGet});
        registry.Register({"selection.set", "Selects exactly the given entities.", entityList, selectionResult, CommandEffect::UNDOABLE, example(R"({"entities": ["crank", "rod"]})"), selectionSet});
        registry.Register({"selection.add", "Adds entities to the selection.", entityList, selectionResult, CommandEffect::UNDOABLE, example(R"({"entities": ["slider"]})"), selectionAdd});
        registry.Register({"selection.remove", "Removes entities from the selection.", entityList, selectionResult, CommandEffect::UNDOABLE, example(R"({"entities": ["ground"]})"), selectionRemove});
        registry.Register({"selection.clear", "Empties the selection.", objectSchema({}), selectionResult, CommandEffect::UNDOABLE, example("{}"), selectionClear});

        registry.Register({"settings.get",
                           "Returns the simulation settings of the scene (the SimSettings component), and which of them mean something in the model kind they select.",
                           objectSchema({}),
                           objectSchema({{"settings", mapSchema("{\"<field>\": value}.")}, {"enabled", mapSchema("{\"<field>\": true or false}.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           settingsGet});
        registry.Register({"settings.set",
                           "Sets one simulation setting (a field of SimSettings; component.describe lists them). A list of parameters without a name it had removes the bindings to that parameter and empties the parameter of the actuators that set it, in the same step of undo (settings.rename_parameter renames one and carries the name).",
                           objectSchema({{"field", stringSchema("Field name.")}, {"value", anySchema("The new value.")}, {"merge", stringSchema(MergeDoc), false}}),
                           objectSchema({{"changed", booleanSchema("False if the setting had the value already.")}, {"unbound", integerSchema("Bindings and actuators that named a parameter the list no longer has; present when there were some."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"field": "end_time", "value": 5.0})"),
                           settingsSet});
        registry.Register({"settings.apply_unit_preset",
                           "Sets the unit names and the magnitude of gravity from a preset: ips (in, lb, 386), fps (ft, lb, 32.174), mks (m, N, 9.81), mmgs (mm, N, 9810). Gravity keeps its direction (down the Y axis if it was zero). Values in the scene are not converted.",
                           objectSchema({{"preset", enumSchema({"ips", "fps", "mks", "mmgs"}, "The preset.")}}),
                           objectSchema({{"changed", booleanSchema("False if the settings had these values already.")}, {"settings", mapSchema("The settings after the command.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"preset": "mmgs"})"),
                           settingsApplyUnitPreset});

        registry.Register({"scene.validate",
                           "Checks the scene: values against their ranges, references (set, existing, to an entity with the needed component), enumeration values against the model kind, expressions. A scene with errors cannot be simulated as it is.",
                           objectSchema({}),
                           objectSchema({{"valid", booleanSchema("True if there is no error (warnings allowed).")},
                                         {"errors", integerSchema("Number of errors.")},
                                         {"warnings", integerSchema("Number of warnings.")},
                                         {"issues", arraySchema(objectSchema({{"severity", enumSchema({"error", "warning"}, "Kind of issue.")},
                                                                              {"entity", entityOrNullSchema("Identifier of the entity, or null for the settings.")},
                                                                              {"name", anySchema("Name of the entity, or null.")},
                                                                              {"component", stringSchema("Component name.")},
                                                                              {"field", stringSchema("Field name; empty if the issue is with the component.")},
                                                                              {"message", stringSchema("What is wrong.")}}),
                                                                "The issues in scene order, at most 1000.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           sceneValidate});

        registry.Register({"expression.evaluate",
                           "Parses an expression of t and evaluates it with its first and second derivative, with the parameters of the scene's settings and any given here. For trying out a driver's expression.",
                           objectSchema({{"expression", stringSchema("The expression, for example \"A*sin(2*pi*t)\".")},
                                         {"t", numberSchema("The time. Default 0."), false},
                                         {"parameters", mapSchema("Parameters as {\"<name>\": number}; they replace scene parameters of the same name."), false}}),
                           objectSchema({{"value", anySchema("f(t), or null if it is not finite.")},
                                         {"first", anySchema("f'(t), or null.")},
                                         {"second", anySchema("f''(t), or null.")},
                                         {"finite", booleanSchema("True if all three are finite numbers.")},
                                         {"depends_on_time", booleanSchema("False if t does not occur in the expression.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"json({"expression": "omega*t + 0.5*sin(3*t)", "t": 0.25, "parameters": {"omega": 2.0}})json"),
                           expressionEvaluate});
    }
}
