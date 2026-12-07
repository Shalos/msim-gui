#include "commandsets.h"

#include <algorithm>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/expression.h"
#include "mse/editor/nodegraph.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/components.h"
#include "mse/scene/fieldbinding.h"

// The commands of parameter bindings (field.bind, field.unbind), of the fields a node shows as pins (node.expose)
// and of a parameter's name (settings.rename_parameter, which carries the name into what uses it). A binding is an entry of the entity's Bindings component (mse/scene/fieldbinding.h), an exposed
// field one of its NodeLayout's: each command is one step of undo - the component is added with its first entry and
// removed with its last, so that unbinding or hiding everything gives the document's bytes back.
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

        // The key of the "field" parameter: a bindable field of a component the entity has (`anyComponent`: or a
        // component it no longer has - what hides an exposed field after its component went).
        bool readKey(CommandContext& context, Entity entity, BindingKey& key, std::string& text, bool anyComponent = false)
        {
            text = context.GetString("field");
            std::string error;
            if(!parseBindingKey(text, key, error))
            {
                return context.FailParam("field", error);
            }
            if(!anyComponent && !context.GetScene().HasComponent(entity, *key.Component))
            {
                return context.FailParam("field", "'" + context.GetScene().GetName(entity).substr(0, 64) + "' has no " + key.Component->Name + " component");
            }
            return true;
        }

        // Writes a property list of an entity's component: the component is added if it is missing (with the list),
        // removed if the list becomes empty and `removeEmpty` holds, otherwise its field changes. `changed` says
        // whether anything did.
        bool writeList(CommandContext& context, Entity entity, const ComponentInfo& info, const FieldInfo& field, const PropertyList& list, bool removeEmpty, bool& changed)
        {
            Scene& scene = context.GetScene();
            const void* instance = scene.GetComponent(entity, info);
            changed = false;
            if(instance == nullptr)
            {
                if(list.empty())
                {
                    return true;
                }
                entt::registry registry;
                const entt::entity scratch = registry.create();
                void* fresh = info.Emplace(registry, scratch);
                field.Set(fresh, list);
                SceneEdit edit;
                edit.Kind = EditKind::COMPONENT;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                edit.Added = true;
                edit.Data = componentToJson(info, fresh);
                changed = true;
                return context.Apply(std::move(edit));
            }
            const FieldValue before = field.Get(instance);
            if(sameFieldValue(before, list))
            {
                return true;
            }
            changed = true;
            if(list.empty() && removeEmpty)
            {
                SceneEdit edit;
                edit.Kind = EditKind::COMPONENT;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                edit.Added = false;
                edit.Data = componentToJson(info, instance);
                return context.Apply(std::move(edit));
            }
            SceneEdit edit;
            edit.Kind = EditKind::FIELD;
            edit.Entity = scene.GetId(entity);
            edit.Component = info.Name;
            edit.Field = field.Name;
            edit.Before = before;
            edit.After = list;
            return context.Apply(std::move(edit));
        }

        // The list with the entry `key` set to `value` (in its place if it is there, else at the end), or without it.
        PropertyList withEntry(PropertyList list, const std::string& key, const std::optional<Property>& entry)
        {
            for(uint64_t i = 0; i < list.size(); ++i)
            {
                if(list[i].Name == key)
                {
                    if(entry.has_value())
                    {
                        list[i] = *entry;
                    }
                    else
                    {
                        list.erase(list.begin() + static_cast<int64_t>(i));
                    }
                    return list;
                }
            }
            if(entry.has_value())
            {
                list.push_back(*entry);
            }
            return list;
        }

        bool fieldBind(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            bool changed = false;
            std::string binding;
            if(!bindField(context, entity, context.GetString("field"), context.GetString("parameter"), "field", "parameter", changed, binding))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            context.Result()["binding"] = binding;
            return true;
        }

        bool fieldUnbind(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            bool changed = false;
            if(!unbindField(context, entity, context.GetString("field"), changed))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool nodeExpose(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            Entity entity = NullEntity;
            BindingKey key;
            std::string text;
            const Json* flag = context.Find("exposed");
            bool exposed = true;
            if(flag != nullptr)
            {
                jsonToBool(*flag, exposed);
            }
            //hiding needs no component: an exposed field whose component was removed can still be hidden
            if(!context.ResolveEntity("entity", entity) || !readKey(context, entity, key, text, !exposed))
            {
                return false;
            }
            const ComponentInfo& info = *findComponent("NodeLayout");
            const FieldInfo& field = *findField(info, "exposed");
            const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity);
            const PropertyList before = layout != nullptr ? layout->Exposed : PropertyList();
            const PropertyList after = withEntry(before, text, exposed ? std::optional<Property>(Property{text, true}) : std::nullopt);
            bool changed = false;
            if(layout == nullptr)
            {
                //a component for the exposed fields only: the automatic layout still places the node
                if(!after.empty())
                {
                    NodeLayoutComponent fresh;
                    fresh.Placed = false;
                    fresh.Exposed = after;
                    SceneEdit edit;
                    edit.Kind = EditKind::COMPONENT;
                    edit.Entity = scene.GetId(entity);
                    edit.Component = info.Name;
                    edit.Added = true;
                    edit.Data = componentToJson(info, &fresh);
                    changed = true;
                    if(!context.Apply(std::move(edit)))
                    {
                        return false;
                    }
                }
            }
            //a component that holds shown ports too stays (NodeLayout.ports)
            else if(!writeList(context, entity, info, field, after, !layout->Placed && layout->Ports.empty(), changed))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            return true;
        }
    }

    namespace
    {
        bool isNameStart(char c)
        {
            return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '_';
        }

        bool isDigit(char c)
        {
            return c >= '0' && c <= '9';
        }

        // The text of an expression with every name `from` replaced by `to`, by the tokens of the expression language
        // (mse/core/expression.h): a number is passed over whole (the e of 1e-3 is no name), a name is
        // [A-Za-z_][A-Za-z0-9_]*. `count` is the number of names replaced.
        std::string renameInExpression(std::string_view text, std::string_view from, std::string_view to, uint32_t& count)
        {
            std::string result;
            result.reserve(text.size());
            uint64_t i = 0;
            while(i < text.size())
            {
                const char c = text[i];
                if(isDigit(c) || (c == '.' && i + 1 < text.size() && isDigit(text[i + 1])))
                {
                    uint64_t end = i;
                    while(end < text.size() && (isDigit(text[end]) || text[end] == '.'))
                    {
                        ++end;
                    }
                    if(end < text.size() && (text[end] == 'e' || text[end] == 'E'))
                    {
                        uint64_t exponent = end + 1;
                        if(exponent < text.size() && (text[exponent] == '+' || text[exponent] == '-'))
                        {
                            ++exponent;
                        }
                        if(exponent < text.size() && isDigit(text[exponent]))
                        {
                            end = exponent;
                            while(end < text.size() && isDigit(text[end]))
                            {
                                ++end;
                            }
                        }
                    }
                    result.append(text.substr(i, end - i));
                    i = end;
                }
                else if(isNameStart(c))
                {
                    uint64_t end = i;
                    while(end < text.size() && (isNameStart(text[end]) || isDigit(text[end])))
                    {
                        ++end;
                    }
                    const std::string_view name = text.substr(i, end - i);
                    if(name == from)
                    {
                        result.append(to);
                        ++count;
                    }
                    else
                    {
                        result.append(name);
                    }
                    i = end;
                }
                else
                {
                    result.push_back(c);
                    ++i;
                }
            }
            return result;
        }

        // "u1" ... "u8": the input variables of an expression block (mse/scene/blockrules.h).
        bool isInputName(std::string_view name)
        {
            return name.size() == 2 && name[0] == 'u' && name[1] >= '1' && name[1] <= '0' + static_cast<char>(MaxBlockInputs);
        }

        // A FIELD edit of one field, if the value changes.
        bool writeField(CommandContext& context, const Uuid& entity, const ComponentInfo& info, const FieldInfo& field, const void* instance, FieldValue value, uint32_t& count)
        {
            SceneEdit edit;
            edit.Kind = EditKind::FIELD;
            edit.Entity = entity;
            edit.Component = info.Name;
            edit.Field = field.Name;
            edit.Before = field.Get(instance);
            edit.After = std::move(value);
            if(sameFieldValue(edit.Before, edit.After))
            {
                return true;
            }
            ++count;
            return context.Apply(std::move(edit));
        }

        bool settingsRenameParameter(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            const std::string from = context.GetString("from");
            const std::string to = context.GetString("to");
            const PropertyList& parameters = scene.GetSettings().Parameters;
            const auto named = [&parameters](const std::string& name)
            {
                return std::find_if(parameters.begin(), parameters.end(), [&name](const Property& property)
                                    {
                                        return property.Name == name;
                                    });
            };
            if(named(from) == parameters.end())
            {
                return context.FailParam("from", "the settings have no parameter '" + from.substr(0, 64) + "'");
            }
            if(from == to)
            {
                context.Result()["changed"] = false;
                return true;
            }
            if(named(to) != parameters.end())
            {
                return context.FailParam("to", "the settings have a parameter '" + to.substr(0, 64) + "' already");
            }
            //a name the expressions can use: an identifier that is no constant, function or the variable t
            ExpressionError error;
            const ExpressionParameter probe[] = {{to, 0.0}};
            if(!Expression::Parse("0", probe, error).has_value())
            {
                return context.FailParam("to", "'" + to.substr(0, 64) + "' cannot be a parameter's name: " + error.Message);
            }
            //an expression block's inputs are u1 ... u8: a parameter of such a name would be hidden by an input
            if(isInputName(to))
            {
                return context.FailParam("to", "'" + to + "' is the name of an expression block's input (u1 ... u8): a parameter of that name would be hidden by the input");
            }
            const ComponentInfo& settingsInfo = getSettingsInfo();
            PropertyList renamed = parameters;
            renamed[static_cast<uint64_t>(named(from) - parameters.begin())].Name = to;
            //every value the rename writes must be one its field takes (the name's length, an expression's length), or
            //the saved model could not be opened again: checked before anything changes
            {
                std::string invalid;
                const FieldInfo& list = *findField(settingsInfo, "parameters");
                if(!checkFieldValue(list, renamed, true, invalid))
                {
                    return context.FailParam("to", "the renamed list of parameters is not valid: " + invalid);
                }
                for(const Entity entity : scene.GetEntitiesInOrder())
                {
                    for(const ComponentInfo& info : getComponentTable())
                    {
                        const void* instance = info.Singleton ? nullptr : scene.GetComponent(entity, info);
                        for(uint64_t f = 0; instance != nullptr && f < info.Fields.size(); ++f)
                        {
                            const FieldInfo& field = info.Fields[f];
                            const bool blockExpression = std::string_view(info.Name) == "Block" && std::string_view(field.Name) == "expression";
                            if(field.Type != FieldType::EXPRESSION && !blockExpression)
                            {
                                continue;
                            }
                            uint32_t names = 0;
                            const std::string text = renameInExpression(std::get<std::string>(field.Get(instance)), from, to, names);
                            if(names > 0 && !checkFieldValue(field, text, true, invalid))
                            {
                                return context.FailParam("to", "'" + scene.GetName(entity).substr(0, 64) + "' " + info.Name + "." + field.Name + " renamed would not be valid: " + invalid);
                            }
                        }
                    }
                }
            }
            uint32_t settingsChanged = 0;
            if(!writeField(context, Uuid(), settingsInfo, *findField(settingsInfo, "parameters"), &scene.GetSettings(), renamed, settingsChanged))
            {
                return false;
            }
            //what names it: bindings, parameter blocks and actuators, every expression (a driver's, an expression block's)
            uint32_t bindings = 0;
            uint32_t blocks = 0;
            uint32_t expressions = 0;
            const ComponentInfo& bindingsInfo = *findComponent("Bindings");
            const ComponentInfo& blockInfo = *findComponent("Block");
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                const Uuid id = scene.GetId(entity);
                if(const BindingsComponent* component = scene.TryGet<BindingsComponent>(entity))
                {
                    PropertyList list = component->Fields;
                    for(Property& entry : list)
                    {
                        if(const std::string* value = std::get_if<std::string>(&entry.Value); value != nullptr && *value == from)
                        {
                            entry.Value = to;
                        }
                    }
                    if(!writeField(context, id, bindingsInfo, *findField(bindingsInfo, "fields"), component, list, bindings))
                    {
                        return false;
                    }
                }
                if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity))
                {
                    if((block->Kind == BlockKind::PARAMETER || block->Kind == BlockKind::ACTUATOR) && block->Parameter == from && !writeField(context, id, blockInfo, *findField(blockInfo, "parameter"), block, to, blocks))
                    {
                        return false;
                    }
                    //where `from` is one of the block's inputs (u1 ... u<inputs>) the text means the input, not the parameter
                    uint32_t names = 0;
                    const bool input = isInputName(from) && std::stoul(from.substr(1)) <= block->Inputs.size();
                    const std::string text = input ? block->Expression : renameInExpression(block->Expression, from, to, names);
                    if(block->Kind == BlockKind::EXPRESSION && names > 0 && !writeField(context, id, blockInfo, *findField(blockInfo, "expression"), block, text, expressions))
                    {
                        return false;
                    }
                }
                for(const ComponentInfo& info : getComponentTable())
                {
                    const void* instance = info.Singleton ? nullptr : scene.GetComponent(entity, info);
                    if(instance == nullptr)
                    {
                        continue;
                    }
                    for(const FieldInfo& field : info.Fields)
                    {
                        if(field.Type != FieldType::EXPRESSION)
                        {
                            continue;
                        }
                        uint32_t names = 0;
                        const std::string text = renameInExpression(std::get<std::string>(field.Get(instance)), from, to, names);
                        if(names > 0 && !writeField(context, id, info, field, instance, text, expressions))
                        {
                            return false;
                        }
                    }
                }
            }
            //the place of its node in the node editor
            const Json& data = scene.GetEditorData();
            if(const Json* places = jsonFind(data, ParameterNodesMember); places != nullptr && places->is_object() && jsonFind(*places, from) != nullptr)
            {
                Json after = Json::object();
                for(auto member = places->begin(); member != places->end(); ++member)
                {
                    //a stale place under the new name (a parameter removed earlier) gives way
                    if(member.key() != to)
                    {
                        after[member.key() == from ? to : member.key()] = member.value();
                    }
                }
                uint32_t index = 0;
                for(auto member = data.begin(); member != data.end() && member.key() != ParameterNodesMember; ++member)
                {
                    ++index;
                }
                SceneEdit edit;
                edit.Kind = EditKind::EDITOR_DATA;
                edit.Field = ParameterNodesMember;
                edit.EditorBefore = *places;
                edit.EditorAfter = std::move(after);
                edit.IndexBefore = index;
                edit.IndexAfter = index;
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            //the diagram's groups that hold its node (docs/architecture.md, "Groups")
            if(!keepGroupsAfterParameters(context, from, to))
            {
                return false;
            }
            //Properties' page of the parameter follows it (UI state, no part of the step)
            InspectedItem& inspected = context.GetSession().GetUi().Inspected;
            if(inspected.Kind == InspectedKind::PARAMETER && inspected.Parameter == from)
            {
                inspected.Parameter = to;
            }
            context.Result()["changed"] = true;
            context.Result()["bindings"] = bindings;
            context.Result()["blocks"] = blocks;
            context.Result()["expressions"] = expressions;
            return true;
        }
    }

    bool bindField(CommandContext& context, Entity entity, const std::string& text, const std::string& parameter, std::string_view fieldPath, std::string_view parameterPath, bool& changed, std::string& binding)
    {
        Scene& scene = context.GetScene();
        BindingKey key;
        std::string error;
        if(!parseBindingKey(text, key, error))
        {
            return context.FailParam(fieldPath, error);
        }
        if(!scene.HasComponent(entity, *key.Component))
        {
            return context.FailParam(fieldPath, "'" + scene.GetName(entity).substr(0, 64) + "' has no " + key.Component->Name + " component");
        }
        double value = 0.0;
        if(!findNumberParameter(scene.GetSettings(), parameter, value))
        {
            return context.FailParam(parameterPath, "the settings have no number parameter '" + parameter.substr(0, 64) + "' (settings.set with the field parameters adds one)");
        }
        //the binding must be valid as validation checks it (mse/scene/fieldbinding.h)
        const BindingsComponent* existing = scene.TryGet<BindingsComponent>(entity);
        const PropertyList before = existing != nullptr ? existing->Fields : PropertyList();
        BindingsComponent candidate;
        candidate.Fields = withEntry(before, text, Property{text, parameter});
        for(const BindingIssue& issue : checkBindings(scene, entity, candidate))
        {
            if(issue.Key == text)
            {
                return context.FailParam(issue.Message.find("parameter") != std::string::npos && issue.Message.find("range") != std::string::npos ? parameterPath : fieldPath, issue.Message);
            }
        }
        if(key.Axis < 0 && key.Field->Type == FieldType::VEC3)
        {
            for(int32_t axis = 0; axis < 3; ++axis)
            {
                if(findBinding(candidate, makeBindingKey(*key.Component, *key.Field, axis)) != nullptr)
                {
                    return context.FailParam(fieldPath, text + " is bound by component: field.unbind those first, or bind the components");
                }
            }
        }
        const ComponentInfo& info = *findComponent("Bindings");
        changed = false;
        if(!writeList(context, entity, info, *findField(info, "fields"), candidate.Fields, true, changed))
        {
            return false;
        }
        binding = getFieldBindingName(key.Field->Binding);
        return true;
    }

    bool unbindField(CommandContext& context, Entity entity, const std::string& text, bool& changed)
    {
        const BindingsComponent* existing = context.GetScene().TryGet<BindingsComponent>(entity);
        changed = false;
        //an entry that is no name of a parameter is removed too: it is bound, only wrongly
        bool held = false;
        for(const Property& property : existing != nullptr ? existing->Fields : PropertyList())
        {
            held = held || property.Name == text;
        }
        if(!held)
        {
            return true;
        }
        const ComponentInfo& info = *findComponent("Bindings");
        return writeList(context, entity, info, *findField(info, "fields"), withEntry(existing->Fields, text, std::nullopt), true, changed);
    }

    bool dropParameterUses(CommandContext& context, const PropertyList& before, const PropertyList& after, uint32_t& removed)
    {
        removed = 0;
        std::vector<std::string> gone;
        for(const Property& property : before)
        {
            if(std::none_of(after.begin(), after.end(), [&property](const Property& kept)
                            {
                                return kept.Name == property.Name;
                            }))
            {
                gone.push_back(property.Name);
            }
        }
        if(gone.empty())
        {
            return true;
        }
        const auto isGone = [&gone](const std::string& name)
        {
            return std::find(gone.begin(), gone.end(), name) != gone.end();
        };
        Scene& scene = context.GetScene();
        const ComponentInfo& bindingsInfo = *findComponent("Bindings");
        const FieldInfo& fields = *findField(bindingsInfo, "fields");
        const ComponentInfo& blockInfo = *findComponent("Block");
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            if(const BindingsComponent* component = scene.TryGet<BindingsComponent>(entity))
            {
                PropertyList list = component->Fields;
                const uint64_t count = list.size();
                std::erase_if(list, [&isGone](const Property& entry)
                              {
                                  const std::string* value = std::get_if<std::string>(&entry.Value);
                                  return value != nullptr && isGone(*value);
                              });
                bool changed = false;
                removed += static_cast<uint32_t>(count - list.size());
                if(list.size() != count && !writeList(context, entity, bindingsInfo, fields, list, true, changed))
                {
                    return false;
                }
            }
            if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity); block != nullptr && block->Kind == BlockKind::ACTUATOR && block->TargetQuantity == ActuatorQuantity::PARAMETER && isGone(block->Parameter))
            {
                if(!writeField(context, scene.GetId(entity), blockInfo, *findField(blockInfo, "parameter"), block, std::string(), removed))
                {
                    return false;
                }
            }
        }
        //the places of their nodes in the node editor go too
        const Json& data = scene.GetEditorData();
        if(const Json* places = jsonFind(data, ParameterNodesMember); places != nullptr && places->is_object())
        {
            Json kept = Json::object();
            for(auto member = places->begin(); member != places->end(); ++member)
            {
                if(!isGone(member.key()))
                {
                    kept[member.key()] = member.value();
                }
            }
            if(kept.size() != places->size())
            {
                uint32_t index = 0;
                for(auto member = data.begin(); member != data.end() && member.key() != ParameterNodesMember; ++member)
                {
                    ++index;
                }
                SceneEdit edit;
                edit.Kind = EditKind::EDITOR_DATA;
                edit.Field = ParameterNodesMember;
                edit.EditorBefore = *places;
                edit.EditorAfter = kept.empty() ? Json(nullptr) : std::move(kept);
                edit.IndexBefore = index;
                edit.IndexAfter = index;
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
        }
        //and their places in the diagram's groups (docs/architecture.md, "Groups")
        return keepGroupsAfterParameterRemoval(context);
    }

    void registerBindingCommands(CommandRegistry& registry)
    {
        const Json changed = objectSchema({{"changed", booleanSchema("False if it was so already (then there is no step of undo).")}});
        registry.Register({"field.bind",
                           "Binds a field of an entity to a parameter of the settings: a run gives the field the parameter's value (docs/components.md, the Binding column: a field whose binding is run also follows the parameter when sim.set_parameter changes it during the run; one whose binding is start "
                           "only at the start). The binding is an entry of the entity's Bindings component, which is added with the first; the field keeps its own value in the document, for when it is unbound. A vector field is bound whole (every component gets the value) or by component (\"Body.force.x\"), not both. Refused if the field "
                           "cannot be bound, the entity lacks its component, the parameter is missing or no number, or its value is outside the field's range. One step of undo.",
                           objectSchema({{"entity", entitySchema("The entity.")},
                                         {"field", stringSchema("The field: \"<Component>.<field>\" (\"SpringDamper.stiffness\") or \"<Component>.<field>.<x|y|z>\" for one component of a vector (\"Body.force.x\").")},
                                         {"parameter", stringSchema("The name of a number parameter of SimSettings.parameters.")}}),
                           objectSchema({{"changed", booleanSchema("False if the field was bound to the parameter already.")}, {"binding", enumSchema({"start", "run"}, "When the bound value reaches a run's model.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "return_spring", "field": "SpringDamper.stiffness", "parameter": "omega"})"),
                           fieldBind});
        registry.Register({"field.unbind",
                           "Removes the binding of a field (field.bind): the field has its own value again. The Bindings component goes with its last binding. One step of undo.",
                           objectSchema({{"entity", entitySchema("The entity.")}, {"field", stringSchema("The bound field's key, as field.bind took it.")}}),
                           changed,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank", "field": "Body.mass"})"),
                           fieldUnbind});
        registry.Register({"node.expose",
                           "Shows a field of an entity as an input pin of its node in the node editor (exposed true), or hides it again (false), without binding it: an exposed pin shows the field's value and edits it in place, and a link from a parameter's node to it binds the field (field.bind). A bound field is a pin either way. "
                           "The exposed fields are part of the document (the entity's NodeLayout component: a node that was not placed by hand stays where the automatic layout puts it). Only fields that can be bound can be exposed. One step of undo.",
                           objectSchema({{"entity", entitySchema("The entity.")},
                                         {"field", stringSchema("The field, as field.bind names it.")},
                                         {"exposed", booleanSchema("True (the default): show it; false: hide it."), false}}),
                           changed,
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "return_spring", "field": "SpringDamper.stiffness", "exposed": true})"),
                           nodeExpose});
        registry.Register({"settings.rename_parameter",
                           "Renames a parameter of the settings and everything in the model that names it, as one step of undo: the bindings to it (Bindings), the parameter blocks and actuators that read or set it (Block.parameter), every expression that uses it (a driver's, an expression block's: the name as a token, not inside another name, and not where an expression block's input of that name hides it) and the place of its node in the node editor. Script files are not changed (a script's sim.parameter names stay). Its value and its place in the list stay; a page of Properties that shows the parameter (ui.inspect) follows the new name. Refused if there is no such parameter, or the new name is taken, is no name an expression can use, is an expression block's input name (u1 ... u8), or would make a name or an expression longer than its field takes.",
                           objectSchema({{"from", stringSchema("The parameter's name.")}, {"to", stringSchema("The new name: letters, digits and _, not starting with a digit, no constant (pi, e), function or t.")}}),
                           objectSchema({{"changed", booleanSchema("False if the names are the same.")},
                                         {"bindings", integerSchema("Bindings components that were changed."), false},
                                         {"blocks", integerSchema("Parameter blocks and actuators that were changed."), false},
                                         {"expressions", integerSchema("Expressions that were changed."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"from": "omega", "to": "crank_rate"})"),
                           settingsRenameParameter});
    }
}
