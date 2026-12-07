#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>

#include "commandsets.h"
#include "mse/editor/agentdocs.h"
#include "mse/analysis/signals.h"
#include "mse/editor/framehost.h"
#include "mse/scene/blockwidths.h"
#include "mse/scene/gravity.h"
#include "mse/scene/reflection.h"

// The commands written for agents: a model's worth of context in one answer (agent.describe_scene), the command
// index without two hundred schemas (agent.describe_commands), the numbers that judge a run without a plot
// (agent.describe_results), events by polling (events.poll) and a bounded wait for a run (sim.wait). All but
// sim.wait are read-only; none is a second way to change anything: what they report is what the other commands
// report, gathered and bounded.
namespace mse::editor
{
    namespace
    {
        // Entries of one list of agent.describe_scene by default and at most. Beyond the limit a list is cut in
        // scene order; "counts" always has the totals and "truncated" names the lists that were cut.
        constexpr int64_t DefaultSceneItems = 50;
        constexpr int64_t MaxSceneItems = 1000;
        // Issues of the validation that agent.describe_scene repeats (sim.validate has all).
        constexpr uint32_t MaxSceneIssues = 20;
        // Signals of agent.describe_results by default and at most.
        constexpr int64_t DefaultResultSignals = 100;
        constexpr int64_t MaxResultSignals = 2000;
        // Contact events agent.describe_results lists (physics.events has all).
        constexpr int64_t MaxResultEvents = 20;
        // events.poll: events per request by default and at most.
        constexpr int64_t DefaultPollEvents = 100;
        constexpr int64_t MaxPollEvents = 1000;
        // sim.wait: the longest wait, the default, and the most frames it lets pass (60 s of frames at 60 Hz).
        constexpr double MaxWaitSeconds = 60.0;
        constexpr double DefaultWaitSeconds = 10.0;
        constexpr uint32_t MaxWaitFrames = 3600;

        Json parsed(const char* text)
        {
            std::string error;
            std::optional<Json> value = parseJson(text, error);
            return value.has_value() ? std::move(*value) : Json::object();
        }

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        // A number as an agent reads it in text: up to 6 significant digits.
        std::string shortNumber(double value)
        {
            if(!std::isfinite(value))
            {
                return "null";
            }
            char buffer[32];
            std::snprintf(buffer, sizeof(buffer), "%.6g", value);
            return buffer;
        }

        std::string shortValue(const Json& value)
        {
            double number = 0.0;
            if(value.is_number() && jsonToDouble(value, number))
            {
                return shortNumber(number);
            }
            if(value.is_array())
            {
                std::string text = "(";
                for(const Json& element : value)
                {
                    text += (text.size() > 1 ? ", " : "") + shortValue(element);
                }
                return text + ")";
            }
            std::string text;
            if(jsonToString(value, text))
            {
                return text;
            }
            formatJson(value, JsonStyle::COMPACT, text);
            return text;
        }

        // The name of the entity an identifier refers to, if exactly one entity has that name; otherwise the
        // identifier (it is then what commands take). null for no reference.
        Json referenceName(const Scene& scene, const Uuid& id)
        {
            if(id.IsNil())
            {
                return nullptr;
            }
            const Entity entity = scene.FindEntity(id);
            if(entity == NullEntity)
            {
                return "missing:" + id.ToString();
            }
            const std::string& name = scene.GetName(entity);
            return scene.FindEntitiesByName(name).size() == 1 ? Json(name) : Json(id.ToString());
        }

        // One component of an entity as the summary shows it: the fields that mean something in the scene's kind
        // of model, references by name.
        Json describeComponent(const Scene& scene, const ComponentInfo& info, const void* instance)
        {
            const Json all = componentToJson(info, instance);
            Json described = Json::object();
            for(const FieldInfo& field : info.Fields)
            {
                const Json* value = jsonFind(all, field.Name);
                if(value == nullptr || field.Hidden || !isFieldEnabled(info, field, instance, scene.GetMode()))
                {
                    continue;
                }
                std::string text;
                if(field.Type == FieldType::ENTITY && jsonToString(*value, text))
                {
                    const std::optional<Uuid> id = Uuid::Parse(text);
                    described[field.Name] = id.has_value() ? referenceName(scene, *id) : Json(nullptr);
                }
                else if(field.Type == FieldType::ENTITIES && value->is_array())
                {
                    //each element by name, as a single reference
                    Json names = Json::array();
                    for(const Json& element : *value)
                    {
                        const std::optional<Uuid> id = jsonToString(element, text) ? Uuid::Parse(text) : std::nullopt;
                        names.push_back(id.has_value() ? referenceName(scene, *id) : Json(nullptr));
                    }
                    described[field.Name] = std::move(names);
                }
                else
                {
                    described[field.Name] = *value;
                }
            }
            return described;
        }

        struct SceneList
        {
            // Name of the component, the list's name in the summary, and its heading in the text.
            const char* Component;
            const char* List;
        };

        // The model's components, in the order of the summary.
        constexpr SceneList SceneLists[] = {{"Body", "bodies"}, {"Joint", "joints"}, {"Driver", "drivers"}, {"SpringDamper", "spring_dampers"}, {"Force", "forces"}, {"PointOfInterest", "points"}, {"Collider", "colliders"}, {"Script", "scripts"}, {"Block", "blocks"}};

        // One line of text for an entry of a list.
        std::string describeLine(const std::string& list, const Json& entry, bool planar)
        {
            const auto get = [&entry](const char* name)
            {
                const Json* value = jsonFind(entry, name);
                return value != nullptr ? shortValue(*value) : std::string("?");
            };
            const auto has = [&entry](const char* name)
            {
                return jsonFind(entry, name) != nullptr;
            };
            std::string line = "  " + get("name") + ": ";
            if(list == "bodies")
            {
                bool ground = false;
                const Json* groundMember = jsonFind(entry, "ground");
                if(groundMember != nullptr && jsonToBool(*groundMember, ground) && ground)
                {
                    return line + "the ground, at " + get("position");
                }
                const Json* inertia = jsonFind(entry, "inertia");
                //a planar body turns about Z only
                line += "mass " + get("mass") + (planar && inertia != nullptr && inertia->is_array() && inertia->size() == 3 ? ", inertia about Z " + shortValue((*inertia)[2]) : ", inertia " + get("inertia")) + ", at " + get("position") + (has("angle") ? ", angle " + get("angle") + " rad" : ", rotation (w, x, y, z) " + get("rotation"));
                for(const char* extra : {"linear_velocity", "angular_velocity", "force", "torque"})
                {
                    const Json* value = jsonFind(entry, extra);
                    if(value != nullptr && value->is_array() && std::any_of(value->begin(), value->end(), [](const Json& element)
                                                                            {
                                                                                return element != Json(0.0) && element != Json(0);
                                                                            }))
                    {
                        line += std::string(", ") + extra + " " + shortValue(*value);
                    }
                }
                bool gravity = true;
                const Json* gravityMember = jsonFind(entry, "gravity");
                if(gravityMember != nullptr && jsonToBool(*gravityMember, gravity) && !gravity)
                {
                    line += ", no gravity";
                }
                return line;
            }
            if(list == "joints")
            {
                line += get("type") + " between " + get("body_i") + " at " + get("pi") + " and " + get("body_j") + " at " + get("pj");
                if(has("qi"))
                {
                    line += ", axis points qi " + get("qi") + ", qj " + get("qj");
                }
                if(has("length"))
                {
                    line += ", length " + get("length");
                }
                return line;
            }
            if(list == "drivers")
            {
                return line + get("body") + "." + get("coordinate") + " = " + get("expression");
            }
            if(list == "spring_dampers")
            {
                return line + get("body_i") + " at " + get("pi") + " to " + get("body_j") + " at " + get("pj") + ", free length " + get("free_length") + ", stiffness " + get("stiffness") + ", damping " + get("damping") + ", actuator force " + get("actuator_force");
            }
            if(list == "forces")
            {
                const std::string type = get("type");
                if(type == "gravity")
                {
                    return line + "gravity, acceleration " + get("acceleration");
                }
                if(type == "drag")
                {
                    return line + "drag on " + get("body_i") + ", linear " + get("linear_drag") + ", quadratic " + get("quadratic_drag");
                }
                return line + type + " on " + get("body_i") + (has("body_j") ? " to " + get("body_j") : "");
            }
            if(list == "points")
            {
                return line + "on " + get("body") + " at " + get("position");
            }
            if(list == "colliders")
            {
                return line + get("shape") + " size " + get("size") + " offset " + get("offset") + ", response " + get("response");
            }
            if(list == "blocks")
            {
                //the kind, and what it reads: its inputs by name (with the element an input takes), or a source's
                //signal; the width of a vector
                line += get("kind");
                int64_t width = 0;
                const Json* widthMember = jsonFind(entry, "width");
                const std::string values = widthMember != nullptr && jsonToInt(*widthMember, width) && width > 1 ? " (" + std::to_string(width) + " values)" : "";
                if(has("source"))
                {
                    return line + " of " + get("source") + "." + get("quantity") + values;
                }
                const Json* inputs = jsonFind(entry, "inputs");
                const Json* elements = jsonFind(entry, "elements");
                if(inputs != nullptr && inputs->is_array() && elements != nullptr && elements->is_object())
                {
                    std::string text = "(";
                    for(uint64_t k = 0; k < inputs->size(); ++k)
                    {
                        const Json* element = jsonFind(*elements, "u" + std::to_string(k + 1));
                        text += (k > 0 ? ", " : "") + shortValue((*inputs)[k]) + (element != nullptr ? "[" + shortValue(*element) + "]" : "");
                    }
                    return line + " of " + text + ")" + values;
                }
                return (has("inputs") ? line + " of " + get("inputs") : line) + values;
            }
            return line + get("asset");
        }

        bool describeScene(CommandContext& context)
        {
            const std::string format = context.GetString("format", "both");
            const int64_t maxItems = context.GetInteger("max_items", DefaultSceneItems);
            if(maxItems < 1 || maxItems > MaxSceneItems)
            {
                return context.FailParam("max_items", "must be between 1 and " + std::to_string(MaxSceneItems));
            }
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            const bool planar = scene.GetSettings().Dimension == ModelDimension::PLANAR;
            Json summary = Json::object();
            summary["file"] = session.GetPath().empty() ? Json(nullptr) : Json(session.GetPath().string());
            summary["modified"] = session.IsModified();
            summary["settings"] = componentToJson(getSettingsInfo(), &scene.GetSettings());

            Json counts = Json::object();
            Json lists = Json::object();
            Json truncated = Json::array();
            Json other = Json::array();
            uint64_t otherCount = 0;
            for(const SceneList& list : SceneLists)
            {
                counts[list.List] = 0;
                lists[list.List] = Json::array();
            }
            const ComponentInfo* transformInfo = findComponent("Transform");
            const std::vector<Entity> entities = scene.GetEntitiesInOrder();
            //the blocks' widths, given for every block once some block is a vector (so the summary of a scene of
            //scalar blocks is what it was before there were vectors)
            BlockWidths widths;
            bool vectors = false;
            if(!scene.GetRegistry().view<const BlockComponent>().empty())
            {
                std::vector<WidthIssue> widthIssues;
                inferBlockWidths(scene, widths, widthIssues);
                vectors = std::any_of(widths.Widths.begin(), widths.Widths.end(), [](uint32_t width)
                                      {
                                          return isKnownWidth(width) && width > 1;
                                      });
            }
            Json ground = nullptr;
            for(const Entity entity : entities)
            {
                bool model = false;
                for(const SceneList& list : SceneLists)
                {
                    const ComponentInfo* info = findComponent(list.Component);
                    const void* instance = info != nullptr ? scene.GetComponent(entity, *info) : nullptr;
                    if(instance == nullptr)
                    {
                        continue;
                    }
                    model = true;
                    int64_t count = 0;
                    jsonToInt(counts[list.List], count);
                    counts[list.List] = count + 1;
                    const bool isBody = std::string_view(list.Component) == "Body";
                    if(isBody && static_cast<const BodyComponent*>(instance)->Ground && ground.is_null())
                    {
                        ground = scene.GetName(entity);
                    }
                    if(count >= maxItems)
                    {
                        continue;
                    }
                    Json entry = Json::object();
                    entry["name"] = scene.GetName(entity);
                    entry["id"] = scene.GetId(entity).ToString();
                    if(isBody || std::string_view(list.Component) == "Collider")
                    {
                        //where it is: bodies are placed by their entity's transform
                        const TransformComponent* transform = scene.TryGet<TransformComponent>(entity);
                        if(transform != nullptr && transformInfo != nullptr)
                        {
                            const Json placed = componentToJson(*transformInfo, transform);
                            entry["position"] = *jsonFind(placed, "position");
                            if(planar && isBody)
                            {
                                const BodyComponent& body = *static_cast<const BodyComponent*>(instance);
                                entry["angle"] = numberOrNull(body.UseAngle ? body.Angle : 2.0 * std::atan2(transform->Rotation.z, transform->Rotation.w));
                            }
                            else
                            {
                                entry["rotation"] = *jsonFind(placed, "rotation");
                            }
                        }
                    }
                    const Json described = describeComponent(scene, *info, instance);
                    for(auto member = described.begin(); member != described.end(); ++member)
                    {
                        //the planar start angle is shown once, as "angle"
                        if(isBody && (member.key() == "use_angle" || member.key() == "angle"))
                        {
                            continue;
                        }
                        entry[member.key()] = member.value();
                    }
                    if(std::string_view(list.Component) == "Block")
                    {
                        //Block.elements is no field of its own in a user interface: given where it holds something
                        const BlockComponent& block = *static_cast<const BlockComponent*>(instance);
                        if(!block.Elements.empty())
                        {
                            entry["elements"] = *jsonFind(componentToJson(*info, instance), "elements");
                        }
                        if(vectors)
                        {
                            const uint32_t width = widths.WidthOf(scene.GetId(entity));
                            entry["width"] = isKnownWidth(width) ? width : 0;
                        }
                    }
                    lists[list.List].push_back(std::move(entry));
                }
                if(!model)
                {
                    //not part of the model: its name and what it carries
                    ++otherCount;
                    if(other.size() < static_cast<uint64_t>(maxItems))
                    {
                        Json entry = Json::object();
                        entry["name"] = scene.GetName(entity);
                        Json components = Json::array();
                        for(const ComponentInfo& info : getComponentTable())
                        {
                            if(!info.Required && !info.Singleton && scene.HasComponent(entity, info))
                            {
                                components.push_back(info.Name);
                            }
                        }
                        entry["components"] = std::move(components);
                        other.push_back(std::move(entry));
                    }
                }
            }
            Json allCounts = Json::object();
            allCounts["entities"] = entities.size();
            //a scene without signal blocks or force elements has no list of them: its summary stays compact
            const auto listed = [&lists](const SceneList& list)
            {
                return (std::string_view(list.List) != "blocks" && std::string_view(list.List) != "forces") || !lists[list.List].empty();
            };
            for(const SceneList& list : SceneLists)
            {
                if(!listed(list))
                {
                    continue;
                }
                allCounts[list.List] = counts[list.List];
                int64_t count = 0;
                jsonToInt(counts[list.List], count);
                if(count > maxItems)
                {
                    truncated.push_back(list.List);
                }
            }
            allCounts["other"] = otherCount;
            if(otherCount > static_cast<uint64_t>(maxItems))
            {
                truncated.push_back("other");
            }
            summary["counts"] = allCounts;
            summary["ground"] = ground;
            for(const SceneList& list : SceneLists)
            {
                if(listed(list))
                {
                    summary[list.List] = lists[list.List];
                }
            }
            summary["other"] = other;
            summary["truncated"] = truncated;

            //whether it can be simulated, as sim.validate says it
            Json validation = Json::object();
            const CommandOutcome validated = context.GetRegistry().Execute(session, "sim.validate", Json::object());
            if(validated.Status == CommandStatus::OK)
            {
                for(const char* member : {"valid", "errors", "warnings", "degrees_of_freedom", "constraint_equations", "coordinates", "explanation"})
                {
                    if(const Json* value = jsonFind(validated.Result, member))
                    {
                        validation[member] = *value;
                    }
                }
                Json issues = Json::array();
                if(const Json* all = jsonFind(validated.Result, "issues"))
                {
                    for(const Json& issue : *all)
                    {
                        if(issues.size() >= MaxSceneIssues)
                        {
                            break;
                        }
                        Json entry = Json::object();
                        for(const char* member : {"severity", "name", "component", "field", "message"})
                        {
                            if(const Json* value = jsonFind(issue, member))
                            {
                                entry[member] = *value;
                            }
                        }
                        issues.push_back(std::move(entry));
                    }
                }
                validation["issues"] = std::move(issues);
            }
            else
            {
                validation["valid"] = false;
                validation["message"] = validated.Error;
            }
            summary["validation"] = validation;
            const SimRunner& runner = session.GetSimRunner();
            Json run = Json::object();
            run["state"] = std::string(getSimStateName(runner.GetState()));
            run["time"] = runner.GetState() == SimState::IDLE ? Json(nullptr) : numberOrNull(runner.GetTime());
            summary["run"] = run;
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            Json resultsSummary = nullptr;
            if(results != nullptr)
            {
                resultsSummary = Json::object();
                resultsSummary["samples"] = results->GetSampleCount();
                resultsSummary["stale"] = session.AreResultsStale();
                resultsSummary["from_file"] = session.AreResultsFromFile();
            }
            summary["results"] = resultsSummary;

            if(format != "json")
            {
                //the same as text: one line per thing, numbers with six digits
                const Json& settings = summary["settings"];
                const auto setting = [&settings](const char* name)
                {
                    const Json* value = jsonFind(settings, name);
                    return value != nullptr ? shortValue(*value) : std::string("?");
                };
                const GravitySummary gravity = resolveSceneGravity(scene);
                std::string gravityText = setting("gravity");
                if(gravity.FromEntities)
                {
                    const Json eff = Json::array({gravity.Effective.x, gravity.Effective.y, gravity.Effective.z});
                    gravityText = shortValue(eff) + (gravity.EnabledCount == 1 ? " (from Gravity entity)" : " (from " + std::to_string(gravity.EnabledCount) + " Gravity entities)");
                }
                std::string text = "model: " + setting("dimension") + " " + setting("analysis") + ", step " + setting("step_size") + " " + setting("time_unit") + ", end time " + setting("end_time") + ", gravity " + gravityText + ", units " + setting("length_unit") + " "
                                   + setting("force_unit") + " " + setting("time_unit") + (planar ? "; planar: motion in the XY plane, angles about Z, Y up" : "; spatial: Y up, rotations as quaternions (w, x, y, z)") + "\n";
                text += "file: " + (session.GetPath().empty() ? std::string("none") : session.GetPath().string()) + (session.IsModified() ? " (unsaved changes)" : "") + "\n";
                if(const Json* parameters = jsonFind(settings, "parameters"))
                {
                    if(parameters->is_object() && !parameters->empty())
                    {
                        text += "parameters:";
                        for(auto member = parameters->begin(); member != parameters->end(); ++member)
                        {
                            text += " " + member.key() + " = " + shortValue(member.value());
                        }
                        text += "\n";
                    }
                }
                for(const SceneList& list : SceneLists)
                {
                    int64_t count = 0;
                    if(!listed(list))
                    {
                        continue;
                    }
                    jsonToInt(allCounts[list.List], count);
                    if(count == 0)
                    {
                        continue;
                    }
                    const Json& entries = summary[list.List];
                    text += std::string(list.List) + " (" + std::to_string(count) + (static_cast<uint64_t>(count) > entries.size() ? ", the first " + std::to_string(entries.size()) + " listed" : "") + "):\n";
                    for(const Json& entry : entries)
                    {
                        text += describeLine(list.List, entry, planar) + "\n";
                    }
                }
                if(otherCount > 0)
                {
                    text += "other entities (" + std::to_string(otherCount) + (otherCount > other.size() ? ", the first " + std::to_string(other.size()) + " listed" : "") + "):";
                    for(const Json& entry : other)
                    {
                        text += " " + shortValue(*jsonFind(entry, "name"));
                    }
                    text += "\n";
                }
                bool valid = false;
                const Json* validMember = jsonFind(validation, "valid");
                if(validMember != nullptr && jsonToBool(*validMember, valid) && valid)
                {
                    text += "validation: valid";
                    if(const Json* dof = jsonFind(validation, "degrees_of_freedom"))
                    {
                        text += ", " + shortValue(*dof) + " degrees of freedom";
                    }
                    text += "\n";
                }
                else
                {
                    text += "validation: NOT valid\n";
                }
                if(const Json* explanation = jsonFind(validation, "explanation"))
                {
                    std::string words;
                    if(jsonToString(*explanation, words) && !words.empty())
                    {
                        text += "  " + words + "\n";
                    }
                }
                if(const Json* issues = jsonFind(validation, "issues"))
                {
                    for(const Json& issue : *issues)
                    {
                        const auto part = [&issue](const char* name)
                        {
                            const Json* value = jsonFind(issue, name);
                            std::string words;
                            return value != nullptr && jsonToString(*value, words) ? words : std::string();
                        };
                        text += "  " + part("severity") + ": " + (part("name").empty() ? "" : part("name") + ": ") + (part("component").empty() ? "" : part("component") + (part("field").empty() ? "" : "." + part("field")) + ": ") + part("message") + "\n";
                    }
                }
                text += "run: " + std::string(getSimStateName(runner.GetState())) + (runner.GetState() == SimState::IDLE ? "" : " at t = " + shortNumber(runner.GetTime())) + "; results: "
                        + (results == nullptr ? std::string("none") : std::to_string(results->GetSampleCount()) + " samples" + (session.AreResultsStale() ? " (of an older state of the document)" : "")) + "\n";
                context.Result()["text"] = std::move(text);
            }
            if(format != "text")
            {
                context.Result()["summary"] = std::move(summary);
            }
            return true;
        }

        // "entity" of "entity.create".
        std::string groupOf(const std::string& name)
        {
            return name.substr(0, name.find('.'));
        }

        std::string firstSentence(const std::string& doc)
        {
            const uint64_t end = doc.find(". ");
            return end == std::string::npos ? doc : doc.substr(0, end + 1);
        }

        // "name: type" for every parameter, required ones first, optional ones in brackets.
        std::string signature(const Command& command)
        {
            std::string text;
            const Json* properties = jsonFind(command.Params, "properties");
            const Json* required = jsonFind(command.Params, "required");
            if(properties == nullptr)
            {
                return text;
            }
            for(uint32_t pass = 0; pass < 2; ++pass)
            {
                for(auto property = properties->begin(); property != properties->end(); ++property)
                {
                    bool isRequired = false;
                    if(required != nullptr)
                    {
                        for(const Json& key : *required)
                        {
                            isRequired = isRequired || key == Json(property.key());
                        }
                    }
                    if(isRequired != (pass == 0))
                    {
                        continue;
                    }
                    std::string type = "any";
                    if(const Json* typeMember = jsonFind(property.value(), "type"))
                    {
                        if(!jsonToString(*typeMember, type))
                        {
                            type = "string or null";
                        }
                    }
                    if(const Json* values = jsonFind(property.value(), "enum"))
                    {
                        type.clear();
                        for(const Json& value : *values)
                        {
                            type += (type.empty() ? "" : "|") + shortValue(value);
                        }
                    }
                    text += (text.empty() ? "" : ", ") + std::string(isRequired ? "" : "[") + property.key() + ": " + type + (isRequired ? "" : "]");
                }
            }
            return text;
        }

        bool describeCommands(CommandContext& context)
        {
            const std::string format = context.GetString("format", "json");
            const std::string group = context.GetString("group");
            const std::string name = context.GetString("command");
            const CommandRegistry& registry = context.GetRegistry();
            Json& result = context.Result();
            if(!name.empty())
            {
                //one command in full
                const Command* command = registry.Find(name);
                if(command == nullptr)
                {
                    return context.FailParam("command", "there is no command '" + name.substr(0, 64) + "'; without parameters this command lists all");
                }
                Json described = Json::object();
                described["name"] = command->Name;
                described["doc"] = command->Doc;
                described["effect"] = std::string(getCommandEffectName(command->Effect));
                described["signature"] = signature(*command);
                described["params"] = command->Params;
                described["result"] = command->Result;
                described["example"] = command->Example;
                result["command"] = std::move(described);
                return true;
            }
            std::map<std::string, std::vector<const Command*>> groups;
            std::vector<std::string> order;
            for(const Command& command : registry.GetCommands())
            {
                const std::string commandGroup = groupOf(command.Name);
                if(!groups.contains(commandGroup))
                {
                    order.push_back(commandGroup);
                }
                groups[commandGroup].push_back(&command);
            }
            if(!group.empty() && !groups.contains(group))
            {
                std::string names;
                for(const std::string& known : order)
                {
                    names += (names.empty() ? "" : ", ") + known;
                }
                return context.FailParam("group", "there is no group '" + group.substr(0, 64) + "'; the groups are: " + names);
            }
            Json list = Json::array();
            std::string text;
            uint64_t count = 0;
            for(const std::string& commandGroup : order)
            {
                if(!group.empty() && commandGroup != group)
                {
                    continue;
                }
                Json entry = Json::object();
                entry["group"] = commandGroup;
                Json commands = Json::array();
                text += commandGroup + ":\n";
                for(const Command* command : groups[commandGroup])
                {
                    Json described = Json::object();
                    described["name"] = command->Name;
                    described["effect"] = std::string(getCommandEffectName(command->Effect));
                    described["summary"] = firstSentence(command->Doc);
                    if(!group.empty())
                    {
                        //a group on its own also shows what its commands take
                        described["signature"] = signature(*command);
                    }
                    commands.push_back(std::move(described));
                    text += "  " + command->Name + (group.empty() ? "" : "(" + signature(*command) + ")") + " [" + std::string(getCommandEffectName(command->Effect)) + "]: " + firstSentence(command->Doc) + "\n";
                    ++count;
                }
                entry["commands"] = std::move(commands);
                list.push_back(std::move(entry));
            }
            result["count"] = count;
            if(format != "text")
            {
                result["groups"] = std::move(list);
            }
            if(format != "json")
            {
                result["text"] = std::move(text);
            }
            return true;
        }

        struct SeriesStats
        {
            // Samples with a finite value; the others (a sample msim-core could not evaluate) do not count.
            uint32_t Finite = 0;
            double Start = std::numeric_limits<double>::quiet_NaN();
            double End = std::numeric_limits<double>::quiet_NaN();
            double Min = std::numeric_limits<double>::quiet_NaN();
            double Max = std::numeric_limits<double>::quiet_NaN();
            double TimeOfMin = std::numeric_limits<double>::quiet_NaN();
            double TimeOfMax = std::numeric_limits<double>::quiet_NaN();
            double Mean = std::numeric_limits<double>::quiet_NaN();
        };

        SeriesStats computeStats(const std::vector<double>& values, const std::vector<double>& times)
        {
            SeriesStats stats;
            double sum = 0.0;
            for(uint64_t i = 0; i < values.size(); ++i)
            {
                const double value = values[i];
                if(!std::isfinite(value))
                {
                    continue;
                }
                const double time = i < times.size() ? times[i] : std::numeric_limits<double>::quiet_NaN();
                if(stats.Finite == 0)
                {
                    stats.Start = value;
                    stats.Min = value;
                    stats.Max = value;
                    stats.TimeOfMin = time;
                    stats.TimeOfMax = time;
                }
                if(value < stats.Min)
                {
                    stats.Min = value;
                    stats.TimeOfMin = time;
                }
                if(value > stats.Max)
                {
                    stats.Max = value;
                    stats.TimeOfMax = time;
                }
                stats.End = value;
                sum += value;
                stats.Finite++;
            }
            if(stats.Finite > 0)
            {
                stats.Mean = sum / stats.Finite;
            }
            return stats;
        }

        Json statsJson(const SeriesStats& stats)
        {
            Json json = Json::object();
            json["start"] = numberOrNull(stats.Start);
            json["end"] = numberOrNull(stats.End);
            json["min"] = numberOrNull(stats.Min);
            json["max"] = numberOrNull(stats.Max);
            json["t_min"] = numberOrNull(stats.TimeOfMin);
            json["t_max"] = numberOrNull(stats.TimeOfMax);
            json["mean"] = numberOrNull(stats.Mean);
            return json;
        }

        bool describeResults(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            if(results == nullptr)
            {
                return context.FailCode(ErrorNoResults, "there are no results: run a simulation (sim.run) or load a results file (results.load)");
            }
            const int64_t maxSignals = context.GetInteger("max_signals", DefaultResultSignals);
            if(maxSignals < 1 || maxSignals > MaxResultSignals)
            {
                return context.FailParam("max_signals", "must be between 1 and " + std::to_string(MaxResultSignals));
            }
            const std::string format = context.GetString("format", "both");
            const SignalCatalogue catalogue(results);
            const std::vector<double> times = catalogue.GetTimes();
            //the signals asked for, or all in the catalogue's order
            std::vector<const SignalInfo*> chosen;
            if(const Json* names = context.Find("signals"))
            {
                for(uint64_t i = 0; i < names->size(); ++i)
                {
                    std::string name;
                    jsonToString((*names)[i], name);
                    const SignalInfo* signal = catalogue.Find(name);
                    if(signal == nullptr)
                    {
                        return context.FailParam("signals[" + std::to_string(i) + "]", "there is no signal '" + name.substr(0, 96) + "'; analysis.signals lists them");
                    }
                    chosen.push_back(signal);
                }
            }
            else
            {
                const std::string object = context.GetString("object");
                for(const SignalInfo& signal : catalogue.GetSignals())
                {
                    if(object.empty() || signal.Object == object)
                    {
                        chosen.push_back(&signal);
                    }
                }
                if(!object.empty() && chosen.empty())
                {
                    return context.FailParam("object", "the results have no signals of an object '" + object.substr(0, 96) + "'; analysis.signals lists them");
                }
            }
            Json& result = context.Result();
            result["samples"] = results->GetSampleCount();
            result["time_start"] = times.empty() ? Json(nullptr) : numberOrNull(times.front());
            result["time_end"] = times.empty() ? Json(nullptr) : numberOrNull(times.back());
            result["stale"] = session.AreResultsStale();
            result["from_file"] = session.AreResultsFromFile();
            const SimRunner& runner = session.GetSimRunner();
            Json run = Json::object();
            run["state"] = std::string(getSimStateName(runner.GetState()));
            run["failure"] = runner.GetError().empty() ? Json(nullptr) : Json(cutText(runner.GetError(), EventLog::MaxTextBytes));
            result["run"] = run;

            Json signals = Json::array();
            std::string text = "results: " + std::to_string(results->GetSampleCount()) + " samples" + (times.empty() ? "" : " from t = " + shortNumber(times.front()) + " to " + shortNumber(times.back())) + (session.AreResultsStale() ? " (of an older state of the document)" : "")
                               + "; run " + std::string(getSimStateName(runner.GetState())) + (runner.GetError().empty() ? "" : ": " + cutText(runner.GetError(), 300)) + "\n";
            text += "signal [unit]: start -> end, min (at t) .. max (at t)\n";
            for(const SignalInfo* signal : chosen)
            {
                if(signals.size() >= static_cast<uint64_t>(maxSignals))
                {
                    break;
                }
                const SeriesStats stats = computeStats(catalogue.GetValues(*signal), times);
                Json entry = Json::object();
                entry["name"] = signal->Name;
                entry["unit"] = signal->Unit;
                const Json numbers = statsJson(stats);
                for(auto member = numbers.begin(); member != numbers.end(); ++member)
                {
                    entry[member.key()] = member.value();
                }
                entry["finite"] = stats.Finite;
                signals.push_back(std::move(entry));
                text += "  " + signal->Name + (signal->Unit.empty() ? "" : " [" + signal->Unit + "]") + ": " + shortNumber(stats.Start) + " -> " + shortNumber(stats.End) + ", " + shortNumber(stats.Min) + " (" + shortNumber(stats.TimeOfMin) + ") .. " + shortNumber(stats.Max) + " ("
                        + shortNumber(stats.TimeOfMax) + ")\n";
            }
            result["signal_count"] = chosen.size();
            result["truncated"] = chosen.size() > signals.size();
            if(chosen.size() > signals.size())
            {
                text += "  ... " + std::to_string(chosen.size() - signals.size()) + " more signals: ask with \"object\" or \"signals\", or raise \"max_signals\"\n";
            }
            result["signals"] = std::move(signals);

            //energy: what there is, and whether it adds up. The balance is mechanical energy plus what was
            //dissipated minus the work done from outside: constant for an exact solution.
            const EnergySeries energy = computeEnergy(*results);
            Json energyJson = Json::object();
            energyJson["kinetic"] = statsJson(computeStats(energy.Kinetic, times));
            energyJson["potential"] = statsJson(computeStats(energy.Potential, times));
            energyJson["elastic"] = statsJson(computeStats(energy.Elastic, times));
            const SeriesStats mechanical = computeStats(energy.Mechanical, times);
            energyJson["mechanical"] = statsJson(mechanical);
            energyJson["dissipated"] = statsJson(computeStats(energy.Dissipated, times));
            energyJson["external_work"] = statsJson(computeStats(energy.ExternalWork, times));
            double first = std::numeric_limits<double>::quiet_NaN();
            double drift = 0.0;
            double scale = 0.0;
            for(uint64_t i = 0; i < energy.Balance.size(); ++i)
            {
                if(!std::isfinite(energy.Balance[i]))
                {
                    continue;
                }
                if(!std::isfinite(first))
                {
                    first = energy.Balance[i];
                }
                drift = std::max(drift, std::fabs(energy.Balance[i] - first));
                //the size of the energies that are exchanged: the relative drift is against the largest of them
                scale = std::max({scale, std::fabs(energy.Kinetic[i]), std::fabs(energy.Potential[i] - energy.Potential[0]), std::fabs(energy.Elastic[i])});
            }
            energyJson["balance_drift"] = numberOrNull(drift);
            energyJson["exchanged"] = numberOrNull(scale);
            energyJson["relative_drift"] = scale > 0.0 ? numberOrNull(drift / scale) : Json(nullptr);
            result["energy"] = energyJson;
            text += "energy: mechanical " + shortNumber(mechanical.Start) + " -> " + shortNumber(mechanical.End) + " (min " + shortNumber(mechanical.Min) + ", max " + shortNumber(mechanical.Max) + "); balance drift " + shortNumber(drift)
                    + (scale > 0.0 ? ", relative to the largest exchanged energy " + shortNumber(scale) + ": " + shortNumber(drift / scale) : "") + "\n";

            //contact events of the recording, the first few
            Json eventParams = Json::object();
            eventParams["source"] = "recording";
            eventParams["max"] = MaxResultEvents;
            const CommandOutcome events = context.GetRegistry().Execute(session, "physics.events", eventParams);
            if(events.Status == CommandStatus::OK)
            {
                result["contact_events"] = events.Result;
                if(const Json* list = jsonFind(events.Result, "events"))
                {
                    text += "contact events: " + std::to_string(list->size()) + " listed (physics.events has all)\n";
                }
            }
            else
            {
                result["contact_events"] = nullptr;
            }
            if(format == "json")
            {
                return true;
            }
            result["text"] = std::move(text);
            if(format == "text")
            {
                result.erase("signals");
            }
            return true;
        }

        bool readDocument(CommandContext& context)
        {
            const std::string name = context.GetString("name");
            Json& result = context.Result();
            if(name.empty())
            {
                Json documents = Json::array();
                for(const AgentDocument& document : listAgentDocuments())
                {
                    Json entry = Json::object();
                    entry["name"] = document.Name;
                    entry["title"] = document.Title;
                    entry["description"] = document.Description;
                    entry["mime"] = document.MimeType;
                    documents.push_back(std::move(entry));
                }
                result["documents"] = std::move(documents);
                return true;
            }
            for(const AgentDocument& document : listAgentDocuments())
            {
                std::string text;
                if(document.Name == name && readAgentDocument(context.GetRegistry(), name, text))
                {
                    result["name"] = document.Name;
                    result["mime"] = document.MimeType;
                    result["bytes"] = text.size();
                    result["text"] = std::move(text);
                    return true;
                }
            }
            return context.FailParam("name", "there is no document '" + name.substr(0, 96) + "'; without parameters this command lists them");
        }

        bool eventsPoll(CommandContext& context)
        {
            const int64_t after = context.GetInteger("after", 0);
            const int64_t max = context.GetInteger("max", DefaultPollEvents);
            if(after < 0)
            {
                return context.FailParam("after", "must be 0 or the \"next\" of an earlier answer");
            }
            if(max < 1 || max > MaxPollEvents)
            {
                return context.FailParam("max", "must be between 1 and " + std::to_string(MaxPollEvents));
            }
            std::vector<std::string> kinds;
            if(const Json* list = context.Find("kinds"))
            {
                for(const Json& kind : *list)
                {
                    std::string name;
                    jsonToString(kind, name);
                    kinds.push_back(name);
                }
            }
            const EventLog& log = context.GetSession().GetEvents();
            uint64_t last = 0;
            uint64_t dropped = 0;
            const std::vector<EditorEvent> events = log.Read(static_cast<uint64_t>(after), static_cast<uint32_t>(max), kinds, last, dropped);
            Json list = Json::array();
            for(const EditorEvent& event : events)
            {
                Json entry = Json::object();
                entry["seq"] = event.Sequence;
                entry["kind"] = event.Kind;
                for(auto member = event.Data.begin(); member != event.Data.end(); ++member)
                {
                    entry[member.key()] = member.value();
                }
                list.push_back(std::move(entry));
            }
            Json& result = context.Result();
            result["events"] = std::move(list);
            result["next"] = last;
            result["dropped"] = dropped;
            result["latest"] = log.GetNextSequence() - 1;
            result["more"] = last + 1 < log.GetNextSequence();
            return true;
        }

        bool simWait(CommandContext& context)
        {
            const double maxSeconds = context.GetNumber("max_seconds", DefaultWaitSeconds);
            if(!(maxSeconds > 0.0 && maxSeconds <= MaxWaitSeconds))
            {
                return context.FailParam("max_seconds", "must be greater than 0 and at most " + shortNumber(MaxWaitSeconds));
            }
            const int64_t maxSteps = context.GetInteger("max_steps", 100000);
            if(maxSteps < 1 || maxSteps > 1000000)
            {
                return context.FailParam("max_steps", "must be between 1 and 1000000");
            }
            EditorSession& session = context.GetSession();
            const CommandRegistry& registry = context.GetRegistry();
            SimRunner& runner = session.GetSimRunner();
            if(runner.GetState() == SimState::IDLE)
            {
                return context.FailCode(ErrorNoRun, "there is no run to wait for: sim.start begins one (sim.run starts one and runs it)");
            }
            FrameHost* host = session.GetFrameHost();
            const bool frames = host != nullptr && host->DrawsOwnFrames();
            uint32_t passed = 0;
            uint64_t stepsBefore = runner.GetStepCount();
            const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
            bool timedOut = false;
            if(frames)
            {
                //a window: a playing run advances with the frames; a run that stands still is returned as it is
                while(runner.GetState() == SimState::RUNNING)
                {
                    if(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= maxSeconds || passed >= MaxWaitFrames)
                    {
                        timedOut = true;
                        break;
                    }
                    std::string error;
                    if(!host->RunFrames(1, error))
                    {
                        return context.FailCode(ErrorNeedsFrames, error.empty() ? "the frames could not be drawn" : error);
                    }
                    ++passed;
                }
            }
            else if(runner.GetState() == SimState::PAUSED || runner.GetState() == SimState::RUNNING)
            {
                //no window: nothing moves the run but requests, so this one does, as sim.run
                Json params = Json::object();
                params["max_steps"] = maxSteps;
                params["max_seconds"] = maxSeconds;
                const CommandOutcome outcome = registry.Execute(session, "sim.run", params);
                if(outcome.Status != CommandStatus::OK)
                {
                    return context.FailCode(outcome.Code, outcome.Error);
                }
                bool budget = false;
                const Json* reached = jsonFind(outcome.Result, "budget_reached");
                timedOut = reached != nullptr && jsonToBool(*reached, budget) && budget;
            }
            const CommandOutcome status = registry.Execute(session, "sim.status", Json::object());
            if(status.Status != CommandStatus::OK)
            {
                return context.Fail(status.Error);
            }
            context.Result() = status.Result;
            Json& result = context.Result();
            result["finished"] = runner.GetState() == SimState::FINISHED;
            result["timed_out"] = timedOut;
            result["frames"] = passed;
            result["steps_taken"] = runner.GetStepCount() - stepsBefore;
            return true;
        }
    }

    void registerAgentCommands(CommandRegistry& registry)
    {
        const Json formatParam = enumSchema({"json", "text", "both"}, "What to return: the structured summary, the text, or both.");
        registry.Register({"agent.describe_scene",
                           "Describes the model in one answer, for a reader that has to keep it in mind: the settings; the bodies with their mass properties and where they are; the joints with the bodies they connect and their points; drivers, spring-dampers, points of "
                           "interest, colliders, scripts and signal blocks (their inputs by name); the entities that are no part of the model by name; whether the model can be simulated and its degrees of freedom (as sim.validate says); the state of the run and of the results. References are given by "
                           "entity name where the name is unique, otherwise by identifier. Only the fields that mean something in the scene's kind of model are listed. The answer is bounded: every list holds at most max_items entries in scene order, \"counts\" has "
                           "the totals, \"truncated\" names the lists that were cut, and at most 20 validation issues are repeated. The same scene gives the same answer.",
                           objectSchema({{"format", enumSchema({"json", "text", "both"}, "summary, text or both (the default)."), false}, {"max_items", integerSchema("Most entries per list (default 50, at most 1000)."), false}}),
                           objectSchema({{"summary", mapSchema("file, modified, settings, counts, ground, bodies, joints, drivers, spring_dampers, points, colliders, scripts, blocks (only if the scene has signal blocks), other, truncated, validation, run, results."), false},
                                         {"text", stringSchema("The same as lines of text: one line per body, joint and so on."), false}}),
                           CommandEffect::READ_ONLY,
                           parsed(R"({"format": "text"})"),
                           describeScene});
        const Json commandSummary = objectSchema({{"name", stringSchema("Command name.")}, {"effect", stringSchema("read-only, undoable, replaces-document or session.")}, {"summary", stringSchema("The first sentence of its documentation.")}, {"signature", stringSchema("Its parameters; with group."), false}});
        registry.Register({"agent.describe_commands",
                           "Lists the commands compactly, or describes one in full. Without parameters: every command by group with its effect and the first sentence of its documentation (no schemas). With group: the commands of that group, each with its parameters "
                           "as a signature - required ones as \"name: type\", optional ones in brackets. With command: that command's full documentation, the JSON schemas of its parameters and result, and an example.",
                           objectSchema({{"group", stringSchema("A group: the part of a command name before the dot."), false}, {"command", stringSchema("A command name."), false}, {"format", formatParam, false}}),
                           objectSchema({{"count", integerSchema("Number of commands listed."), false},
                                         {"groups", arraySchema(objectSchema({{"group", stringSchema("Group name.")}, {"commands", arraySchema(commandSummary, "Its commands in registration order.")}}), "The groups in registration order."), false},
                                         {"text", stringSchema("The list as text."), false},
                                         {"command", mapSchema("With command: name, doc, effect, signature, params, result, example."), false}}),
                           CommandEffect::READ_ONLY,
                           parsed(R"({"group": "sim"})"),
                           describeCommands});
        const Json statsSchema = mapSchema("start, end, min, max, t_min, t_max, mean.");
        registry.Register({"agent.describe_results",
                           "Describes the results in numbers, enough to judge a run without a plot: for every signal its unit, start and end value, minimum and maximum with their times, and mean; the energies with the drift of the energy balance (mechanical energy "
                           "plus dissipated energy minus external work, constant for an exact solution), absolute and relative to the largest energy that was exchanged; the state of the run with its failure; the first 20 contact events. Values that are not finite "
                           "(a sample msim-core could not evaluate) do not count and are reported as null. Bounded: at most max_signals signals in the catalogue's order, with signal_count and truncated; object or signals choose a part.",
                           objectSchema({{"max_signals", integerSchema("Most signals listed (default 100, at most 2000)."), false},
                                         {"object", stringSchema("Only the signals of this object (an entity's name, \"energy\", ...)."), false},
                                         {"signals", arraySchema(stringSchema("Signal name."), "Only these signals, in this order."), false},
                                         {"format", enumSchema({"json", "text", "both"}, "json: no text; text: the text without the list of signals; both (the default)."), false}}),
                           objectSchema({{"samples", integerSchema("Recorded samples.")},
                                         {"time_start", anySchema("Time of the first sample, or null.")},
                                         {"time_end", anySchema("Time of the last sample, or null.")},
                                         {"stale", booleanSchema("True if the document changed since the run that recorded them started.")},
                                         {"from_file", booleanSchema("True for a loaded results file.")},
                                         {"run", objectSchema({{"state", stringSchema("State of the run.")}, {"failure", anySchema("Why the run failed, or null.")}})},
                                         {"signal_count", integerSchema("Signals chosen, before the bound.")},
                                         {"truncated", booleanSchema("True if not all of them are listed.")},
                                         {"signals", arraySchema(mapSchema("name, unit, start, end, min, max, t_min, t_max, mean, finite (number of samples that count)."), "The signals."), false},
                                         {"energy", objectSchema({{"kinetic", statsSchema}, {"potential", statsSchema}, {"elastic", statsSchema}, {"mechanical", statsSchema}, {"dissipated", statsSchema}, {"external_work", statsSchema}, {"balance_drift", anySchema("Largest absolute change of the energy balance from its first value.")}, {"exchanged", anySchema("The largest of: kinetic energy, change of potential energy, elastic energy.")}, {"relative_drift", anySchema("balance_drift over exchanged, or null if no energy was exchanged.")}})},
                                         {"contact_events", anySchema("The answer of physics.events for the recording with at most 20 events, or null.")},
                                         {"text", stringSchema("The same as lines of text."), false}}),
                           CommandEffect::READ_ONLY,
                           parsed(R"({"object": "slider"})"),
                           describeResults});
        registry.Register({"agent.read_document",
                           "Returns a document the program carries for agents - the generated references of this very program (docs/commands, docs/components, docs/lua-api), the guide for agents (docs/agent-guide), the skill that teaches building and analysing a "
                           "simulation and its worked examples - or lists them when no name is given. docs/commands is large (several hundred kilobytes): agent.describe_commands is the compact way to find a command.",
                           objectSchema({{"name", stringSchema("The document's name, as the list gives it."), false}}),
                           objectSchema({{"documents", arraySchema(objectSchema({{"name", stringSchema("Name.")}, {"title", stringSchema("Title.")}, {"description", stringSchema("What it holds.")}, {"mime", stringSchema("Its media type.")}}), "Without name: the documents."), false},
                                         {"name", stringSchema("With name: the document's name."), false},
                                         {"mime", stringSchema("Its media type."), false},
                                         {"bytes", integerSchema("Its size."), false},
                                         {"text", stringSchema("Its text."), false}}),
                           CommandEffect::READ_ONLY,
                           parsed(R"({"name": "docs/agent-guide"})"),
                           readDocument});
        registry.Register({"events.poll",
                           "Returns what happened since the event number given: log lines (kind log: level, category, message), changes of the run's state (run: state, previous, time, steps, failure), failures of scripts (script_error: source, error_kind, script, entity_name, "
                           "function, file, line, message) and changes of the document (document: path, modified, entities, content_changed, file_changed). The editor keeps the newest 4096 events and sends nothing on its own: a client asks, passes the answer's "
                           "\"next\" as \"after\" the next time, and sees in \"dropped\" how many events it missed because they were older than what is kept. Events are numbered from 1 in the order they happened.",
                           objectSchema({{"after", integerSchema("Return events with a number above this one (default 0: from the oldest kept)."), false},
                                         {"max", integerSchema("Most events returned (default 100, at most 1000)."), false},
                                         {"kinds", arraySchema(enumSchema(getEventKinds(), "A kind of event."), "Only events of these kinds (default: all)."), false}}),
                           objectSchema({{"events", arraySchema(mapSchema("seq, kind and the event's own members."), "The events, oldest first.")},
                                         {"next", integerSchema("The number of the last event looked at: pass it as after.")},
                                         {"dropped", integerSchema("Events above after that are no longer kept.")},
                                         {"latest", integerSchema("The number of the newest event.")},
                                         {"more", booleanSchema("True if events above next exist: ask again.")}}),
                           CommandEffect::READ_ONLY,
                           parsed(R"({"after": 0, "max": 10})"),
                           eventsPoll});
        //the members of sim.status and four of its own
        Json waitResult = registry.Find("sim.status") != nullptr ? registry.Find("sim.status")->Result : objectSchema({});
        waitResult["properties"]["finished"] = booleanSchema("True if the run reached its end time.");
        waitResult["properties"]["timed_out"] = booleanSchema("True if the bound was reached while the run could still go on: send the request again.");
        waitResult["properties"]["frames"] = integerSchema("Frames that passed while waiting (a program with a window).");
        waitResult["properties"]["steps_taken"] = integerSchema("Steps the run took during the request.");
        for(const char* member : {"finished", "timed_out", "frames", "steps_taken"})
        {
            waitResult["required"].push_back(member);
        }
        registry.Register({"sim.wait",
                           "Waits until the run stands still - finished, failed or paused - within a bound, and returns its status. In a program without a window nothing moves a run but requests, so this request moves it, exactly as sim.run does (up to max_steps "
                           "steps and max_seconds of computing; a paused run is run too). In a program with a window a playing run advances with the frames: the request lets frames pass until the run is no longer running or max_seconds have passed (at most 3600 "
                           "frames), and a run that stands still is returned as it is. timed_out says that the bound came first: send the request again. Needs a run (sim.start); it never starts one.",
                           objectSchema({{"max_seconds", numberSchema("Longest wait in seconds (default 10, at most 60)."), false}, {"max_steps", integerSchema("Most steps the request takes itself where it moves the run (default 100000, at most 1000000)."), false}}),
                           waitResult,
                           CommandEffect::SESSION,
                           parsed(R"({"max_seconds": 5})"),
                           simWait});
    }
}
