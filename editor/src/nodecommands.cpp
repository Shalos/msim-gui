#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <unordered_set>

#include "ui/modelkinds.h"

#include "mse/editor/diagramgroups.h"
#include "mse/editor/nodegraph.h"
#include "mse/scene/components.h"
#include "mse/scene/fieldbinding.h"
#include "mse/scene/scenefile.h"

// The commands of the node editor (node.*): where nodes stand (document data: the NodeLayout component), the links
// (the reference fields of the components), and the editor's view of the canvas. The panel executes these and
// entity.create / entity.delete; nothing here is specific to a component.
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

        Json viewJson(const NodeEditorView& view)
        {
            Json json = Json::object();
            Json pan = Json::array();
            pan.push_back(view.PanX);
            pan.push_back(view.PanY);
            json["pan"] = std::move(pan);
            json["zoom"] = view.Zoom;
            return json;
        }

        // The ports of a node as node.ports and node.get list them: name, kind, side, row, label and what each is
        // linked to.
        Json portRefJson(const NodeGraph& graph, uint32_t node, int32_t port)
        {
            const GraphNode& other = graph.Nodes[node];
            Json ref = Json::object();
            if(other.Role == NodeRole::GROUP)
            {
                ref["group"] = other.Name;
            }
            else if(!other.Parameter.empty())
            {
                ref["parameter"] = other.Parameter;
            }
            else
            {
                ref["entity"] = other.Id.ToString();
                ref["name"] = other.Name;
            }
            ref["port"] = port >= 0 ? Json(other.Ports[static_cast<uint64_t>(port)].Name) : Json(nullptr);
            return ref;
        }

        // A link into a block's input that names the node `source` (a folded source's consumers start at its owner's
        // port; the source's own "out" stands for them too).
        bool takesFrom(const NodeGraph& graph, const GraphLink& link, uint32_t source)
        {
            if(link.Kind != LinkKind::SIGNAL || link.ToPort < 0 || !graph.Nodes[source].Folded)
            {
                return false;
            }
            const GraphNode& to = graph.Nodes[link.ToNode];
            const int32_t input = to.Ports[static_cast<uint64_t>(link.ToPort)].Input;
            return input >= 0 && to.Inputs[static_cast<uint64_t>(input)].Signal && to.Inputs[static_cast<uint64_t>(input)].Field != "Block.source" && to.Inputs[static_cast<uint64_t>(input)].SourceNode == static_cast<int32_t>(source);
        }

        Json portsJson(const NodeGraph& graph, uint32_t index)
        {
            const GraphNode& node = graph.Nodes[index];
            Json ports = Json::array();
            for(uint32_t p = 0; p < node.Ports.size(); ++p)
            {
                const NodePort& port = node.Ports[p];
                Json item = Json::object();
                item["name"] = port.Name;
                item["kind"] = getPortKindName(port.Kind);
                item["side"] = getPortSideName(port.Side);
                item["row"] = port.Row;
                item["label"] = port.Label;
                const bool valued = port.Kind == PortKind::SIGNAL || port.Kind == PortKind::BLOCK_INPUT || port.Kind == PortKind::BLOCK_OUTPUT;
                item["width"] = valued ? Json(port.Width) : Json(nullptr);
                item["vector_element"] = port.VectorElement > 0 ? Json(port.VectorElement) : Json(nullptr);
                item["enabled"] = port.Enabled;
                Json links = Json::array();
                for(const GraphLink& link : graph.Links)
                {
                    //(a group's boundary links are drawings: the model's links they stand for are listed)
                    if(!link.StandsFor.empty())
                    {
                        continue;
                    }
                    if((link.FromNode == index && link.FromPort == static_cast<int32_t>(p)) || (port.Name == "out" && takesFrom(graph, link, index)))
                    {
                        links.push_back(portRefJson(graph, link.ToNode, link.ToPort));
                    }
                    else if(link.ToNode == index && link.ToPort == static_cast<int32_t>(p))
                    {
                        links.push_back(portRefJson(graph, link.FromNode, link.FromPort));
                    }
                }
                item["links"] = std::move(links);
                ports.push_back(std::move(item));
            }
            return ports;
        }

        bool nodeGet(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodeGraph(scene);
            Json nodes = Json::array();
            Json parameters = Json::array();
            const auto groupOf = [&graph](const GraphNode& node)
            {
                return node.Group >= 0 ? Json(graph.Groups[static_cast<uint64_t>(node.Group)].Name) : Json(nullptr);
            };
            for(uint32_t index = 0; index < graph.Nodes.size(); ++index)
            {
                const GraphNode& node = graph.Nodes[index];
                if(node.Role == NodeRole::GROUP)
                {
                    // a collapsed group's node: listed with its group
                    continue;
                }
                if(!node.Parameter.empty())
                {
                    // a parameter's node, with the field pins its output leads to
                    Json item = Json::object();
                    item["name"] = node.Parameter;
                    item["node"] = std::string(ParameterNodePrefix) + node.Parameter;
                    item["x"] = node.X;
                    item["y"] = node.Y;
                    item["width"] = node.Width;
                    item["height"] = node.Height;
                    item["stored"] = node.Stored;
                    Json links = Json::array();
                    for(const GraphNode& other : graph.Nodes)
                    {
                        for(const NodeInput& input : other.Inputs)
                        {
                            if(!input.Field.empty() && input.Parameter == node.Parameter)
                            {
                                Json link = Json::object();
                                link["entity"] = other.Id.ToString();
                                link["name"] = other.Name;
                                link["field"] = input.Field;
                                links.push_back(std::move(link));
                            }
                        }
                    }
                    item["links"] = std::move(links);
                    item["ports"] = portsJson(graph, index);
                    item["group"] = groupOf(node);
                    item["hidden"] = node.Hidden;
                    parameters.push_back(std::move(item));
                    continue;
                }
                Json item = Json::object();
                item["entity"] = node.Id.ToString();
                item["name"] = node.Name;
                item["kind"] = node.Kind;
                item["x"] = node.X;
                item["y"] = node.Y;
                item["width"] = node.Width;
                item["height"] = node.Height;
                item["stored"] = node.Stored;
                Json inputs = Json::array();
                Json inputPoints = Json::array();
                for(const std::string& name : getInputPinNames(node))
                {
                    inputs.push_back(name);
                }
                Json inputFields = Json::array();
                Json inputLinks = Json::array();
                for(const NodeInput& input : node.Inputs)
                {
                    inputPoints.push_back(input.Entity.IsNil() || input.Signal ? Json(nullptr) : Json(input.Entity.ToString()));
                    //a block's pin: where its value comes from
                    inputLinks.push_back(input.Signal && !input.Entity.IsNil() ? Json(input.Entity.ToString()) : Json(nullptr));
                    if(input.Field.empty() || input.Signal)
                    {
                        inputFields.push_back(nullptr);
                        continue;
                    }
                    Json pin = Json::object();
                    pin["field"] = input.Field;
                    pin["parameter"] = input.Parameter.empty() ? Json(nullptr) : Json(input.Parameter);
                    pin["linked"] = input.SourceNode >= 0;
                    pin["exposed"] = input.Exposed;
                    inputFields.push_back(std::move(pin));
                }
                item["inputs"] = std::move(inputs);
                item["input_points"] = std::move(inputPoints);
                item["input_fields"] = std::move(inputFields);
                item["input_links"] = std::move(inputLinks);
                item["block"] = node.Block.empty() ? Json(nullptr) : Json(node.Block);
                item["output"] = node.HasOutput;
                item["signal_width"] = node.Block.empty() ? Json(nullptr) : Json(isKnownWidth(node.SignalWidth) ? node.SignalWidth : 0);
                item["folded"] = node.Folded;
                item["port"] = node.Folded && node.FoldPort >= 0 ? portRefJson(graph, static_cast<uint32_t>(node.FoldNode), node.FoldPort) : Json(nullptr);
                Json outputs = Json::array();
                for(const NodeOutput& output : node.Outputs)
                {
                    Json pin = Json::object();
                    pin["pin"] = getPinName(output);
                    pin["asks"] = output.Asks;
                    pin["target"] = output.Target.IsNil() ? Json(nullptr) : Json(output.Target.ToString());
                    pin["target_name"] = output.TargetNode >= 0 ? graph.Nodes[static_cast<uint64_t>(output.TargetNode)].Name : std::string();
                    pin["linked"] = output.TargetNode >= 0 && output.Fits;
                    pin["point_pin"] = output.PointField.empty() ? Json(nullptr) : Json(output.Component + "." + output.PointField);
                    pin["point"] = output.Point.IsNil() ? Json(nullptr) : Json(output.Point.ToString());
                    outputs.push_back(std::move(pin));
                }
                item["outputs"] = std::move(outputs);
                item["ports"] = portsJson(graph, index);
                item["group"] = groupOf(node);
                item["hidden"] = node.Hidden;
                nodes.push_back(std::move(item));
            }
            // every link drawn, with its curve: its two ends and two control points (canvas units); a group's boundary
            // link with the links of the model it stands for
            const auto kindName = [](const GraphLink& link)
            {
                return link.Kind == LinkKind::PHYSICAL ? "physical" : (link.Kind == LinkKind::SIGNAL ? "signal" : "binding");
            };
            Json links = Json::array();
            for(const GraphLink& link : graph.Links)
            {
                if(link.Hidden)
                {
                    continue;
                }
                Json item = Json::object();
                item["kind"] = link.Kind == LinkKind::PHYSICAL ? "physical" : (link.Kind == LinkKind::SIGNAL ? "signal" : "binding");
                item["from"] = portRefJson(graph, link.FromNode, link.FromPort);
                item["to"] = portRefJson(graph, link.ToNode, link.ToPort);
                item["fits"] = link.Fits;
                const LinkCurve curve = getLinkCurve(graph, link);
                item["curve"] = Json::array({curve.X0, curve.Y0, curve.X1, curve.Y1, curve.X2, curve.Y2, curve.X3, curve.Y3});
                item["width"] = link.Kind == LinkKind::SIGNAL ? Json(link.Width) : Json(nullptr);
                item["take"] = link.Take > 0 ? Json(link.Take) : Json(nullptr);
                item["ground_symbol"] = link.GroundSymbol;
                double box[4] = {0.0, 0.0, 0.0, 0.0};
                item["symbol"] = getGroundSymbolBox(graph, link, box[0], box[1], box[2], box[3]) ? Json::array({box[0], box[1], box[2], box[3]}) : Json(nullptr);
                Json standsFor = link.StandsFor.empty() ? Json(nullptr) : Json::array();
                for(const uint32_t model : link.StandsFor)
                {
                    const GraphLink& stood = graph.Links[model];
                    Json one = Json::object();
                    one["kind"] = kindName(stood);
                    one["from"] = portRefJson(graph, stood.FromNode, stood.FromPort);
                    one["to"] = portRefJson(graph, stood.ToNode, stood.ToPort);
                    standsFor.push_back(std::move(one));
                }
                item["stands_for"] = std::move(standsFor);
                links.push_back(std::move(item));
            }
            // the groups (docs/architecture.md, "Groups"): a collapsed one's node with its boundary ports, an expanded one's frame
            Json groups = Json::array();
            for(const GraphGroup& group : graph.Groups)
            {
                Json item = Json::object();
                item["name"] = group.Name;
                item["collapsed"] = group.Collapsed;
                Json members = Json::array();
                Json memberParameters = Json::array();
                for(const uint32_t m : group.Members)
                {
                    if(graph.Nodes[m].Parameter.empty())
                    {
                        members.push_back(graph.Nodes[m].Id.ToString());
                    }
                    else
                    {
                        memberParameters.push_back(graph.Nodes[m].Parameter);
                    }
                }
                item["members"] = std::move(members);
                item["parameters"] = std::move(memberParameters);
                item["x"] = group.X;
                item["y"] = group.Y;
                item["width"] = group.Width;
                item["height"] = group.Height;
                item["stored"] = group.Stored;
                Json ports = Json::array();
                if(group.Node >= 0)
                {
                    const uint32_t index = static_cast<uint32_t>(group.Node);
                    const GraphNode& node = graph.Nodes[index];
                    for(uint32_t p = 0; p < node.Ports.size(); ++p)
                    {
                        const NodePort& port = node.Ports[p];
                        Json shown = Json::object();
                        shown["name"] = port.Name;
                        shown["kind"] = getBoundaryKindName(group.PortKinds[p]);
                        shown["side"] = getPortSideName(port.Side);
                        shown["row"] = port.Row;
                        shown["label"] = port.Label;
                        Json inside = Json::array();
                        for(const auto& [member, memberPort] : group.Inside[p])
                        {
                            inside.push_back(portRefJson(graph, member, memberPort));
                        }
                        shown["inside"] = std::move(inside);
                        Json portLinks = Json::array();
                        for(const GraphLink& link : graph.Links)
                        {
                            if(link.StandsFor.empty())
                            {
                                continue;
                            }
                            if(link.FromNode == index && link.FromPort == static_cast<int32_t>(p))
                            {
                                portLinks.push_back(portRefJson(graph, link.ToNode, link.ToPort));
                            }
                            else if(link.ToNode == index && link.ToPort == static_cast<int32_t>(p))
                            {
                                portLinks.push_back(portRefJson(graph, link.FromNode, link.FromPort));
                            }
                        }
                        shown["links"] = std::move(portLinks);
                        ports.push_back(std::move(shown));
                    }
                }
                item["ports"] = std::move(ports);
                groups.push_back(std::move(item));
            }
            context.Result()["nodes"] = std::move(nodes);
            context.Result()["links"] = std::move(links);
            context.Result()["parameters"] = std::move(parameters);
            context.Result()["groups"] = std::move(groups);
            context.Result()["truncated"] = graph.Truncated;
            context.Result()["view"] = viewJson(context.GetSession().GetUi().Nodes);
            return true;
        }

        // Where a member of the editor data stands among the others (the end if it is not there): where undo puts a
        // removed member back.
        uint32_t memberIndex(const Json& data, std::string_view key)
        {
            uint32_t index = 0;
            for(auto member = data.begin(); member != data.end(); ++member)
            {
                if(member.key() == key)
                {
                    return index;
                }
                ++index;
            }
            return index;
        }

        bool readCoordinate(CommandContext& context, const Json& json, const std::string& path, double& value)
        {
            if(!jsonToDouble(json, value) || !std::isfinite(value) || std::fabs(value) > MaxNodeCoordinate)
            {
                return context.FailParam(path, "expected a number between -1e9 and 1e9");
            }
            return true;
        }

        // Puts a node at a place: the entity gets a NodeLayout, or its fields change. `changed` says whether
        // anything did.
        bool placeNode(CommandContext& context, Entity entity, double x, double y, bool& changed)
        {
            Scene& scene = context.GetScene();
            const ComponentInfo& info = *findComponent("NodeLayout");
            const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity);
            if(layout == nullptr)
            {
                NodeLayoutComponent placed;
                placed.X = x;
                placed.Y = y;
                SceneEdit edit;
                edit.Kind = EditKind::COMPONENT;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                edit.Added = true;
                edit.Data = componentToJson(info, &placed);
                changed = true;
                return context.Apply(std::move(edit));
            }
            //a component that held exposed fields only (Placed false) is placed now
            const FieldValue values[3] = {x, y, true};
            const char* const names[3] = {"x", "y", "placed"};
            for(uint32_t i = 0; i < 3; ++i)
            {
                const FieldInfo& field = *findField(info, names[i]);
                SceneEdit edit;
                edit.Kind = EditKind::FIELD;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                edit.Field = field.Name;
                //read again: the first edit may have replaced the component's storage
                edit.Before = field.Get(scene.GetComponent(entity, info));
                edit.After = values[i];
                if(!sameFieldValue(edit.Before, edit.After))
                {
                    changed = true;
                    if(!context.Apply(std::move(edit)))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        bool nodeMove(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodeGraph(scene);
            const Json& nodes = *context.Find("nodes");
            if(nodes.empty() || nodes.size() > MaxGraphNodes)
            {
                return context.FailParam("nodes", "expected 1 to 4096 nodes");
            }
            std::string target;
            uint32_t moved = 0;
            std::vector<Entity> seen;
            std::vector<std::string> seenParameters;
            Json parameterPlaces = Json::object();
            std::vector<GroupPlace> groupPlaces;
            // the members placed by hand of an expanded group that moves go with it (docs/architecture.md, "Groups"), unless they are
            // named themselves
            struct Follower
            {
                uint32_t Node = 0;
                double Dx = 0.0;
                double Dy = 0.0;
            };
            std::vector<Follower> followers;
            for(uint64_t i = 0; i < nodes.size(); ++i)
            {
                const std::string path = "nodes[" + std::to_string(i) + "]";
                Entity entity = NullEntity;
                double x = 0.0;
                double y = 0.0;
                if(!readCoordinate(context, *jsonFind(nodes[i], "x"), path + ".x", x) || !readCoordinate(context, *jsonFind(nodes[i], "y"), path + ".y", y))
                {
                    return false;
                }
                const Json* entityParam = jsonFind(nodes[i], "entity");
                const Json* parameterParam = jsonFind(nodes[i], "parameter");
                const Json* groupParam = jsonFind(nodes[i], "group");
                if((entityParam != nullptr ? 1 : 0) + (parameterParam != nullptr ? 1 : 0) + (groupParam != nullptr ? 1 : 0) != 1)
                {
                    return context.FailParam(path, "a node is an entity (\"entity\") or a parameter (\"parameter\"), one of the two - or a group (\"group\") alone");
                }
                if(groupParam != nullptr)
                {
                    std::string name;
                    jsonToString(*groupParam, name);
                    const int32_t g = findGraphGroup(graph, name);
                    if(g < 0 || graph.Groups[static_cast<uint64_t>(g)].Members.empty())
                    {
                        return context.FailParam(path + ".group", g < 0 ? "there is no group '" + name.substr(0, 64) + "'" : "the group '" + name.substr(0, 64) + "' has no node to show");
                    }
                    if(std::any_of(groupPlaces.begin(), groupPlaces.end(), [&name](const GroupPlace& place)
                                   {
                                       return place.Name == name;
                                   }))
                    {
                        return context.FailParam(path + ".group", "the group is named twice");
                    }
                    const GraphGroup& group = graph.Groups[static_cast<uint64_t>(g)];
                    // x, y are the frame's (node.get's); the stored place moves by the same offset
                    groupPlaces.push_back({name, true, std::clamp(group.PlaceX + (x - group.X), -MaxNodeCoordinate, MaxNodeCoordinate), std::clamp(group.PlaceY + (y - group.Y), -MaxNodeCoordinate, MaxNodeCoordinate)});
                    if(!group.Collapsed)
                    {
                        for(const uint32_t m : group.Members)
                        {
                            if(graph.Nodes[m].Stored)
                            {
                                followers.push_back({m, x - group.X, y - group.Y});
                            }
                        }
                    }
                    target += std::string(GroupNodePrefix) + name;
                    continue;
                }
                if(parameterParam != nullptr)
                {
                    std::string parameter;
                    jsonToString(*parameterParam, parameter);
                    if(findParameterNode(graph, parameter) < 0)
                    {
                        return context.FailParam(path + ".parameter", "the parameter '" + parameter.substr(0, 64) + "' has no node: the settings' number parameters are nodes while a node shows a field pin (node.expose)");
                    }
                    if(std::find(seenParameters.begin(), seenParameters.end(), parameter) != seenParameters.end())
                    {
                        return context.FailParam(path + ".parameter", "the parameter is named twice");
                    }
                    seenParameters.push_back(parameter);
                    parameterPlaces[parameter] = Json::array({x, y});
                    target += std::string(ParameterNodePrefix) + parameter;
                    continue;
                }
                if(!context.ResolveEntity(*entityParam, path + ".entity", entity))
                {
                    return false;
                }
                if(findGraphNode(graph, scene.GetId(entity)) < 0)
                {
                    return context.FailParam(path + ".entity", "the entity is no node: it has no component with links (a body, a joint, a driver, a spring-damper, a point of interest)");
                }
                if(std::find(seen.begin(), seen.end(), entity) != seen.end())
                {
                    return context.FailParam(path + ".entity", "the entity is named twice");
                }
                seen.push_back(entity);
                bool changed = false;
                if(!placeNode(context, entity, x, y, changed))
                {
                    return false;
                }
                moved += changed ? 1 : 0;
                target += scene.GetId(entity).ToString();
            }
            //the members placed by hand of the groups that move, by the groups' offsets
            for(const Follower& follower : followers)
            {
                const GraphNode& node = graph.Nodes[follower.Node];
                if(!node.Parameter.empty())
                {
                    if(!parameterPlaces.contains(node.Parameter))
                    {
                        parameterPlaces[node.Parameter] = Json::array({std::clamp(node.X + follower.Dx, -MaxNodeCoordinate, MaxNodeCoordinate), std::clamp(node.Y + follower.Dy, -MaxNodeCoordinate, MaxNodeCoordinate)});
                    }
                    continue;
                }
                const Entity entity = scene.FindEntity(node.Id);
                if(entity == NullEntity || std::find(seen.begin(), seen.end(), entity) != seen.end())
                {
                    continue;
                }
                bool changed = false;
                if(!placeNode(context, entity, std::clamp(node.X + follower.Dx, -MaxNodeCoordinate, MaxNodeCoordinate), std::clamp(node.Y + follower.Dy, -MaxNodeCoordinate, MaxNodeCoordinate), changed))
                {
                    return false;
                }
                moved += changed ? 1 : 0;
            }
            //the groups' places: one edit of the editor data member
            if(!groupPlaces.empty())
            {
                uint32_t placed = 0;
                if(!placeGroups(context, groupPlaces, placed))
                {
                    return false;
                }
                moved += placed;
            }
            //the parameters' places: one edit of the editor data member
            if(!parameterPlaces.empty())
            {
                const Json& data = context.GetScene().GetEditorData();
                const Json* old = jsonFind(data, ParameterNodesMember);
                Json after = old != nullptr && old->is_object() ? *old : Json::object();
                for(auto member = parameterPlaces.begin(); member != parameterPlaces.end(); ++member)
                {
                    const Json* held = jsonFind(after, member.key());
                    moved += held == nullptr || *held != member.value() ? 1 : 0;
                    after[member.key()] = member.value();
                }
                if(old == nullptr || *old != after)
                {
                    SceneEdit edit;
                    edit.Kind = EditKind::EDITOR_DATA;
                    edit.Field = ParameterNodesMember;
                    edit.EditorBefore = old != nullptr ? *old : Json(nullptr);
                    edit.EditorAfter = after;
                    edit.IndexBefore = memberIndex(data, ParameterNodesMember);
                    edit.IndexAfter = edit.IndexBefore;
                    if(!context.Apply(std::move(edit)))
                    {
                        return false;
                    }
                }
            }
            context.SetMergeTarget(std::move(target));
            context.Result()["changed"] = moved > 0;
            context.Result()["moved"] = moved;
            return true;
        }

        bool nodeAutoLayout(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            const ComponentInfo& info = *findComponent("NodeLayout");
            std::vector<Entity> entities;
            const Json* groupList = context.Find("groups");
            const bool everything = context.Find("entities") == nullptr && groupList == nullptr;
            if(const Json* list = context.Find("entities"))
            {
                for(uint64_t i = 0; i < list->size(); ++i)
                {
                    Entity entity = NullEntity;
                    if(!context.ResolveEntity((*list)[i], "entities[" + std::to_string(i) + "]", entity))
                    {
                        return false;
                    }
                    entities.push_back(entity);
                }
            }
            else if(everything)
            {
                entities = scene.GetEntitiesInOrder();
            }
            // the groups' places: those named, or without lists every group's
            std::vector<GroupPlace> groupPlaces;
            if(groupList != nullptr || everything)
            {
                for(const DiagramGroup& group : readDiagramGroups(scene.GetEditorData(), nullptr))
                {
                    groupPlaces.push_back({group.Name, false, 0.0, 0.0});
                }
                for(uint64_t i = 0; groupList != nullptr && i < groupList->size(); ++i)
                {
                    std::string name;
                    jsonToString((*groupList)[i], name);
                    if(std::none_of(groupPlaces.begin(), groupPlaces.end(), [&name](const GroupPlace& place)
                                    {
                                        return place.Name == name;
                                    }))
                    {
                        return context.FailParam("groups[" + std::to_string(i) + "]", "there is no group '" + name.substr(0, 64) + "'");
                    }
                }
                if(groupList != nullptr)
                {
                    std::erase_if(groupPlaces, [groupList](const GroupPlace& place)
                                  {
                                      return std::none_of(groupList->begin(), groupList->end(), [&place](const Json& name)
                                                          {
                                                              return name.is_string() && name.get<std::string>() == place.Name;
                                                          });
                                  });
                }
            }
            uint32_t removed = 0;
            for(Entity entity : entities)
            {
                const void* instance = scene.GetComponent(entity, info);
                if(instance == nullptr)
                {
                    continue;
                }
                //a node that exposes fields or shows ports keeps them: only its place goes (Placed false, the place at its
                //default)
                if(const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity); !layout->Exposed.empty() || !layout->Ports.empty())
                {
                    if(!layout->Placed)
                    {
                        continue;
                    }
                    const FieldValue values[3] = {0.0, 0.0, false};
                    const char* const names[3] = {"x", "y", "placed"};
                    for(uint32_t i = 0; i < 3; ++i)
                    {
                        const FieldInfo& field = *findField(info, names[i]);
                        SceneEdit unplace;
                        unplace.Kind = EditKind::FIELD;
                        unplace.Entity = scene.GetId(entity);
                        unplace.Component = info.Name;
                        unplace.Field = field.Name;
                        unplace.Before = field.Get(scene.GetComponent(entity, info));
                        unplace.After = values[i];
                        if(!sameFieldValue(unplace.Before, unplace.After) && !context.Apply(std::move(unplace)))
                        {
                            return false;
                        }
                    }
                    removed++;
                    continue;
                }
                SceneEdit edit;
                edit.Kind = EditKind::COMPONENT;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                edit.Added = false;
                edit.Data = componentToJson(info, instance);
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
                removed++;
            }
            if(!groupPlaces.empty())
            {
                uint32_t unplaced = 0;
                if(!placeGroups(context, groupPlaces, unplaced))
                {
                    return false;
                }
                removed += unplaced;
            }
            //without a list: the parameters' nodes too
            const Json* places = jsonFind(scene.GetEditorData(), ParameterNodesMember);
            if(everything && places != nullptr)
            {
                SceneEdit edit;
                edit.Kind = EditKind::EDITOR_DATA;
                edit.Field = ParameterNodesMember;
                edit.EditorBefore = *places;
                edit.EditorAfter = nullptr;
                edit.IndexBefore = memberIndex(scene.GetEditorData(), ParameterNodesMember);
                edit.IndexAfter = edit.IndexBefore;
                removed += static_cast<uint32_t>(places->size());
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            context.Result()["changed"] = removed > 0;
            context.Result()["removed"] = removed;
            return true;
        }

        // node.link and node.unlink of a list's pin (a block's inputs): "<Component>.<field>" appends, ".<k>" replaces
        // element k or removes it, the elements after it moving up. A sum's signs (one per input, or none) follow
        // their inputs in the same step of undo: a '+' for an appended input, the removed input's sign goes.
        // `target`: what is linked (NullEntity to remove); `path`: the parameter a refusal names for the pin.
        // The entries of a block's elements (Block.elements, "u<k>" -> element) in the order u1, u2, ... after an
        // input's link changed: `at` (0-based) takes `take` (0: the whole signal, no entry) - `removed`: the input at
        // `at` went, so its entry goes and those after it move up (u5 becomes u4). Entries of the form u<k> are sorted by
        // k (also a k beyond the inputs, which validation reports; an entry at the place of an input appended without
        // take goes); entries of any other key are kept after them, in their order. False if nothing changes: the
        // field is not written then.
        bool renumberElements(PropertyList& elements, uint64_t at, uint32_t take, bool removed)
        {
            std::vector<std::pair<uint64_t, Property>> numbered;
            PropertyList others;
            bool touched = take > 0 || removed;
            for(Property& entry : elements)
            {
                uint64_t k = 0;
                bool key = entry.Name.size() >= 2 && entry.Name.size() <= 3 && entry.Name[0] == 'u' && entry.Name[1] != '0';
                for(uint64_t i = 1; key && i < entry.Name.size(); ++i)
                {
                    key = entry.Name[i] >= '0' && entry.Name[i] <= '9';
                    k = 10 * k + static_cast<uint64_t>(entry.Name[i] - '0');
                }
                if(!key || k == 0)
                {
                    others.push_back(std::move(entry));
                    continue;
                }
                if(k - 1 == at)
                {
                    //the input's own entry goes (replaced by `take` below)
                    touched = true;
                    continue;
                }
                if(removed && k - 1 > at)
                {
                    k--;
                    entry.Name = "u" + std::to_string(k);
                }
                numbered.push_back({k, std::move(entry)});
            }
            if(take > 0)
            {
                numbered.push_back({at + 1, Property{"u" + std::to_string(at + 1), static_cast<double>(take)}});
            }
            if(!touched)
            {
                return false;
            }
            std::stable_sort(numbered.begin(), numbered.end(), [](const auto& a, const auto& b)
                             {
                                 return a.first < b.first;
                             });
            elements.clear();
            for(auto& [k, entry] : numbered)
            {
                elements.push_back(std::move(entry));
            }
            elements.insert(elements.end(), others.begin(), others.end());
            return true;
        }

        bool setListLink(CommandContext& context, Entity entity, const ComponentInfo& component, const FieldInfo& field, Entity target, int32_t element, std::string_view targetPath, std::string_view pinPath, bool& changed, uint32_t take = 0)
        {
            Scene& scene = context.GetScene();
            const std::string pin = std::string(component.Name) + "." + field.Name;
            EntityList list = std::get<EntityList>(field.Get(scene.GetComponent(entity, component)));
            const FieldInfo* signsField = std::string_view(component.Name) == "Block" ? findField(component, "signs") : nullptr;
            std::string signs = signsField != nullptr ? std::get<std::string>(signsField->Get(scene.GetComponent(entity, component))) : std::string();
            const bool withSigns = !signs.empty();
            //the elements the inputs take (Block.elements) follow their inputs too
            const FieldInfo* elementsField = signsField != nullptr ? findField(component, "elements") : nullptr;
            PropertyList elements = elementsField != nullptr ? std::get<PropertyList>(elementsField->Get(scene.GetComponent(entity, component))) : PropertyList();
            bool elementsChanged = false;
            const uint64_t at = element >= 0 ? static_cast<uint64_t>(element) : 0;
            if(target != NullEntity)
            {
                std::string error;
                if(!fitsReference(scene, field, target, error))
                {
                    return context.FailParam(targetPath, "the link was not made: " + pin + " needs entities with a " + field.RequiredComponent + " component, and " + error);
                }
                if(element < 0)
                {
                    if(list.size() >= field.MaxLength)
                    {
                        return context.FailParam(pinPath, pin + " holds at most " + std::to_string(field.MaxLength) + " entities: replace one (" + pin + ".<k>)");
                    }
                    elementsChanged = renumberElements(elements, list.size(), take, false);
                    list.push_back(scene.GetId(target));
                    signs += withSigns ? "+" : "";
                }
                else if(at < list.size())
                {
                    list[at] = scene.GetId(target);
                    elementsChanged = renumberElements(elements, at, take, false);
                }
                else
                {
                    return context.FailParam(pinPath, pin + " has " + std::to_string(list.size()) + " elements (0 to " + std::to_string(list.size()) + " - 1): " + pin + " without a number appends one");
                }
            }
            else
            {
                if(element < 0 || at >= list.size())
                {
                    return context.FailParam(pinPath, element < 0 ? "name the element to remove: " + pin + ".<k>" : pin + " has " + std::to_string(list.size()) + " elements");
                }
                list.erase(list.begin() + static_cast<int64_t>(at));
                if(withSigns && at < signs.size())
                {
                    signs.erase(at, 1);
                }
                elementsChanged = !elements.empty() && renumberElements(elements, at, 0, true);
            }
            changed = false;
            const auto apply = [&](const FieldInfo& written, FieldValue after)
            {
                SceneEdit edit;
                edit.Kind = EditKind::FIELD;
                edit.Entity = scene.GetId(entity);
                edit.Component = component.Name;
                edit.Field = written.Name;
                edit.Before = written.Get(scene.GetComponent(entity, component));
                edit.After = std::move(after);
                if(sameFieldValue(edit.Before, edit.After))
                {
                    return true;
                }
                changed = true;
                return context.Apply(std::move(edit));
            };
            return apply(field, list) && (signsField == nullptr || apply(*signsField, signs)) && (elementsField == nullptr || !elementsChanged || apply(*elementsField, elements));
        }

        // The reference field behind a pin gets another value: `target` (NullEntity: none). A point field writes its
        // body field too, another body clears a point (applyFieldEdit), in one step; a list's pin as setListLink.
        bool writePin(CommandContext& context, Entity entity, std::string_view pin, Entity target, std::string_view targetPath, std::string_view pinPath, bool& changed, uint32_t take = 0)
        {
            Scene& scene = context.GetScene();
            const ComponentInfo* component = nullptr;
            const FieldInfo* field = nullptr;
            std::string error;
            changed = false;
            if(!findPinField(scene, entity, pin, component, field, error))
            {
                return context.FailParam(pinPath, error);
            }
            if(field->Type == FieldType::ENTITIES)
            {
                return setListLink(context, entity, *component, *field, target, getPinElement(pin), targetPath, pinPath, changed, take);
            }
            Uuid value;
            if(target != NullEntity)
            {
                if(!fitsReference(scene, *field, target, error))
                {
                    return context.FailParam(targetPath, "the link was not made: " + std::string(component->Name) + "." + field->Name + " needs an entity with a " + field->RequiredComponent + " component, and " + error);
                }
                value = scene.GetId(target);
            }
            return applyFieldEdit(context, scene.GetId(entity), *component, *field, value, changed);
        }

        // node.link and node.unlink: the reference field behind a pin gets another value.
        bool setLink(CommandContext& context, bool link)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const std::string pin = context.GetString("pin");
            Entity target = NullEntity;
            uint32_t take = 0;
            if(link)
            {
                const ComponentInfo* component = nullptr;
                const FieldInfo* field = nullptr;
                std::string error;
                //the pin is checked before the target, as before
                if(!findPinField(context.GetScene(), entity, pin, component, field, error))
                {
                    return context.FailParam("pin", error);
                }
                if(!context.ResolveEntity("target", target))
                {
                    return false;
                }
                //the element an input of a block takes (Block.elements), 1-based; 0 or none: the whole signal
                const int64_t taken = context.GetInteger("take", 0);
                if(taken < 0 || taken > MaxSignalWidth)
                {
                    return context.FailParam("take", "is " + std::to_string(taken) + ": an element is 1 to " + std::to_string(MaxSignalWidth) + ", or 0 for the whole signal");
                }
                if(taken > 0 && !(std::string_view(component->Name) == "Block" && field->Type == FieldType::ENTITIES))
                {
                    return context.FailParam("take", "an element is taken by a block's input (Block.inputs, Block.inputs.<k>), not by " + pin.substr(0, 64));
                }
                take = static_cast<uint32_t>(taken);
            }
            bool changed = false;
            if(!writePin(context, entity, pin, target, "target", "pin", changed, take))
            {
                return false;
            }
            context.Result()["changed"] = changed;
            return true;
        }

        std::string joinPath(const std::string& prefix, const char* key)
        {
            return prefix.empty() ? std::string(key) : prefix + "." + key;
        }

        // The node an object of parameters names - {"entity": ...} or {"parameter": ...} - as node.connect's ports and
        // node.disconnect's and node.ports' own parameters do. Refuses with the path of what is wrong.
        bool resolveNode(CommandContext& context, const NodeGraph& graph, const Json& value, const std::string& prefix, int32_t& node)
        {
            const Json* entityParam = value.is_object() ? jsonFind(value, "entity") : nullptr;
            const Json* parameterParam = value.is_object() ? jsonFind(value, "parameter") : nullptr;
            const Json* groupParam = value.is_object() ? jsonFind(value, "group") : nullptr;
            if((entityParam != nullptr ? 1 : 0) + (parameterParam != nullptr ? 1 : 0) + (groupParam != nullptr ? 1 : 0) != 1)
            {
                return context.FailParam(prefix.empty() ? std::string("entity") : prefix, "a node is an entity (\"entity\") or a parameter's node (\"parameter\"), one of the two - or a collapsed group (\"group\") alone");
            }
            if(groupParam != nullptr)
            {
                // a collapsed group's node (docs/architecture.md, "Groups")
                std::string name;
                jsonToString(*groupParam, name);
                const int32_t g = findGraphGroup(graph, name);
                std::string known;
                for(uint32_t k = 0; k < graph.Groups.size() && k < 12; ++k)
                {
                    known += (known.empty() ? "" : ", ") + graph.Groups[k].Name.substr(0, 64);
                }
                if(g < 0)
                {
                    return context.FailParam(joinPath(prefix, "group"), "there is no group '" + name.substr(0, 64) + "'" + (known.empty() ? std::string() : "; the groups: " + known + (graph.Groups.size() > 12 ? ", ..." : "")));
                }
                node = graph.Groups[static_cast<uint64_t>(g)].Node;
                if(node < 0)
                {
                    return context.FailParam(joinPath(prefix, "group"), "the group '" + name.substr(0, 64) + "' is not collapsed: its members are nodes of their own");
                }
                return true;
            }
            if(parameterParam != nullptr)
            {
                std::string parameter;
                jsonToString(*parameterParam, parameter);
                node = findParameterNode(graph, parameter);
                if(node < 0)
                {
                    return context.FailParam(joinPath(prefix, "parameter"), "the parameter '" + parameter.substr(0, 64) + "' has no node: the settings' number parameters are nodes while a node shows a field pin (node.expose)");
                }
                return true;
            }
            Entity entity = NullEntity;
            if(!context.ResolveEntity(*entityParam, joinPath(prefix, "entity"), entity))
            {
                return false;
            }
            node = findGraphNode(graph, context.GetScene().GetId(entity));
            if(node < 0)
            {
                return context.FailParam(joinPath(prefix, "entity"), "the entity is no node of the diagram: it has no component with links (a body, a joint, a driver, a spring-damper, a sensor, a block)");
            }
            return true;
        }

        // The node and its port that an object of parameters names (resolveNode and "port"): a port the node shows, or
        // one it offers without showing it (offerPort: a signal port, an element port of a block's output, a hidden
        // output). Refuses a port the node does not have, naming the node's ports.
        // A collapsed group's port (docs/architecture.md, "Groups"): a physical boundary port is the inside port it stands for; a
        // value or ground port stands for several, and is taken as it is only where `boundary` allows it (node.disconnect).
        bool resolvePort(CommandContext& context, NodeGraph& graph, const Json& value, const std::string& prefix, PortRef& ref, bool boundary = false)
        {
            if(!resolveNode(context, graph, value, prefix, ref.Node))
            {
                return false;
            }
            const Json* portParam = jsonFind(value, "port");
            std::string portName;
            if(portParam == nullptr || !jsonToString(*portParam, portName))
            {
                return context.FailParam(joinPath(prefix, "port"), "expected the port's name (node.ports lists them)");
            }
            if(graph.Nodes[static_cast<uint64_t>(ref.Node)].Role == NodeRole::GROUP)
            {
                const GraphNode& node = graph.Nodes[static_cast<uint64_t>(ref.Node)];
                const GraphGroup& group = graph.Groups[static_cast<uint64_t>(node.Group)];
                ref.Port = findPort(node, portName);
                if(ref.Port < 0)
                {
                    std::string names;
                    for(uint32_t p = 0; p < node.Ports.size() && names.size() < 400; ++p)
                    {
                        names += (names.empty() ? "" : ", ") + node.Ports[p].Name;
                    }
                    return context.FailParam(joinPath(prefix, "port"), "the group '" + node.Name.substr(0, 64) + "' has no port '" + portName.substr(0, 64) + "'" + (names.empty() ? std::string() : "; its ports: " + names));
                }
                const uint64_t p = static_cast<uint64_t>(ref.Port);
                if(group.PortKinds[p] == BoundaryKind::PHYSICAL && !group.Inside[p].empty() && group.Inside[p][0].second >= 0)
                {
                    ref.Node = static_cast<int32_t>(group.Inside[p][0].first);
                    ref.Port = group.Inside[p][0].second;
                    return true;
                }
                if(!boundary)
                {
                    return context.FailParam(joinPath(prefix, "port"), "expand the group to connect inside it: '" + portName.substr(0, 64) + "' stands for " + (group.PortKinds[p] == BoundaryKind::GROUND ? "the ground's links of its members" : "values of its members"));
                }
                return true;
            }
            ref.Port = offerPort(graph, static_cast<uint32_t>(ref.Node), portName);
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(ref.Node)];
            if(ref.Port >= 0)
            {
                return true;
            }
            std::string names;
            for(const NodePort& port : node.Ports)
            {
                names += (names.empty() ? "" : ", ") + port.Name;
                if(names.size() > 400)
                {
                    names += ", ...";
                    break;
                }
            }
            const std::string signals = node.Signals.empty() ? std::string() : " (and the signal ports of its properties: " + node.Signals.front().Name + ", ... - node.ports lists those shown, the Signals of Properties all)";
            return context.FailParam(joinPath(prefix, "port"), "'" + node.Name.substr(0, 64) + "' has no port '" + portName.substr(0, 64) + "'" + (names.empty() ? std::string() : "; its ports: " + names) + signals);
        }

        // A component's JSON with its defaults (as entity.create makes it without fields).
        Json defaultComponentJson(const char* name)
        {
            const ComponentInfo& info = *findComponent(name);
            Json json = Json::object();
            for(const FieldInfo& field : info.Fields)
            {
                json[field.Name] = fieldValueToJson(field, field.Default);
            }
            return json;
        }

        // The value of an enumeration by its name, if the field has it.
        bool findEnumValue(const char* component, const char* field, std::string_view name, const EnumValueInfo*& value)
        {
            const FieldInfo* info = findField(*findComponent(component), field);
            for(const EnumValueInfo& candidate : info->EnumValues)
            {
                if(name == candidate.Name)
                {
                    value = &candidate;
                    return true;
                }
            }
            return false;
        }

        // An entity's JSON for an ENTITIES edit: a new identifier, the name, the parent, the components.
        Json newEntityJson(const Scene& scene, Uuid& id, const std::string& name, const Uuid& parent, Json components)
        {
            do
            {
                id = Uuid::Generate();
            } while(scene.FindEntity(id) != NullEntity);
            Json nameJson = Json::object();
            nameJson["name"] = name;
            components["Name"] = std::move(nameJson);
            Json hierarchy = Json::object();
            hierarchy["parent"] = parent.IsNil() ? Json(nullptr) : Json(parent.ToString());
            components["Hierarchy"] = std::move(hierarchy);
            Json entity = Json::object();
            entity["id"] = id.ToString();
            entity["components"] = std::move(components);
            return entity;
        }

        // The bytes an entity name may have (the Name field's bound in the reflection table).
        constexpr uint64_t FoldedNameLength = 256;

        // The name of a new folded source (docs/architecture.md, "Signal ports and folded sources", docs/architecture.md, "Signal ports and folded sources"): "<owner>_<quantity>" with every
        // character outside [A-Za-z0-9_] made "_" ("bob_position_phi", "bob_position"), then "_2", "_3", ... while an
        // entity has the name; the owner's part is cut so that the whole name stays within FoldedNameLength bytes.
        std::string foldedSourceName(const Scene& scene, const std::string& owner, const std::string& quantity)
        {
            const auto clean = [](std::string text)
            {
                for(char& c : text)
                {
                    const bool kept = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
                    c = kept ? c : '_';
                }
                return text;
            };
            const std::string tail = "_" + clean(quantity);
            std::vector<std::string> taken;
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                taken.push_back(scene.GetName(entity));
            }
            for(uint64_t number = 1; number <= taken.size() + 1; ++number)
            {
                const std::string suffix = number == 1 ? std::string() : "_" + std::to_string(number);
                const uint64_t room = FoldedNameLength > tail.size() + suffix.size() ? FoldedNameLength - tail.size() - suffix.size() : 0;
                const std::string name = clean(owner.substr(0, room)) + tail + suffix;
                if(std::find(taken.begin(), taken.end(), name) == taken.end())
                {
                    return name.substr(0, FoldedNameLength);
                }
            }
            return clean(owner.substr(0, 16)) + tail;
        }

        // The folded source of `owner` and `quantity` (docs/architecture.md, "Signal ports and folded sources"): the first one in scene order that is folded
        // with that owner and the same quantity text, else a new source block created right before the block that will
        // take it - its parent, its sibling index - so that sources come before the blocks that read them, as one writes
        // them by hand (docs/architecture.md, "Signal ports and folded sources"). `created` says which.
        bool makeFoldedSource(CommandContext& context, Entity owner, const std::string& quantity, Entity consumer, Entity& source, bool& created)
        {
            Scene& scene = context.GetScene();
            created = false;
            if(owner == NullEntity || consumer == NullEntity)
            {
                return context.FailParam("from", "the signal's entity or the block is gone");
            }
            for(const FoldedSource& fold : findFoldedSources(scene))
            {
                if(fold.Owner == owner && scene.TryGet<BlockComponent>(fold.Source)->Quantity == quantity)
                {
                    source = fold.Source;
                    return true;
                }
            }
            Json components = Json::object();
            components["Block"] = defaultComponentJson("Block");
            components["Block"]["kind"] = "source";
            components["Block"]["source"] = scene.GetId(owner).ToString();
            components["Block"]["quantity"] = quantity;
            const Entity parent = scene.GetParent(consumer);
            Uuid id;
            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Data = Json::array({newEntityJson(scene, id, foldedSourceName(scene, scene.GetName(owner), quantity), parent != NullEntity ? scene.GetId(parent) : Uuid(), std::move(components))});
            edit.Entity = id;
            edit.Added = true;
            edit.IndexAfter = scene.GetSiblingIndex(consumer);
            if(!context.Apply(std::move(edit)))
            {
                return false;
            }
            source = context.GetScene().FindEntity(id);
            created = true;
            return source != NullEntity;
        }

        // True if a string of the JSON value (the document's editor data: plot curves' signals and expressions)
        // names a channel of the block `name` ("block.<name>.value", "block.<name>.value2", ...). Bounded by the
        // value's size.
        bool namesBlockChannel(const Json& value, const std::string& prefix)
        {
            if(value.is_string())
            {
                return value.get_ref<const std::string&>().find(prefix) != std::string::npos;
            }
            if(value.is_array() || value.is_object())
            {
                for(const Json& member : value)
                {
                    if(namesBlockChannel(member, prefix))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // Removes the folded sources of `candidates` that no block input names any more and no plot curve names (a
        // source a plot names stays, as a tap): docs/architecture.md, "Signal ports and folded sources", in the step of undo of the command.
        // `checkFolded` false: the caller found the candidates folded before its own edits (entity.destroy may have
        // destroyed a source's owner with it, which unfolds it).
        bool removeUnusedSources(CommandContext& context, const std::vector<Uuid>& candidates, Json& removed, bool checkFolded = true)
        {
            Scene& scene = context.GetScene();
            for(const Uuid& id : candidates)
            {
                const Entity source = scene.FindEntity(id);
                const BlockComponent* block = source != NullEntity ? scene.TryGet<BlockComponent>(source) : nullptr;
                if(block == nullptr || block->Kind != BlockKind::SOURCE)
                {
                    continue;
                }
                bool folded = !checkFolded;
                for(const FoldedSource& fold : checkFolded ? findFoldedSources(scene) : std::vector<FoldedSource>())
                {
                    folded = folded || fold.Source == source;
                }
                bool named = !folded;
                for(const auto& [handle, other] : scene.GetRegistry().view<const BlockComponent>().each())
                {
                    named = named || std::find(other.Inputs.begin(), other.Inputs.end(), id) != other.Inputs.end();
                }
                //a curve names the channel by the block's name or by its identifier (signals.cpp takes both)
                named = named || namesBlockChannel(scene.GetEditorData(), "block." + scene.GetName(source) + ".value") || namesBlockChannel(scene.GetEditorData(), "block." + id.ToString() + ".value");
                if(named)
                {
                    continue;
                }
                std::vector<Uuid> selection = context.GetSession().GetSelection();
                if(std::find(selection.begin(), selection.end(), id) != selection.end())
                {
                    SceneEdit leave;
                    leave.Kind = EditKind::SELECTION;
                    leave.SelectionBefore = selection;
                    selection.erase(std::remove(selection.begin(), selection.end(), id), selection.end());
                    leave.SelectionAfter = selection;
                    if(!context.Apply(std::move(leave)))
                    {
                        return false;
                    }
                }
                SceneEdit edit;
                edit.Kind = EditKind::ENTITIES;
                edit.Entity = id;
                edit.Added = false;
                edit.IndexAfter = scene.GetSiblingIndex(source);
                edit.Data = Json::array({entityToJson(scene, source)});
                removed.push_back(id.ToString());
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            return true;
        }

        // Writes what planConnection decided: the reference (a frame link clears the point field first), a block's
        // input (with the element it takes), a binding, or a signal port's folded source into a block's input. `fields`
        // gets the pins or keys written.
        bool writeConnection(CommandContext& context, const NodeGraph& graph, const Connection& connection, bool& changed, Json& fields)
        {
            Scene& scene = context.GetScene();
            const Entity element = scene.FindEntity(graph.Nodes[static_cast<uint64_t>(connection.Element)].Id);
            changed = false;
            if(connection.Kind == ConnectionKind::BINDING)
            {
                std::string binding;
                fields.push_back(connection.Field);
                return bindField(context, element, connection.Field, connection.Parameter, "to", "from", changed, binding);
            }
            if(connection.Kind == ConnectionKind::SIGNAL)
            {
                Entity source = NullEntity;
                bool created = false;
                if(!makeFoldedSource(context, scene.FindEntity(connection.Owner), connection.Quantity, element, source, created))
                {
                    return false;
                }
                bool written = false;
                if(!writePin(context, element, connection.Pin, source, "to", "from", written))
                {
                    return false;
                }
                fields.push_back(connection.Pin);
                changed = created || written;
                return true;
            }
            const Entity target = scene.FindEntity(connection.Target);
            if(!connection.ClearPoint.empty())
            {
                const ComponentInfo* component = nullptr;
                const FieldInfo* field = nullptr;
                std::string error;
                bool cleared = false;
                if(findPinField(scene, element, connection.ClearPoint, component, field, error) && !std::get<Uuid>(field->Get(scene.GetComponent(element, *component))).IsNil())
                {
                    if(!writePin(context, element, connection.ClearPoint, NullEntity, "to", "from", cleared))
                    {
                        return false;
                    }
                    fields.push_back(connection.ClearPoint);
                    changed = changed || cleared;
                }
            }
            bool written = false;
            if(!writePin(context, element, connection.Pin, target, "to", "from", written, connection.Take))
            {
                return false;
            }
            fields.push_back(connection.Pin);
            changed = changed || written;
            return true;
        }

        // writeConnection, then the folded sources the element's inputs named before and name no longer - an input
        // replaced - removed when nothing else names them (docs/architecture.md, "Signal ports and folded sources"), in
        // the same step of undo; `removed` gets their identifiers.
        bool applyConnection(CommandContext& context, const NodeGraph& graph, const Connection& connection, bool& changed, Json& fields, Json& removed)
        {
            const Entity element = context.GetScene().FindEntity(graph.Nodes[static_cast<uint64_t>(connection.Element)].Id);
            const std::vector<Uuid> before = findFoldedInputs(context.GetScene(), {element});
            if(!writeConnection(context, graph, connection, changed, fields))
            {
                return false;
            }
            const BlockComponent* block = element != NullEntity ? context.GetScene().TryGet<BlockComponent>(element) : nullptr;
            std::vector<Uuid> replaced;
            for(const Uuid& id : before)
            {
                if(block == nullptr || std::find(block->Inputs.begin(), block->Inputs.end(), id) == block->Inputs.end())
                {
                    replaced.push_back(id);
                }
            }
            if(!removeUnreadSources(context, replaced, removed))
            {
                return false;
            }
            //a removed source leaves the diagram's groups too, as after entity.destroy (docs/architecture.md, "Groups")
            std::vector<Uuid> gone;
            for(const Json& id : removed)
            {
                if(const std::optional<Uuid> parsed = Uuid::Parse(id.get_ref<const std::string&>()))
                {
                    gone.push_back(*parsed);
                }
            }
            if(!gone.empty() && !keepGroupsAfterDestroy(context, gone))
            {
                return false;
            }
            changed = changed || !removed.empty();
            return true;
        }

        bool nodeConnect(CommandContext& context)
        {
            NodeGraph graph = buildNodeGraph(context.GetScene());
            PortRef from;
            PortRef to;
            if(!resolvePort(context, graph, *context.Find("from"), "from", from) || !resolvePort(context, graph, *context.Find("to"), "to", to))
            {
                return false;
            }
            Connection connection;
            std::string reason;
            if(!planConnection(context.GetScene(), graph, from, to, connection, reason))
            {
                return context.FailParam("to", "no link: " + reason);
            }
            bool changed = false;
            Json fields = Json::array();
            Json removed = Json::array();
            if(!applyConnection(context, graph, connection, changed, fields, removed))
            {
                return false;
            }
            const GraphNode& element = graph.Nodes[static_cast<uint64_t>(connection.Element)];
            context.SetMergeTarget(element.Id.ToString() + connection.Pin + connection.Field);
            Json link = Json::object();
            link["element"] = element.Id.ToString();
            link["fields"] = std::move(fields);
            context.Result()["changed"] = changed;
            context.Result()["link"] = std::move(link);
            if(!removed.empty())
            {
                context.Result()["removed"] = std::move(removed);
            }
            return true;
        }

        bool nodeDisconnect(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            NodeGraph graph = buildNodeGraph(scene);
            PortRef at;
            if(!resolvePort(context, graph, context.GetParams(), "", at, true))
            {
                return false;
            }
            // a collapsed group's value or ground port: every link of the model through it (docs/architecture.md, "Groups")
            const bool throughGroup = graph.Nodes[static_cast<uint64_t>(at.Node)].Role == NodeRole::GROUP;
            std::vector<uint32_t> through;
            for(const GraphLink& link : graph.Links)
            {
                if(throughGroup && ((link.FromNode == static_cast<uint32_t>(at.Node) && link.FromPort == at.Port) || (link.ToNode == static_cast<uint32_t>(at.Node) && link.ToPort == at.Port)))
                {
                    through.insert(through.end(), link.StandsFor.begin(), link.StandsFor.end());
                }
            }
            PortRef other;
            const Json* otherParam = context.Find("other");
            if(otherParam != nullptr && !resolvePort(context, graph, *otherParam, "other", other))
            {
                return false;
            }
            // the links at the port (only the one to `other` if it is given); block inputs from the highest element
            // down, so that removing one does not move the others
            struct Removal
            {
                Uuid Entity;
                std::string Pin;
                std::string Key;
                int32_t Element = -1;
            };
            std::vector<Removal> removals;
            // the folded sources whose inputs go, and those standing at the port: removed too if nothing names them
            // any more (docs/architecture.md, "Signal ports and folded sources")
            std::vector<Uuid> sources;
            for(const GraphNode& node : graph.Nodes)
            {
                if(node.Folded && node.FoldNode == at.Node && node.FoldPort == at.Port)
                {
                    sources.push_back(node.Id);
                }
            }
            for(uint32_t l = 0; l < graph.Links.size(); ++l)
            {
                const GraphLink& link = graph.Links[l];
                if(!link.StandsFor.empty())
                {
                    continue;
                }
                //(a folded source's "out": the inputs that name it, drawn from its owner's port)
                const bool fromHere = throughGroup ? std::find(through.begin(), through.end(), l) != through.end() : (link.FromNode == static_cast<uint32_t>(at.Node) && link.FromPort == at.Port) || (graph.Nodes[static_cast<uint64_t>(at.Node)].Ports[static_cast<uint64_t>(at.Port)].Name == "out" && takesFrom(graph, link, static_cast<uint32_t>(at.Node)));
                const bool toHere = !throughGroup && link.ToNode == static_cast<uint32_t>(at.Node) && link.ToPort == at.Port;
                if(!fromHere && !toHere)
                {
                    continue;
                }
                // through a group the far end is the one outside it (a value-in port's links end inside the group)
                const bool farIsTo = throughGroup ? graph.Nodes[link.FromNode].Group == graph.Nodes[static_cast<uint64_t>(at.Node)].Group : fromHere;
                const uint32_t farNode = farIsTo ? link.ToNode : link.FromNode;
                const int32_t farPort = farIsTo ? link.ToPort : link.FromPort;
                if(otherParam != nullptr && (farNode != static_cast<uint32_t>(other.Node) || farPort != other.Port))
                {
                    continue;
                }
                Removal removal;
                if(link.Kind == LinkKind::BINDING)
                {
                    const GraphNode& holder = graph.Nodes[link.ToNode];
                    removal.Entity = holder.Id;
                    removal.Key = holder.Inputs[static_cast<uint64_t>(holder.Ports[static_cast<uint64_t>(link.ToPort)].Input)].Field;
                }
                else if(link.Kind == LinkKind::PHYSICAL || (!graph.Nodes[link.FromNode].Block.empty() && link.FromPort >= 0 && graph.Nodes[link.FromNode].Ports[static_cast<uint64_t>(link.FromPort)].Output >= 0))
                {
                    // an element's reference (or an actuator's target): its body field (which clears its point)
                    const GraphNode& holder = graph.Nodes[link.FromNode];
                    removal.Entity = holder.Id;
                    removal.Pin = getPinName(holder.Outputs[static_cast<uint64_t>(holder.Ports[static_cast<uint64_t>(link.FromPort)].Output)]);
                }
                else
                {
                    // a block's input (an element of its list, or a source's entity)
                    const GraphNode& holder = graph.Nodes[link.ToNode];
                    const NodeInput& input = holder.Inputs[static_cast<uint64_t>(holder.Ports[static_cast<uint64_t>(link.ToPort)].Input)];
                    removal.Entity = holder.Id;
                    removal.Pin = input.Field;
                    removal.Element = getPinElement(removal.Pin);
                    if(input.SourceNode >= 0 && graph.Nodes[static_cast<uint64_t>(input.SourceNode)].Folded)
                    {
                        sources.push_back(input.Entity);
                    }
                }
                removals.push_back(std::move(removal));
            }
            // an element's port (or an actuator's target, a source's entity port) without "other": its reference goes
            // whatever the graph draws of it (a reference to an entity that is no node draws no link) - node.unlink
            // of its pin
            if(otherParam == nullptr && !throughGroup)
            {
                const GraphNode& node = graph.Nodes[static_cast<uint64_t>(at.Node)];
                const NodePort& port = node.Ports[static_cast<uint64_t>(at.Port)];
                std::string pin;
                if(port.Output >= 0)
                {
                    pin = getPinName(node.Outputs[static_cast<uint64_t>(port.Output)]);
                }
                else if(port.Kind == PortKind::BLOCK_INPUT && port.Name == "source")
                {
                    pin = "Block.source";
                }
                if(!pin.empty())
                {
                    removals.clear();
                    Removal removal;
                    removal.Entity = node.Id;
                    removal.Pin = pin;
                    removals.push_back(std::move(removal));
                }
            }
            std::stable_sort(removals.begin(), removals.end(), [](const Removal& a, const Removal& b)
                             {
                                 return a.Element > b.Element;
                             });
            bool changed = false;
            Json fields = Json::array();
            for(const Removal& removal : removals)
            {
                const Entity entity = scene.FindEntity(removal.Entity);
                bool one = false;
                if(!removal.Key.empty() ? !unbindField(context, entity, removal.Key, one) : !writePin(context, entity, removal.Pin, NullEntity, "port", "port", one))
                {
                    return false;
                }
                changed = changed || one;
                Json field = Json::object();
                field["entity"] = removal.Entity.ToString();
                field["field"] = !removal.Key.empty() ? removal.Key : removal.Pin;
                fields.push_back(std::move(field));
            }
            Json removed = Json::array();
            if(!removeUnusedSources(context, sources, removed))
            {
                return false;
            }
            context.Result()["changed"] = changed || !removed.empty();
            context.Result()["fields"] = std::move(fields);
            context.Result()["removed"] = std::move(removed);
            return true;
        }

        // The order node.show_port writes NodeLayout.ports in: a block's "out", then "out[1]" ... ; a mechanism node's
        // signal ports in catalogue order (a whole port before its elements); entries that name no port of the node
        // after those, in their order (docs/architecture.md, "Diagram ports and port names").
        PropertyList orderShownPorts(const GraphNode& node, const PropertyList& entries)
        {
            std::vector<std::string> order;
            if(!node.Block.empty())
            {
                order.push_back("out");
                for(uint32_t e = 1; e <= MaxSignalWidth; ++e)
                {
                    order.push_back(getElementPortName(e));
                }
            }
            for(const SignalProperty& property : node.Signals)
            {
                if(property.Variables.size() > 1)
                {
                    order.push_back("signal/" + property.Name);
                }
                for(const SignalVariable& variable : property.Variables)
                {
                    order.push_back("signal/" + property.Name + "." + variable.Name);
                }
            }
            PropertyList sorted;
            for(const std::string& name : order)
            {
                for(const Property& entry : entries)
                {
                    if(entry.Name == name)
                    {
                        sorted.push_back(entry);
                    }
                }
            }
            for(const Property& entry : entries)
            {
                if(std::find(order.begin(), order.end(), entry.Name) == order.end())
                {
                    sorted.push_back(entry);
                }
            }
            return sorted;
        }

        bool nodeShowPort(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            NodeGraph graph = buildNodeGraph(scene);
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity))
            {
                return false;
            }
            const int32_t index = findGraphNode(graph, scene.GetId(entity));
            if(index < 0)
            {
                return context.FailParam("entity", "the entity is no node of the diagram");
            }
            const std::string name = context.GetString("port");
            bool shown = true;
            if(const Json* flag = context.Find("shown"))
            {
                jsonToBool(*flag, shown);
            }
            const bool output = name == "out" || getElementPortElement(name) > 0;
            const bool signal = name.rfind("signal/", 0) == 0;
            if(!output && !signal)
            {
                return context.FailParam("port", "node.show_port shows or hides a block's out or out[<e>] and a signal port signal/<property> or signal/<property>.<variable>; '" + name.substr(0, 64) + "' is none of them");
            }
            const int32_t port = offerPort(graph, static_cast<uint32_t>(index), name);
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(index)];
            if(port < 0)
            {
                return context.FailParam("port", "'" + node.Name.substr(0, 64) + "' has no port '" + name.substr(0, 64) + "'" + (output ? std::string(" (an element port out[<e>] of a block whose output has at least e values)") : std::string(" (its signals: the Signals of Properties)")));
            }
            // what the port is linked to (a folded source at a signal port counts, a tap too)
            std::string linked;
            for(const GraphLink& link : graph.Links)
            {
                //(a group's boundary links are drawings of the model's)
                const bool from = link.StandsFor.empty() && link.FromNode == static_cast<uint32_t>(index) && link.FromPort == port;
                const bool to = link.StandsFor.empty() && link.ToNode == static_cast<uint32_t>(index) && link.ToPort == port;
                if(from || to)
                {
                    linked = graph.Nodes[from ? link.ToNode : link.FromNode].Name;
                }
            }
            for(const GraphNode& other : graph.Nodes)
            {
                if(other.Folded && other.FoldNode == index && other.FoldPort == port && linked.empty())
                {
                    linked = other.Name;
                }
            }
            if(!shown && !linked.empty())
            {
                return context.FailParam("shown", "the port is linked to '" + linked.substr(0, 64) + "': remove the link to hide it");
            }
            const ComponentInfo& info = *findComponent("NodeLayout");
            const FieldInfo& field = *findField(info, "ports");
            const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity);
            PropertyList entries = layout != nullptr ? layout->Ports : PropertyList();
            entries.erase(std::remove_if(entries.begin(), entries.end(), [&name](const Property& entry)
                                         {
                                             return entry.Name == name;
                                         }),
                          entries.end());
            //a whole output is shown unless hidden ({"out": false}); every other port is hidden unless shown (true) - a
            //mechanism node's element ports too: kept in the file like its whole ports (docs/architecture.md, "Properties:
            //pages, rows, labels": enabled signals survive reopening)
            if(name == "out" ? !shown : shown)
            {
                entries.push_back(Property{name, name != "out"});
            }
            entries = orderShownPorts(node, entries);
            if(entries.size() > MaxShownPorts)
            {
                return context.FailParam("port", "the node shows " + std::to_string(MaxShownPorts) + " ports by NodeLayout.ports already");
            }
            bool changed = false;
            if(layout == nullptr)
            {
                if(!entries.empty())
                {
                    //a component for the shown ports only: the automatic layout still places the node
                    NodeLayoutComponent fresh;
                    fresh.Placed = false;
                    fresh.Ports = entries;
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
            else if(layout->Ports != entries)
            {
                changed = true;
                SceneEdit edit;
                edit.Kind = EditKind::COMPONENT;
                edit.Entity = scene.GetId(entity);
                edit.Component = info.Name;
                if(entries.empty() && !layout->Placed && layout->Exposed.empty())
                {
                    //nothing but defaults left: the component goes
                    edit.Added = false;
                    edit.Data = componentToJson(info, layout);
                }
                else
                {
                    edit.Kind = EditKind::FIELD;
                    edit.Field = field.Name;
                    edit.Before = layout->Ports;
                    edit.After = entries;
                }
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool nodePorts(CommandContext& context)
        {
            NodeGraph graph = buildNodeGraph(context.GetScene());
            int32_t index = -1;
            if(!resolveNode(context, graph, context.GetParams(), "", index))
            {
                return false;
            }
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(index)];
            context.Result()["node"] = node.Parameter.empty() ? node.Name : std::string(ParameterNodePrefix) + node.Parameter;
            context.Result()["ports"] = portsJson(graph, static_cast<uint32_t>(index));
            return true;
        }

        bool createEntity(CommandContext& context, Json entity, const Uuid& id)
        {
            SceneEdit edit;
            edit.Kind = EditKind::ENTITIES;
            edit.Entity = id;
            edit.Added = true;
            edit.Data = Json::array({std::move(entity)});
            edit.IndexAfter = AtEnd;
            return context.Apply(std::move(edit));
        }

        // Connects a port of a new node (the first of its ports that connects, `skip` excepted) with the port `other`
        // names (the node by its entity or parameter, the port by name). Returns false after FailParam(path) if none
        // does; `used` is the new node's port that did, `removed` gets the folded sources a replaced input left
        // unread (applyConnection). `take` (from a whole vector port, docs/architecture.md, "Quick-connect"): the link
        // takes that element - a block's output's element, or a mechanism node's element source.
        bool connectNew(CommandContext& context, const Uuid& created, const std::string& otherEntity, const std::string& otherParameter, const std::string& otherPort, const std::string& skip, const std::string& path, std::string& used, Json& removed, uint32_t take = 0)
        {
            NodeGraph graph = buildNodeGraph(context.GetScene());
            const int32_t node = findGraphNode(graph, created);
            const std::optional<Uuid> otherId = Uuid::Parse(otherEntity);
            const int32_t otherNode = otherParameter.empty() ? (otherId.has_value() ? findGraphNode(graph, *otherId) : -1) : findParameterNode(graph, otherParameter);
            const int32_t port = otherNode >= 0 ? offerPort(graph, static_cast<uint32_t>(otherNode), otherPort) : -1;
            if(node < 0 || port < 0)
            {
                return context.FailParam(path, "the new node or the port to link it to is not in the diagram");
            }
            std::string first;
            for(uint32_t p = 0; p < graph.Nodes[static_cast<uint64_t>(node)].Ports.size(); ++p)
            {
                if(graph.Nodes[static_cast<uint64_t>(node)].Ports[p].Name == skip)
                {
                    continue;
                }
                Connection connection;
                std::string reason;
                if(!planConnection(context.GetScene(), graph, {node, static_cast<int32_t>(p)}, {otherNode, port}, connection, reason))
                {
                    first = first.empty() ? reason : first;
                    continue;
                }
                if(take > 0 && connection.Kind == ConnectionKind::BLOCK_INPUT)
                {
                    connection.Take = take;
                }
                else if(take > 0 && connection.Kind == ConnectionKind::SIGNAL)
                {
                    // the element source of the property's element `take` (docs/architecture.md, "Signal ports and folded sources" form)
                    const GraphNode& owner = graph.Nodes[static_cast<uint64_t>(otherNode)];
                    const SignalProperty* property = findSignalProperty(owner.Signals, connection.Quantity);
                    if(property != nullptr && take <= property->Variables.size())
                    {
                        connection.Quantity += "." + property->Variables[take - 1].Name;
                    }
                }
                bool changed = false;
                Json fields = Json::array();
                used = graph.Nodes[static_cast<uint64_t>(node)].Ports[p].Name;
                return applyConnection(context, graph, connection, changed, fields, removed);
            }
            return context.FailParam(path, "a new " + graph.Nodes[static_cast<uint64_t>(node)].Kind + " does not connect to " + otherPort + (first.empty() ? std::string() : ": " + first));
        }

        bool nodeCreateLinked(CommandContext& context)
        {
            Scene& scene = context.GetScene();
            NodeGraph graph = buildNodeGraph(scene);
            PortRef from;
            PortRef to;
            const Json* toParam = context.Find("to");
            if(!resolvePort(context, graph, *context.Find("from"), "from", from) || (toParam != nullptr && !resolvePort(context, graph, *toParam, "to", to)))
            {
                return false;
            }
            // the element of a whole vector port the new link takes (docs/architecture.md, "Quick-connect"): 0 or none, the whole signal
            const int64_t taken = context.GetInteger("take", 0);
            {
                const NodePort& port = graph.Nodes[static_cast<uint64_t>(from.Node)].Ports[static_cast<uint64_t>(from.Port)];
                const bool whole = (port.Kind == PortKind::SIGNAL && port.VectorElement == 0) || (port.Kind == PortKind::BLOCK_OUTPUT && port.VectorElement == 0);
                if(taken < 0 || taken > MaxSignalWidth || (taken > 0 && (!whole || port.Width < 2 || static_cast<uint64_t>(taken) > port.Width)))
                {
                    return context.FailParam("take", "is " + std::to_string(taken) + ": take is an element 1 ... n of a whole vector port of n values (a signal/<property> port, a block's out of known width), or 0 for the whole signal");
                }
            }
            const uint32_t take = static_cast<uint32_t>(taken);
            // what the ends are, by identity (the graph is built again after each edit)
            const auto identify = [&graph](PortRef ref, std::string& entity, std::string& parameter, std::string& port)
            {
                const GraphNode& node = graph.Nodes[static_cast<uint64_t>(ref.Node)];
                entity = node.Parameter.empty() ? node.Id.ToString() : std::string();
                parameter = node.Parameter;
                port = node.Ports[static_cast<uint64_t>(ref.Port)].Name;
            };
            std::string fromEntity;
            std::string fromParameter;
            std::string fromPort;
            std::string toEntity;
            std::string toParameter;
            std::string toPort;
            identify(from, fromEntity, fromParameter, fromPort);
            if(toParam != nullptr)
            {
                identify(to, toEntity, toParameter, toPort);
            }
            const Json& create = *context.Find("create");
            std::string kind;
            std::string type;
            std::string through;
            jsonToString(*jsonFind(create, "kind"), kind);
            if(const Json* given = jsonFind(create, "type"))
            {
                jsonToString(*given, type);
            }
            if(const Json* given = jsonFind(create, "through"))
            {
                jsonToString(*given, through);
            }
            double x = 0.0;
            double y = 0.0;
            const Json* at = context.Find("at");
            if(at != nullptr && (at->size() != 2 || !readCoordinate(context, (*at)[0], "at[0]", x) || !readCoordinate(context, (*at)[1], "at[1]", y)))
            {
                return at->size() != 2 ? context.FailParam("at", "expected [x, y]") : false;
            }
            const ModeMask mode = scene.GetMode();
            // the components of the new entity, and its name
            Json components = Json::object();
            std::string name;
            Uuid parent;
            if(kind == "body" || kind == "ground")
            {
                components["Body"] = defaultComponentJson("Body");
                components["Body"]["ground"] = kind == "ground";
                name = kind == "ground" ? "Ground" : "Body";
            }
            else if(kind == "joint")
            {
                const EnumValueInfo* value = nullptr;
                type = type.empty() ? std::string("revolute") : type;
                if(!findEnumValue("Joint", "type", type, value) || (value->Modes & mode) == 0)
                {
                    return context.FailParam("create.type", "'" + type.substr(0, 64) + "' is no joint type of this model's kind (Joint.type in docs/components.md)");
                }
                components["Joint"] = defaultComponentJson("Joint");
                components["Joint"]["type"] = type;
                name = type + " joint";
            }
            else if(kind == "spring_damper")
            {
                components["SpringDamper"] = defaultComponentJson("SpringDamper");
                name = "Spring-damper";
            }
            else if(kind == "driver")
            {
                components["Driver"] = defaultComponentJson("Driver");
                name = "Driver";
            }
            else if(kind == "sensor")
            {
                components["PointOfInterest"] = defaultComponentJson("PointOfInterest");
                name = "Point";
            }
            else if(kind == "block" || kind == "scope")
            {
                const EnumValueInfo* value = nullptr;
                type = kind == "scope" ? std::string("scope") : type;
                if(!findEnumValue("Block", "kind", type, value))
                {
                    return context.FailParam("create.type", "'" + type.substr(0, 64) + "' is no block kind (the Block kind list of docs/components.md)");
                }
                components["Block"] = defaultComponentJson("Block");
                components["Block"]["kind"] = type;
                if(type == "script")
                {
                    components["Block"]["script_code"] = ui::DefaultScriptBlockCode;
                }
                if(const Json* parameter = jsonFind(create, "parameter"))
                {
                    std::string text;
                    jsonToString(*parameter, text);
                    double number = 0.0;
                    if(!findNumberParameter(scene.GetSettings(), text, number))
                    {
                        return context.FailParam("create.parameter", "the settings have no number parameter '" + text.substr(0, 64) + "'");
                    }
                    components["Block"]["parameter"] = text;
                }
                name = type + " block";
            }
            else if(kind == "attachment_point")
            {
                // a place on the body whose port the link starts from: a child of its entity (point.add's)
                const GraphNode& body = graph.Nodes[static_cast<uint64_t>(from.Node)];
                if(body.Role != NodeRole::BODY || body.Ports[static_cast<uint64_t>(from.Port)].Kind != PortKind::PHYSICAL)
                {
                    return context.FailParam("from", "an attachment point is a place on a body: start from a body's frame or point");
                }
                components["Transform"] = defaultComponentJson("Transform");
                components["AttachmentPoint"] = defaultComponentJson("AttachmentPoint");
                name = "point";
                parent = body.Id;
            }
            else
            {
                return context.FailParam("create.kind", "expected body, ground, joint, spring_damper, driver, sensor, attachment_point, block or scope");
            }
            if(!through.empty())
            {
                const EnumValueInfo* value = nullptr;
                if(kind != "body")
                {
                    return context.FailParam("create.through", "through makes a body linked through a joint: kind body");
                }
                if(toParam != nullptr)
                {
                    return context.FailParam("to", "a body through a joint links one port; to links the new entity to a second port (a joint or a spring-damper between two bodies): not both");
                }
                if(!findEnumValue("Joint", "type", through, value) || (value->Modes & mode) == 0)
                {
                    return context.FailParam("create.through", "'" + through.substr(0, 64) + "' is no joint type of this model's kind (Joint.type in docs/components.md)");
                }
            }
            if(const Json* given = context.Find("name"))
            {
                jsonToString(*given, name);
                const FieldInfo& field = *findField(*findComponent("Name"), "name");
                std::string error;
                if(!checkFieldValue(field, FieldValue(name), true, error))
                {
                    return context.FailParam("name", error);
                }
            }
            const auto place = [&components](double px, double py)
            {
                NodeLayoutComponent layout;
                layout.X = px;
                layout.Y = py;
                components["NodeLayout"] = componentToJson(*findComponent("NodeLayout"), &layout);
            };
            if(at != nullptr && kind != "attachment_point")
            {
                place(through.empty() ? x : x + ElementNodeWidth + NodeColumnGap, y);
            }
            Uuid created;
            if(!createEntity(context, newEntityJson(scene, created, name, parent, std::move(components)), created))
            {
                return false;
            }
            std::string used;
            Json removed = Json::array();
            if(!through.empty())
            {
                // the body through a new joint: the joint between the port and the body, one step with both
                Json joint = Json::object();
                joint["Joint"] = defaultComponentJson("Joint");
                joint["Joint"]["type"] = through;
                if(at != nullptr)
                {
                    NodeLayoutComponent layout;
                    layout.X = x;
                    layout.Y = y;
                    joint["NodeLayout"] = componentToJson(*findComponent("NodeLayout"), &layout);
                }
                Uuid jointId;
                if(!createEntity(context, newEntityJson(scene, jointId, through + " joint", Uuid(), std::move(joint)), jointId))
                {
                    return false;
                }
                std::string jointPort;
                if(!connectNew(context, jointId, fromEntity, fromParameter, fromPort, std::string(), "from", jointPort, removed) || !connectNew(context, jointId, created.ToString(), std::string(), "frame", jointPort, "create", used, removed))
                {
                    return false;
                }
                context.Result()["joint"] = jointId.ToString();
            }
            else if(kind != "attachment_point")
            {
                if(!connectNew(context, created, fromEntity, fromParameter, fromPort, std::string(), "from", used, removed, take))
                {
                    return false;
                }
                // the second link from another port of the new entity - unless the one used holds any number of links
                // (a body's frame or point: a new body between two free joint ends)
                std::string second;
                const bool many = kind == "body" || kind == "ground";
                if(toParam != nullptr && !connectNew(context, created, toEntity, toParameter, toPort, many ? std::string() : used, "to", second, removed))
                {
                    return false;
                }
            }
            // the new entity is the selection, in the same step
            if(context.GetSession().GetSelection() != std::vector<Uuid>{created})
            {
                SceneEdit edit;
                edit.Kind = EditKind::SELECTION;
                edit.SelectionBefore = context.GetSession().GetSelection();
                edit.SelectionAfter = {created};
                if(!context.Apply(std::move(edit)))
                {
                    return false;
                }
            }
            context.GetSession().NoteSelection();
            context.Result()["entity"] = created.ToString();
            context.Result()["name"] = name;
            context.Result()["changed"] = true;
            if(!removed.empty())
            {
                context.Result()["removed"] = std::move(removed);
            }
            return true;
        }

        bool nodeLink(CommandContext& context)
        {
            return setLink(context, true);
        }

        bool nodeUnlink(CommandContext& context)
        {
            return setLink(context, false);
        }

        // The size in pixels of the diagram's canvas the last frame drew, else one of DefaultCanvasWidth x
        // DefaultCanvasHeight (a program without frames, or a diagram not shown yet).
        constexpr double DefaultCanvasWidth = 900.0;
        constexpr double DefaultCanvasHeight = 500.0;

        // Brings the diagram forward and moves its view so that the nodes of the entities are in its middle; the zoom
        // stays. The model tree's "Show in diagram".
        bool nodeFocus(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            const Json* list = context.Find("entities");
            if(list == nullptr || !list->is_array() || list->empty())
            {
                return context.FailParam("entities", "expected a list of at least one entity");
            }
            std::vector<Uuid> ids;
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                Entity entity = NullEntity;
                if(!context.ResolveEntity((*list)[i], "entities[" + std::to_string(i) + "]", entity))
                {
                    return false;
                }
                ids.push_back(scene.GetId(entity));
            }
            const NodeGraph graph = buildNodeGraph(scene);
            double left = 0.0;
            double top = 0.0;
            double right = 0.0;
            double bottom = 0.0;
            uint32_t found = 0;
            for(const GraphNode& node : graph.Nodes)
            {
                if(node.Parameter.empty() && std::find(ids.begin(), ids.end(), node.Id) != ids.end())
                {
                    left = found == 0 ? node.X : std::min(left, node.X);
                    top = found == 0 ? node.Y : std::min(top, node.Y);
                    right = found == 0 ? node.X + node.Width : std::max(right, node.X + node.Width);
                    bottom = found == 0 ? node.Y + node.Height : std::max(bottom, node.Y + node.Height);
                    ++found;
                }
            }
            if(found == 0)
            {
                return context.FailAt("entities", ErrorCommandFailed, "none of the entities is a node of the diagram");
            }
            UiState& ui = session.GetUi();
            double width = DefaultCanvasWidth;
            double height = DefaultCanvasHeight;
            if(const UiItem* canvas = findUiItem(ui, "nodes/canvas"); canvas != nullptr && canvas->Rect.X1 > canvas->Rect.X0 && canvas->Rect.Y1 > canvas->Rect.Y0)
            {
                width = static_cast<double>(canvas->Rect.X1 - canvas->Rect.X0);
                height = static_cast<double>(canvas->Rect.Y1 - canvas->Rect.Y0);
            }
            //a canvas point p is drawn at (p - pan) * zoom: the middle of the nodes at the middle of the canvas
            ui.Nodes.PanX = std::clamp(0.5 * (left + right) - 0.5 * width / ui.Nodes.Zoom, -MaxNodeCoordinate, MaxNodeCoordinate);
            ui.Nodes.PanY = std::clamp(0.5 * (top + bottom) - 0.5 * height / ui.Nodes.Zoom, -MaxNodeCoordinate, MaxNodeCoordinate);
            PanelId panel = PanelId::NODES;
            findPanel("nodes", panel);
            ui.PanelOpen[static_cast<uint32_t>(panel)] = true;
            ui.FocusRequested = true;
            ui.FocusPanel = panel;
            context.Result()["view"] = viewJson(ui.Nodes);
            context.Result()["nodes"] = found;
            return true;
        }

        bool nodeSetView(CommandContext& context)
        {
            NodeEditorView view = context.GetSession().GetUi().Nodes;
            if(const Json* pan = context.Find("pan"))
            {
                if(pan->size() != 2 || !readCoordinate(context, (*pan)[0], "pan[0]", view.PanX) || !readCoordinate(context, (*pan)[1], "pan[1]", view.PanY))
                {
                    return pan->size() != 2 ? context.FailParam("pan", "expected [x, y]") : false;
                }
            }
            if(const Json* zoom = context.Find("zoom"))
            {
                if(!jsonToDouble(*zoom, view.Zoom) || !(view.Zoom >= MinNodeZoom) || !(view.Zoom <= MaxNodeZoom))
                {
                    return context.FailParam("zoom", "expected a number from 0.1 to 4");
                }
            }
            context.GetSession().GetUi().Nodes = view;
            context.Result()["view"] = viewJson(view);
            return true;
        }
    }

    std::vector<Uuid> findFoldedInputs(const Scene& scene, const std::vector<Entity>& readers)
    {
        std::vector<Uuid> found;
        std::unordered_set<Uuid> folded;
        std::unordered_set<Uuid> seen;
        for(const FoldedSource& fold : findFoldedSources(scene))
        {
            folded.insert(scene.GetId(fold.Source));
        }
        for(const Entity reader : readers)
        {
            const BlockComponent* block = reader != NullEntity ? scene.TryGet<BlockComponent>(reader) : nullptr;
            if(block == nullptr)
            {
                continue;
            }
            for(const Uuid& input : block->Inputs)
            {
                if(folded.contains(input) && seen.insert(input).second)
                {
                    found.push_back(input);
                }
            }
        }
        return found;
    }

    bool removeUnreadSources(CommandContext& context, const std::vector<Uuid>& sources, Json& removed)
    {
        return removeUnusedSources(context, sources, removed, false);
    }

    void registerNodeCommands(CommandRegistry& registry)
    {
        const Json view = objectSchema({{"pan", arraySchema(numberSchema("A canvas coordinate."), "The canvas point at the top left corner of the node editor's drawing area: [x, y].")}, {"zoom", numberSchema("Pixels per canvas unit.")}}, "The node editor's view.");
        const Json portRef = objectSchema({{"entity", entitySchema("The node's entity; or"), false}, {"parameter", stringSchema("the parameter whose node it is; or"), false}, {"group", stringSchema("a collapsed group (docs/architecture.md, \"Groups\"): its physical boundary port is the member's port it stands for; its value and ground ports take no link (expand the group to connect inside it)."), false}, {"port", stringSchema("The port's name (node.ports lists a node's ports): \"frame\", \"point/<point>\", \"base\", \"follower\", \"end_i\", \"end_j\", \"body\", \"target\", \"source\", \"in/<k>\", \"in\", \"out\", \"out[<e>]\" (element e of a block's output), \"field/<key>\", \"value\", \"signal/<property>\" and \"signal/<property>.<variable>\" (a signal of a body, the ground, a joint, a driver, a spring-damper or a sensor: also one the node does not show).")}},
                                          "A port: a node (its entity, or a parameter's) and the port's name.");
        const Json portList = arraySchema(objectSchema({{"name", stringSchema("The port's name.")},
                                                        {"kind", stringSchema("physical (a body's frame and points, an element's ends, an actuator's target), field (a bound or exposed field's row), block_input, block_output (out and its element ports out[<e>]), parameter (a parameter's value), signal (a signal port of a mechanism node), signals (its \"signals\" row, which lists its signals).")},
                                                        {"side", stringSchema("Where it is drawn: left, right, or both (a body's frame and points; a link uses the edge facing its other end). An element's two ports face their bodies in the chain.")},
                                                        {"row", integerSchema("Its row on the node, from 0.")},
                                                        {"label", stringSchema("What the diagram writes next to it.")},
                                                        {"width", anySchema("A signal port's, a block input's and a block output's values in one pass (1 ... 16; 0 while unknown); null for the other ports.")},
                                                        {"vector_element", anySchema("An element port's element (a block's out[<e>], a signal port of one variable: 1-based), else null.")},
                                                        {"enabled", booleanSchema("Shown without a link because NodeLayout.ports enables it (node.show_port).")},
                                                        {"links", arraySchema(objectSchema({{"entity", stringSchema("The other end's entity (or \"parameter\": its parameter)."), false}, {"name", stringSchema("Its name."), false}, {"parameter", stringSchema("A parameter's node: its parameter."), false}, {"group", stringSchema("A collapsed group's node: its group."), false}, {"port", anySchema("The other end's port, or null where the link ends at the node as a whole.")}}), "What the port is linked to.")}}),
                                          "The node's ports in order: a body's frame and points, an element's ports, the field rows, the signal ports shown (linked or enabled) and the signals row; a block's inputs, its output and the element ports shown; a parameter's value.");
        const Json output = objectSchema({{"pin", stringSchema("The pin: \"<Component>.<field>\" of the reference field.")},
                                          {"asks", stringSchema("The component the referenced entity must have; empty: any entity.")},
                                          {"target", entityOrNullSchema("What the field holds: an identifier, or null.")},
                                          {"target_name", stringSchema("The name of the node the link leads to; empty if there is none.")},
                                          {"linked", booleanSchema("True if the field names a node that has the component asked for (and, with a point, the point is a row of that node): a link is drawn.")},
                                          {"point_pin", anySchema("The point field that fixes this field (\"Joint.point_i\" for Joint.body_i), or null if the component has none. node.link with it and a point as the target sets both.")},
                                          {"point", entityOrNullSchema("What the point field holds: an attachment point's identifier, or null. While it is set the link ends at the point's row.")}});
        const Json node = objectSchema({{"entity", stringSchema("The entity's identifier.")},
                                        {"name", stringSchema("The entity's name.")},
                                        {"kind", stringSchema("What the node is: ground, body, revolute joint, driver, spring damper, point of interest, ...")},
                                        {"x", numberSchema("The node's left edge on the canvas.")},
                                        {"y", numberSchema("The node's top edge on the canvas (y grows downwards).")},
                                        {"width", numberSchema("Width in canvas units.")},
                                        {"height", numberSchema("Height in canvas units.")},
                                        {"stored", booleanSchema("True: the position is the entity's NodeLayout. False: the automatic layout placed it.")},
                                        {"inputs", arraySchema(stringSchema("A pin's name: a component's name, \"<Component>/<point name>\" (a number \"#2\" from the second equal name on), a field's key (\"SpringDamper.stiffness\"), or a block's pin (\"Block.inputs.0\", \"Block.inputs\" to append, \"Block.source\")."), "The input pins, one per row, as the items name them: the components of the entity that links can lead to, then each attachment point below the entity, then the fields that are bound or exposed, in table order; a block's: its inputs in order, then the free pin.")},
                                        {"input_points", arraySchema(entityOrNullSchema("An attachment point's identifier, or null."), "For each input pin: the attachment point whose row it is, or null for a component's own row.")},
                                        {"input_fields",
                                         arraySchema(anySchema("Null, or an object: field (the key, as field.bind takes it), parameter (the parameter it is bound to, or null), linked (a link from the parameter's node is drawn), exposed (node.expose shows it)."), "For each input pin: the field whose row it is (a bound or exposed field), or null for the other rows.")},
                                        {"input_links", arraySchema(entityOrNullSchema("An entity, or null."), "For each input pin of a block: the entity its value comes from (an input block, a source's entity), or null (the free pin; the pins of other nodes).")},
                                        {"block", anySchema("A block's node: its kind (\"gain\", ...); null for the other nodes.")},
                                        {"output", booleanSchema("The node has an output pin of its own (a block with an output: every kind but scope and actuator).")},
                                        {"outputs", arraySchema(output, "The output pins: the entity's reference fields.")},
                                        {"ports", portList},
                                        {"signal_width", anySchema("A block's values in one pass (1 ... 16; 0 while unknown or for a block without an output); null for the other nodes.")},
                                        {"folded", booleanSchema("A source block drawn as its entity's signal port (no node of its own on the canvas; it stands at the port).")},
                                        {"port", anySchema("A folded source's port: {entity, name, port}; else null.")},
                                        {"group", anySchema("The diagram group the node is in (its name), or null.")},
                                        {"hidden", booleanSchema("A member of a collapsed group (or a folded source of one): not drawn; it stands at its group's place.")}});
        registry.Register({"node.get",
                           "Returns the model as the node editor shows it: the entities that take part in links as nodes with their positions and pins, and the editor's view. Nodes and pins follow from the components' reference fields; a node without a stored position stands where the automatic layout puts it. The diagram's groups are listed with their boundary ports; a collapsed group's members are listed as nodes with hidden true, at its place, and the links that leave it are drawn as its boundary links (stands_for).",
                           objectSchema({}),
                           objectSchema({{"nodes", arraySchema(node, "The nodes of entities in scene order.")},
                                         {"parameters",
                                          arraySchema(objectSchema({{"name", stringSchema("The parameter.")},
                                                                    {"node", stringSchema("The node's name in items: \"parameter:<name>\".")},
                                                                    {"x", numberSchema("The node's left edge.")},
                                                                    {"y", numberSchema("The node's top edge.")},
                                                                    {"width", numberSchema("Width.")},
                                                                    {"height", numberSchema("Height.")},
                                                                    {"stored", booleanSchema("True: placed by hand (node.move with \"parameter\"; the editor data of the document).")},
                                                                    {"links", arraySchema(objectSchema({{"entity", stringSchema("The entity.")}, {"name", stringSchema("Its name.")}, {"field", stringSchema("The bound field.")}}), "The field pins bound to it.")},
                                                                    {"ports", portList},
                                                                    {"group", anySchema("The diagram group the node is in, or null.")},
                                                                    {"hidden", booleanSchema("A member of a collapsed group: not drawn.")}}),
                                                      "The nodes of the settings' number parameters, in the settings' order: there are some while a node shows a field pin (a bound or exposed field).")},
                                         {"links",
                                          arraySchema(objectSchema({{"kind", stringSchema("physical (an element's reference to a body), signal (into a block's input, a source's entity, an actuator's target) or binding (a parameter's value to a field row).")},
                                                                    {"from", anySchema("The end that holds the reference or where the value comes from: as a port's links name it.")},
                                                                    {"to", anySchema("The other end.")},
                                                                    {"fits", booleanSchema("False if the field names an entity of the wrong kind or a point not on the body (a reference to an entity that is no node, or a binding to a parameter that has no node, draws no link).")},
                                                                    {"curve", arraySchema(numberSchema("A canvas coordinate."), "The drawn curve: [x0, y0, x1, y1, x2, y2, x3, y3], its ends and two control points (a cubic Bezier curve); a ground symbol's stem from the element's port.")},
                                                                    {"width", anySchema("A signal link's values in one pass (1 ... 16; 0 while unknown); null for the others.")},
                                                                    {"take", anySchema("The element the input takes of the signal (Block.elements), or null for the whole signal.")},
                                                                    {"ground_symbol", booleanSchema("A link to the ground's frame or point, drawn as a ground symbol beside the element's port.")},
                                                                    {"symbol", anySchema("A ground symbol's box [x0, y0, x1, y1]; null for the other links.")},
                                                                    {"stands_for", anySchema("A collapsed group's boundary link: the links of the model it draws, each {kind, from, to}; null for a link of the model.")}}),
                                                      "Every link the diagram draws (the links of a collapsed group's members are not drawn: its boundary links stand for those that leave it).")},
                                         {"groups",
                                          arraySchema(objectSchema({{"name", stringSchema("The group's name.")},
                                                                    {"collapsed", booleanSchema("Drawn as one node with its boundary ports.")},
                                                                    {"members", arraySchema(stringSchema("An entity's identifier."), "The entities whose nodes it holds, in scene order.")},
                                                                    {"parameters", arraySchema(stringSchema("A parameter."), "The parameters whose nodes it holds.")},
                                                                    {"x", numberSchema("A collapsed group's node, or an expanded group's frame (with its header): the left edge.")},
                                                                    {"y", numberSchema("The top edge.")},
                                                                    {"width", numberSchema("Width.")},
                                                                    {"height", numberSchema("Height.")},
                                                                    {"stored", booleanSchema("True: placed by hand (node.move with \"group\").")},
                                                                    {"ports",
                                                                     arraySchema(objectSchema({{"name", stringSchema("The boundary port's name: \"<member>/<port>\" (physical), \"ground/<port>\", \"in:<node>/<port>\" (a value from outside), \"out:<member>/<port>\" (a member's value that goes out).")},
                                                                                               {"kind", stringSchema("physical, ground, value_in or value_out.")},
                                                                                               {"side", stringSchema("left, right or both.")},
                                                                                               {"row", integerSchema("Its row on the group's node.")},
                                                                                               {"label", stringSchema("What the diagram writes next to it.")},
                                                                                               {"inside", arraySchema(anySchema("A member's port it stands for: {entity, name, port} or {parameter, port}."), "The members' ports it stands for.")},
                                                                                               {"links", arraySchema(anySchema("The other end of a boundary link: as a port's links name it."), "The boundary links drawn at it.")}}),
                                                                                 "A collapsed group's boundary ports (docs/architecture.md, \"Groups\"), in rows: physical, ground, then values in (left) and out (right) sharing rows; none for an expanded group.")}}),
                                                      "The diagram's groups (the document's editor data), in their order.")},
                                         {"truncated", booleanSchema("True if the scene has more nodes than the editor shows (4096).")},
                                         {"view", view}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           nodeGet});
        registry.Register({"node.move",
                           "Puts nodes of the node editor at positions on the canvas. The positions are stored with the entities (the NodeLayout component) and saved with the model; a parameter's node (named by \"parameter\") and a group (named by \"group\": a collapsed group's node, an expanded group's frame, whose members placed by hand move with it by the same offset) in the document's editor data.",
                           objectSchema({{"nodes", arraySchema(objectSchema({{"entity", entitySchema("The node's entity; or"), false}, {"parameter", stringSchema("the parameter whose node it is; or"), false}, {"group", stringSchema("a group (its node while collapsed, its frame while expanded - x and y as node.get gives them: every member moves by the same offset)."), false}, {"x", numberSchema("The left edge.")}, {"y", numberSchema("The top edge.")}}), "The nodes and where they go.")},
                                         {"merge", stringSchema("Consecutive executions with the same string on the same nodes become one step of undo (for a drag)."), false}}),
                           objectSchema({{"changed", booleanSchema("False if every node stood there already.")}, {"moved", integerSchema("Number of nodes whose stored position changed.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"nodes": [{"entity": "crank", "x": 400.0, "y": 60.0}]})"),
                           nodeMove});
        registry.Register({"node.auto_layout",
                           "Gives nodes back to the automatic layout: their stored positions are removed (a node that exposes fields or shows ports keeps them; without either list the parameters' nodes and the groups go back too; \"groups\" names groups whose places go). The automatic layout depends on the scene alone, so a model without stored positions is saved as if the node editor had never been used.",
                           objectSchema({{"entities", arraySchema(entitySchema("An entity."), "The entities; without either list: all, the parameters' nodes and the groups."), false}, {"groups", arraySchema(stringSchema("A group's name."), "Groups whose places go (docs/architecture.md, \"Groups\")."), false}}),
                           objectSchema({{"changed", booleanSchema("False if none of them had a stored position.")}, {"removed", integerSchema("Number of stored positions removed.")}}),
                           CommandEffect::UNDOABLE,
                           example("{}"),
                           nodeAutoLayout});
        registry.Register({"node.link",
                           "Makes a link: the reference field behind an output pin names the target entity. Refused, with the reason, if the target does not have the component the field asks for; nothing changes then. A point field (\"Joint.point_i\", the pin's point_pin in node.get) with an attachment point as the target also sets the body field it fixes to the point's body, and a body field set to a body that the element's point is not on clears that point - in the same step of undo. A list of references (a block's inputs): \"Block.inputs\" appends the target, \"Block.inputs.<k>\" replaces element k (a sum's signs get a + for an appended input); \"Block.source\" is a source block's entity. A block's input takes the whole signal of the target, or with take the element take of a vector (Block.elements, written in the same step of undo; replacing an input without take makes it take the whole signal; an element beyond the target's width is not refused - validation reports it while the width does not allow it).",
                           objectSchema({{"entity", entitySchema("The entity with the pin.")}, {"pin", stringSchema("The pin: \"<Component>.<field>\", like \"Joint.body_i\", a point field like \"Joint.point_i\", or an element of a list like \"Block.inputs.0\".")}, {"target", entitySchema("The entity the link leads to.")}, {"take", integerSchema("For a block's input (Block.inputs, Block.inputs.<k>): the element of the target's signal the input takes, 1 to 16 (1-based); 0 or left out: the whole signal."), false}}),
                           objectSchema({{"changed", booleanSchema("False if the link existed.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank_pin", "pin": "Joint.body_j", "target": "slider"})"),
                           nodeLink});
        registry.Register({"node.unlink",
                           "Removes a link: the reference field behind an output pin becomes empty. The model check then reports a reference that is needed. Unlinking a body field also clears the point field that fixes it (one step of undo); unlinking a point field leaves the body. An element of a list (\"Block.inputs.<k>\") is removed, the elements after it move up, and a sum's sign of that input goes with it, as does the element the input took (Block.elements: the entries of the inputs after it are renumbered, u5 becoming u4) - one step of undo.",
                           objectSchema({{"entity", entitySchema("The entity with the pin.")}, {"pin", stringSchema("The pin: \"<Component>.<field>\", or an element of a list: \"Block.inputs.<k>\".")}}),
                           objectSchema({{"changed", booleanSchema("False if the pin had no link.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank_pin", "pin": "Joint.body_j"})"),
                           nodeUnlink});
        registry.Register({"node.ports",
                           "Returns the ports of one node of the diagram with what each is linked to: the names node.connect, node.disconnect and node.create_linked take.",
                           objectSchema({{"entity", entitySchema("The node's entity; or"), false}, {"parameter", stringSchema("the parameter whose node it is."), false}}),
                           objectSchema({{"node", stringSchema("The node's name in items (\"parameter:<name>\" for a parameter's).")}, {"ports", portList}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "crank_pin"})"),
                           nodePorts});
        registry.Register({"node.connect",
                           "Makes a link between two ports, in either order, in one step of undo: an element's port (a joint's base or follower, a spring-damper's end_i or end_j, a sensor's body) and a body's frame or point/<point> - its body field and point field (a frame clears the point); a driver's body and a body's frame; an actuator's target and a body's frame or a spring-damper's node (as its quantity asks for); a source block's source and a body's frame or any port of a joint, driver, spring-damper or sensor; a block's out and another block's in (appends) or in/<k> (replaces), an element port out[<e>] the same with take e (Block.elements); a signal port signal/<property> or signal/<property>.<variable> of a body, the ground, a joint, a driver, a spring-damper or a sensor and a block's in or in/<k> - the signal's source block, folded into the port (the first in scene order with that entity and quantity, else a new one named <entity>_<quantity> right before the block), linked as the block's input; a parameter's value and a field/<key> row (field.bind). Anything else is refused with the reason, and nothing changes: two ports of one node, two element ports, two body ports (a joint between two bodies: node.create_linked with to), a driver on a point. The fields written are those node.link writes with the pin names. A folded source whose input this replaces is removed in the same step when no block input (a scope's, an actuator's) and no plot curve names it any more (node.link leaves it); a source drawn as a node of its own stays.",
                           objectSchema({{"from", portRef}, {"to", portRef}, {"merge", stringSchema("Consecutive executions with the same string on the same element become one step of undo."), false}}),
                           objectSchema({{"changed", booleanSchema("False if the link existed.")}, {"link", objectSchema({{"element", stringSchema("The entity whose fields were written.")}, {"fields", arraySchema(stringSchema("A pin (\"Joint.body_i\") or a bound field's key."), "What was written, in order.")}})}, {"removed", arraySchema(stringSchema("A source block's identifier."), "The folded sources removed because the replaced input was the last that read them; only when there are some."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"from": {"entity": "crank_pin", "port": "follower"}, "to": {"entity": "slider", "port": "frame"}})"),
                           nodeConnect});
        registry.Register({"node.disconnect",
                           "Removes the links at a port, in one step of undo: an element's port clears its body field and point field (node.unlink of the body field); a body's port removes every link that ends there (each element's fields); a block's input removes that input (node.unlink of Block.inputs.<k>), its output every input drawn from it (those that take the whole output, and those that take an element it shows no port of: an unknown width, an element beyond it; of a folded source, the inputs that name it, drawn from its owner's port), an element port out[<e>] every input that takes element e; a signal port every input drawn from it; a source's source and an actuator's target clear their field; a field row's binding goes (field.unbind), a parameter's value unbinds every field bound to it. A folded source (a signal port's source block) whose inputs go, or that stands at the port, is removed too in the same step when no block input and no plot curve names it any more. \"other\" chooses one link where a port has several.",
                           objectSchema({{"entity", entitySchema("The node's entity; or"), false}, {"parameter", stringSchema("the parameter whose node it is; or"), false}, {"group", stringSchema("a collapsed group: its physical boundary port is the member's port it stands for, its value or ground port every link of the model through it."), false}, {"port", stringSchema("The port.")}, {"other", portRef, false}}),
                           objectSchema({{"changed", booleanSchema("False if the port had no link.")}, {"fields", arraySchema(objectSchema({{"entity", stringSchema("The entity.")}, {"field", stringSchema("The pin or key cleared.")}}), "What was cleared.")}, {"removed", arraySchema(stringSchema("A source block's identifier."), "The folded sources removed because nothing names them any more.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank_pin", "port": "follower"})"),
                           nodeDisconnect});
        registry.Register({"node.create_linked",
                           "Creates an entity and links it to a port (and to a second port) in one step of undo: what the diagram's quick-connect menu does. create.kind: body, ground, joint (create.type: the joint type, revolute if not given), spring_damper, driver, sensor, attachment_point (a point on the body of the port \"from\": no link), block (create.type: the block kind, combine included), scope. From a signal port the new block takes the signal (its folded source); with take, from a whole vector port (signal/<property>, a block's out), it takes that element (a mechanism node's element source). The new entity's first port that connects to \"from\" is linked to it, and with \"to\" another of its ports to \"to\" (a joint or a spring-damper between two bodies). create.through (with kind body): a joint type - a body created linked to \"from\" through a new joint of that type (two entities). With \"at\" the new node is placed there (its NodeLayout), else the chain layout places it. Names as the model tree's create menu gives them, or \"name\". The new entity becomes the selection. A folded source whose input a link replaces goes as with node.connect.",
                           objectSchema({{"from", portRef},
                                         {"create", objectSchema({{"kind", stringSchema("body, ground, joint, spring_damper, driver, sensor, attachment_point, block, scope.")}, {"type", stringSchema("A joint's type; a block's kind."), false}, {"through", stringSchema("With kind body: the type of a joint between the port and the new body."), false}, {"parameter", stringSchema("A parameter block's (or an actuator's) parameter."), false}}, "What to create.")},
                                         {"to", portRef, false},
                                         {"take", integerSchema("From a whole vector port of n values: the element 1 ... n the new link takes; 0 or left out: the whole signal."), false},
                                         {"at", arraySchema(numberSchema("A canvas coordinate."), "Where the new node goes: [x, y] (its top left corner)."), false},
                                         {"name", stringSchema("The new entity's name."), false}}),
                           objectSchema({{"entity", stringSchema("The new entity (with through: the body).")}, {"joint", stringSchema("With through: the new joint."), false}, {"name", stringSchema("Its name.")}, {"changed", booleanSchema("True.")}, {"removed", arraySchema(stringSchema("A source block's identifier."), "The folded sources removed because a replaced input was the last that read them; only when there are some."), false}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"from": {"entity": "crank", "port": "frame"}, "create": {"kind": "sensor"}, "at": [100.0, 400.0]})"),
                           nodeCreateLinked});
        registry.Register({"node.show_port",
                           "Shows or hides a port of a node that has no link (a port with a link is shown either way): a block's element port out[<e>] (e up to its output's width), its whole output out (hidden while unlinked), a mechanism node's signal port signal/<property> or signal/<property>.<variable>. Kept in the entity's NodeLayout.ports, in the node's port order (a NodeLayout that is not placed is made if there is none, and goes again when it holds nothing else), one step of undo. Refused for a port the node does not have, for hiding a port that has a link, and for any other kind of port.",
                           objectSchema({{"entity", entitySchema("The node's entity.")}, {"port", stringSchema("out, out[<e>], signal/<property> or signal/<property>.<variable>.")}, {"shown", booleanSchema("True (the default): shown; false: hidden."), false}}),
                           objectSchema({{"changed", booleanSchema("False if the port was shown (or hidden) already.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"entity": "crank", "port": "signal/position"})"),
                           nodeShowPort});
        registry.Register({"node.focus",
                           "Brings the diagram (the node editor) forward and moves its view so that the nodes of the entities are in the middle of its canvas, at the zoom it has: what the model tree's \"Show in diagram\" does. Refused if none of them is a node. It is not part of the document.",
                           objectSchema({{"entities", arraySchema(entitySchema("An entity."), "The entities.")}}),
                           objectSchema({{"view", view}, {"nodes", integerSchema("How many of the entities are nodes.")}}),
                           CommandEffect::SESSION,
                           example(R"({"entities": ["crank"]})"),
                           nodeFocus});
        registry.Register({"node.set_view",
                           "Sets which part of the canvas the node editor shows. It is not part of the document.",
                           objectSchema({{"pan", arraySchema(numberSchema("A canvas coordinate."), "The canvas point at the top left corner of the drawing area: [x, y]."), false}, {"zoom", numberSchema("Pixels per canvas unit, from 0.1 to 4."), false}}),
                           objectSchema({{"view", view}}),
                           CommandEffect::SESSION,
                           example(R"({"pan": [-100.0, -50.0], "zoom": 1.5})"),
                           nodeSetView});
    }
}
