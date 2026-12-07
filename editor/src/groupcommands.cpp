#include "commandsets.h"

#include <algorithm>
#include <unordered_map>
#include <optional>

#include "mse/editor/diagramgroups.h"
#include "mse/editor/nodegraph.h"

// The commands of the diagram's groups (docs/architecture.md, "Groups"): node.group, node.ungroup, node.rename_group, node.collapse,
// node.expand, node.group_add, node.group_remove; and what entity.destroy, entity.duplicate and the parameters' commands
// do to the groups. A group is a record of the document's editor data "groups" (mse/editor/diagramgroups.h); every
// change is one edit of that member (EDITOR_DATA), so one step of undo. A group a command changes is written with the
// members it uses only (nodes of the diagram that no earlier group holds; entities in scene order, parameters in the
// settings' order); the others are written as read (the members that name nothing included).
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

        // The groups of the document as a command changes them: the records as read (what was left out with a warning is
        // dropped when the member is written: docs/model-format.md, "Editor data"), and which ones changed.
        struct GroupList
        {
            std::vector<DiagramGroup> Groups;
            std::vector<bool> Changed;
        };

        GroupList loadGroups(const Scene& scene)
        {
            GroupList list;
            list.Groups = readDiagramGroups(scene.GetEditorData(), nullptr);
            list.Changed.assign(list.Groups.size(), false);
            return list;
        }

        // Where a member of the editor data stands among the others (the end if it is not there).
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

        // A node a command names: an entity's node (Id) or a parameter's node (Parameter), with its index in the graph.
        struct NodeName
        {
            Uuid Id;
            std::string Parameter;
            int32_t Node = -1;
        };

        bool sameNode(const NodeName& a, const NodeName& b)
        {
            return a.Node == b.Node;
        }

        // The members a group uses after a change, written in its record: the nodes of the diagram it names that no
        // earlier record holds (an entity's node that is no folded source, a number parameter of the settings; each in
        // the first record that names it), entities in the graph's order (scene order), parameters in the settings'.
        // Every changed record is written so; a changed record left without members and parameters is removed.
        void normalize(const Scene& scene, const NodeGraph& graph, GroupList& list)
        {
            std::vector<int32_t> holder(graph.Nodes.size(), -1);
            //lookups by name and by identifier (a damaged file may hold 256 records of 4096 members and parameters)
            std::unordered_map<std::string, int32_t> parameterHolder;
            for(const Property& property : scene.GetSettings().Parameters)
            {
                if(std::holds_alternative<double>(property.Value))
                {
                    parameterHolder.emplace(property.Name, -1);
                }
            }
            std::unordered_map<std::string, int32_t> nodeOf;
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                if(graph.Nodes[i].Parameter.empty() && graph.Nodes[i].Role != NodeRole::GROUP)
                {
                    nodeOf.emplace(graph.Nodes[i].Id.ToString(), static_cast<int32_t>(i));
                }
            }
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                if(!nodeOf.empty())
                {
                    for(const std::string& member : list.Groups[g].Members)
                    {
                        //Members are stored in Uuid::ToString() canonical form (readDiagramGroups, addNodes, duplicate).
                        const auto found = nodeOf.find(member);
                        const int32_t n = found != nodeOf.end() ? found->second : -1;
                        if(n >= 0 && !graph.Nodes[static_cast<uint64_t>(n)].Folded && holder[static_cast<uint64_t>(n)] < 0)
                        {
                            holder[static_cast<uint64_t>(n)] = static_cast<int32_t>(g);
                        }
                    }
                }
                if(!parameterHolder.empty())
                {
                    for(const std::string& parameter : list.Groups[g].Parameters)
                    {
                        //the first record that names it holds it
                        const auto found = parameterHolder.find(parameter);
                        if(found != parameterHolder.end() && found->second < 0)
                        {
                            found->second = static_cast<int32_t>(g);
                        }
                    }
                }
            }
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                if(!list.Changed[g])
                {
                    continue;
                }
                DiagramGroup& group = list.Groups[g];
                group.Members.clear();
                for(uint32_t n = 0; n < graph.Nodes.size(); ++n)
                {
                    if(holder[n] == static_cast<int32_t>(g) && graph.Nodes[n].Parameter.empty())
                    {
                        group.Members.push_back(graph.Nodes[n].Id.ToString());
                    }
                }
                std::vector<std::string> parameters;
                for(const Property& property : scene.GetSettings().Parameters)
                {
                    const auto holderOf = parameterHolder.find(property.Name);
                    const bool mine = holderOf != parameterHolder.end() && holderOf->second == static_cast<int32_t>(g);
                    if(mine && std::holds_alternative<double>(property.Value))
                    {
                        parameters.push_back(property.Name);
                    }
                }
                group.Parameters = std::move(parameters);
            }
            for(uint64_t g = list.Groups.size(); g-- > 0;)
            {
                if(list.Changed[g] && list.Groups[g].Members.empty() && list.Groups[g].Parameters.empty())
                {
                    list.Groups.erase(list.Groups.begin() + static_cast<int64_t>(g));
                    list.Changed.erase(list.Changed.begin() + static_cast<int64_t>(g));
                }
            }
        }

        // Writes the member "groups" as one edit of the editor data (absent while there is no group): every record as the
        // program holds it - a changed one with the members it uses (normalize), the others as read, members that name
        // nothing included. `changed` says whether it changed anything.
        bool writeGroups(CommandContext& context, const GroupList& list, bool& changed)
        {
            const Json& data = context.GetScene().GetEditorData();
            const Json* old = jsonFind(data, GroupsMember);
            Json after = Json::array();
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                after.push_back(diagramGroupToJson(list.Groups[g]));
            }
            Json written = after.empty() ? Json(nullptr) : std::move(after);
            if((old == nullptr && written.is_null()) || (old != nullptr && *old == written))
            {
                changed = false;
                return true;
            }
            SceneEdit edit;
            edit.Kind = EditKind::EDITOR_DATA;
            edit.Field = GroupsMember;
            edit.EditorBefore = old != nullptr ? *old : Json(nullptr);
            edit.EditorAfter = std::move(written);
            edit.IndexBefore = memberIndex(data, GroupsMember);
            edit.IndexAfter = edit.IndexBefore;
            changed = true;
            return context.Apply(std::move(edit));
        }

        // The group a command names by its "group" parameter; refused naming the groups there are (at most 12).
        bool resolveGroup(CommandContext& context, const GroupList& list, const std::string& path, uint32_t& index)
        {
            const std::string name = context.GetString(path);
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                if(list.Groups[g].Name == name)
                {
                    index = g;
                    return true;
                }
            }
            std::string known;
            for(uint32_t g = 0; g < list.Groups.size() && g < 12; ++g)
            {
                known += (known.empty() ? "" : ", ") + list.Groups[g].Name.substr(0, 64);
            }
            known += list.Groups.size() > 12 ? ", ..." : "";
            return context.FailParam(path, "there is no group '" + name.substr(0, 64) + "'" + (known.empty() ? std::string("; the document has no groups (node.group makes one)") : "; the groups: " + known));
        }

        // A name for a group: refused as checkGroupName refuses it, or taken by another group than `except`.
        bool checkName(CommandContext& context, const GroupList& list, const std::string& name, const std::string& path, int32_t except)
        {
            std::string reason;
            if(!checkGroupName(name, reason))
            {
                return context.FailParam(path, reason);
            }
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                if(static_cast<int32_t>(g) != except && list.Groups[g].Name == name)
                {
                    return context.FailParam(path, "the name '" + name.substr(0, 64) + "' is another group's");
                }
            }
            return true;
        }

        // The nodes a list of {"entity"} or {"parameter"} names, each a node of the diagram, none twice; a folded source
        // is refused (it is drawn as its entity's port: its entity's node is grouped).
        bool resolveNodes(CommandContext& context, const NodeGraph& graph, const std::string& key, std::vector<NodeName>& nodes)
        {
            const Json* list = context.Find(key);
            if(list == nullptr || !list->is_array() || list->empty() || list->size() > MaxGroupMembers)
            {
                return context.FailParam(key, "expected 1 to " + std::to_string(MaxGroupMembers) + " nodes");
            }
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                const std::string path = key + "[" + std::to_string(i) + "]";
                const Json& item = (*list)[i];
                const Json* entityParam = jsonFind(item, "entity");
                const Json* parameterParam = jsonFind(item, "parameter");
                if((entityParam == nullptr) == (parameterParam == nullptr))
                {
                    return context.FailParam(path, "a node is an entity (\"entity\") or a parameter's node (\"parameter\"), one of the two");
                }
                NodeName name;
                if(parameterParam != nullptr)
                {
                    jsonToString(*parameterParam, name.Parameter);
                    name.Node = findParameterNode(graph, name.Parameter);
                    if(name.Node < 0)
                    {
                        return context.FailParam(path + ".parameter", "the parameter '" + name.Parameter.substr(0, 64) + "' has no node: the settings' number parameters are nodes while a node shows a field pin (node.expose)");
                    }
                }
                else
                {
                    Entity entity = NullEntity;
                    if(!context.ResolveEntity(*entityParam, path + ".entity", entity))
                    {
                        return false;
                    }
                    name.Id = context.GetScene().GetId(entity);
                    name.Node = findGraphNode(graph, name.Id);
                    if(name.Node < 0)
                    {
                        return context.FailParam(path + ".entity", "the entity is no node of the diagram: it has no component with links (a body, a joint, a driver, a spring-damper, a sensor, a block)");
                    }
                    const GraphNode& node = graph.Nodes[static_cast<uint64_t>(name.Node)];
                    if(node.Folded && node.FoldNode >= 0)
                    {
                        const GraphNode& owner = graph.Nodes[static_cast<uint64_t>(node.FoldNode)];
                        return context.FailParam(path + ".entity", "'" + node.Name.substr(0, 64) + "' is drawn as " + owner.Name.substr(0, 64) + "'s port: group " + owner.Name.substr(0, 64));
                    }
                }
                if(std::any_of(nodes.begin(), nodes.end(), [&name](const NodeName& other)
                               {
                                   return sameNode(other, name);
                               }))
                {
                    return context.FailParam(path, "the node is named twice");
                }
                nodes.push_back(std::move(name));
            }
            return true;
        }

        // Whether a record names a node (as a member or a parameter).
        bool names(const DiagramGroup& group, const NodeName& node)
        {
            if(!node.Parameter.empty())
            {
                return std::find(group.Parameters.begin(), group.Parameters.end(), node.Parameter) != group.Parameters.end();
            }
            const std::string id = node.Id.ToString();
            return std::find(group.Members.begin(), group.Members.end(), id) != group.Members.end();
        }

        // The node as a result names it: {"entity": <id>, "name": <name>} or {"parameter": <name>}.
        Json nodeJson(const NodeGraph& graph, const NodeName& node)
        {
            Json json = Json::object();
            if(!node.Parameter.empty())
            {
                json["parameter"] = node.Parameter;
            }
            else
            {
                json["entity"] = node.Id.ToString();
                json["name"] = graph.Nodes[static_cast<uint64_t>(node.Node)].Name;
            }
            return json;
        }

        // Takes the nodes out of every record but `keep` that names them (the moved ones listed with the group that held
        // them: the first record that names a node holds it).
        void takeFromOthers(GroupList& list, const NodeGraph& graph, const std::vector<NodeName>& nodes, int32_t keep, Json& moved)
        {
            for(const NodeName& node : nodes)
            {
                bool first = true;
                for(uint32_t g = 0; g < list.Groups.size(); ++g)
                {
                    DiagramGroup& group = list.Groups[g];
                    if(!names(group, node))
                    {
                        continue;
                    }
                    if(static_cast<int32_t>(g) == keep)
                    {
                        first = false;
                        continue;
                    }
                    if(first)
                    {
                        Json item = nodeJson(graph, node);
                        item["group"] = group.Name;
                        moved.push_back(std::move(item));
                        first = false;
                    }
                    if(!node.Parameter.empty())
                    {
                        group.Parameters.erase(std::remove(group.Parameters.begin(), group.Parameters.end(), node.Parameter), group.Parameters.end());
                    }
                    else
                    {
                        group.Members.erase(std::remove(group.Members.begin(), group.Members.end(), node.Id.ToString()), group.Members.end());
                    }
                    list.Changed[g] = true;
                }
            }
        }

        void addNodes(DiagramGroup& group, const std::vector<NodeName>& nodes)
        {
            for(const NodeName& node : nodes)
            {
                if(names(group, node))
                {
                    continue;
                }
                if(!node.Parameter.empty())
                {
                    group.Parameters.push_back(node.Parameter);
                }
                else
                {
                    group.Members.push_back(node.Id.ToString());
                }
            }
        }

        // The members of a record as a result lists them (the nodes it uses).
        Json membersJson(const NodeGraph& graph, const DiagramGroup& group)
        {
            Json members = Json::array();
            for(const std::string& member : group.Members)
            {
                const std::optional<Uuid> id = Uuid::Parse(member);
                if(!id.has_value())
                {
                    continue;
                }
                const int32_t n = findGraphNode(graph, *id);
                if(n >= 0)
                {
                    members.push_back(nodeJson(graph, {*id, std::string(), n}));
                }
            }
            for(const std::string& parameter : group.Parameters)
            {
                Json item = Json::object();
                item["parameter"] = parameter;
                members.push_back(std::move(item));
            }
            return members;
        }

        bool nodeGroup(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            std::vector<NodeName> nodes;
            if(!resolveNodes(context, graph, "nodes", nodes))
            {
                return false;
            }
            if(list.Groups.size() >= MaxDiagramGroups)
            {
                return context.FailParam("nodes", "a document has at most " + std::to_string(MaxDiagramGroups) + " groups");
            }
            std::string name = context.GetString("name");
            if(context.Find("name") != nullptr)
            {
                if(!checkName(context, list, name, "name", -1))
                {
                    return false;
                }
            }
            else
            {
                // "group", "group 2", ...: the first that is free
                for(uint32_t k = 1; k <= MaxDiagramGroups + 1; ++k)
                {
                    name = k == 1 ? std::string("group") : "group " + std::to_string(k);
                    if(std::none_of(list.Groups.begin(), list.Groups.end(), [&name](const DiagramGroup& group)
                                    {
                                        return group.Name == name;
                                    }))
                    {
                        break;
                    }
                }
            }
            Json moved = Json::array();
            takeFromOthers(list, graph, nodes, -1, moved);
            DiagramGroup group;
            group.Name = name;
            const Json* collapsed = context.Find("collapsed");
            group.Collapsed = collapsed != nullptr && collapsed->is_boolean() && collapsed->get<bool>();
            addNodes(group, nodes);
            list.Groups.push_back(group);
            list.Changed.push_back(true);
            normalize(scene, graph, list);
            bool changed = false;
            if(!writeGroups(context, list, changed))
            {
                return false;
            }
            context.Result()["name"] = name;
            context.Result()["members"] = membersJson(graph, list.Groups.back());
            context.Result()["moved"] = std::move(moved);
            context.Result()["changed"] = changed;
            return true;
        }

        bool nodeUngroup(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            uint32_t g = 0;
            if(!resolveGroup(context, list, "group", g))
            {
                return false;
            }
            const Json members = membersJson(graph, list.Groups[g]);
            list.Groups.erase(list.Groups.begin() + g);
            list.Changed.erase(list.Changed.begin() + g);
            bool changed = false;
            if(!writeGroups(context, list, changed))
            {
                return false;
            }
            context.Result()["members"] = members;
            return true;
        }

        bool nodeRenameGroup(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            uint32_t g = 0;
            const std::string name = context.GetString("name");
            if(!resolveGroup(context, list, "group", g) || !checkName(context, list, name, "name", static_cast<int32_t>(g)))
            {
                return false;
            }
            bool changed = false;
            if(list.Groups[g].Name != name)
            {
                list.Groups[g].Name = name;
                list.Changed[g] = true;
                normalize(scene, graph, list);
                if(!writeGroups(context, list, changed))
                {
                    return false;
                }
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool setCollapsed(CommandContext& context, bool collapsed)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            uint32_t g = 0;
            if(!resolveGroup(context, list, "group", g))
            {
                return false;
            }
            bool changed = false;
            if(list.Groups[g].Collapsed != collapsed)
            {
                list.Groups[g].Collapsed = collapsed;
                list.Changed[g] = true;
                normalize(scene, graph, list);
                if(!writeGroups(context, list, changed))
                {
                    return false;
                }
            }
            context.Result()["changed"] = changed;
            return true;
        }

        bool nodeCollapse(CommandContext& context)
        {
            return setCollapsed(context, true);
        }

        bool nodeExpand(CommandContext& context)
        {
            return setCollapsed(context, false);
        }

        bool nodeGroupAdd(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            uint32_t g = 0;
            std::vector<NodeName> nodes;
            if(!resolveGroup(context, list, "group", g) || !resolveNodes(context, graph, "nodes", nodes))
            {
                return false;
            }
            Json moved = Json::array();
            takeFromOthers(list, graph, nodes, static_cast<int32_t>(g), moved);
            Json added = Json::array();
            for(const NodeName& node : nodes)
            {
                if(!names(list.Groups[g], node))
                {
                    added.push_back(nodeJson(graph, node));
                }
            }
            addNodes(list.Groups[g], nodes);
            list.Changed[g] = true;
            normalize(scene, graph, list);
            bool changed = false;
            if(!writeGroups(context, list, changed))
            {
                return false;
            }
            context.Result()["added"] = std::move(added);
            context.Result()["moved"] = std::move(moved);
            context.Result()["changed"] = changed;
            return true;
        }

        bool nodeGroupRemove(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const NodeGraph graph = buildNodePorts(scene);
            GroupList list = loadGroups(scene);
            uint32_t g = 0;
            std::vector<NodeName> nodes;
            if(!resolveGroup(context, list, "group", g) || !resolveNodes(context, graph, "nodes", nodes))
            {
                return false;
            }
            DiagramGroup& group = list.Groups[g];
            Json removed = Json::array();
            for(uint64_t i = 0; i < nodes.size(); ++i)
            {
                const NodeName& node = nodes[i];
                if(!names(group, node))
                {
                    return context.FailParam("nodes[" + std::to_string(i) + "]", "'" + (node.Parameter.empty() ? graph.Nodes[static_cast<uint64_t>(node.Node)].Name : node.Parameter).substr(0, 64) + "' is not in the group '" + group.Name.substr(0, 64) + "'");
                }
                if(!node.Parameter.empty())
                {
                    group.Parameters.erase(std::remove(group.Parameters.begin(), group.Parameters.end(), node.Parameter), group.Parameters.end());
                }
                else
                {
                    group.Members.erase(std::remove(group.Members.begin(), group.Members.end(), node.Id.ToString()), group.Members.end());
                }
                removed.push_back(nodeJson(graph, node));
            }
            list.Changed[g] = true;
            const uint64_t before = list.Groups.size();
            normalize(scene, graph, list);
            const bool ungrouped = list.Groups.size() < before;
            bool changed = false;
            if(!writeGroups(context, list, changed))
            {
                return false;
            }
            context.Result()["removed"] = std::move(removed);
            context.Result()["ungrouped"] = ungrouped;
            context.Result()["changed"] = changed;
            return true;
        }
    }

    bool placeGroups(CommandContext& context, const std::vector<GroupPlace>& places, uint32_t& changedCount)
    {
        const Scene& scene = context.GetScene();
        GroupList list = loadGroups(scene);
        changedCount = 0;
        for(const GroupPlace& place : places)
        {
            for(uint32_t g = 0; g < list.Groups.size(); ++g)
            {
                DiagramGroup& group = list.Groups[g];
                if(group.Name != place.Name || (group.Placed == place.Placed && (!place.Placed || (group.X == place.X && group.Y == place.Y))))
                {
                    continue;
                }
                group.Placed = place.Placed;
                group.X = place.Placed ? place.X : 0.0;
                group.Y = place.Placed ? place.Y : 0.0;
                list.Changed[g] = true;
                ++changedCount;
            }
        }
        if(changedCount == 0)
        {
            return true;
        }
        normalize(scene, buildNodePorts(scene), list);
        bool changed = false;
        return writeGroups(context, list, changed);
    }

    bool keepGroupsAfterDestroy(CommandContext& context, const std::vector<Uuid>& gone)
    {
        const Scene& scene = context.GetScene();
        GroupList list = loadGroups(scene);
        bool any = false;
        for(uint32_t g = 0; g < list.Groups.size(); ++g)
        {
            for(const Uuid& id : gone)
            {
                const std::string text = id.ToString();
                if(std::find(list.Groups[g].Members.begin(), list.Groups[g].Members.end(), text) != list.Groups[g].Members.end())
                {
                    list.Changed[g] = true;
                    any = true;
                }
            }
        }
        if(!any)
        {
            return true;
        }
        normalize(scene, buildNodePorts(scene), list);
        bool changed = false;
        return writeGroups(context, list, changed);
    }

    bool keepGroupsAfterDuplicate(CommandContext& context, const std::vector<std::pair<Uuid, Uuid>>& copies)
    {
        const Scene& scene = context.GetScene();
        GroupList list = loadGroups(scene);
        bool any = false;
        for(uint32_t g = 0; g < list.Groups.size(); ++g)
        {
            DiagramGroup& group = list.Groups[g];
            for(const auto& [original, copy] : copies)
            {
                if(std::find(group.Members.begin(), group.Members.end(), original.ToString()) != group.Members.end())
                {
                    group.Members.push_back(copy.ToString());
                    list.Changed[g] = true;
                    any = true;
                }
            }
        }
        if(!any)
        {
            return true;
        }
        normalize(scene, buildNodePorts(scene), list);
        bool changed = false;
        return writeGroups(context, list, changed);
    }

    bool keepGroupsAfterParameters(CommandContext& context, const std::string& from, const std::string& to)
    {
        const Scene& scene = context.GetScene();
        GroupList list = loadGroups(scene);
        bool any = false;
        for(uint32_t g = 0; g < list.Groups.size(); ++g)
        {
            DiagramGroup& group = list.Groups[g];
            for(std::string& parameter : group.Parameters)
            {
                if(parameter == from)
                {
                    parameter = to;
                    list.Changed[g] = true;
                    any = true;
                }
            }
        }
        if(!any)
        {
            return true;
        }
        normalize(scene, buildNodePorts(scene), list);
        bool changed = false;
        return writeGroups(context, list, changed);
    }

    bool keepGroupsAfterParameterRemoval(CommandContext& context)
    {
        // a changed record keeps only the number parameters the settings have (normalize)
        const Scene& scene = context.GetScene();
        GroupList list = loadGroups(scene);
        bool any = false;
        for(uint32_t g = 0; g < list.Groups.size(); ++g)
        {
            for(const std::string& parameter : list.Groups[g].Parameters)
            {
                const bool kept = std::any_of(scene.GetSettings().Parameters.begin(), scene.GetSettings().Parameters.end(), [&parameter](const Property& property)
                                              {
                                                  return property.Name == parameter && std::holds_alternative<double>(property.Value);
                                              });
                if(!kept)
                {
                    list.Changed[g] = true;
                    any = true;
                }
            }
        }
        if(!any)
        {
            return true;
        }
        normalize(scene, buildNodePorts(scene), list);
        bool changed = false;
        return writeGroups(context, list, changed);
    }

    void registerGroupCommands(CommandRegistry& registry)
    {
        const Json nodeList = arraySchema(objectSchema({{"entity", entitySchema("A node's entity; or"), false}, {"parameter", stringSchema("a parameter whose node it is."), false}}), "The nodes: entities' nodes and parameters' nodes of the diagram (a folded source is drawn as its entity's port: group that entity).");
        const Json nodeResults = arraySchema(objectSchema({{"entity", stringSchema("An entity's identifier; or"), false}, {"name", stringSchema("its name."), false}, {"parameter", stringSchema("A parameter whose node it is."), false}}), "Nodes.");
        const Json movedSchema = arraySchema(objectSchema({{"entity", stringSchema("An entity's identifier; or"), false}, {"name", stringSchema("its name."), false}, {"parameter", stringSchema("A parameter whose node it is."), false}, {"group", stringSchema("The group that held it.")}}), "The nodes taken from other groups (a group left with no node is removed).");
        const Json groupName = stringSchema("The group's name.");
        const Json changed = booleanSchema("False if it was so already (then there is no step of undo).");
        registry.Register({"node.group",
                           "Makes a group of nodes of the diagram (docs/architecture.md, \"Groups\"): a named set of nodes that can be collapsed into one node, kept in the document's editor data (saved with the model; the simulation and the exported program ignore it). A node is in one group at most: nodes in another group move into the new one (a group left with none is removed). The name is the given one or the first free of \"group\", \"group 2\", ...; refused: a name taken, empty, longer than 256 bytes or with control characters, a node that is no node of the diagram (a folded source: group its entity), more than 256 groups. One step of undo.",
                           objectSchema({{"nodes", nodeList}, {"name", stringSchema("The group's name."), false}, {"collapsed", booleanSchema("True: the group is collapsed at once; default false."), false}}),
                           objectSchema({{"name", groupName}, {"members", nodeResults}, {"moved", movedSchema}, {"changed", booleanSchema("True.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"nodes": [{"entity": "crank_pin"}, {"entity": "crank"}], "name": "crank"})"),
                           nodeGroup});
        registry.Register({"node.ungroup",
                           "Removes a group: its nodes stay in the diagram where the layout puts them (a node placed by hand keeps its place; the group's place goes). One step of undo.",
                           objectSchema({{"group", groupName}}),
                           objectSchema({{"members", nodeResults}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links"})"),
                           nodeUngroup});
        registry.Register({"node.rename_group",
                           "Renames a group; refused as node.group refuses a name. One step of undo.",
                           objectSchema({{"group", groupName}, {"name", stringSchema("The new name.")}}),
                           objectSchema({{"changed", changed}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links", "name": "rod and slider"})"),
                           nodeRenameGroup});
        registry.Register({"node.collapse",
                           "Collapses a group: the diagram draws it as one node with its boundary ports (a port per member's port a link from outside reaches, per port of the ground its members use, per value that comes in and per value that goes out) and hides its members and the links between them. The collapsed state is saved with the model. One step of undo.",
                           objectSchema({{"group", groupName}}),
                           objectSchema({{"changed", changed}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links"})"),
                           nodeCollapse});
        registry.Register({"node.expand",
                           "Expands a collapsed group: its members are drawn again, inside the group's frame. One step of undo.",
                           objectSchema({{"group", groupName}}),
                           objectSchema({{"changed", changed}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links"})"),
                           nodeExpand});
        registry.Register({"node.group_add",
                           "Adds nodes to a group, taking them from another group as node.group does. One step of undo.",
                           objectSchema({{"group", groupName}, {"nodes", nodeList}}),
                           objectSchema({{"added", nodeResults}, {"moved", movedSchema}, {"changed", changed}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links", "nodes": [{"entity": "slider"}]})"),
                           nodeGroupAdd});
        registry.Register({"node.group_remove",
                           "Takes nodes out of a group; a group left with no node is removed. Refused for a node that is not in the group. One step of undo.",
                           objectSchema({{"group", groupName}, {"nodes", nodeList}}),
                           objectSchema({{"removed", nodeResults}, {"ungrouped", booleanSchema("True if the group was removed because no node was left in it.")}, {"changed", changed}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"group": "links", "nodes": [{"entity": "rod"}]})"),
                           nodeGroupRemove});
    }
}
