#include "nodegraph.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>

#include "mse/editor/diagramgroups.h"
#include "mse/scene/attachment.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/blockwidths.h"
#include "mse/scene/components.h"
#include "mse/scene/fieldbinding.h"

namespace mse::editor
{
    namespace
    {
        // An end of a link: its anchor and the direction a curve leaves it in (+1 to the right, -1 to the left); a port
        // of -1 is the node's header.
        void anchorOf(const NodeGraph& graph, uint32_t index, int32_t port, bool right, double& x, double& y, double& direction)
        {
            const GraphNode& node = graph.Nodes[index];
            if(port < 0)
            {
                x = right ? node.X + node.Width : node.X;
                y = node.Y + getPortOffset(node, -1);
            }
            else
            {
                getPortAnchor(node, static_cast<uint32_t>(port), right, x, y);
            }
            direction = right ? 1.0 : -1.0;
        }

        // How far the control points leave the ends (docs/architecture.md, "The chain layout and link geometry"): against both directions (the end behind the
        // start, and the start behind the end) an S by the height, else by the width.
        double getLinkBend(double x0, double y0, double from, double x3, double y3, double to)
        {
            const double dx = x3 - x0;
            const bool back = from * dx < 0.0 && to * -dx < 0.0;
            return back ? std::max(LinkBackBendMin, LinkBackBendFactor * std::fabs(y3 - y0)) : std::max(LinkBendMin, std::min(LinkBendMax, LinkBendFactor * std::fabs(dx)));
        }
    }

    namespace
    {
        // A reference field that node.link writes: an entity reference, or a list of them (a block's inputs), that
        // commands may write, outside the components every entity has (the hierarchy's parent is not a link of the
        // model).
        bool isLinkField(const ComponentInfo& component, const FieldInfo& field)
        {
            return (field.Type == FieldType::ENTITY || field.Type == FieldType::ENTITIES) && !field.ReadOnly && !component.Required && !component.Singleton && !component.Key;
        }

        // A reference field that makes an output pin: a single reference that is no point field (a point field is
        // drawn on the row of the body field it fixes; a list is a block's, whose node is of its own kind).
        bool isPinField(const ComponentInfo& component, const FieldInfo& field)
        {
            return field.Type == FieldType::ENTITY && isLinkField(component, field) && field.BodyField == nullptr;
        }

        // The components that some pin field asks for, in table order.
        const std::vector<const ComponentInfo*>& getAskedComponents()
        {
            static const std::vector<const ComponentInfo*> asked = []()
            {
                std::vector<const ComponentInfo*> list;
                for(const ComponentInfo& candidate : getComponentTable())
                {
                    bool found = false;
                    for(const ComponentInfo& component : getComponentTable())
                    {
                        for(const FieldInfo& field : component.Fields)
                        {
                            found = found || (isPinField(component, field) && field.RequiredComponent != nullptr && std::string_view(field.RequiredComponent) == candidate.Name);
                        }
                    }
                    if(found)
                    {
                        list.push_back(&candidate);
                    }
                }
                return list;
            }();
            return asked;
        }

        // The port components (isPortComponent), each with the component of the body its entities lie below (the
        // component the fixed body field asks for), in table order.
        struct PortComponent
        {
            const ComponentInfo* Port = nullptr;
            const ComponentInfo* Owner = nullptr;
        };
        const std::vector<PortComponent>& getPortComponents()
        {
            static const std::vector<PortComponent> ports = []()
            {
                std::vector<PortComponent> list;
                for(const ComponentInfo& candidate : getComponentTable())
                {
                    const ComponentInfo* owner = nullptr;
                    bool asked = false;
                    bool askedByPin = false;
                    for(const ComponentInfo& component : getComponentTable())
                    {
                        for(const FieldInfo& field : component.Fields)
                        {
                            if(!isLinkField(component, field) || field.RequiredComponent == nullptr || std::string_view(field.RequiredComponent) != candidate.Name)
                            {
                                continue;
                            }
                            if(field.BodyField == nullptr)
                            {
                                askedByPin = true;
                                continue;
                            }
                            asked = true;
                            const FieldInfo* bodyField = findField(component, field.BodyField);
                            if(owner == nullptr && bodyField != nullptr && bodyField->RequiredComponent != nullptr)
                            {
                                owner = findComponent(bodyField->RequiredComponent);
                            }
                        }
                    }
                    if(asked && !askedByPin && owner != nullptr)
                    {
                        list.push_back({&candidate, owner});
                    }
                }
                return list;
            }();
            return ports;
        }

        // The nearest ancestor of `entity` (not the entity) with the component `owner`; NullEntity if none.
        Entity findOwner(const Scene& scene, Entity entity, const ComponentInfo& owner)
        {
            Entity current = scene.GetParent(entity);
            for(uint32_t depth = 0; current != NullEntity && depth < MaxHierarchyDepth; ++depth)
            {
                if(scene.HasComponent(current, owner))
                {
                    return current;
                }
                current = scene.GetParent(current);
            }
            return NullEntity;
        }

        std::string lowerWords(std::string_view name)
        {
            //"SpringDamper" -> "spring damper"
            std::string text;
            for(char c : name)
            {
                if(c >= 'A' && c <= 'Z')
                {
                    if(!text.empty())
                    {
                        text += ' ';
                    }
                    text += static_cast<char>(c - 'A' + 'a');
                }
                else
                {
                    text += c;
                }
            }
            return text;
        }

        // What the node is called besides its name. Only the wording looks at particular fields (a ground, a
        // joint's type); pins and links do not.
        std::string describeKind(const Scene& scene, Entity entity, const std::vector<const ComponentInfo*>& components)
        {
            std::string kind;
            for(const ComponentInfo* component : components)
            {
                std::string part = lowerWords(component->Name);
                const void* instance = scene.GetComponent(entity, *component);
                if(const FieldInfo* ground = findField(*component, "ground"); ground != nullptr && ground->Type == FieldType::BOOL && std::get<bool>(ground->Get(instance)))
                {
                    part = "ground";
                }
                if(const FieldInfo* type = findField(*component, "type"); type != nullptr && type->Type == FieldType::ENUM)
                {
                    const int64_t value = std::get<int64_t>(type->Get(instance));
                    if(value >= 0 && static_cast<uint64_t>(value) < type->EnumValues.size())
                    {
                        part = std::string(type->EnumValues[static_cast<uint64_t>(value)].Name) + " " + part;
                    }
                }
                kind += (kind.empty() ? "" : ", ") + part;
            }
            return kind;
        }

        // The diagram's canvas in the default layout at 1600 x 900 when the bounds of docs/architecture.md, "The diagram's measures" were measured
        // (pixels): the band of blocks goes where the diagram fits it best.
        constexpr double LayoutCanvasWidth = 877.0;
        constexpr double LayoutCanvasHeight = 342.0;
        // The arrangements of the band of blocks that placeChain weighs: those that fit the canvas at this part of the
        // best one's zoom at least.
        constexpr double BandZoomShare = 0.9;
        // Graphs of more nodes keep the facing edges of their links (chooseLinkEdges), which looks at a curve in
        // EdgeCheckSamples pieces.
        constexpr uint32_t MaxEdgeCheckNodes = 256;
        constexpr uint32_t EdgeCheckSamples = 24;
        // The contracted graph's search (placeFlow) for graphs of at most FlowSearchNodes nodes, in FlowSearchRounds
        // rounds at most.
        constexpr uint32_t FlowSearchNodes = 64;
        constexpr uint32_t FlowSearchRounds = 8;
        // The search's work in all (placeFlow): evaluations of a layout counted as its links times its nodes, at most this
        // many (the feature scene's six groups collapsed take about 1.3 million: 4,500 evaluations of 26 links and 11
        // nodes; a contracted graph of 64 nodes and 200 links gets some 1,500 evaluations, about half a second).
        constexpr uint64_t FlowSearchWork = 20000000;
        // The readable zoom of docs/architecture.md, "The diagram's measures" (row labels drawn, node titles about 8.5 px): the search's fit zoom
        // counts up to it.
        constexpr double FlowReadableZoom = 0.65;

        // The table of ports (docs/architecture.md, "Diagram ports and port names"): which reference field of which component is which port of its node.
        // A pair (a joint's, a spring-damper's two ends) is drawn on one row, each end on the side that faces its body
        // in the chain; a single port on the right. Any other reference field gets a port named after the field, on
        // the right (portRuleOf).
        struct PortRule
        {
            const char* Component;
            const char* Field;
            const char* Port;
            // the other end of a pair (its field), or nullptr
            const char* Pair;
            bool First;
        };
        constexpr PortRule PortRules[] = {
            {"Joint", "body_i", "base", "body_j", true},
            {"Joint", "body_j", "follower", "body_i", false},
            {"SpringDamper", "body_i", "end_i", "body_j", true},
            {"SpringDamper", "body_j", "end_j", "body_i", false},
            {"Force", "body_i", "end_i", "body_j", true},
            {"Force", "body_j", "end_j", "body_i", false},
            {"Driver", "body", "body", nullptr, true},
            {"PointOfInterest", "body", "body", nullptr, true},
            {"Block", "target", "target", nullptr, true},
        };

        const PortRule* portRuleOf(std::string_view component, std::string_view field)
        {
            for(const PortRule& rule : PortRules)
            {
                if(component == rule.Component && field == rule.Field)
                {
                    return &rule;
                }
            }
            return nullptr;
        }

        // A node's role by the first component of the table that makes it one (an entity with several: the first).
        NodeRole roleOf(const Scene& scene, Entity entity)
        {
            if(scene.TryGet<BodyComponent>(entity) != nullptr)
            {
                return NodeRole::BODY;
            }
            if(scene.TryGet<JointComponent>(entity) != nullptr)
            {
                return NodeRole::JOINT;
            }
            if(scene.TryGet<SpringDamperComponent>(entity) != nullptr)
            {
                return NodeRole::SPRING_DAMPER;
            }
            if(scene.TryGet<ForceComponent>(entity) != nullptr)
            {
                return NodeRole::FORCE;
            }
            if(scene.TryGet<DriverComponent>(entity) != nullptr)
            {
                return NodeRole::DRIVER;
            }
            if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
            {
                return NodeRole::SENSOR;
            }
            return NodeRole::OTHER;
        }

        double widthOf(NodeRole role)
        {
            switch(role)
            {
            case NodeRole::BODY:
                return BodyNodeWidth;
            case NodeRole::BLOCK:
                return BlockNodeWidth;
            case NodeRole::PARAMETER:
                return ParameterNodeWidth;
            default:
                break;
            }
            return ElementNodeWidth;
        }

        //"SpringDamper.stiffness" -> "stiffness", "Body.force.x" -> "force.x"
        std::string fieldLabel(const std::string& key)
        {
            const uint64_t dot = key.find('.');
            return dot == std::string::npos ? key : key.substr(dot + 1);
        }

        // The body node an output's link ends at (its target's node, if that is a body's and the link fits), or -1.
        int32_t bodyOfOutput(const NodeGraph& graph, const NodeOutput& output)
        {
            if(output.TargetNode < 0 || !output.Fits || !output.TargetField.empty() || !output.Parameter.empty())
            {
                return -1;
            }
            return graph.Nodes[static_cast<uint64_t>(output.TargetNode)].Role == NodeRole::BODY ? output.TargetNode : -1;
        }

        // The two body nodes of an element with a pair of ports (a joint, a spring-damper: the outputs of the pair's
        // first rule), -1 where an end is not set to a body; false if the node has no pair.
        bool findPairBodies(const NodeGraph& graph, const GraphNode& node, int32_t& first, int32_t& second, int32_t& firstOutput, int32_t& secondOutput)
        {
            first = -1;
            second = -1;
            firstOutput = -1;
            secondOutput = -1;
            for(uint32_t k = 0; k < node.Outputs.size(); ++k)
            {
                const PortRule* rule = portRuleOf(node.Outputs[k].Component, node.Outputs[k].Field);
                if(rule == nullptr || rule->Pair == nullptr || node.Outputs[k].Component != (node.Role == NodeRole::JOINT ? "Joint" : (node.Role == NodeRole::FORCE ? "Force" : "SpringDamper")))
                {
                    continue;
                }
                (rule->First ? firstOutput : secondOutput) = static_cast<int32_t>(k);
                (rule->First ? first : second) = bodyOfOutput(graph, node.Outputs[k]);
            }
            return firstOutput >= 0 && secondOutput >= 0;
        }

        // The chain (docs/architecture.md, "The chain layout and link geometry"): a breadth-first search over the joints from the ground (the first
        // body with ground set, else the first body), the neighbours of a body in the scene order of the joints; every
        // body it reaches gets its depth and band 0. Bodies not reached are parts of their own, each searched from its
        // first body in scene order: bands 1, 2, ... Bounded by one search over the bodies and joints.
        void findChain(NodeGraph& graph)
        {
            std::vector<uint32_t> bodies;
            std::vector<uint32_t> joints;
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                graph.Nodes[i].Depth = -1;
                graph.Nodes[i].Band = -1;
                if(graph.Nodes[i].Role == NodeRole::BODY)
                {
                    bodies.push_back(i);
                }
                else if(graph.Nodes[i].Role == NodeRole::JOINT)
                {
                    joints.push_back(i);
                }
            }
            if(bodies.empty())
            {
                return;
            }
            // the kinematic edges: joints whose two ends name bodies
            struct Edge
            {
                int32_t A = -1;
                int32_t B = -1;
            };
            std::vector<Edge> edges;
            for(const uint32_t j : joints)
            {
                Edge edge;
                int32_t firstOutput = -1;
                int32_t secondOutput = -1;
                if(findPairBodies(graph, graph.Nodes[j], edge.A, edge.B, firstOutput, secondOutput) && edge.A >= 0 && edge.B >= 0 && edge.A != edge.B)
                {
                    edges.push_back(edge);
                }
            }
            uint32_t ground = bodies[0];
            for(const uint32_t b : bodies)
            {
                if(graph.Nodes[b].Ground)
                {
                    ground = b;
                    break;
                }
            }
            std::vector<uint32_t> roots = {ground};
            for(const uint32_t b : bodies)
            {
                if(b != ground)
                {
                    roots.push_back(b);
                }
            }
            int32_t band = 0;
            std::vector<uint32_t> queue;
            for(const uint32_t root : roots)
            {
                if(graph.Nodes[root].Depth >= 0)
                {
                    continue;
                }
                graph.Nodes[root].Depth = 0;
                graph.Nodes[root].Band = band;
                queue.assign(1, root);
                for(uint64_t at = 0; at < queue.size(); ++at)
                {
                    const uint32_t body = queue[at];
                    for(const Edge& edge : edges)
                    {
                        const int32_t other = static_cast<uint32_t>(edge.A) == body ? edge.B : (static_cast<uint32_t>(edge.B) == body ? edge.A : -1);
                        if(other >= 0 && graph.Nodes[static_cast<uint64_t>(other)].Depth < 0)
                        {
                            graph.Nodes[static_cast<uint64_t>(other)].Depth = graph.Nodes[body].Depth + 1;
                            graph.Nodes[static_cast<uint64_t>(other)].Band = band;
                            queue.push_back(static_cast<uint32_t>(other));
                        }
                    }
                }
                ++band;
            }
        }

        // The ports a node shows besides those it always has: its signal ports and a block's element ports that have
        // a link or are enabled (NodeLayout.ports), and whether a block's whole output is hidden (docs/architecture.md, "Diagram ports and port names",
        // 3.4, 4.4). Found by buildGraph before the ports are assigned.
        struct ShownPorts
        {
            std::vector<std::string> LinkedSignals;
            std::vector<std::string> EnabledSignals;
            std::vector<uint32_t> LinkedElements;
            std::vector<uint32_t> EnabledElements;
            bool HideOutput = false;
        };

        bool contains(const std::vector<std::string>& list, std::string_view name)
        {
            return std::find(list.begin(), list.end(), name) != list.end();
        }

        // The ports of every node (docs/architecture.md, "Diagram ports and port names") with their rows, sides and labels; and each node's height. A
        // body's own row and its points' rows are two-sided, at rows 0, 1, ...; an element's pair of ports shares a
        // row, the end whose body is nearer the ground (smaller depth; on equal depth, or with an end not set, the
        // pair's first) on the left; single ports on the right, one row each; field rows on the left after them. A
        // mechanism node's signal ports (docs/architecture.md, "The chain layout and link geometry") on the right from the row after its physical rows, in
        // catalogue order (a whole port before its elements), then its "signals" row - so field rows and signal rows
        // share rows. A block's inputs on the left in their rows, its output (or an actuator's target) on the right at
        // row 0, its element ports below it in element order; a parameter's value on the right at row 0.
        void assignPorts(NodeGraph& graph, const std::vector<ShownPorts>& shown)
        {
            for(uint32_t index = 0; index < graph.Nodes.size(); ++index)
            {
                GraphNode& node = graph.Nodes[index];
                const ShownPorts& extra = shown[index];
                node.Ports.clear();
                // equal names (an entity with two components of one port name) get a number from the second on
                std::unordered_map<std::string, uint32_t> used;
                const auto add = [&node, &used](std::string name, PortKind kind, PortSide side, uint32_t row, std::string label, int32_t output, int32_t input)
                {
                    const uint32_t equal = used[name]++;
                    if(equal > 0)
                    {
                        name += "#" + std::to_string(equal + 1);
                    }
                    NodePort port;
                    port.Name = std::move(name);
                    port.Kind = kind;
                    port.Side = side;
                    port.Row = row;
                    port.Label = std::move(label);
                    port.Output = output;
                    port.Input = input;
                    node.Ports.push_back(std::move(port));
                    return static_cast<int32_t>(node.Ports.size() - 1);
                };
                if(!node.Parameter.empty())
                {
                    add("value", PortKind::PARAMETER, PortSide::RIGHT, 0, "value", -1, -1);
                    continue;
                }
                const std::vector<std::string> pinNames = getInputPinNames(node);
                if(!node.Block.empty())
                {
                    for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                    {
                        NodeInput& input = node.Inputs[k];
                        input.Row = k;
                        const std::string& field = input.Field;
                        const std::string name = field == "Block.source" ? std::string("source") : (field == "Block.inputs" ? std::string("in") : "in/" + field.substr(std::string("Block.inputs.").size()));
                        input.Port = add(name, PortKind::BLOCK_INPUT, PortSide::LEFT, k, input.Label, -1, static_cast<int32_t>(k));
                    }
                    const uint32_t width = isKnownWidth(node.SignalWidth) ? node.SignalWidth : 0;
                    if(node.HasOutput && !extra.HideOutput)
                    {
                        const int32_t out = add("out", PortKind::BLOCK_OUTPUT, PortSide::RIGHT, 0, "y", -1, -1);
                        node.Ports[static_cast<uint64_t>(out)].Width = width;
                    }
                    // the element ports shown (linked or enabled), in element order below the output
                    if(node.HasOutput && width > 1)
                    {
                        uint32_t row = 1;
                        for(uint32_t e = 1; e <= width; ++e)
                        {
                            const bool linked = std::find(extra.LinkedElements.begin(), extra.LinkedElements.end(), e) != extra.LinkedElements.end();
                            const bool enabled = std::find(extra.EnabledElements.begin(), extra.EnabledElements.end(), e) != extra.EnabledElements.end();
                            if(!linked && !enabled)
                            {
                                continue;
                            }
                            const std::string label = e <= node.ElementLabels.size() ? node.ElementLabels[e - 1] : std::string();
                            const int32_t port = add(getElementPortName(e), PortKind::BLOCK_OUTPUT, PortSide::RIGHT, row++, "y[" + std::to_string(e) + "]" + (label.empty() ? "" : " " + label), -1, -1);
                            node.Ports[static_cast<uint64_t>(port)].VectorElement = e;
                            node.Ports[static_cast<uint64_t>(port)].Width = 1;
                            node.Ports[static_cast<uint64_t>(port)].Enabled = !linked;
                        }
                    }
                    for(uint32_t k = 0; k < node.Outputs.size(); ++k)
                    {
                        node.Outputs[k].Port = add(node.Outputs[k].Field, PortKind::PHYSICAL, PortSide::RIGHT, k, node.Outputs[k].Field, static_cast<int32_t>(k), -1);
                    }
                    continue;
                }
                // a body's rows: its own (the frame) and its points', on both edges
                uint32_t next = 0;
                for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                {
                    NodeInput& input = node.Inputs[k];
                    if(!input.Field.empty())
                    {
                        continue;
                    }
                    input.Row = next++;
                    if(input.Entity.IsNil())
                    {
                        input.Port = add("frame", PortKind::PHYSICAL, PortSide::BOTH, input.Row, "frame", -1, static_cast<int32_t>(k));
                    }
                    else
                    {
                        const uint64_t slash = pinNames[k].find('/');
                        input.Port = add("point/" + pinNames[k].substr(slash == std::string::npos ? 0 : slash + 1), PortKind::PHYSICAL, PortSide::BOTH, input.Row, input.Label, -1, static_cast<int32_t>(k));
                    }
                }
                // an element's ports: a pair on one row, single ones on a row each
                std::vector<bool> done(node.Outputs.size(), false);
                for(uint32_t k = 0; k < node.Outputs.size(); ++k)
                {
                    if(done[k])
                    {
                        continue;
                    }
                    NodeOutput& output = node.Outputs[k];
                    const PortRule* rule = portRuleOf(output.Component, output.Field);
                    int32_t partner = -1;
                    if(rule != nullptr && rule->Pair != nullptr)
                    {
                        for(uint32_t m = k + 1; m < node.Outputs.size(); ++m)
                        {
                            if(!done[m] && node.Outputs[m].Component == output.Component && node.Outputs[m].Field == rule->Pair)
                            {
                                partner = static_cast<int32_t>(m);
                            }
                        }
                    }
                    if(partner < 0)
                    {
                        output.Port = add(rule != nullptr ? rule->Port : output.Field, PortKind::PHYSICAL, PortSide::RIGHT, next++, rule != nullptr ? rule->Port : output.Field, static_cast<int32_t>(k), -1);
                        done[k] = true;
                        continue;
                    }
                    NodeOutput& other = node.Outputs[static_cast<uint64_t>(partner)];
                    const PortRule* otherRule = portRuleOf(other.Component, other.Field);
                    const int32_t a = bodyOfOutput(graph, output);
                    const int32_t b = bodyOfOutput(graph, other);
                    //the first of the pair on the left unless its body is farther from the ground than the other's
                    const bool swapped = a >= 0 && b >= 0 && graph.Nodes[static_cast<uint64_t>(a)].Band == graph.Nodes[static_cast<uint64_t>(b)].Band && graph.Nodes[static_cast<uint64_t>(a)].Depth > graph.Nodes[static_cast<uint64_t>(b)].Depth;
                    const bool firstIsK = rule->First;
                    const bool kLeft = firstIsK != swapped;
                    output.Port = add(rule->Port, PortKind::PHYSICAL, kLeft ? PortSide::LEFT : PortSide::RIGHT, next, rule->Port, static_cast<int32_t>(k), -1);
                    other.Port = add(otherRule->Port, PortKind::PHYSICAL, kLeft ? PortSide::RIGHT : PortSide::LEFT, next, otherRule->Port, partner, -1);
                    done[k] = true;
                    done[static_cast<uint64_t>(partner)] = true;
                    ++next;
                }
                // the field rows, on the left after the others
                const uint32_t signalRow = next;
                for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                {
                    NodeInput& input = node.Inputs[k];
                    if(input.Field.empty())
                    {
                        continue;
                    }
                    input.Row = next++;
                    input.Port = add("field/" + input.Field, PortKind::FIELD, PortSide::LEFT, input.Row, fieldLabel(input.Field), -1, static_cast<int32_t>(k));
                }
                // the signal ports shown, on the right from the same row as the field rows, and the "signals" row
                if(node.Signals.empty())
                {
                    continue;
                }
                uint32_t row = signalRow;
                const auto signal = [&](const std::string& quantity, uint32_t width, uint32_t element)
                {
                    const std::string name = "signal/" + quantity;
                    const bool linked = contains(extra.LinkedSignals, name);
                    if(!linked && !contains(extra.EnabledSignals, name))
                    {
                        return;
                    }
                    const int32_t port = add(name, PortKind::SIGNAL, PortSide::RIGHT, row++, getSignalPortLabel(quantity), -1, -1);
                    node.Ports[static_cast<uint64_t>(port)].Quantity = quantity;
                    node.Ports[static_cast<uint64_t>(port)].Width = width;
                    node.Ports[static_cast<uint64_t>(port)].VectorElement = element;
                    node.Ports[static_cast<uint64_t>(port)].Enabled = !linked;
                };
                for(const SignalProperty& property : node.Signals)
                {
                    const uint32_t variables = static_cast<uint32_t>(property.Variables.size());
                    if(variables > 1)
                    {
                        signal(property.Name, variables, 0);
                    }
                    for(uint32_t v = 0; v < variables; ++v)
                    {
                        signal(property.Name + "." + property.Variables[v].Name, 1, v + 1);
                    }
                }
                add("signal", PortKind::SIGNAL_MENU, PortSide::RIGHT, row, "signals", -1, -1);
                // an element port's label is its variable ("x", docs/architecture.md, "The chain layout and link geometry") unless another element port shown
                // on the node has a variable of that name (position.x and velocity.x): then its quantity
                for(NodePort& port : node.Ports)
                {
                    if(port.Kind != PortKind::SIGNAL || port.Quantity.find('.') == std::string::npos)
                    {
                        continue;
                    }
                    const std::string variable = port.Quantity.substr(port.Quantity.find('.') + 1);
                    bool shared = false;
                    for(const NodePort& other : node.Ports)
                    {
                        shared = shared || (&other != &port && other.Kind == PortKind::SIGNAL && other.Quantity.find('.') != std::string::npos && other.Quantity.substr(other.Quantity.find('.') + 1) == variable);
                    }
                    port.Label = shared ? port.Quantity : variable;
                }
            }
        }

        double nodeHeight(const GraphNode& node)
        {
            if(node.Compact)
            {
                return getCompactSymbolHeight(node) + CompactCaptionHeight;
            }
            uint64_t rows = 1;
            for(const NodePort& port : node.Ports)
            {
                rows = std::max<uint64_t>(rows, port.Row + 1);
            }
            //a block's symbol, and a scope's preview
            if(!node.Block.empty())
            {
                rows = std::max<uint64_t>(rows, node.Block == "scope" ? ScopeSymbolRows : BlockSymbolRows);
            }
            return NodeTitleHeight + NodeRowHeight * static_cast<double>(rows) + NodePadding;
        }

        // A compact block's width (docs/architecture.md, "Compact blocks"): CompactNodeWidth, or what its value needs - a
        // gain's in its triangle (FieldCharWidth a character and 36 for the triangle's slope and margins), a bias's and a
        // constant's in its box (20 for the margins) -, rounded up to a multiple of 8; and CompactTagWidth for the tags
        // "[e]" of each side that has an element port or an input taking one element.
        double compactWidth(const Scene& scene, const GraphNode& node)
        {
            double width = CompactNodeWidth;
            const std::string value = getCompactValueText(scene, node);
            if(!value.empty())
            {
                const double needed = FieldCharWidth * static_cast<double>(value.size()) + (node.Block == "gain" ? 36.0 : 20.0);
                width = std::max(width, 8.0 * std::ceil(needed / 8.0));
            }
            bool left = false;
            bool right = false;
            for(const NodePort& port : node.Ports)
            {
                left = left || (port.Side == PortSide::LEFT && port.Input >= 0 && node.Inputs[static_cast<uint64_t>(port.Input)].Take > 0);
                right = right || (port.Side == PortSide::RIGHT && port.VectorElement > 0);
            }
            return width + (left ? CompactTagWidth : 0.0) + (right ? CompactTagWidth : 0.0);
        }

        // The port a signal link from the node `source` starts at when the input takes element `take` of it (0: the
        // whole signal), with what the link carries: a folded source's at its owner's signal port (an element of a
        // whole folded source at that element's port), a block's at its output or the element port it takes. `pill`:
        // the element is not shown as a port of its own (an unknown width, an element beyond it).
        void signalStart(const NodeGraph& graph, uint32_t source, uint32_t take, uint32_t& node, int32_t& port, uint32_t& width, bool& pill)
        {
            const GraphNode& from = graph.Nodes[source];
            pill = false;
            const uint32_t values = isKnownWidth(from.SignalWidth) ? from.SignalWidth : 0;
            width = take > 0 ? 1 : values;
            if(from.Folded)
            {
                node = static_cast<uint32_t>(from.FoldNode);
                port = from.FoldPort;
                const GraphNode& owner = graph.Nodes[node];
                if(take > 0 && values > 1 && take <= values && port >= 0)
                {
                    const NodePort& whole = owner.Ports[static_cast<uint64_t>(port)];
                    const SignalProperty* property = findSignalProperty(owner.Signals, whole.Quantity);
                    if(property != nullptr && take <= property->Variables.size())
                    {
                        const int32_t element = findPort(owner, "signal/" + whole.Quantity + "." + property->Variables[take - 1].Name);
                        port = element >= 0 ? element : port;
                        pill = element < 0;
                        return;
                    }
                }
                pill = take > 0 && !(take == 1 && values == 1);
                return;
            }
            node = source;
            if(!from.Block.empty())
            {
                const int32_t element = take > 0 && values > 1 && take <= values ? findPort(from, getElementPortName(take)) : -1;
                port = element >= 0 ? element : findPort(from, "out");
                pill = take > 0 && element < 0 && !(take == 1 && values == 1);
                return;
            }
            port = from.Role == NodeRole::BODY ? findPort(from, "frame") : -1;
        }

        // The links drawn (GraphLink), in the order NodeGraph::Links says. `faults` holds, per node, the inputs (by
        // their index) that have a width error.
        void buildLinks(NodeGraph& graph, const std::vector<std::vector<uint32_t>>& faults)
        {
            graph.Links.clear();
            const auto portOfInput = [&graph](int32_t node, int32_t input)
            {
                return input >= 0 ? graph.Nodes[static_cast<uint64_t>(node)].Inputs[static_cast<uint64_t>(input)].Port : -1;
            };
            // the references of elements to bodies; to a ground body's frame or point a ground symbol
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                for(const NodeOutput& output : graph.Nodes[i].Outputs)
                {
                    if(output.TargetNode < 0 || !output.TargetField.empty() || !output.Parameter.empty() || !graph.Nodes[i].Block.empty())
                    {
                        continue;
                    }
                    GraphLink link;
                    link.Kind = LinkKind::PHYSICAL;
                    link.FromNode = i;
                    link.FromPort = output.Port;
                    link.ToNode = static_cast<uint32_t>(output.TargetNode);
                    link.ToPort = output.Fits ? portOfInput(output.TargetNode, output.TargetInput) : -1;
                    link.Fits = output.Fits;
                    const GraphNode& target = graph.Nodes[link.ToNode];
                    link.GroundSymbol = link.Fits && link.FromPort >= 0 && link.ToPort >= 0 && target.Role == NodeRole::BODY && target.Ground && target.Ports[static_cast<uint64_t>(link.ToPort)].Kind == PortKind::PHYSICAL;
                    graph.Links.push_back(link);
                }
            }
            // the bindings: a parameter's value to a field row
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                for(const NodeInput& input : graph.Nodes[i].Inputs)
                {
                    if(input.Field.empty() || input.Signal || input.Parameter.empty() || input.SourceNode < 0)
                    {
                        continue;
                    }
                    GraphLink link;
                    link.Kind = LinkKind::BINDING;
                    link.FromNode = static_cast<uint32_t>(input.SourceNode);
                    link.FromPort = findPort(graph.Nodes[static_cast<uint64_t>(input.SourceNode)], "value");
                    link.ToNode = i;
                    link.ToPort = input.Port;
                    graph.Links.push_back(link);
                }
            }
            // a block's inputs: from a block's output (or the element port it takes), from the signal port of a folded
            // source, or from the entity an unfolded source reads (a body's frame, another node as a whole)
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                for(uint32_t k = 0; k < graph.Nodes[i].Inputs.size(); ++k)
                {
                    const NodeInput& input = graph.Nodes[i].Inputs[k];
                    if(!input.Signal || input.Entity.IsNil() || input.SourceNode < 0 || (graph.Nodes[i].Folded && input.Field == "Block.source"))
                    {
                        continue;
                    }
                    const GraphNode& source = graph.Nodes[static_cast<uint64_t>(input.SourceNode)];
                    GraphLink link;
                    link.Kind = LinkKind::SIGNAL;
                    if(input.Field == "Block.source")
                    {
                        link.FromNode = static_cast<uint32_t>(input.SourceNode);
                        link.FromPort = !source.Block.empty() ? findPort(source, "out") : (source.Role == NodeRole::BODY ? findPort(source, "frame") : -1);
                        //what the source reads of the entity: its width
                        link.Width = isKnownWidth(graph.Nodes[i].SignalWidth) ? graph.Nodes[i].SignalWidth : 0;
                    }
                    else
                    {
                        signalStart(graph, static_cast<uint32_t>(input.SourceNode), input.Take, link.FromNode, link.FromPort, link.Width, link.ElementPill);
                    }
                    link.ToNode = i;
                    link.ToPort = input.Port;
                    link.Take = input.Take;
                    link.Fits = input.Field == "Block.source" ? source.Block.empty() && source.Parameter.empty() : source.HasOutput;
                    link.WidthFault = std::find(faults[i].begin(), faults[i].end(), k) != faults[i].end();
                    //the input's port: the values that come in
                    if(input.Port >= 0 && input.Field != "Block.source")
                    {
                        graph.Nodes[i].Ports[static_cast<uint64_t>(input.Port)].Width = link.Width;
                    }
                    graph.Links.push_back(link);
                }
            }
            // the actuators' targets: to the field row they write, or to a parameter's node
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                if(graph.Nodes[i].Block.empty())
                {
                    continue;
                }
                for(const NodeOutput& output : graph.Nodes[i].Outputs)
                {
                    if(output.TargetNode < 0)
                    {
                        continue;
                    }
                    GraphLink link;
                    link.Kind = LinkKind::SIGNAL;
                    link.FromNode = i;
                    link.FromPort = output.Port;
                    link.ToNode = static_cast<uint32_t>(output.TargetNode);
                    link.ToPort = output.Parameter.empty() ? portOfInput(output.TargetNode, output.TargetInput) : -1;
                    link.Fits = output.Fits;
                    link.Width = 1;
                    graph.Links.push_back(link);
                }
            }
        }

        void chooseLinkEdges(NodeGraph& graph);
        uint64_t layoutFaults(const NodeGraph& graph);

        // The chain layout (docs/architecture.md, "The chain layout and link geometry"): columns from the chain - a body at 2 depth, a joint or a
        // spring-damper between its bodies (one level apart: the column between them; on one level: right of both),
        // a driver or sensor left of its body, the parameters left of everything, the blocks in a band below -;
        // rows in a column by three sweeps of barycentres (left to right, right to left, left to right); x from the
        // columns' widths, y stacked from the band's top, every element moved down (never up) to have its right-hand
        // port level with the body port it links to in the next column. Nodes placed by hand keep their place and do
        // not move the others (`all`: every node is placed). The whole layout starts at the canvas' origin. Every
        // loop runs over the nodes, their ports or links (bounded by MaxGraphNodes and the nodes' rows).
        // `fixed` (an expanded group's own layout, docs/architecture.md, "The groups' flow layout" step 2): every node of the mechanism and the
        // parameters keeps the band and column it has.
        void placeChain(NodeGraph& graph, bool all, bool fixed = false)
        {
            const uint64_t count = graph.Nodes.size();
            std::vector<double> placeX(count, 0.0);
            std::vector<double> placeY(count, 0.0);
            std::vector<bool> mechanism(count, false);
            bool leftColumn = false;
            const auto depthOf = [&graph](int32_t body)
            {
                return body >= 0 ? graph.Nodes[static_cast<uint64_t>(body)].Depth : -1;
            };
            // step 3: the columns and bands
            for(uint32_t i = 0; i < count; ++i)
            {
                GraphNode& node = graph.Nodes[i];
                if(!node.Parameter.empty() || !node.Block.empty())
                {
                    continue;
                }
                mechanism[i] = true;
                if(fixed)
                {
                    continue;
                }
                if(node.Role == NodeRole::BODY)
                {
                    node.Column = 2 * node.Depth;
                    continue;
                }
                int32_t a = -1;
                int32_t b = -1;
                int32_t firstOutput = -1;
                int32_t secondOutput = -1;
                if((node.Role == NodeRole::JOINT || node.Role == NodeRole::SPRING_DAMPER || node.Role == NodeRole::FORCE) && findPairBodies(graph, node, a, b, firstOutput, secondOutput))
                {
                    if(a >= 0 && b >= 0)
                    {
                        const GraphNode& bodyA = graph.Nodes[static_cast<uint64_t>(a)];
                        const GraphNode& bodyB = graph.Nodes[static_cast<uint64_t>(b)];
                        const int32_t low = bodyA.Band == bodyB.Band ? std::min(bodyA.Depth, bodyB.Depth) : 0;
                        const int32_t high = bodyA.Band == bodyB.Band ? std::max(bodyA.Depth, bodyB.Depth) : 0;
                        node.Column = high > low ? 2 * high - 1 : 2 * low + 1;
                        node.Band = std::min(bodyA.Band, bodyB.Band);
                    }
                    else
                    {
                        //one end set: right of its body; none: right of the first column
                        const int32_t set = a >= 0 ? a : b;
                        node.Column = set >= 0 ? 2 * depthOf(set) + 1 : 1;
                        node.Band = set >= 0 ? graph.Nodes[static_cast<uint64_t>(set)].Band : 0;
                    }
                    continue;
                }
                // a driver, a sensor: left of its body
                int32_t body = -1;
                for(const NodeOutput& output : node.Outputs)
                {
                    body = body < 0 ? bodyOfOutput(graph, output) : body;
                }
                node.Column = body >= 0 ? 2 * depthOf(body) - 1 : (node.Role == NodeRole::DRIVER || node.Role == NodeRole::SENSOR ? -1 : 1);
                node.Band = body >= 0 ? graph.Nodes[static_cast<uint64_t>(body)].Band : 0;
                leftColumn = leftColumn || node.Column == -1;
            }
            for(uint32_t i = 0; i < count; ++i)
            {
                if(!graph.Nodes[i].Parameter.empty())
                {
                    if(!fixed)
                    {
                        graph.Nodes[i].Column = leftColumn ? -3 : -2;
                        graph.Nodes[i].Band = 0;
                    }
                    mechanism[i] = true;
                }
            }
            // the bands: one per part of the mechanism (every node of a part has its part's band)
            int32_t bands = 1;
            for(uint32_t i = 0; i < count; ++i)
            {
                bands = mechanism[i] ? std::max(bands, graph.Nodes[i].Band + 1) : bands;
            }
            // the nodes of each band and column, in scene order
            int32_t minColumn = 0;
            int32_t maxColumn = 0;
            bool any = false;
            for(uint32_t i = 0; i < count; ++i)
            {
                if(mechanism[i])
                {
                    minColumn = any ? std::min(minColumn, graph.Nodes[i].Column) : graph.Nodes[i].Column;
                    maxColumn = any ? std::max(maxColumn, graph.Nodes[i].Column) : graph.Nodes[i].Column;
                    any = true;
                }
            }
            const uint32_t columns = any ? static_cast<uint32_t>(maxColumn - minColumn + 1) : 0;
            std::vector<std::vector<std::vector<uint32_t>>> cells(static_cast<uint64_t>(bands), std::vector<std::vector<uint32_t>>(columns));
            for(uint32_t i = 0; i < count; ++i)
            {
                if(mechanism[i])
                {
                    cells[static_cast<uint64_t>(graph.Nodes[i].Band)][static_cast<uint64_t>(graph.Nodes[i].Column - minColumn)].push_back(i);
                }
            }
            // step 4: the order in a column by the barycentre of the rows of its neighbours in the column on the left
            // (then on the right, then on the left again); ties and nodes without such neighbours keep their order
            std::vector<std::vector<uint32_t>> neighbours(count);
            for(const GraphLink& link : graph.Links)
            {
                if(link.Kind == LinkKind::PHYSICAL && mechanism[link.FromNode] && mechanism[link.ToNode] && link.FromNode != link.ToNode)
                {
                    neighbours[link.FromNode].push_back(link.ToNode);
                    neighbours[link.ToNode].push_back(link.FromNode);
                }
            }
            std::vector<double> position(count, 0.0);
            for(const auto& band : cells)
            {
                for(const auto& cell : band)
                {
                    for(uint32_t k = 0; k < cell.size(); ++k)
                    {
                        position[cell[k]] = static_cast<double>(k);
                    }
                }
            }
            for(const int32_t direction : std::array<int32_t, 3>{-1, 1, -1})
            {
                for(auto& band : cells)
                {
                    for(uint32_t step = 0; step < columns; ++step)
                    {
                        const uint32_t c = direction < 0 ? step : columns - 1 - step;
                        std::vector<uint32_t>& cell = band[c];
                        struct Key
                        {
                            uint32_t Node = 0;
                            double Value = 0.0;
                        };
                        std::vector<Key> keys;
                        for(const uint32_t n : cell)
                        {
                            double sum = 0.0;
                            uint32_t found = 0;
                            for(const uint32_t m : neighbours[n])
                            {
                                if(graph.Nodes[m].Band == graph.Nodes[n].Band && graph.Nodes[m].Column == graph.Nodes[n].Column + direction)
                                {
                                    sum += position[m];
                                    ++found;
                                }
                            }
                            keys.push_back({n, found > 0 ? sum / static_cast<double>(found) : position[n]});
                        }
                        std::stable_sort(keys.begin(), keys.end(), [](const Key& x, const Key& y)
                                         {
                                             return x.Value < y.Value;
                                         });
                        for(uint32_t k = 0; k < keys.size(); ++k)
                        {
                            cell[k] = keys[k].Node;
                            position[keys[k].Node] = static_cast<double>(k);
                        }
                    }
                }
            }
            // each element's right-hand port and the body port in the next column it links to (step 5 aligns them), found
            // in one pass over the links: -1 where there is none
            std::vector<int32_t> alignBody(count, -1);
            std::vector<int32_t> alignFrom(count, -1);
            std::vector<int32_t> alignTo(count, -1);
            for(const GraphLink& link : graph.Links)
            {
                const GraphNode& node = graph.Nodes[link.FromNode];
                if(link.Kind == LinkKind::PHYSICAL && alignBody[link.FromNode] < 0 && link.FromPort >= 0 && link.ToPort >= 0 && node.Ports[static_cast<uint64_t>(link.FromPort)].Side == PortSide::RIGHT && node.Role != NodeRole::BODY && node.Parameter.empty() && mechanism[link.FromNode] && graph.Nodes[link.ToNode].Band == node.Band && graph.Nodes[link.ToNode].Column == node.Column + 1)
                {
                    alignBody[link.FromNode] = static_cast<int32_t>(link.ToNode);
                    alignFrom[link.FromNode] = link.FromPort;
                    alignTo[link.FromNode] = link.ToPort;
                }
            }
            // the elements of a column in the order of the body ports their right-hand ports are aligned with (step 5),
            // where they have one in the next column, so that aligning them leaves no gap above them (the sweeps
            // order them by both sides; ties keep the sweeps' order)
            for(auto& band : cells)
            {
                for(uint32_t c = 0; c + 1 < columns; ++c)
                {
                    struct Key
                    {
                        uint32_t Node = 0;
                        double Value = 0.0;
                    };
                    std::vector<Key> keys;
                    bool aligned = false;
                    for(const uint32_t n : band[c])
                    {
                        // the body's row, then the port's row on it
                        const int32_t body = alignBody[n];
                        const double value = body >= 0 ? position[static_cast<uint64_t>(body)] + static_cast<double>(graph.Nodes[static_cast<uint64_t>(body)].Ports[static_cast<uint64_t>(alignTo[n])].Row) / static_cast<double>(MaxNodeInputs + 1) : position[n];
                        aligned = aligned || body >= 0;
                        keys.push_back({n, value});
                    }
                    if(!aligned)
                    {
                        continue;
                    }
                    std::stable_sort(keys.begin(), keys.end(), [](const Key& a, const Key& b)
                                     {
                                         return a.Value < b.Value;
                                     });
                    for(uint32_t k = 0; k < keys.size(); ++k)
                    {
                        band[c][k] = keys[k].Node;
                    }
                }
            }
            // step 5: x from the columns' widths (an empty column takes no room), y stacked in each band
            std::vector<double> columnX(columns, 0.0);
            double x = 0.0;
            for(uint32_t c = 0; c < columns; ++c)
            {
                double width = 0.0;
                for(const auto& band : cells)
                {
                    for(const uint32_t n : band[c])
                    {
                        width = std::max(width, graph.Nodes[n].Width);
                    }
                }
                columnX[c] = x;
                x += width > 0.0 ? width + NodeColumnGap : 0.0;
            }
            const auto rowY = [](const GraphNode& node, int32_t port)
            {
                return port >= 0 || node.Compact ? getPortOffset(node, port) : NodeTitleHeight + NodeRowHeight * 0.5;
            };
            double bandTop = 0.0;
            double mechanismBottom = 0.0;
            for(auto& band : cells)
            {
                double bandBottom = bandTop;
                bool used = false;
                // A column of elements and the column of bodies right of it are placed together, the bodies from the
                // top in their order: each body as high as the column allows and low enough that the first element
                // linked to it from the left stands level with it, then those elements level with their ports (moved
                // down where the one above takes the place, never up); the column's other elements below them. Any
                // other column (bodies without elements left of them, the parameters) stacked from the top.
                const auto place = [&](uint32_t n, double top)
                {
                    placeX[n] = columnX[static_cast<uint64_t>(graph.Nodes[n].Column - minColumn)];
                    placeY[n] = top;
                    bandBottom = std::max(bandBottom, top + graph.Nodes[n].Height);
                    used = true;
                    return top + graph.Nodes[n].Height + NodeRowGap;
                };
                std::vector<bool> placedColumn(columns, false);
                for(uint32_t c = 0; c < columns; ++c)
                {
                    if(placedColumn[c])
                    {
                        continue;
                    }
                    placedColumn[c] = true;
                    bool hasBodies = false;
                    for(const uint32_t n : band[c])
                    {
                        hasBodies = hasBodies || graph.Nodes[n].Role == NodeRole::BODY;
                    }
                    bool nextBodies = false;
                    for(const uint32_t n : c + 1 < columns ? band[c + 1] : std::vector<uint32_t>())
                    {
                        nextBodies = nextBodies || graph.Nodes[n].Role == NodeRole::BODY;
                    }
                    if(hasBodies || !nextBodies)
                    {
                        double y = bandTop;
                        for(const uint32_t n : band[c])
                        {
                            y = place(n, y);
                        }
                        continue;
                    }
                    placedColumn[c + 1] = true;
                    double bodyY = bandTop;
                    double elementY = bandTop;
                    std::vector<bool> done(band[c].size(), false);
                    // the elements of the column by the body they are aligned with, in the column's order
                    std::unordered_map<uint32_t, std::vector<uint32_t>> byBody;
                    for(uint32_t k = 0; k < band[c].size(); ++k)
                    {
                        if(alignBody[band[c][k]] >= 0)
                        {
                            byBody[static_cast<uint32_t>(alignBody[band[c][k]])].push_back(k);
                        }
                    }
                    for(const uint32_t b : band[c + 1])
                    {
                        const auto found = byBody.find(b);
                        const std::vector<uint32_t> none;
                        const std::vector<uint32_t>& linked = found != byBody.end() ? found->second : none;
                        const auto offset = [&](uint32_t k)
                        {
                            const uint32_t n = band[c][k];
                            return rowY(graph.Nodes[b], alignTo[n]) - rowY(graph.Nodes[n], alignFrom[n]);
                        };
                        const double top = linked.empty() ? bodyY : std::max(bodyY, elementY - offset(linked[0]));
                        bodyY = place(b, top);
                        for(const uint32_t k : linked)
                        {
                            elementY = place(band[c][k], std::max(elementY, top + offset(k)));
                            done[k] = true;
                        }
                    }
                    for(uint32_t k = 0; k < band[c].size(); ++k)
                    {
                        if(!done[k])
                        {
                            elementY = place(band[c][k], elementY);
                        }
                    }
                }
                mechanismBottom = std::max(mechanismBottom, bandBottom);
                bandTop = used ? bandBottom + NodeBandGap : bandTop;
            }
            // step 6: the blocks in a band below, in columns by their depth in the links - a block one column right of
            // the deepest block it takes (an integrator's or a low-pass's input does not count: their output is their
            // state) -, each column from the top in scene order; found by as many passes as there are blocks, so a
            // loop (which the run refuses) ends at that bound. A folded source is no block of the band: it is its
            // owner's port, and what takes it reads the mechanism.
            std::vector<uint32_t> blocks;
            for(uint32_t i = 0; i < count; ++i)
            {
                if(!graph.Nodes[i].Block.empty() && !graph.Nodes[i].Folded)
                {
                    blocks.push_back(i);
                }
            }
            const auto inBand = [&graph](int32_t node)
            {
                return node >= 0 && !graph.Nodes[static_cast<uint64_t>(node)].Block.empty() && !graph.Nodes[static_cast<uint64_t>(node)].Folded;
            };
            const auto delaying = [&graph](uint32_t node)
            {
                return graph.Nodes[node].Block == "integrator" || graph.Nodes[node].Block == "low_pass";
            };
            std::vector<uint32_t> depth(count, 0);
            for(uint32_t pass = 0; pass < blocks.size(); ++pass)
            {
                bool changed = false;
                for(const uint32_t i : blocks)
                {
                    const GraphNode& node = graph.Nodes[i];
                    if(delaying(i))
                    {
                        continue;
                    }
                    for(const NodeInput& input : node.Inputs)
                    {
                        if(input.Signal && inBand(input.SourceNode) && depth[static_cast<uint64_t>(input.SourceNode)] + 1 > depth[i] && depth[static_cast<uint64_t>(input.SourceNode)] < blocks.size())
                        {
                            depth[i] = depth[static_cast<uint64_t>(input.SourceNode)] + 1;
                            changed = true;
                        }
                    }
                }
                if(!changed)
                {
                    break;
                }
            }
            // Where each block's links come from: the blocks it takes and gives to, the height of what it reads in the
            // mechanism (an unfolded source's entity, a folded source's port), and - for the aligned candidates - the
            // first of its inputs that has a link with the port that link starts at.
            std::vector<std::vector<uint32_t>> takes(count);
            std::vector<std::vector<uint32_t>> gives(count);
            std::vector<double> reads(count, 0.0);
            std::vector<bool> reading(count, false);
            // (right of the leftmost node of the mechanism a block reads, a column gap from its right edge, where its ports
            // are: where the band below may start, docs/architecture.md, "Compact blocks")
            double readLeft = 1e300;
            const auto portY = [&graph](uint32_t node, int32_t port)
            {
                const GraphNode& shown = graph.Nodes[node];
                return port >= 0 || shown.Compact ? getPortOffset(shown, port) : NodeTitleHeight + NodeRowHeight * 0.5;
            };
            struct FirstLink
            {
                int32_t From = -1;
                double FromY = 0.0;
                double InputY = 0.0;
            };
            std::vector<FirstLink> firstLink(count);
            for(const GraphLink& link : graph.Links)
            {
                if(link.Kind != LinkKind::SIGNAL || !inBand(static_cast<int32_t>(link.ToNode)) || link.ToPort < 0 || graph.Nodes[link.ToNode].Ports[static_cast<uint64_t>(link.ToPort)].Kind != PortKind::BLOCK_INPUT)
                {
                    continue;
                }
                FirstLink& first = firstLink[link.ToNode];
                const double inputY = portY(link.ToNode, link.ToPort);
                if(first.From < 0 || inputY < first.InputY)
                {
                    first.From = static_cast<int32_t>(link.FromNode);
                    first.FromY = portY(link.FromNode, link.FromPort);
                    first.InputY = inputY;
                }
            }
            for(const uint32_t i : blocks)
            {
                for(const NodeInput& input : graph.Nodes[i].Inputs)
                {
                    if(!input.Signal || input.SourceNode < 0)
                    {
                        continue;
                    }
                    const uint32_t source = static_cast<uint32_t>(input.SourceNode);
                    if(inBand(input.SourceNode))
                    {
                        takes[i].push_back(source);
                        gives[source].push_back(i);
                    }
                    else if(graph.Nodes[source].Folded && !reading[i])
                    {
                        const uint32_t owner = static_cast<uint32_t>(graph.Nodes[source].FoldNode);
                        reads[i] = placeY[owner] + portY(owner, graph.Nodes[source].FoldPort);
                        reading[i] = true;
                        readLeft = std::min(readLeft, placeX[owner] + graph.Nodes[owner].Width + NodeColumnGap);
                    }
                    else if(mechanism[source] && !reading[i])
                    {
                        reads[i] = placeY[source];
                        reading[i] = true;
                        readLeft = std::min(readLeft, placeX[source] + graph.Nodes[source].Width + NodeColumnGap);
                    }
                }
            }
            // The order in each column of a band's columns: the first column's blocks by the place of what they read
            // in the mechanism (the others after them in scene order), then by the barycentre of the blocks each block
            // takes (left to right), gives (right to left), takes again - as the mechanism's columns are ordered; ties
            // keep scene order.
            std::vector<double> rank(count, 0.0);
            const auto sweep = [&](std::vector<std::vector<uint32_t>> lists)
            {
                for(const auto& column : lists)
                {
                    for(uint32_t k = 0; k < column.size(); ++k)
                    {
                        rank[column[k]] = static_cast<double>(k);
                    }
                }
                const auto order = [&](std::vector<uint32_t>& column, auto&& key)
                {
                    struct Key
                    {
                        uint32_t Node = 0;
                        double Value = 0.0;
                    };
                    std::vector<Key> keys;
                    keys.reserve(column.size());
                    for(const uint32_t n : column)
                    {
                        keys.push_back({n, key(n)});
                    }
                    std::stable_sort(keys.begin(), keys.end(), [](const Key& a, const Key& b)
                                     {
                                         return a.Value < b.Value;
                                     });
                    for(uint32_t k = 0; k < keys.size(); ++k)
                    {
                        column[k] = keys[k].Node;
                        rank[keys[k].Node] = static_cast<double>(k);
                    }
                };
                const auto mean = [&rank](const std::vector<uint32_t>& list, double otherwise)
                {
                    double sum = 0.0;
                    for(const uint32_t n : list)
                    {
                        sum += rank[n];
                    }
                    return list.empty() ? otherwise : sum / static_cast<double>(list.size());
                };
                if(!lists.empty())
                {
                    order(lists[0], [&](uint32_t n)
                          {
                              return reading[n] ? reads[n] : 1e300;
                          });
                }
                for(const int32_t direction : std::array<int32_t, 3>{-1, 1, -1})
                {
                    for(uint64_t step = 0; step < lists.size(); ++step)
                    {
                        const uint64_t d = direction < 0 ? step : lists.size() - 1 - step;
                        if(direction < 0 && d == 0)
                        {
                            continue;
                        }
                        order(lists[d], [&](uint32_t n)
                              {
                                  return mean(direction < 0 ? takes[n] : gives[n], rank[n]);
                              });
                    }
                }
                return lists;
            };
            // the columns of the blocks by a list of columns per block, each in scene order
            const auto columnsOf = [&](const std::vector<uint32_t>& of)
            {
                std::vector<std::vector<uint32_t>> lists;
                for(const uint32_t i : blocks)
                {
                    if(of[i] >= lists.size())
                    {
                        lists.resize(of[i] + 1);
                    }
                    lists[of[i]].push_back(i);
                }
                return lists;
            };
            // "pulled right" (docs/architecture.md, "The chain layout and link geometry"): the blocks in decreasing step-6 column (ties in reverse scene order),
            // each with takers - not counting an integrator or a low-pass that takes it - one column left of the
            // nearest of them (as pulled), never left of its own column
            std::vector<uint32_t> pulled = depth;
            {
                std::vector<uint32_t> visit(blocks.rbegin(), blocks.rend());
                std::stable_sort(visit.begin(), visit.end(), [&depth](uint32_t a, uint32_t b)
                                 {
                                     return depth[a] > depth[b];
                                 });
                for(const uint32_t i : visit)
                {
                    uint32_t nearest = UINT32_MAX;
                    for(const uint32_t taker : gives[i])
                    {
                        if(!delaying(taker))
                        {
                            nearest = std::min(nearest, pulled[taker]);
                        }
                    }
                    if(nearest != UINT32_MAX && nearest >= 1)
                    {
                        pulled[i] = std::max(depth[i], nearest - 1);
                    }
                }
            }
            const std::vector<std::vector<uint32_t>> stepColumns = columnsOf(depth);
            const std::vector<std::vector<uint32_t>> pulledColumns = columnsOf(pulled);
            const std::vector<std::vector<uint32_t>> arrangements[2][2] = {{sweep(stepColumns), stepColumns}, {sweep(pulledColumns), pulledColumns}};
            // the band's places for an order of its columns, below the mechanism or right of it, each block moved down
            // to align its first linked input with the port it reads where `aligned` (never up, never onto the block
            // above it); and the size of the whole diagram
            const double mechanismLeft = any && minColumn <= 0 && static_cast<uint32_t>(-minColumn) < columns ? columnX[static_cast<uint64_t>(-minColumn)] : 0.0;
            const double mechanismWidth = any ? x - NodeColumnGap : 0.0;
            // (side: 0 below from column 0, 1 right, 2 below from right of the leftmost node the band reads -, or from column 0 where it reads none)
            const double readsFrom = readLeft < 1e299 ? readLeft : mechanismLeft;
            const auto placeBand = [&](const std::vector<std::vector<uint32_t>>& lists, uint32_t side, bool aligned, double& width, double& height)
            {
                const bool right = side == 1;
                double bandWidth = 0.0;
                double bandHeight = 0.0;
                const double signalLeft = !any ? 0.0 : (right ? mechanismWidth + SignalBandGap : (side == 2 ? readsFrom : mechanismLeft));
                const double signalTop = !any ? 0.0 : (right ? 0.0 : mechanismBottom + SignalBandGap);
                std::vector<bool> placed(count, false);
                std::vector<double> columnBottom(lists.size(), 0.0);
                // every column as wide as its widest node (an empty one as a compact block: docs/architecture.md, "Compact blocks"), at
                // the sum of the widths before it and a gap after each (docs/architecture.md, "The groups' flow layout")
                std::vector<double> columnLeft(lists.size(), 0.0);
                for(uint64_t d = 0; d + 1 < lists.size(); ++d)
                {
                    double widest = lists[d].empty() ? CompactNodeWidth : 0.0;
                    for(const uint32_t i : lists[d])
                    {
                        widest = std::max(widest, graph.Nodes[i].Width);
                    }
                    columnLeft[d + 1] = columnLeft[d] + widest + NodeColumnGap;
                }
                for(uint64_t d = 0; d < lists.size(); ++d)
                {
                    for(const uint32_t i : lists[d])
                    {
                        graph.Nodes[i].Column = static_cast<int32_t>(d);
                        double top = columnBottom[d];
                        const FirstLink& first = firstLink[i];
                        if(aligned && first.From >= 0)
                        {
                            // the port's height in the band's own coordinates
                            const uint32_t from = static_cast<uint32_t>(first.From);
                            const bool known = mechanism[from] || (inBand(first.From) && placed[from]);
                            const double fromY = mechanism[from] ? placeY[from] + first.FromY - signalTop : placeY[from] + first.FromY;
                            if(known)
                            {
                                top = std::max(top, fromY - first.InputY);
                            }
                        }
                        placeX[i] = columnLeft[d];
                        placeY[i] = top;
                        placed[i] = true;
                        columnBottom[d] = top + graph.Nodes[i].Height + NodeRowGap;
                        bandWidth = std::max(bandWidth, placeX[i] + graph.Nodes[i].Width);
                        bandHeight = std::max(bandHeight, columnBottom[d] - NodeRowGap);
                    }
                }
                for(const uint32_t i : blocks)
                {
                    placeX[i] += signalLeft;
                    placeY[i] += signalTop;
                }
                width = !any ? bandWidth : (right ? mechanismWidth + SignalBandGap + bandWidth : std::max(mechanismWidth, signalLeft + bandWidth));
                height = !any ? bandHeight : (right ? std::max(mechanismBottom, bandHeight) : mechanismBottom + (blocks.empty() ? 0.0 : SignalBandGap + bandHeight));
            };
            // step 7 and the origin: the leftmost node at x = 0, the highest at y = 0 (folded sources are placed at
            // their ports afterwards)
            // (`every`: every node at its automatic place, also those placed by hand - the trials of the band, which
            // must not depend on hand placements)
            const auto finish = [&](NodeGraph& target, bool every)
            {
                double left = 0.0;
                double highest = 0.0;
                bool first = true;
                for(uint32_t i = 0; i < count; ++i)
                {
                    if(graph.Nodes[i].Folded)
                    {
                        continue;
                    }
                    left = first ? placeX[i] : std::min(left, placeX[i]);
                    highest = first ? placeY[i] : std::min(highest, placeY[i]);
                    first = false;
                }
                for(uint32_t i = 0; i < count; ++i)
                {
                    GraphNode& node = target.Nodes[i];
                    if(!node.Folded && (all || every || !node.Stored))
                    {
                        node.X = placeX[i] - left;
                        node.Y = placeY[i] - highest;
                        node.Stored = false;
                    }
                }
            };
            const auto fitZoom = [](double width, double height)
            {
                return std::min(LayoutCanvasWidth / (width + 60.0), LayoutCanvasHeight / (height + 60.0));
            };
            // The band goes below the mechanism (docs/architecture.md, "The chain layout and link geometry"), right of it, or below it from right of the leftmost
            // node of the mechanism it reads (docs/architecture.md, "Compact blocks"), in step 6's columns or pulled right (docs/architecture.md, "The chain layout and link geometry"), each
            // column in the swept order, in scene order, or swept and aligned: eighteen arrangements; of those whose fit
            // zoom on the default canvas is at least BandZoomShare of the best one's, the one whose links cross least and
            // pass through the fewest nodes (layoutFaults), ties to the first in that order (below before right before
            // below from what it reads, step 6's columns before pulled right, swept before scene order before
            // aligned). A graph of more than MaxEdgeCheckNodes nodes takes the band below unless right of the mechanism
            // fits it at a larger zoom, step 6's columns swept (Phase 25's rule).
            struct Candidate
            {
                uint32_t Side = 0;
                bool Pulled = false;
                uint32_t Order = 0;
                double Zoom = 0.0;
            };
            std::vector<Candidate> candidates;
            for(uint32_t side = 0; side < 3; ++side)
            {
                for(const bool pull : {false, true})
                {
                    for(uint32_t order = 0; order < 3; ++order)
                    {
                        double width = 0.0;
                        double height = 0.0;
                        placeBand(arrangements[pull ? 1 : 0][order == 1 ? 1 : 0], side, order == 2, width, height);
                        candidates.push_back({side, pull, order, fitZoom(width, height)});
                    }
                }
            }
            Candidate best = candidates[0];
            if(!blocks.empty() && any && candidates[3 * 2].Zoom > candidates[0].Zoom)
            {
                best = candidates[3 * 2];
            }
            if(!blocks.empty() && any && count <= MaxEdgeCheckNodes)
            {
                uint64_t fewest = UINT64_MAX;
                double top = 0.0;
                for(const Candidate& candidate : candidates)
                {
                    top = std::max(top, candidate.Zoom);
                }
                for(const Candidate& candidate : candidates)
                {
                    if(candidate.Zoom < BandZoomShare * top)
                    {
                        continue;
                    }
                    double width = 0.0;
                    double height = 0.0;
                    placeBand(arrangements[candidate.Pulled ? 1 : 0][candidate.Order == 1 ? 1 : 0], candidate.Side, candidate.Order == 2, width, height);
                    NodeGraph trial = graph;
                    finish(trial, true);
                    chooseLinkEdges(trial);
                    const uint64_t faults = layoutFaults(trial);
                    if(faults < fewest)
                    {
                        fewest = faults;
                        best = candidate;
                    }
                }
            }
            double width = 0.0;
            double height = 0.0;
            placeBand(arrangements[best.Pulled ? 1 : 0][best.Order == 1 ? 1 : 0], best.Side, best.Order == 2, width, height);
            finish(graph, false);
        }


        // The key of the field an actuator's quantity writes on its target ("Body.force.x", "SpringDamper.stiffness").
        std::string getActuatedKey(ActuatorQuantity quantity)
        {
            switch(getActuatorTarget(quantity))
            {
            case ActuatorTarget::BODY:
            {
                const uint32_t axis = getActuatorAxis(quantity);
                return std::string(axis < 3 ? "Body.force." : "Body.torque.") + "xyz"[axis % 3];
            }
            case ActuatorTarget::SPRING_DAMPER:
                return quantity == ActuatorQuantity::SPRING_STIFFNESS ? "SpringDamper.stiffness" : (quantity == ActuatorQuantity::SPRING_DAMPING ? "SpringDamper.damping" : "SpringDamper.actuator_force");
            case ActuatorTarget::PARAMETER:
                break;
            }
            return {};
        }

        // A block's node: its pins (the graph's comment says which), its kind; the links are found when every node
        // is there.
        GraphNode makeBlockNode(const Scene& scene, Entity entity, const BlockComponent& block)
        {
            GraphNode node;
            node.Id = scene.GetId(entity);
            node.Handle = entity;
            node.Name = scene.GetName(entity);
            node.Block = std::string(getBlockKindName(block.Kind));
            node.Kind = lowerWords(node.Block) + " block";
            std::replace(node.Kind.begin(), node.Kind.end(), '_', ' ');
            node.HasOutput = hasBlockOutput(block.Kind);
            node.Role = NodeRole::BLOCK;
            node.Compact = isCompactBlockKind(node.Block);
            node.Width = node.Compact ? CompactNodeWidth : BlockNodeWidth;
            const BlockInputCount count = getBlockInputCount(block.Kind);
            const auto pin = [&node](std::string field, const Uuid& source, std::string label)
            {
                NodeInput input;
                input.Component = "Block";
                input.Field = std::move(field);
                input.Entity = source;
                input.Label = std::move(label);
                input.Signal = true;
                node.Inputs.push_back(std::move(input));
            };
            if(block.Kind == BlockKind::SOURCE)
            {
                pin("Block.source", block.Source, block.Quantity.empty() ? std::string("source") : block.Quantity);
            }
            else if(count.Max > 0)
            {
                const auto inputLabel = [&block](uint32_t k, bool freePin) -> std::string
                {
                    if(block.Kind == BlockKind::SUM)
                    {
                        if(freePin)
                        {
                            return "+";
                        }
                        const bool minus = k < block.Signs.size() && block.Signs[k] == '-';
                        return std::string(minus ? "- " : "+ ") + "u" + std::to_string(k + 1);
                    }
                    if(block.Kind == BlockKind::SWITCH)
                    {
                        return k == 0 ? "t" : (k == 1 ? "c" : "f");
                    }
                    if(block.Kind == BlockKind::PID)
                    {
                        return "e";
                    }
                    if(block.Kind == BlockKind::TIME_DELAY || block.Kind == BlockKind::UNIT_DELAY || block.Kind == BlockKind::ZOH || block.Kind == BlockKind::RATE_LIMITER || block.Kind == BlockKind::RELAY)
                    {
                        return "in";
                    }
                    return "u" + std::to_string(k + 1);
                };
                for(uint32_t k = 0; k < block.Inputs.size() && k < MaxBlockInputs; ++k)
                {
                    pin("Block.inputs." + std::to_string(k), block.Inputs[k], inputLabel(k, false));
                    node.Inputs.back().Take = getInputElement(block, k);
                }
                if(block.Inputs.size() < count.Max)
                {
                    pin("Block.inputs", Uuid(), inputLabel(static_cast<uint32_t>(block.Inputs.size()), true));
                }
            }
            if(block.Kind == BlockKind::ACTUATOR)
            {
                NodeOutput output;
                output.Component = "Block";
                output.Field = "target";
                output.Target = block.Target;
                if(getActuatorTarget(block.TargetQuantity) == ActuatorTarget::PARAMETER)
                {
                    output.Parameter = block.Parameter;
                }
                else
                {
                    output.TargetField = getActuatedKey(block.TargetQuantity);
                }
                node.Outputs.push_back(std::move(output));
            }
            return node;
        }

        // The field pins of an entity's node: every bindable field (and component of a vector field) of its
        // components, in table order, that is bound or exposed. Returns true if there is one.
        bool addFieldPins(const Scene& scene, Entity entity, GraphNode& node, const std::vector<std::string>& actuated)
        {
            const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
            const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity);
            if(bindings == nullptr && (layout == nullptr || layout->Exposed.empty()) && actuated.empty())
            {
                return false;
            }
            bool added = false;
            for(const ComponentInfo& component : getComponentTable())
            {
                if(component.Singleton || !scene.HasComponent(entity, component))
                {
                    continue;
                }
                for(const FieldInfo& field : component.Fields)
                {
                    if(field.Binding == FieldBinding::NONE)
                    {
                        continue;
                    }
                    for(int32_t axis = -1; axis < (field.Type == FieldType::VEC3 ? 3 : 0); ++axis)
                    {
                        const std::string key = makeBindingKey(component, field, axis);
                        const std::string* parameter = bindings != nullptr ? findBinding(*bindings, key) : nullptr;
                        bool exposed = false;
                        for(const Property& property : layout != nullptr ? layout->Exposed : PropertyList())
                        {
                            exposed = exposed || property.Name == key;
                        }
                        const bool written = std::find(actuated.begin(), actuated.end(), key) != actuated.end();
                        if(parameter == nullptr && !exposed && !written)
                        {
                            continue;
                        }
                        NodeInput input;
                        input.Component = component.Name;
                        input.Label = key;
                        input.Field = key;
                        input.Parameter = parameter != nullptr ? *parameter : std::string();
                        input.Exposed = exposed;
                        input.Actuated = written;
                        node.Inputs.push_back(std::move(input));
                        added = true;
                    }
                }
            }
            return added;
        }

        // The edges the ends of every link leave from (GraphLink::FromRight, ToRight): a one-sided port's own side; a
        // two-sided port's - and a node's as a whole - the one facing the other end's node (docs/architecture.md, "The chain layout and link geometry"), unless
        // the curve from another edge passes through fewer nodes (a link leaving a body's left edge into the joint
        // that stands beside it in the row). Checked in graphs of at most MaxEdgeCheckNodes nodes (a larger graph
        // keeps the facing edges): O(links x nodes x samples) once per build.
        void chooseLinkEdges(NodeGraph& graph)
        {
            const bool check = graph.Nodes.size() <= MaxEdgeCheckNodes;
            const auto facing = [&graph](uint32_t node, uint32_t other)
            {
                return graph.Nodes[other].X + 0.5 * graph.Nodes[other].Width >= graph.Nodes[node].X + 0.5 * graph.Nodes[node].Width;
            };
            const auto twoSided = [&graph](uint32_t node, int32_t port)
            {
                return port < 0 || graph.Nodes[node].Ports[static_cast<uint64_t>(port)].Side == PortSide::BOTH;
            };
            const auto ownSide = [&graph](uint32_t node, int32_t port)
            {
                return graph.Nodes[node].Ports[static_cast<uint64_t>(port)].Side == PortSide::RIGHT;
            };
            // how many nodes other than its ends the curve passes through (sampled as the panel draws it)
            const auto crossed = [&graph](const GraphLink& link, bool fromRight, bool toRight)
            {
                LinkCurve curve;
                double from = 0.0;
                double to = 0.0;
                anchorOf(graph, link.FromNode, link.FromPort, fromRight, curve.X0, curve.Y0, from);
                anchorOf(graph, link.ToNode, link.ToPort, toRight, curve.X3, curve.Y3, to);
                const double bend = getLinkBend(curve.X0, curve.Y0, from, curve.X3, curve.Y3, to);
                curve.X1 = curve.X0 + from * bend;
                curve.Y1 = curve.Y0;
                curve.X2 = curve.X3 + to * bend;
                curve.Y2 = curve.Y3;
                double xs[EdgeCheckSamples + 1];
                double ys[EdgeCheckSamples + 1];
                for(uint32_t k = 0; k <= EdgeCheckSamples; ++k)
                {
                    evaluateLinkCurve(curve, static_cast<double>(k) / static_cast<double>(EdgeCheckSamples), xs[k], ys[k]);
                }
                uint32_t count = 0;
                for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
                {
                    const GraphNode& node = graph.Nodes[i];
                    if(i == link.FromNode || i == link.ToNode || node.Folded || node.Hidden)
                    {
                        continue;
                    }
                    for(uint32_t k = 0; k <= EdgeCheckSamples; ++k)
                    {
                        if(xs[k] > node.X + 2.0 && xs[k] < node.X + node.Width - 2.0 && ys[k] > node.Y + 2.0 && ys[k] < node.Y + node.Height - 2.0)
                        {
                            ++count;
                            break;
                        }
                    }
                }
                return count;
            };
            for(GraphLink& link : graph.Links)
            {
                if(link.Hidden)
                {
                    continue;
                }
                link.FromRight = twoSided(link.FromNode, link.FromPort) ? facing(link.FromNode, link.ToNode) : ownSide(link.FromNode, link.FromPort);
                link.ToRight = twoSided(link.ToNode, link.ToPort) ? facing(link.ToNode, link.FromNode) : ownSide(link.ToNode, link.ToPort);
                // a ground symbol stands at the element's port, on its side: no curve to choose
                if(!check || link.GroundSymbol || (!twoSided(link.FromNode, link.FromPort) && !twoSided(link.ToNode, link.ToPort)))
                {
                    continue;
                }
                // the facing edges unless another choice passes through fewer nodes
                uint32_t best = crossed(link, link.FromRight, link.ToRight);
                const bool facingFrom = link.FromRight;
                const bool facingTo = link.ToRight;
                for(const bool flipFrom : {false, true})
                {
                    for(const bool flipTo : {false, true})
                    {
                        if((!flipFrom && !flipTo) || (flipFrom && !twoSided(link.FromNode, link.FromPort)) || (flipTo && !twoSided(link.ToNode, link.ToPort)) || best == 0)
                        {
                            continue;
                        }
                        const uint32_t through = crossed(link, facingFrom != flipFrom, facingTo != flipTo);
                        if(through < best)
                        {
                            best = through;
                            link.FromRight = facingFrom != flipFrom;
                            link.ToRight = facingTo != flipTo;
                        }
                    }
                }
            }
        }

        // What the layout's arrangement of the band is weighed by: the pairs of links whose straight lines (from end to
        // end) cross, and the links whose drawn curve passes through a node other than its ends (node_test's measures,
        // docs/architecture.md, "The diagram's measures": ground symbols are no links of it).
        void countFlowFaults(const NodeGraph& graph, uint64_t& crossings, uint64_t& through);

        // What the layout's arrangement of the band is weighed by: the pairs of links whose straight lines (from end to
        // end) cross, and the links whose drawn curve passes through a node other than its ends (docs/architecture.md, "The diagram's measures":
        // ground symbols are no links of it; since Phase 30 a curve's pieces are tested, not only its points - 12.2).
        uint64_t layoutFaults(const NodeGraph& graph)
        {
            uint64_t crossings = 0;
            uint64_t through = 0;
            countFlowFaults(graph, crossings, through);
            return crossings + through;
        }

        // Liang-Barsky: the segment p-q meets the open rectangle (x0, y0)-(x1, y1).
        bool segmentMeetsBox(double px, double py, double qx, double qy, double x0, double y0, double x1, double y1)
        {
            const double dx = qx - px;
            const double dy = qy - py;
            double t0 = 0.0;
            double t1 = 1.0;
            const double ps[4] = {-dx, dx, -dy, dy};
            const double qs[4] = {px - x0, x1 - px, py - y0, y1 - py};
            for(uint32_t k = 0; k < 4; ++k)
            {
                if(ps[k] == 0.0)
                {
                    if(qs[k] <= 0.0)
                    {
                        return false;
                    }
                    continue;
                }
                const double t = qs[k] / ps[k];
                if(ps[k] < 0.0)
                {
                    t0 = std::max(t0, t);
                }
                else
                {
                    t1 = std::min(t1, t);
                }
                if(t0 >= t1)
                {
                    return false;
                }
            }
            return true;
        }

        // The faults of a layout (layoutFaults, and the contracted graph's search, placeFlow): the pairs of drawn links whose
        // straight lines cross, and the drawn links one of whose EdgeCheckSamples pieces meets a node other than its ends
        // (not hidden, not folded), shrunk by 2 - the test of docs/architecture.md, "The diagram's measures"'s measure (a piece, not only its points).
        void countFlowFaults(const NodeGraph& graph, uint64_t& crossings, uint64_t& through)
        {
            std::vector<LinkCurve> curves;
            curves.reserve(graph.Links.size());
            for(const GraphLink& link : graph.Links)
            {
                curves.push_back(getLinkCurve(graph, link));
            }
            const auto side = [](double ax, double ay, double bx, double by, double px, double py)
            {
                return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
            };
            crossings = 0;
            for(uint64_t i = 0; i < curves.size(); ++i)
            {
                for(uint64_t j = i + 1; j < curves.size() && !graph.Links[i].GroundSymbol && !graph.Links[i].Hidden; ++j)
                {
                    if(graph.Links[j].GroundSymbol || graph.Links[j].Hidden)
                    {
                        continue;
                    }
                    const LinkCurve& a = curves[i];
                    const LinkCurve& b = curves[j];
                    const double d1 = side(a.X0, a.Y0, a.X3, a.Y3, b.X0, b.Y0);
                    const double d2 = side(a.X0, a.Y0, a.X3, a.Y3, b.X3, b.Y3);
                    const double d3 = side(b.X0, b.Y0, b.X3, b.Y3, a.X0, a.Y0);
                    const double d4 = side(b.X0, b.Y0, b.X3, b.Y3, a.X3, a.Y3);
                    crossings += ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0)) && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0)) ? 1 : 0;
                }
            }
            through = 0;
            for(uint64_t l = 0; l < graph.Links.size(); ++l)
            {
                const GraphLink& link = graph.Links[l];
                if(link.GroundSymbol || link.Hidden)
                {
                    continue;
                }
                const LinkCurve& curve = curves[l];
                double px = curve.X0;
                double py = curve.Y0;
                bool hit = false;
                for(uint32_t k = 1; k <= EdgeCheckSamples && !hit; ++k)
                {
                    double qx = 0.0;
                    double qy = 0.0;
                    evaluateLinkCurve(curve, static_cast<double>(k) / static_cast<double>(EdgeCheckSamples), qx, qy);
                    for(uint32_t n = 0; n < graph.Nodes.size() && !hit; ++n)
                    {
                        const GraphNode& node = graph.Nodes[n];
                        hit = n != link.FromNode && n != link.ToNode && !node.Folded && !node.Hidden && segmentMeetsBox(px, py, qx, qy, node.X + 2.0, node.Y + 2.0, node.X + node.Width - 2.0, node.Y + node.Height - 2.0);
                    }
                    px = qx;
                    py = qy;
                }
                through += hit ? 1 : 0;
            }
        }

        // A folded source stands at its port's anchor on its owner (wherever the owner stands): 0 wide and 0 high, its
        // ports' anchors there too (each at its row 0).
        void placeFolded(NodeGraph& graph)
        {
            for(GraphNode& node : graph.Nodes)
            {
                if(!node.Folded)
                {
                    continue;
                }
                double x = 0.0;
                double y = 0.0;
                const GraphNode& owner = graph.Nodes[static_cast<uint64_t>(node.FoldNode)];
                if(node.FoldPort >= 0)
                {
                    getPortAnchor(owner, static_cast<uint32_t>(node.FoldPort), true, x, y);
                }
                node.X = x;
                node.Y = y - NodeTitleHeight - 0.5 * NodeRowHeight;
                node.Width = 0.0;
                node.Height = 0.0;
                node.Stored = false;
                for(NodeInput& input : node.Inputs)
                {
                    input.Row = 0;
                }
                for(NodePort& port : node.Ports)
                {
                    port.Row = 0;
                }
            }
        }

        // The groups of the document's editor data as the graph uses them (docs/architecture.md, "Groups"): each record's members
        // that are nodes (an entity's node that is no folded source, a parameter's node), each node in the first record
        // that names it; the rest is not used. GraphNode::Group of every member.
        void resolveGroups(const Scene& scene, NodeGraph& graph)
        {
            //the entities' nodes by identifier, so that a record of many members (a damaged file may hold 256 x 4096)
            //costs one lookup per member, not a walk over the graph
            std::unordered_map<std::string, int32_t> nodeOf;
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                if(graph.Nodes[i].Parameter.empty() && graph.Nodes[i].Role != NodeRole::GROUP)
                {
                    nodeOf.emplace(graph.Nodes[i].Id.ToString(), static_cast<int32_t>(i));
                }
            }
            for(const DiagramGroup& record : readDiagramGroups(scene.GetEditorData(), nullptr))
            {
                GraphGroup group;
                group.Name = record.Name;
                group.Collapsed = record.Collapsed;
                group.Stored = record.Placed;
                group.X = record.X;
                group.Y = record.Y;
                group.PlaceX = record.X;
                group.PlaceY = record.Y;
                const int32_t index = static_cast<int32_t>(graph.Groups.size());
                const auto take = [&](int32_t n)
                {
                    if(n >= 0 && graph.Nodes[static_cast<uint64_t>(n)].Group < 0 && !graph.Nodes[static_cast<uint64_t>(n)].Folded)
                    {
                        graph.Nodes[static_cast<uint64_t>(n)].Group = index;
                        group.Members.push_back(static_cast<uint32_t>(n));
                    }
                };
                for(const std::string& member : record.Members)
                {
                    const std::optional<Uuid> id = Uuid::Parse(member);
                    const auto found = id.has_value() && !id->IsNil() ? nodeOf.find(id->ToString()) : nodeOf.end();
                    take(found != nodeOf.end() ? found->second : -1);
                }
                for(const std::string& parameter : record.Parameters)
                {
                    take(findParameterNode(graph, parameter));
                }
                std::sort(group.Members.begin(), group.Members.end());
                graph.Groups.push_back(std::move(group));
            }
        }

        // The group a node is drawn in: its own, or a folded source's owner's; -1 for none.
        int32_t drawnGroupOf(const NodeGraph& graph, uint32_t n)
        {
            const GraphNode& node = graph.Nodes[n];
            return node.Folded && node.FoldNode >= 0 ? graph.Nodes[static_cast<uint64_t>(node.FoldNode)].Group : node.Group;
        }

        // A collapsed group's node and boundary ports (docs/architecture.md, "Groups"): its members (and their folded sources) are
        // hidden, and so is every link with a hidden end but a ground symbol of an element that is not; every such link
        // that leaves the group is drawn as a boundary link from the group's port that stands for its inside end - a
        // physical port per member's port, a ground port per port of the ground, a value-in port per source outside, a
        // value-out port per member's port whose value goes out - one drawn link per pair of ends, standing for every
        // model link it draws. Rows: the physical ports (members' order, then port order), the ground ports (the ground's
        // port order), then value in on the left and value out on the right sharing rows, each list in the order of its
        // first link. The group nodes follow every other node; the boundary links follow the model's links. At most
        // MaxNodeInputs ports a group: the others are left out (Truncated).
        void collapseGroups(NodeGraph& graph)
        {
            const std::vector<std::string> names = getNodeNames(graph);
            const uint64_t nodeCount = graph.Nodes.size();
            for(uint32_t n = 0; n < nodeCount; ++n)
            {
                const int32_t g = drawnGroupOf(graph, n);
                graph.Nodes[n].Hidden = g >= 0 && graph.Groups[static_cast<uint64_t>(g)].Collapsed;
            }
            struct Port
            {
                BoundaryKind Kind = BoundaryKind::PHYSICAL;
                std::string Name;
                std::string Label;
                PortSide Side = PortSide::LEFT;
                // what orders it: a member's node and port (physical), the ground's port (ground), the first link (value)
                uint64_t Order = 0;
                uint64_t Within = 0;
                std::vector<std::pair<uint32_t, int32_t>> Inside;
                uint32_t Width = 0;
            };
            std::vector<std::vector<Port>> ports(graph.Groups.size());
            struct Drawn
            {
                GraphLink Link;
                int32_t FromGroup = -1;
                int32_t ToGroup = -1;
            };
            std::vector<Drawn> drawn;
            const auto portName = [&graph](uint32_t n, int32_t p)
            {
                return p >= 0 ? graph.Nodes[n].Ports[static_cast<uint64_t>(p)].Name : std::string();
            };
            const auto portLabel = [&graph](uint32_t n, int32_t p)
            {
                return p >= 0 ? graph.Nodes[n].Ports[static_cast<uint64_t>(p)].Label : std::string();
            };
            // the port of group g named `name` (made with `make` the first time), with the inside port added
            const auto portOf = [&](int32_t g, const std::string& name, uint32_t insideNode, int32_t insidePort, auto&& make)
            {
                std::vector<Port>& list = ports[static_cast<uint64_t>(g)];
                for(uint32_t k = 0; k < list.size(); ++k)
                {
                    if(list[k].Name == name)
                    {
                        if(std::find(list[k].Inside.begin(), list[k].Inside.end(), std::make_pair(insideNode, insidePort)) == list[k].Inside.end())
                        {
                            list[k].Inside.push_back({insideNode, insidePort});
                        }
                        return static_cast<int32_t>(k);
                    }
                }
                Port port;
                port.Name = name;
                make(port);
                port.Inside.push_back({insideNode, insidePort});
                list.push_back(std::move(port));
                return static_cast<int32_t>(list.size() - 1);
            };
            const uint64_t modelLinks = graph.Links.size();
            for(uint32_t l = 0; l < modelLinks; ++l)
            {
                GraphLink& link = graph.Links[l];
                const int32_t ga = graph.Nodes[link.FromNode].Hidden ? drawnGroupOf(graph, link.FromNode) : -1;
                const int32_t gb = graph.Nodes[link.ToNode].Hidden ? drawnGroupOf(graph, link.ToNode) : -1;
                if(ga < 0 && gb < 0)
                {
                    continue;
                }
                if(link.GroundSymbol && ga < 0)
                {
                    // an element outside: its symbol stays where it is
                    continue;
                }
                link.Hidden = true;
                if(ga >= 0 && ga == gb)
                {
                    continue;
                }
                Drawn shown;
                shown.Link = link;
                shown.Link.Hidden = false;
                shown.Link.StandsFor = {l};
                if(link.GroundSymbol)
                {
                    const GraphNode& ground = graph.Nodes[link.ToNode];
                    shown.FromGroup = ga;
                    shown.Link.FromPort = portOf(ga, "ground/" + portName(link.ToNode, link.ToPort), link.FromNode, link.FromPort, [&](Port& port)
                                                 {
                                                     port.Kind = BoundaryKind::GROUND;
                                                     port.Label = "ground: " + (link.ToPort >= 0 && ground.Ports[static_cast<uint64_t>(link.ToPort)].Name == "frame" ? std::string("frame") : portLabel(link.ToNode, link.ToPort));
                                                     port.Side = PortSide::LEFT;
                                                     port.Order = static_cast<uint64_t>(std::max(link.ToPort, 0));
                                                 });
                }
                const bool physical = link.Kind == LinkKind::PHYSICAL;
                if(ga >= 0 && !link.GroundSymbol)
                {
                    const uint32_t n = link.FromNode;
                    const int32_t p = link.FromPort;
                    const std::string inside = names[n] + (p >= 0 ? "/" + portName(n, p) : std::string());
                    shown.FromGroup = ga;
                    shown.Link.FromPort = portOf(ga, physical ? inside : "out:" + inside, n, p, [&](Port& port)
                                                 {
                                                     port.Kind = physical ? BoundaryKind::PHYSICAL : BoundaryKind::VALUE_OUT;
                                                     port.Label = names[n] + (p >= 0 ? ": " + portLabel(n, p) : std::string());
                                                     port.Side = physical && p >= 0 ? graph.Nodes[n].Ports[static_cast<uint64_t>(p)].Side : PortSide::RIGHT;
                                                     port.Order = physical ? n : l;
                                                     port.Within = static_cast<uint64_t>(std::max(p, 0));
                                                     port.Width = link.Width;
                                                 });
                }
                if(gb >= 0 && !link.GroundSymbol)
                {
                    const uint32_t n = link.ToNode;
                    const int32_t p = link.ToPort;
                    // a value comes in from its source outside (the link's other end in the model)
                    const std::string source = names[link.FromNode] + (link.FromPort >= 0 ? "/" + portName(link.FromNode, link.FromPort) : std::string());
                    const std::string inside = names[n] + (p >= 0 ? "/" + portName(n, p) : std::string());
                    shown.ToGroup = gb;
                    shown.Link.ToPort = portOf(gb, physical ? inside : "in:" + source, n, p, [&](Port& port)
                                               {
                                                   port.Kind = physical ? BoundaryKind::PHYSICAL : BoundaryKind::VALUE_IN;
                                                   port.Label = physical ? names[n] + (p >= 0 ? ": " + portLabel(n, p) : std::string()) : "from " + names[link.FromNode] + (link.FromPort >= 0 ? ": " + portLabel(link.FromNode, link.FromPort) : std::string());
                                                   port.Side = physical && p >= 0 ? graph.Nodes[n].Ports[static_cast<uint64_t>(p)].Side : PortSide::LEFT;
                                                   port.Order = physical ? n : l;
                                                   port.Within = static_cast<uint64_t>(std::max(p, 0));
                                                   port.Width = link.Width;
                                               });
                }
                // one drawn link per pair of ends
                bool merged = false;
                for(Drawn& other : drawn)
                {
                    if(other.FromGroup == shown.FromGroup && other.ToGroup == shown.ToGroup && other.Link.FromPort == shown.Link.FromPort && other.Link.ToPort == shown.Link.ToPort && other.Link.GroundSymbol == shown.Link.GroundSymbol && (shown.FromGroup >= 0 || other.Link.FromNode == shown.Link.FromNode) && (shown.ToGroup >= 0 || other.Link.ToNode == shown.Link.ToNode))
                    {
                        other.Link.StandsFor.push_back(l);
                        other.Link.Fits = other.Link.Fits && link.Fits;
                        merged = true;
                        break;
                    }
                }
                if(!merged)
                {
                    drawn.push_back(std::move(shown));
                }
            }
            // the groups' nodes: their ports in rows, at most MaxNodeInputs
            std::vector<std::vector<int32_t>> remap(graph.Groups.size());
            for(uint32_t g = 0; g < graph.Groups.size(); ++g)
            {
                GraphGroup& group = graph.Groups[g];
                if(!group.Collapsed || group.Members.empty())
                {
                    continue;
                }
                std::vector<Port>& list = ports[g];
                std::vector<uint32_t> order(list.size());
                for(uint32_t k = 0; k < list.size(); ++k)
                {
                    order[k] = k;
                }
                std::stable_sort(order.begin(), order.end(), [&list](uint32_t a, uint32_t b)
                                 {
                                     const auto rank = [](BoundaryKind kind)
                                     {
                                         return kind == BoundaryKind::PHYSICAL ? 0 : (kind == BoundaryKind::GROUND ? 1 : 2);
                                     };
                                     if(rank(list[a].Kind) != rank(list[b].Kind))
                                     {
                                         return rank(list[a].Kind) < rank(list[b].Kind);
                                     }
                                     return list[a].Order != list[b].Order ? list[a].Order < list[b].Order : list[a].Within < list[b].Within;
                                 });
                if(order.size() > MaxNodeInputs)
                {
                    order.resize(MaxNodeInputs);
                    graph.Truncated = true;
                }
                GraphNode node;
                node.Name = group.Name;
                node.Kind = "group";
                node.Role = NodeRole::GROUP;
                node.Width = GroupNodeWidth;
                node.Group = static_cast<int32_t>(g);
                remap[g].assign(list.size(), -1);
                uint32_t row = 0;
                uint32_t valueIn = 0;
                uint32_t valueOut = 0;
                uint32_t valueRow = 0;
                for(const uint32_t k : order)
                {
                    const Port& port = list[k];
                    NodePort shown;
                    shown.Name = port.Name;
                    shown.Kind = PortKind::GROUP;
                    shown.Side = port.Side;
                    shown.Label = port.Label;
                    shown.Width = port.Kind == BoundaryKind::VALUE_IN || port.Kind == BoundaryKind::VALUE_OUT ? port.Width : 0;
                    if(port.Kind == BoundaryKind::VALUE_IN)
                    {
                        valueRow = valueRow == 0 ? row : valueRow;
                        shown.Row = valueRow + valueIn++;
                    }
                    else if(port.Kind == BoundaryKind::VALUE_OUT)
                    {
                        valueRow = valueRow == 0 ? row : valueRow;
                        shown.Row = valueRow + valueOut++;
                    }
                    else
                    {
                        shown.Row = row++;
                    }
                    remap[g][k] = static_cast<int32_t>(node.Ports.size());
                    node.Ports.push_back(std::move(shown));
                    group.PortKinds.push_back(port.Kind);
                    group.Inside.push_back(port.Inside);
                }
                node.Height = nodeHeight(node);
                group.Node = static_cast<int32_t>(graph.Nodes.size());
                graph.Nodes.push_back(std::move(node));
            }
            for(Drawn& shown : drawn)
            {
                bool kept = true;
                if(shown.FromGroup >= 0)
                {
                    shown.Link.FromNode = static_cast<uint32_t>(graph.Groups[static_cast<uint64_t>(shown.FromGroup)].Node);
                    shown.Link.FromPort = remap[static_cast<uint64_t>(shown.FromGroup)][static_cast<uint64_t>(shown.Link.FromPort)];
                    kept = shown.Link.FromPort >= 0;
                }
                if(shown.ToGroup >= 0)
                {
                    shown.Link.ToNode = static_cast<uint32_t>(graph.Groups[static_cast<uint64_t>(shown.ToGroup)].Node);
                    shown.Link.ToPort = remap[static_cast<uint64_t>(shown.ToGroup)][static_cast<uint64_t>(shown.Link.ToPort)];
                    kept = kept && shown.Link.ToPort >= 0;
                }
                if(kept)
                {
                    graph.Links.push_back(std::move(shown.Link));
                }
            }
        }

        // What the automatic places of placeFlow depend on, as bytes: every node's size and ports (kind, side, row), every
        // link (ends, ports, kind, ground symbol, hidden) and the edges - the same bytes give the same places.
        std::string getFlowKey(const NodeGraph& graph, const std::vector<std::pair<uint32_t, uint32_t>>& edges)
        {
            std::string key;
            const auto add = [&key](const auto& value)
            {
                key.append(reinterpret_cast<const char*>(&value), sizeof(value));
            };
            add(static_cast<uint64_t>(graph.Nodes.size()));
            for(const GraphNode& node : graph.Nodes)
            {
                add(node.Width);
                add(node.Height);
                add(node.Compact);
                add(static_cast<uint64_t>(node.Ports.size()));
                for(const NodePort& port : node.Ports)
                {
                    add(port.Kind);
                    add(port.Side);
                    add(port.Row);
                }
            }
            add(static_cast<uint64_t>(graph.Links.size()));
            for(const GraphLink& link : graph.Links)
            {
                add(link.FromNode);
                add(link.FromPort);
                add(link.ToNode);
                add(link.ToPort);
                add(link.Kind);
                add(link.GroundSymbol);
                add(link.Hidden);
            }
            add(static_cast<uint64_t>(edges.size()));
            for(const auto& [from, to] : edges)
            {
                add(from);
                add(to);
            }
            return key;
        }

        // The last automatic places placeFlow found, by their key (one slot: dragging a node, which changes no key, does
        // not search again).
        struct FlowPlaces
        {
            std::string Key;
            std::vector<double> X;
            std::vector<double> Y;
        };

        // The contracted graph's layout (docs/architecture.md, "The groups' flow layout"): one flow of
        // columns from left to right over `edges` (pairs of nodes, the first before the second).
        //   - The edges that close a cycle - found by a depth-first search from the nodes in their order, each node's edges
        //     in their order - are left out (`kept` holds the others).
        //   - Columns: in the order of the longest path over the kept edges (ties in the nodes' order) each node goes into
        //     the first column right of every node before it whose stack (heights and NodeRowGap between) stays within the
        //     room of FlowReadableZoom on the default canvas (466); then a node that no edge reaches stands one column left
        //     of the nearest node after it where that column has the room (pulled right).
        //   - Rows in a column by three sweeps of barycentres over every edge (left to right, right to left, left to
        //     right), ties in the nodes' order; x from the columns' widths (each its widest node) and NodeColumnGap.
        //   - Eight starts: the sweeps' order or the nodes' order, each stacked from the top, aligned (each node moved
        //     down so that the first of its ports a link from an earlier column reaches is level with that link's start),
        //     stacked up from the bottom, or centred. Each is improved by the search (at most FlowSearchNodes nodes, at
        //     most FlowSearchRounds rounds while a round changes something): every node tried in each column its kept
        //     edges allow and at every height on a grid of half NodeRowGap where it overlaps no node of that column, then
        //     every two nodes trading their places where every kept edge still goes forward; a change is taken when it
        //     raises the fit zoom (counted up to FlowReadableZoom), or keeps it and fewer drawn links pass through a node
        //     (countFlowFaults), or as many with fewer straight crossings. The best result by the same order, ties to the
        //     first start. A graph of more than MaxEdgeCheckNodes nodes: the sweeps' order stacked from the top.
        // The automatic places start at the canvas' origin; nodes placed by hand keep their place (unless `all`); the
        // places are the same for the same key (getFlowKey), and the last ones are kept by it. Bounded: the search stops
        // after FlowSearchWork (links x nodes of its evaluations), each evaluation O(links x nodes x EdgeCheckSamples).
        void placeFlow(NodeGraph& graph, const std::vector<std::pair<uint32_t, uint32_t>>& edges, bool all)
        {
            const uint32_t count = static_cast<uint32_t>(graph.Nodes.size());
            thread_local FlowPlaces last;
            const std::string key = getFlowKey(graph, edges);
            if(last.Key == key)
            {
                for(uint32_t n = 0; n < count; ++n)
                {
                    GraphNode& node = graph.Nodes[n];
                    if(all || !node.Stored)
                    {
                        node.X = last.X[n];
                        node.Y = last.Y[n];
                        node.Stored = false;
                    }
                }
                return;
            }
            std::vector<std::vector<uint32_t>> after(count);
            for(const auto& [from, to] : edges)
            {
                if(from != to)
                {
                    after[from].push_back(to);
                }
            }
            // the edges that close a cycle: to a node on the search's path
            std::vector<uint8_t> state(count, 0);
            std::vector<std::vector<uint32_t>> kept(count);
            std::vector<uint32_t> finished;
            for(uint32_t start = 0; start < count; ++start)
            {
                if(state[start] != 0)
                {
                    continue;
                }
                std::vector<std::pair<uint32_t, uint32_t>> path{{start, 0}};
                state[start] = 1;
                while(!path.empty())
                {
                    auto& [node, next] = path.back();
                    if(next < after[node].size())
                    {
                        const uint32_t to = after[node][next++];
                        if(state[to] == 1)
                        {
                            continue;
                        }
                        kept[node].push_back(to);
                        if(state[to] == 0)
                        {
                            state[to] = 1;
                            path.push_back({to, 0});
                        }
                        continue;
                    }
                    state[node] = 2;
                    finished.push_back(node);
                    path.pop_back();
                }
            }
            // the longest path, in the search's reverse finishing order (an order in which every kept edge goes forward)
            std::vector<uint32_t> longest(count, 0);
            std::vector<std::vector<uint32_t>> before(count);
            for(auto n = finished.rbegin(); n != finished.rend(); ++n)
            {
                for(const uint32_t to : kept[*n])
                {
                    longest[to] = std::max(longest[to], longest[*n] + 1);
                    before[to].push_back(*n);
                }
            }
            // the columns, bounded in height: in the order of the longest path (then the nodes' order) each node in the
            // first column right of the nodes before it whose nodes and it stack within the room of the readable zoom
            std::vector<uint32_t> visit(count);
            for(uint32_t n = 0; n < count; ++n)
            {
                visit[n] = n;
            }
            std::stable_sort(visit.begin(), visit.end(), [&longest](uint32_t a, uint32_t b)
                             {
                                 return longest[a] < longest[b];
                             });
            const double room = LayoutCanvasHeight / FlowReadableZoom - 60.0;
            std::vector<uint32_t> column(count, 0);
            std::vector<double> used;
            for(const uint32_t n : visit)
            {
                uint32_t c = 0;
                for(const uint32_t p : before[n])
                {
                    c = std::max(c, column[p] + 1);
                }
                const double height = graph.Nodes[n].Height;
                for(;; ++c)
                {
                    if(c >= used.size())
                    {
                        used.resize(c + 1, -1.0);
                    }
                    if(used[c] < 0.0 || used[c] + NodeRowGap + height <= room)
                    {
                        break;
                    }
                }
                used[c] = used[c] < 0.0 ? height : used[c] + NodeRowGap + height;
                column[n] = c;
            }
            // a node that no edge reaches stands one column left of the nearest node after it (pulled right: a driver or
            // a sensor beside its body, the parameters beside what they feed), where that column has the room
            for(auto n = visit.rbegin(); n != visit.rend(); ++n)
            {
                if(!before[*n].empty() || kept[*n].empty())
                {
                    continue;
                }
                uint32_t nearest = UINT32_MAX;
                for(const uint32_t to : kept[*n])
                {
                    nearest = std::min(nearest, column[to]);
                }
                const double height = graph.Nodes[*n].Height;
                if(nearest >= 1 && nearest - 1 > column[*n] && (used[nearest - 1] < 0.0 || used[nearest - 1] + NodeRowGap + height <= room))
                {
                    const uint32_t was = column[*n];
                    used[was] = used[was] - height - NodeRowGap;
                    used[nearest - 1] = used[nearest - 1] < 0.0 ? height : used[nearest - 1] + NodeRowGap + height;
                    column[*n] = nearest - 1;
                }
            }
            uint32_t columns = 0;
            for(uint32_t n = 0; n < count; ++n)
            {
                columns = std::max(columns, column[n] + 1);
            }
            std::vector<std::vector<uint32_t>> cells(columns);
            for(uint32_t n = 0; n < count; ++n)
            {
                cells[column[n]].push_back(n);
            }
            const std::vector<std::vector<uint32_t>> sceneCells = cells;
            // the sweeps, over the edges in both directions
            std::vector<std::vector<uint32_t>> neighbours(count);
            for(uint32_t n = 0; n < count; ++n)
            {
                for(const uint32_t to : after[n])
                {
                    neighbours[n].push_back(to);
                    neighbours[to].push_back(n);
                }
            }
            std::vector<double> position(count, 0.0);
            for(const auto& cell : cells)
            {
                for(uint32_t k = 0; k < cell.size(); ++k)
                {
                    position[cell[k]] = static_cast<double>(k);
                }
            }
            for(const int32_t direction : std::array<int32_t, 3>{-1, 1, -1})
            {
                for(uint32_t step = 0; step < columns; ++step)
                {
                    std::vector<uint32_t>& cell = cells[direction < 0 ? step : columns - 1 - step];
                    struct Key
                    {
                        uint32_t Node = 0;
                        double Value = 0.0;
                    };
                    std::vector<Key> keys;
                    for(const uint32_t n : cell)
                    {
                        double sum = 0.0;
                        uint32_t found = 0;
                        for(const uint32_t m : neighbours[n])
                        {
                            if(static_cast<int64_t>(column[m]) == static_cast<int64_t>(column[n]) + direction)
                            {
                                sum += position[m];
                                ++found;
                            }
                        }
                        keys.push_back({n, found > 0 ? sum / static_cast<double>(found) : position[n]});
                    }
                    std::stable_sort(keys.begin(), keys.end(), [](const Key& a, const Key& b)
                                     {
                                         return a.Value < b.Value;
                                     });
                    for(uint32_t k = 0; k < keys.size(); ++k)
                    {
                        cell[k] = keys[k].Node;
                        position[keys[k].Node] = static_cast<double>(k);
                    }
                }
            }
            std::vector<double> columnX(columns, 0.0);
            double x = 0.0;
            for(uint32_t c = 0; c < columns; ++c)
            {
                double width = 0.0;
                for(const uint32_t n : cells[c])
                {
                    width = std::max(width, graph.Nodes[n].Width);
                }
                columnX[c] = x;
                x += width > 0.0 ? width + NodeColumnGap : 0.0;
            }
            // the first port of each node that a link from an earlier column reaches, with that link's start
            struct FirstLink
            {
                int32_t From = -1;
                double FromY = 0.0;
                double InputY = 0.0;
            };
            std::vector<FirstLink> firstLink(count);
            for(const GraphLink& link : graph.Links)
            {
                if(link.FromNode == link.ToNode || link.GroundSymbol)
                {
                    continue;
                }
                // (the link's end in the later column is the one that moves)
                const bool forward = column[link.FromNode] < column[link.ToNode];
                const uint32_t near = forward ? link.FromNode : link.ToNode;
                const uint32_t far = forward ? link.ToNode : link.FromNode;
                if(column[near] == column[far])
                {
                    continue;
                }
                const double nearY = getPortOffset(graph.Nodes[near], forward ? link.FromPort : link.ToPort);
                const double farY = getPortOffset(graph.Nodes[far], forward ? link.ToPort : link.FromPort);
                FirstLink& first = firstLink[far];
                if(first.From < 0 || farY < first.InputY)
                {
                    first = {static_cast<int32_t>(near), nearY, farY};
                }
            }
            std::vector<double> placeX(count, 0.0);
            std::vector<double> placeY(count, 0.0);
            // the vertical candidates: stacked from the top, aligned, stacked up from the bottom, centred
            const auto arrange = [&](const std::vector<std::vector<uint32_t>>& lists, uint32_t mode)
            {
                std::vector<double> heights(columns, 0.0);
                double tallest = 0.0;
                for(uint32_t c = 0; c < columns; ++c)
                {
                    for(const uint32_t n : lists[c])
                    {
                        heights[c] += graph.Nodes[n].Height + (heights[c] > 0.0 ? NodeRowGap : 0.0);
                    }
                    tallest = std::max(tallest, heights[c]);
                }
                double width = 0.0;
                double height = 0.0;
                for(uint32_t c = 0; c < columns; ++c)
                {
                    double y = mode == 2 ? tallest - heights[c] : (mode == 3 ? 0.5 * (tallest - heights[c]) : 0.0);
                    for(const uint32_t n : lists[c])
                    {
                        double top = y;
                        const FirstLink& first = firstLink[n];
                        if(mode == 1 && first.From >= 0)
                        {
                            top = std::max(top, placeY[static_cast<uint64_t>(first.From)] + first.FromY - first.InputY);
                        }
                        placeX[n] = columnX[c];
                        placeY[n] = top;
                        y = top + graph.Nodes[n].Height + NodeRowGap;
                        width = std::max(width, placeX[n] + graph.Nodes[n].Width);
                        height = std::max(height, top + graph.Nodes[n].Height);
                    }
                }
                return std::min(LayoutCanvasWidth / (width + 60.0), LayoutCanvasHeight / (height + 60.0));
            };
            const auto finish = [&](NodeGraph& target, bool every)
            {
                for(uint32_t n = 0; n < count; ++n)
                {
                    GraphNode& node = target.Nodes[n];
                    if(all || every || !node.Stored)
                    {
                        node.X = placeX[n];
                        node.Y = placeY[n];
                        node.Stored = false;
                    }
                }
            };
            // the search: each node in turn tried in every column between the nodes before it and those after it in the
            // flow, at every height on a grid of half a row gap where it overlaps no node of that column, within the room
            // of the readable zoom (or the start's height); a place is taken when it makes the fit zoom larger (counted up
            // to FlowReadableZoom), or keeps it and fewer links pass through a node, or as many with fewer crossings; as
            // many rounds as change something, FlowSearchRounds at most
            std::vector<uint32_t> at(column);
            const auto layoutX = [&]()
            {
                std::vector<double> widths(columns, 0.0);
                for(uint32_t n = 0; n < count; ++n)
                {
                    widths[at[n]] = std::max(widths[at[n]], graph.Nodes[n].Width);
                }
                double next = 0.0;
                std::vector<double> left(columns, 0.0);
                for(uint32_t c = 0; c < columns; ++c)
                {
                    left[c] = next;
                    next += widths[c] > 0.0 ? widths[c] + NodeColumnGap : 0.0;
                }
                double width = 0.0;
                double height = 0.0;
                for(uint32_t n = 0; n < count; ++n)
                {
                    placeX[n] = left[at[n]];
                    width = std::max(width, placeX[n] + graph.Nodes[n].Width);
                    height = std::max(height, placeY[n] + graph.Nodes[n].Height);
                }
                return std::min(LayoutCanvasWidth / (width + 60.0), LayoutCanvasHeight / (height + 60.0));
            };
            // (in place: the places and the links' edges change, every node's own place is kept aside and given back)
            std::vector<double> ownX(count);
            std::vector<double> ownY(count);
            for(uint32_t n = 0; n < count; ++n)
            {
                ownX[n] = graph.Nodes[n].X;
                ownY[n] = graph.Nodes[n].Y;
            }
            // (the search's work: FlowSearchWork in links x nodes of the evaluations, then it stops)
            uint64_t work = 0;
            const uint64_t unit = std::max<uint64_t>(graph.Links.size(), 1) * std::max<uint64_t>(count, 1);
            const auto evaluate = [&](uint64_t& crossings, uint64_t& through)
            {
                work += unit;
                for(uint32_t n = 0; n < count; ++n)
                {
                    graph.Nodes[n].X = placeX[n];
                    graph.Nodes[n].Y = placeY[n];
                }
                chooseLinkEdges(graph);
                countFlowFaults(graph, crossings, through);
            };
            struct Result
            {
                double Zoom = 0.0;
                uint64_t Through = UINT64_MAX;
                uint64_t Crossings = UINT64_MAX;
            };
            const auto better = [](const Result& a, const Result& b)
            {
                return a.Zoom > b.Zoom || (a.Zoom == b.Zoom && (a.Through < b.Through || (a.Through == b.Through && a.Crossings < b.Crossings)));
            };
            const auto search = [&](Result& result)
            {
                double height = 0.0;
                for(uint32_t n = 0; n < count; ++n)
                {
                    height = std::max(height, placeY[n] + graph.Nodes[n].Height);
                }
                const double searchRoom = std::max(height, room);
                for(uint32_t round = 0; round < FlowSearchRounds; ++round)
                {
                    bool changed = false;
                    for(uint32_t n = 0; n < count; ++n)
                    {
                        const uint32_t wasColumn = at[n];
                        const double wasY = placeY[n];
                        uint32_t bestColumn = wasColumn;
                        double bestY = wasY;
                        uint32_t low = 0;
                        uint32_t high = columns - 1;
                        for(uint32_t m = 0; m < count; ++m)
                        {
                            for(const uint32_t to : kept[m])
                            {
                                low = to == n ? std::max(low, at[m] + 1) : low;
                                high = m == n && at[to] > 0 ? std::min(high, at[to] - 1) : high;
                            }
                        }
                        for(uint32_t c = low; c <= high; ++c)
                        {
                            for(double y = 0.0; y + graph.Nodes[n].Height <= searchRoom && work < FlowSearchWork; y += 0.5 * NodeRowGap)
                            {
                                bool free = c != wasColumn || y != wasY;
                                for(uint32_t m = 0; m < count && free; ++m)
                                {
                                    free = m == n || at[m] != c || y + graph.Nodes[n].Height + NodeRowGap <= placeY[m] || placeY[m] + graph.Nodes[m].Height + NodeRowGap <= y;
                                }
                                if(!free)
                                {
                                    continue;
                                }
                                at[n] = c;
                                placeY[n] = y;
                                Result trial;
                                trial.Zoom = std::min(layoutX(), FlowReadableZoom);
                                if(trial.Zoom >= result.Zoom)
                                {
                                    evaluate(trial.Crossings, trial.Through);
                                    if(better(trial, result))
                                    {
                                        result = trial;
                                        bestColumn = c;
                                        bestY = y;
                                    }
                                }
                                at[n] = bestColumn;
                                placeY[n] = bestY;
                            }
                        }
                        at[n] = bestColumn;
                        placeY[n] = bestY;
                        layoutX();
                        changed = changed || bestColumn != wasColumn || bestY != wasY;
                    }
                    // two nodes trading their places (column and top), where every edge still goes forward and neither
                    // overlaps a node of its new column
                    for(uint32_t n = 0; n < count; ++n)
                    {
                        for(uint32_t m = n + 1; m < count && work < FlowSearchWork; ++m)
                        {
                            std::swap(at[n], at[m]);
                            std::swap(placeY[n], placeY[m]);
                            bool fits = placeY[n] + graph.Nodes[n].Height <= searchRoom && placeY[m] + graph.Nodes[m].Height <= searchRoom;
                            for(uint32_t from = 0; from < count && fits; ++from)
                            {
                                for(const uint32_t to : kept[from])
                                {
                                    fits = fits && at[from] < at[to];
                                }
                            }
                            for(const uint32_t moved : {n, m})
                            {
                                for(uint32_t other = 0; other < count && fits; ++other)
                                {
                                    fits = other == moved || at[other] != at[moved] || placeY[moved] + graph.Nodes[moved].Height + NodeRowGap <= placeY[other] || placeY[other] + graph.Nodes[other].Height + NodeRowGap <= placeY[moved];
                                }
                            }
                            Result trial;
                            if(fits)
                            {
                                trial.Zoom = std::min(layoutX(), FlowReadableZoom);
                                if(trial.Zoom >= result.Zoom)
                                {
                                    evaluate(trial.Crossings, trial.Through);
                                }
                            }
                            if(fits && trial.Zoom >= result.Zoom && better(trial, result))
                            {
                                result = trial;
                                changed = true;
                                continue;
                            }
                            std::swap(at[n], at[m]);
                            std::swap(placeY[n], placeY[m]);
                            layoutX();
                        }
                    }
                    if(!changed)
                    {
                        break;
                    }
                }
            };
            // the starts: the sweeps' order and the nodes' order, each stacked from the top, aligned, stacked up from the
            // bottom and centred; each improved by the search (graphs of at most FlowSearchNodes nodes); the best result
            // by `better`, ties to the first start. A graph of more than MaxEdgeCheckNodes nodes: the sweeps' order stacked.
            if(count > MaxEdgeCheckNodes)
            {
                arrange(cells, 0);
            }
            else
            {
                Result best;
                std::vector<uint32_t> bestAt;
                std::vector<double> bestX;
                std::vector<double> bestY;
                for(uint32_t order = 0; order < 2; ++order)
                {
                    for(uint32_t mode = 0; mode < 4; ++mode)
                    {
                        at = column;
                        Result result;
                        result.Zoom = std::min(arrange(order == 0 ? cells : sceneCells, mode), FlowReadableZoom);
                        evaluate(result.Crossings, result.Through);
                        if(count <= FlowSearchNodes)
                        {
                            search(result);
                        }
                        if(bestAt.empty() || better(result, best))
                        {
                            best = result;
                            bestAt = at;
                            bestX = placeX;
                            bestY = placeY;
                        }
                    }
                }
                at = bestAt;
                placeX = bestX;
                placeY = bestY;
                for(uint32_t n = 0; n < count; ++n)
                {
                    graph.Nodes[n].X = ownX[n];
                    graph.Nodes[n].Y = ownY[n];
                }
            }
            // the automatic places from the canvas' origin
            double left = 1e300;
            double top = 1e300;
            for(uint32_t n = 0; n < count; ++n)
            {
                left = std::min(left, placeX[n]);
                top = std::min(top, placeY[n]);
            }
            for(uint32_t n = 0; n < count; ++n)
            {
                placeX[n] -= left;
                placeY[n] -= top;
            }
            last.Key = key;
            last.X = placeX;
            last.Y = placeY;
            finish(graph, false);
        }

        // Groups placed by hand are obstacles of the automatic places: a node the flow put where it would overlap such a
        // group (its node, or an expanded group's frame with its header) moves down to a row gap below it, and a node it
        // then overlaps moves below that one, in the order of the places (left to right, top to bottom). Nothing moves
        // when no group is placed by hand, or where none is in the way. Each node is checked against the groups and the
        // nodes before it: O(n^2) for the n nodes of the contracted graph, and only while a group is placed by hand.
        void avoidPlacedGroups(NodeGraph& graph)
        {
            std::vector<uint32_t> cleared;
            std::vector<uint32_t> automatic;
            for(uint32_t n = 0; n < graph.Nodes.size(); ++n)
            {
                const GraphNode& node = graph.Nodes[n];
                if(node.Role == NodeRole::GROUP && node.Stored)
                {
                    cleared.push_back(n);
                }
                else if(!node.Stored)
                {
                    automatic.push_back(n);
                }
            }
            if(cleared.empty())
            {
                return;
            }
            const uint64_t groups = cleared.size();
            std::stable_sort(automatic.begin(), automatic.end(), [&graph](uint32_t a, uint32_t b)
                             {
                                 const GraphNode& p = graph.Nodes[a];
                                 const GraphNode& q = graph.Nodes[b];
                                 return p.X < q.X || (p.X == q.X && p.Y < q.Y);
                             });
            for(const uint32_t n : automatic)
            {
                GraphNode& node = graph.Nodes[n];
                bool moved = true;
                while(moved)
                {
                    moved = false;
                    for(uint64_t c = 0; c < cleared.size(); ++c)
                    {
                        const GraphNode& other = graph.Nodes[cleared[c]];
                        //a group keeps a row gap free around it; the automatic nodes only must not overlap
                        const double pad = c < groups ? NodeRowGap : 0.0;
                        if(node.X < other.X + other.Width && other.X < node.X + node.Width && node.Y < other.Y + other.Height + pad && other.Y - pad < node.Y + node.Height)
                        {
                            node.Y = other.Y + other.Height + NodeRowGap;
                            moved = true;
                        }
                    }
                }
                cleared.push_back(n);
            }
        }

        // The layout with groups (docs/architecture.md, "The groups' flow layout", steps 2-3 as 12.3 revised them): step 1 has laid out the whole graph
        // without groups (every node's band, column and band column); here every group becomes one node of a contracted
        // graph - a collapsed one as large as its node, an expanded one as its members' own layout (8.4 on the members
        // alone, their columns those of step 1) and its frame -, and the contracted graph is laid out as one flow
        // (placeFlow) over the edges of its links; an expanded group's members stand at its place plus their place in
        // its own layout. Hand placements: a group with a place stands there (unless `automatic`), a member placed by hand
        // keeps its place, a collapsed group's members stand at its place.
        void layoutGroups(NodeGraph& graph, bool automatic)
        {
            const uint64_t count = graph.Nodes.size();
            // the members' own layouts (expanded groups): where each member stands in it, and its size
            std::vector<double> innerX(count, 0.0);
            std::vector<double> innerY(count, 0.0);
            std::vector<double> innerWidth(graph.Groups.size(), 0.0);
            std::vector<double> innerHeight(graph.Groups.size(), 0.0);
            const auto remapped = [](NodeGraph& part, const std::vector<int32_t>& map)
            {
                for(GraphNode& node : part.Nodes)
                {
                    for(NodeInput& input : node.Inputs)
                    {
                        input.SourceNode = input.SourceNode >= 0 ? map[static_cast<uint64_t>(input.SourceNode)] : -1;
                    }
                    for(NodeOutput& output : node.Outputs)
                    {
                        output.TargetNode = output.TargetNode >= 0 ? map[static_cast<uint64_t>(output.TargetNode)] : -1;
                    }
                    node.FoldNode = node.FoldNode >= 0 ? map[static_cast<uint64_t>(node.FoldNode)] : -1;
                }
            };
            for(uint32_t g = 0; g < graph.Groups.size(); ++g)
            {
                const GraphGroup& group = graph.Groups[g];
                if(group.Collapsed || group.Members.empty())
                {
                    continue;
                }
                NodeGraph inner;
                std::vector<int32_t> map(count, -1);
                for(const uint32_t m : group.Members)
                {
                    map[m] = static_cast<int32_t>(inner.Nodes.size());
                    inner.Nodes.push_back(graph.Nodes[m]);
                }
                remapped(inner, map);
                for(const GraphLink& link : graph.Links)
                {
                    if(map[link.FromNode] >= 0 && map[link.ToNode] >= 0 && link.StandsFor.empty())
                    {
                        GraphLink copy = link;
                        copy.FromNode = static_cast<uint32_t>(map[link.FromNode]);
                        copy.ToNode = static_cast<uint32_t>(map[link.ToNode]);
                        inner.Links.push_back(std::move(copy));
                    }
                }
                placeChain(inner, true, true);
                // its box: the nodes, and the ground symbols of its elements (a stem from the port's edge)
                double low[2] = {1e300, 1e300};
                double high[2] = {-1e300, -1e300};
                const auto extend = [&](double x0, double y0, double x1, double y1)
                {
                    low[0] = std::min(low[0], x0);
                    low[1] = std::min(low[1], y0);
                    high[0] = std::max(high[0], x1);
                    high[1] = std::max(high[1], y1);
                };
                for(const GraphNode& node : inner.Nodes)
                {
                    extend(node.X, node.Y, node.X + node.Width, node.Y + node.Height);
                }
                for(const GraphLink& link : graph.Links)
                {
                    if(!link.GroundSymbol || map[link.FromNode] < 0 || link.FromPort < 0)
                    {
                        continue;
                    }
                    const GraphNode& element = inner.Nodes[static_cast<uint64_t>(map[link.FromNode])];
                    const bool right = element.Ports[static_cast<uint64_t>(link.FromPort)].Side == PortSide::RIGHT;
                    double x = 0.0;
                    double y = 0.0;
                    getPortAnchor(element, static_cast<uint32_t>(link.FromPort), right, x, y);
                    extend(right ? x : x - SymbolReach, y - SymbolTop, right ? x + SymbolReach : x, y - SymbolTop + SymbolHeight);
                }
                for(const uint32_t m : group.Members)
                {
                    const GraphNode& node = inner.Nodes[static_cast<uint64_t>(map[m])];
                    innerX[m] = node.X - low[0];
                    innerY[m] = node.Y - low[1];
                }
                innerWidth[g] = high[0] - low[0];
                innerHeight[g] = high[1] - low[1];
            }
            // the contracted graph: every node outside the groups, and a node per group at its first member's place
            NodeGraph contracted;
            std::vector<int32_t> map(count, -1);
            std::vector<int32_t> groupNode(graph.Groups.size(), -1);
            for(uint32_t n = 0; n < count; ++n)
            {
                const GraphNode& node = graph.Nodes[n];
                const int32_t g = node.Role == NodeRole::GROUP ? node.Group : drawnGroupOf(graph, n);
                if(g < 0 && node.Folded)
                {
                    // a folded source outside the groups is no node of the canvas: placeFolded puts it at its port
                    continue;
                }
                if(g < 0)
                {
                    map[n] = static_cast<int32_t>(contracted.Nodes.size());
                    contracted.Nodes.push_back(node);
                    continue;
                }
                if(groupNode[static_cast<uint64_t>(g)] < 0)
                {
                    const GraphGroup& group = graph.Groups[static_cast<uint64_t>(g)];
                    GraphNode shown = group.Node >= 0 ? graph.Nodes[static_cast<uint64_t>(group.Node)] : GraphNode();
                    shown.Name = group.Name;
                    shown.Role = NodeRole::GROUP;
                    shown.Group = g;
                    shown.Hidden = false;
                    if(!group.Collapsed)
                    {
                        shown.Width = innerWidth[static_cast<uint64_t>(g)] + 2.0 * GroupFrameMargin;
                        shown.Height = innerHeight[static_cast<uint64_t>(g)] + 2.0 * GroupFrameMargin + GroupHeaderHeight;
                    }
                    shown.Stored = group.Stored && !automatic;
                    shown.X = shown.Stored ? group.X : 0.0;
                    shown.Y = shown.Stored ? group.Y : 0.0;
                    groupNode[static_cast<uint64_t>(g)] = static_cast<int32_t>(contracted.Nodes.size());
                    contracted.Nodes.push_back(std::move(shown));
                }
                map[n] = groupNode[static_cast<uint64_t>(g)];
            }
            remapped(contracted, map);
            // the flow's edges (step 3): a signal link and a binding from its value's start to its taker, but an actuator's
            // target (a value going back into the model: no edge); a physical link (a ground link too) from the end whose
            // model node stands in the smaller column of step 1 (none between two of one column); a boundary link as the
            // first link of the model it stands for
            std::vector<std::pair<uint32_t, uint32_t>> edges;
            for(const GraphLink& link : graph.Links)
            {
                if(link.Hidden || map[link.FromNode] < 0 || map[link.ToNode] < 0)
                {
                    continue;
                }
                const uint32_t from = static_cast<uint32_t>(map[link.FromNode]);
                const uint32_t to = static_cast<uint32_t>(map[link.ToNode]);
                if(from == to)
                {
                    continue;
                }
                const GraphLink& model = link.StandsFor.empty() ? link : graph.Links[link.StandsFor[0]];
                const GraphNode& start = graph.Nodes[model.FromNode];
                if(model.Kind == LinkKind::PHYSICAL)
                {
                    const int32_t a = start.Column;
                    const int32_t b = graph.Nodes[model.ToNode].Column;
                    if(a != b)
                    {
                        edges.push_back(a < b ? std::make_pair(from, to) : std::make_pair(to, from));
                    }
                }
                else if(!(model.Kind == LinkKind::SIGNAL && !start.Block.empty() && model.FromPort >= 0 && start.Ports[static_cast<uint64_t>(model.FromPort)].Output >= 0))
                {
                    edges.push_back({from, to});
                }
            }
            for(const GraphLink& link : graph.Links)
            {
                if(link.Hidden || map[link.FromNode] < 0 || map[link.ToNode] < 0)
                {
                    continue;
                }
                GraphLink copy = link;
                copy.FromNode = static_cast<uint32_t>(map[link.FromNode]);
                copy.ToNode = static_cast<uint32_t>(map[link.ToNode]);
                if(copy.FromNode == copy.ToNode)
                {
                    continue;
                }
                // an end at a member of an expanded group: the group's node as a whole
                const auto inGroup = [&graph](uint32_t n)
                {
                    return graph.Nodes[n].Role != NodeRole::GROUP && drawnGroupOf(graph, n) >= 0;
                };
                copy.FromPort = inGroup(link.FromNode) ? -1 : link.FromPort;
                copy.ToPort = inGroup(link.ToNode) ? -1 : link.ToPort;
                copy.StandsFor.clear();
                contracted.Links.push_back(std::move(copy));
            }
            placeFlow(contracted, edges, automatic);
            if(!automatic)
            {
                avoidPlacedGroups(contracted);
            }
            // the places back
            for(uint32_t n = 0; n < count; ++n)
            {
                if(map[n] < 0)
                {
                    continue;
                }
                GraphNode& node = graph.Nodes[n];
                const GraphNode& placed = contracted.Nodes[static_cast<uint64_t>(map[n])];
                const int32_t g = node.Role == NodeRole::GROUP ? node.Group : drawnGroupOf(graph, n);
                if(g < 0 || node.Role == NodeRole::GROUP)
                {
                    node.X = placed.X;
                    node.Y = placed.Y;
                    continue;
                }
                const GraphGroup& group = graph.Groups[static_cast<uint64_t>(g)];
                if(group.Collapsed)
                {
                    node.X = placed.X;
                    node.Y = placed.Y;
                }
                else if(!node.Stored && !node.Folded)
                {
                    node.X = placed.X + GroupFrameMargin + innerX[n];
                    node.Y = placed.Y + GroupHeaderHeight + GroupFrameMargin + innerY[n];
                }
            }
            for(uint32_t g = 0; g < graph.Groups.size(); ++g)
            {
                GraphGroup& group = graph.Groups[g];
                if(groupNode[g] >= 0)
                {
                    const GraphNode& placed = contracted.Nodes[static_cast<uint64_t>(groupNode[g])];
                    group.X = placed.X;
                    group.Y = placed.Y;
                    group.PlaceX = placed.X;
                    group.PlaceY = placed.Y;
                    group.Width = placed.Width;
                    group.Height = placed.Height;
                }
            }
        }

        // An expanded group's frame (docs/architecture.md, "Groups"): its members' bounding box with their ground symbols,
        // GroupFrameMargin on every side and the header above.
        void frameGroups(NodeGraph& graph)
        {
            for(GraphGroup& group : graph.Groups)
            {
                if(group.Collapsed || group.Members.empty())
                {
                    continue;
                }
                double low[2] = {1e300, 1e300};
                double high[2] = {-1e300, -1e300};
                for(const uint32_t m : group.Members)
                {
                    const GraphNode& node = graph.Nodes[m];
                    low[0] = std::min(low[0], node.X);
                    low[1] = std::min(low[1], node.Y);
                    high[0] = std::max(high[0], node.X + node.Width);
                    high[1] = std::max(high[1], node.Y + node.Height);
                }
                for(const GraphLink& link : graph.Links)
                {
                    double x0 = 0.0;
                    double y0 = 0.0;
                    double x1 = 0.0;
                    double y1 = 0.0;
                    if(!link.Hidden && graph.Nodes[link.FromNode].Group >= 0 && &graph.Groups[static_cast<uint64_t>(graph.Nodes[link.FromNode].Group)] == &group && getGroundSymbolBox(graph, link, x0, y0, x1, y1))
                    {
                        low[0] = std::min(low[0], x0);
                        low[1] = std::min(low[1], y0);
                        high[0] = std::max(high[0], x1);
                        high[1] = std::max(high[1], y1);
                    }
                }
                group.X = low[0] - GroupFrameMargin;
                group.Y = low[1] - GroupFrameMargin - GroupHeaderHeight;
                group.Width = high[0] - low[0] + 2.0 * GroupFrameMargin;
                group.Height = high[1] - low[1] + 2.0 * GroupFrameMargin + GroupHeaderHeight;
            }
        }

        NodeGraph buildGraph(const Scene& scene, bool automatic, bool arrange = true)
        {
            NodeGraph graph;
            bool hasFieldPins = false;
            // the fields the actuators write, by their target; an actuator on a parameter brings the parameters' nodes
            std::unordered_map<Uuid, std::vector<std::string>> actuated;
            for(const auto& [handle, block] : scene.GetRegistry().view<const BlockComponent>().each())
            {
                if(block.Kind != BlockKind::ACTUATOR)
                {
                    continue;
                }
                if(getActuatorTarget(block.TargetQuantity) == ActuatorTarget::PARAMETER)
                {
                    hasFieldPins = true;
                }
                else if(!block.Target.IsNil())
                {
                    actuated[block.Target].push_back(getActuatedKey(block.TargetQuantity));
                }
            }
            static const std::vector<std::string> NoKeys;
            const std::vector<const ComponentInfo*>& asked = getAskedComponents();
            const std::vector<Entity> entities = scene.GetEntitiesInOrder();
            // the port entities (attachment points) by the entity they belong to, in scene order
            std::unordered_map<Uuid, std::vector<NodeInput>> ports;
            for(const PortComponent& port : getPortComponents())
            {
                for(Entity entity : entities)
                {
                    if(scene.HasComponent(entity, *port.Port))
                    {
                        if(const Entity owner = findOwner(scene, entity, *port.Owner); owner != NullEntity)
                        {
                            ports[scene.GetId(owner)].push_back({port.Port->Name, scene.GetId(entity), scene.GetName(entity), {}, {}, -1, false});
                        }
                    }
                }
            }
            for(Entity entity : entities)
            {
                //a block's node is that block, whatever else the entity has
                if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity))
                {
                    if(graph.Nodes.size() >= MaxGraphNodes)
                    {
                        graph.Truncated = true;
                        break;
                    }
                    GraphNode node = makeBlockNode(scene, entity, *block);
                    if(const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity); layout != nullptr && layout->Placed && !automatic)
                    {
                        node.X = layout->X;
                        node.Y = layout->Y;
                        node.Stored = true;
                    }
                    graph.Nodes.push_back(std::move(node));
                    continue;
                }
                GraphNode node;
                std::vector<const ComponentInfo*> components;
                for(const ComponentInfo& component : getComponentTable())
                {
                    if(component.Required || component.Singleton || component.Key || !scene.HasComponent(entity, component))
                    {
                        continue;
                    }
                    const bool isAsked = std::find(asked.begin(), asked.end(), &component) != asked.end();
                    const bool isForce = std::string_view(component.Name) == "Force";
                    bool hasPins = false;
                    const void* instance = scene.GetComponent(entity, component);
                    const ModeMask mode = scene.GetMode();
                    for(const FieldInfo& field : component.Fields)
                    {
                        if(isPinField(component, field) && (!isForce || getFieldUse(component, field, instance, mode) == FieldUse::ENABLED))
                        {
                            NodeOutput output;
                            output.Component = component.Name;
                            output.Field = field.Name;
                            output.Asks = field.RequiredComponent != nullptr ? field.RequiredComponent : "";
                            output.Target = std::get<Uuid>(field.Get(instance));
                            if(const FieldInfo* pointField = findPointField(component, field.Name))
                            {
                                output.PointField = pointField->Name;
                                output.Point = std::get<Uuid>(pointField->Get(instance));
                            }
                            node.Outputs.push_back(std::move(output));
                            hasPins = true;
                        }
                    }
                    if(isAsked)
                    {
                        node.Inputs.push_back({component.Name, Uuid(), component.Name, {}, {}, -1, false});
                        //the points below the body, after its own row
                        if(const auto found = ports.find(scene.GetId(entity)); found != ports.end())
                        {
                            for(const PortComponent& port : getPortComponents())
                            {
                                if(port.Owner != &component)
                                {
                                    continue;
                                }
                                for(const NodeInput& input : found->second)
                                {
                                    if(input.Component != port.Port->Name)
                                    {
                                        continue;
                                    }
                                    if(node.Inputs.size() >= MaxNodeInputs)
                                    {
                                        graph.Truncated = true;
                                        break;
                                    }
                                    node.Inputs.push_back(input);
                                }
                            }
                        }
                    }
                    if(isAsked || hasPins || isForce)
                    {
                        components.push_back(&component);
                    }
                }
                if(components.empty())
                {
                    continue;
                }
                if(graph.Nodes.size() >= MaxGraphNodes)
                {
                    graph.Truncated = true;
                    break;
                }
                node.Id = scene.GetId(entity);
                node.Handle = entity;
                node.Name = scene.GetName(entity);
                node.Kind = describeKind(scene, entity, components);
                node.Role = roleOf(scene, entity);
                node.Width = widthOf(node.Role);
                if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
                {
                    node.Ground = body->Ground;
                }
                const auto written = actuated.find(node.Id);
                hasFieldPins = addFieldPins(scene, entity, node, written != actuated.end() ? written->second : NoKeys) || hasFieldPins;
                if(const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity); layout != nullptr && layout->Placed && !automatic)
                {
                    node.X = layout->X;
                    node.Y = layout->Y;
                    node.Stored = true;
                }
                graph.Nodes.push_back(std::move(node));
            }
            //the parameters, while there is a field pin to link them to
            if(hasFieldPins && !graph.Truncated)
            {
                const Json* stored = jsonFind(scene.GetEditorData(), ParameterNodesMember);
                for(const Property& property : scene.GetSettings().Parameters)
                {
                    if(!std::holds_alternative<double>(property.Value))
                    {
                        continue;
                    }
                    if(graph.Nodes.size() >= MaxGraphNodes)
                    {
                        graph.Truncated = true;
                        break;
                    }
                    GraphNode node;
                    node.Parameter = property.Name;
                    node.Name = property.Name;
                    node.Kind = "parameter";
                    node.Role = NodeRole::PARAMETER;
                    node.Width = ParameterNodeWidth;
                    const Json* place = stored != nullptr && stored->is_object() && !automatic ? jsonFind(*stored, property.Name) : nullptr;
                    double x = 0.0;
                    double y = 0.0;
                    if(place != nullptr && place->is_array() && place->size() == 2 && jsonToDouble((*place)[0], x) && jsonToDouble((*place)[1], y) && std::isfinite(x) && std::isfinite(y))
                    {
                        node.X = x;
                        node.Y = y;
                        node.Stored = true;
                    }
                    graph.Nodes.push_back(std::move(node));
                }
                for(GraphNode& node : graph.Nodes)
                {
                    for(NodeInput& input : node.Inputs)
                    {
                        input.SourceNode = input.Parameter.empty() ? -1 : findParameterNode(graph, input.Parameter);
                    }
                }
            }
            //a block's pins: from the node of the entity each names
            for(GraphNode& node : graph.Nodes)
            {
                for(NodeInput& input : node.Inputs)
                {
                    if(input.Signal && !input.Entity.IsNil())
                    {
                        input.SourceNode = findGraphNode(graph, input.Entity);
                    }
                }
            }
            for(GraphNode& node : graph.Nodes)
            {
                for(NodeOutput& output : node.Outputs)
                {
                    if(output.Target.IsNil())
                    {
                        continue;
                    }
                    output.TargetNode = findGraphNode(graph, output.Target);
                    if(output.TargetNode >= 0)
                    {
                        const GraphNode& target = graph.Nodes[static_cast<uint64_t>(output.TargetNode)];
                        for(uint32_t i = 0; i < target.Inputs.size(); ++i)
                        {
                            if(target.Inputs[i].Entity.IsNil() && target.Inputs[i].Field.empty() && target.Inputs[i].Component == output.Asks)
                            {
                                output.TargetInput = static_cast<int32_t>(i);
                            }
                        }
                        output.Fits = output.Asks.empty() || output.TargetInput >= 0;
                        //a point that is set: the link ends at its row, which must be on the body the field names
                        if(!output.Point.IsNil())
                        {
                            const int32_t row = findInputRow(target, output.Point);
                            output.Fits = output.Fits && row >= 0;
                            if(row >= 0)
                            {
                                output.TargetInput = row;
                            }
                        }
                    }
                }
            }
            //an actuator's target: the field pin it writes, or the parameter's node
            for(GraphNode& node : graph.Nodes)
            {
                for(NodeOutput& output : node.Outputs)
                {
                    if(!output.Parameter.empty())
                    {
                        output.TargetNode = findParameterNode(graph, output.Parameter);
                        output.TargetInput = -1;
                        output.Fits = output.TargetNode >= 0;
                    }
                    else if(!output.TargetField.empty() && output.TargetNode >= 0)
                    {
                        output.TargetInput = findFieldRow(graph.Nodes[static_cast<uint64_t>(output.TargetNode)], output.TargetField);
                        output.Fits = output.TargetInput >= 0;
                    }
                }
            }
            // the signals of the mechanism's nodes and the widths of the blocks (docs/architecture.md, "Signal blocks: vector signals")
            std::unordered_map<Uuid, uint32_t> indexOf;
            bool anyBlock = false;
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                GraphNode& node = graph.Nodes[i];
                if(!node.Parameter.empty())
                {
                    continue;
                }
                indexOf[node.Id] = i;
                anyBlock = anyBlock || !node.Block.empty();
                if(node.Block.empty())
                {
                    node.Signals = getSignalProperties(scene, node.Handle);
                }
            }
            BlockWidths widths;
            std::vector<WidthIssue> widthIssues;
            if(anyBlock)
            {
                inferBlockWidths(scene, widths, widthIssues);
            }
            std::vector<std::vector<uint32_t>> faults(graph.Nodes.size());
            for(GraphNode& node : graph.Nodes)
            {
                if(node.Block.empty())
                {
                    continue;
                }
                const uint32_t at = widths.IndexOf(node.Id);
                node.SignalWidth = at < widths.Widths.size() ? widths.Widths[at] : UnknownWidth;
                node.ElementLabels = at < widths.Labels.size() ? widths.Labels[at] : std::vector<std::string>();
            }
            // the inputs with a width error (E1, E2, E4 at their input; E5 at every input of the scope)
            for(const WidthIssue& issue : widthIssues)
            {
                const auto found = indexOf.find(scene.GetId(issue.Block));
                if(found == indexOf.end())
                {
                    continue;
                }
                GraphNode& node = graph.Nodes[found->second];
                const std::string& field = issue.Issue.Field;
                if(field.rfind("inputs/", 0) == 0)
                {
                    faults[found->second].push_back(static_cast<uint32_t>(std::strtoul(field.c_str() + 7, nullptr, 10)));
                }
                else if(field == "inputs" && !node.HasOutput && node.Block != "actuator")
                {
                    for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                    {
                        faults[found->second].push_back(k);
                    }
                }
            }
            // the sources folded into their owners' signal ports, and the ports each node shows
            std::vector<ShownPorts> shown(graph.Nodes.size());
            std::vector<std::string> foldPorts(graph.Nodes.size());
            for(const FoldedSource& fold : findFoldedSources(scene))
            {
                const auto source = indexOf.find(scene.GetId(fold.Source));
                const auto owner = indexOf.find(scene.GetId(fold.Owner));
                if(source == indexOf.end() || owner == indexOf.end() || !graph.Nodes[owner->second].Block.empty() || graph.Nodes[owner->second].Signals.empty())
                {
                    continue;
                }
                GraphNode& node = graph.Nodes[source->second];
                node.Folded = true;
                node.FoldNode = static_cast<int32_t>(owner->second);
                foldPorts[source->second] = fold.Port;
                if(!contains(shown[owner->second].LinkedSignals, fold.Port))
                {
                    shown[owner->second].LinkedSignals.push_back(fold.Port);
                }
            }
            std::vector<bool> outputLinked(graph.Nodes.size(), false);
            for(const GraphNode& node : graph.Nodes)
            {
                if(node.Block.empty() || node.Folded)
                {
                    continue;
                }
                for(const NodeInput& input : node.Inputs)
                {
                    if(!input.Signal || input.SourceNode < 0 || input.Field == "Block.source")
                    {
                        continue;
                    }
                    const uint32_t from = static_cast<uint32_t>(input.SourceNode);
                    const GraphNode& source = graph.Nodes[from];
                    const uint32_t values = isKnownWidth(source.SignalWidth) ? source.SignalWidth : 0;
                    const bool element = input.Take > 0 && values > 1 && input.Take <= values;
                    if(source.Folded && element)
                    {
                        // an element of a whole folded source: its element's port on the owner
                        const std::string quantity = foldPorts[from].substr(std::string("signal/").size());
                        const GraphNode& owner = graph.Nodes[static_cast<uint64_t>(source.FoldNode)];
                        const SignalProperty* property = quantity.find('.') == std::string::npos ? findSignalProperty(owner.Signals, quantity) : nullptr;
                        if(property != nullptr && input.Take <= property->Variables.size())
                        {
                            const std::string port = "signal/" + quantity + "." + property->Variables[input.Take - 1].Name;
                            if(!contains(shown[static_cast<uint64_t>(source.FoldNode)].LinkedSignals, port))
                            {
                                shown[static_cast<uint64_t>(source.FoldNode)].LinkedSignals.push_back(port);
                            }
                        }
                    }
                    else if(!source.Block.empty() && !source.Folded)
                    {
                        if(element)
                        {
                            shown[from].LinkedElements.push_back(input.Take);
                        }
                        else
                        {
                            outputLinked[from] = true;
                        }
                    }
                }
            }
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                const GraphNode& node = graph.Nodes[i];
                const NodeLayoutComponent* layout = node.Handle != NullEntity ? scene.TryGet<NodeLayoutComponent>(node.Handle) : nullptr;
                if(layout == nullptr)
                {
                    continue;
                }
                for(const Property& entry : layout->Ports)
                {
                    const bool* value = std::get_if<bool>(&entry.Value);
                    if(value == nullptr)
                    {
                        continue;
                    }
                    if(*value && !node.Signals.empty() && entry.Name.rfind("signal/", 0) == 0 && getSignalPortName(node.Signals, std::string_view(entry.Name).substr(7)) == entry.Name)
                    {
                        shown[i].EnabledSignals.push_back(entry.Name);
                    }
                    else if(*value && !node.Block.empty() && getElementPortElement(entry.Name) > 0)
                    {
                        shown[i].EnabledElements.push_back(getElementPortElement(entry.Name));
                    }
                    else if(!*value && !node.Block.empty() && entry.Name == "out" && !outputLinked[i])
                    {
                        shown[i].HideOutput = true;
                    }
                }
            }
            findChain(graph);
            assignPorts(graph, shown);
            for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
            {
                GraphNode& node = graph.Nodes[i];
                node.Height = nodeHeight(node);
                if(node.Compact)
                {
                    node.Width = compactWidth(scene, node);
                }
                // a field row that shares its row with a right-edge port: room for its label, its value and that port's
                // label (with its width, a whole vector's) and its anchor's margin (the "signals" row's with its "+")
                for(const NodePort& field : node.Ports)
                {
                    if(field.Kind != PortKind::FIELD || field.Input < 0 || !node.Block.empty())
                    {
                        continue;
                    }
                    double reserve = 0.0;
                    for(const NodePort& other : node.Ports)
                    {
                        if(other.Side == PortSide::RIGHT && other.Row == field.Row)
                        {
                            const uint64_t chars = other.Label.size() + (other.Kind == PortKind::SIGNAL && other.Width > 1 ? 1 + std::to_string(other.Width).size() : 0);
                            reserve = std::max(reserve, FieldCharWidth * static_cast<double>(chars) + (other.Kind == PortKind::SIGNAL_MENU ? 21.0 : 11.0));
                        }
                    }
                    if(reserve > 0.0)
                    {
                        const NodeInput& input = node.Inputs[static_cast<uint64_t>(field.Input)];
                        const double value = FieldCharWidth * static_cast<double>(getFieldRowText(scene, node.Handle, input.Field, input.Parameter).size());
                        const double needed = 9.0 + FieldCharWidth * static_cast<double>(field.Label.size()) + 6.0 + value + reserve;
                        node.Width = std::max(node.Width, 8.0 * std::ceil(needed / 8.0));
                    }
                }
                if(node.Folded)
                {
                    node.FoldPort = findPort(graph.Nodes[static_cast<uint64_t>(node.FoldNode)], foldPorts[i]);
                }
            }
            buildLinks(graph, faults);
            // the groups' members (without a layout: who is in which group)
            resolveGroups(scene, graph);
            if(!arrange)
            {
                return graph;
            }
            const bool grouped = std::any_of(graph.Groups.begin(), graph.Groups.end(), [](const GraphGroup& group)
                                             {
                                                 return !group.Members.empty();
                                             });
            placeChain(graph, automatic);
            if(grouped)
            {
                collapseGroups(graph);
                layoutGroups(graph, automatic);
            }
            placeFolded(graph);
            chooseLinkEdges(graph);
            if(grouped)
            {
                frameGroups(graph);
            }
            return graph;
        }
    }

    NodeGraph buildNodeGraph(const Scene& scene)
    {
        return buildGraph(scene, false);
    }

    NodeGraph buildAutomaticNodeGraph(const Scene& scene)
    {
        return buildGraph(scene, true);
    }

    NodeGraph buildNodePorts(const Scene& scene)
    {
        return buildGraph(scene, false, false);
    }

    int32_t findGraphNode(const NodeGraph& graph, const Uuid& id)
    {
        for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
        {
            if(graph.Nodes[i].Parameter.empty() && graph.Nodes[i].Role != NodeRole::GROUP && graph.Nodes[i].Id == id)
            {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    std::string getFieldRowText(const Scene& scene, Entity entity, const std::string& key, const std::string& parameter)
    {
        if(!parameter.empty())
        {
            return "= " + parameter;
        }
        BindingKey binding;
        std::string ignored;
        const void* instance = parseBindingKey(key, binding, ignored) ? scene.GetComponent(entity, *binding.Component) : nullptr;
        if(instance == nullptr)
        {
            return std::string(FieldNumberChars, '0');
        }
        const auto number = [](double value)
        {
            char text[32];
            std::snprintf(text, sizeof(text), "%.6g", value);
            return std::string(text);
        };
        const FieldValue held = binding.Field->Get(instance);
        if(binding.Field->Type == FieldType::DOUBLE)
        {
            return number(std::get<double>(held));
        }
        if(binding.Field->Type == FieldType::VEC3)
        {
            const Vec3 vector = std::get<Vec3>(held);
            return binding.Axis >= 0 ? number(vector[binding.Axis]) : number(vector.x) + " " + number(vector.y) + " " + number(vector.z);
        }
        return std::string(FieldNumberChars, '0');
    }

    int32_t findGraphGroup(const NodeGraph& graph, std::string_view name)
    {
        for(uint32_t g = 0; g < graph.Groups.size(); ++g)
        {
            if(graph.Groups[g].Name == name)
            {
                return static_cast<int32_t>(g);
            }
        }
        return -1;
    }

    std::vector<std::string> getNodeNames(const NodeGraph& graph)
    {
        std::vector<std::string> names;
        names.reserve(graph.Nodes.size());
        std::unordered_map<std::string, uint32_t> seen;
        for(const GraphNode& node : graph.Nodes)
        {
            if(node.Role == NodeRole::GROUP)
            {
                names.push_back(GroupNodePrefix + node.Name);
                continue;
            }
            // equal names get a number from the second on (a parameter's node counts by its name too)
            const uint32_t earlier = seen[node.Name]++;
            names.push_back(!node.Parameter.empty() ? ParameterNodePrefix + node.Parameter : node.Name + (earlier > 0 ? "#" + std::to_string(earlier + 1) : std::string()));
        }
        return names;
    }

    const char* getBoundaryKindName(BoundaryKind kind)
    {
        switch(kind)
        {
        case BoundaryKind::PHYSICAL:
            return "physical";
        case BoundaryKind::GROUND:
            return "ground";
        case BoundaryKind::VALUE_IN:
            return "value_in";
        case BoundaryKind::VALUE_OUT:
            return "value_out";
        }
        return "?";
    }

    int32_t findParameterNode(const NodeGraph& graph, std::string_view parameter)
    {
        for(uint32_t i = 0; i < graph.Nodes.size(); ++i)
        {
            if(!graph.Nodes[i].Parameter.empty() && graph.Nodes[i].Parameter == parameter)
            {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    bool hasComponentInput(const GraphNode& node)
    {
        for(const NodeInput& input : node.Inputs)
        {
            if(input.Entity.IsNil() && input.Field.empty())
            {
                return true;
            }
        }
        return false;
    }

    int32_t findFieldRow(const GraphNode& node, std::string_view key)
    {
        for(uint32_t i = 0; i < node.Inputs.size(); ++i)
        {
            if(!node.Inputs[i].Field.empty() && node.Inputs[i].Field == key)
            {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    int32_t findPort(const GraphNode& node, std::string_view name)
    {
        for(uint32_t i = 0; i < node.Ports.size(); ++i)
        {
            if(node.Ports[i].Name == name)
            {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    void getInputPinPosition(const GraphNode& node, uint32_t input, double& x, double& y)
    {
        const uint32_t row = input < node.Inputs.size() ? node.Inputs[input].Row : input;
        x = node.X;
        y = node.Compact && input < node.Inputs.size() ? node.Y + getPortOffset(node, node.Inputs[input].Port) : node.Y + NodeTitleHeight + NodeRowHeight * (static_cast<double>(row) + 0.5);
    }

    void getOutputPinPosition(const GraphNode& node, uint32_t output, double& x, double& y)
    {
        if(output < node.Outputs.size() && node.Outputs[output].Port >= 0)
        {
            const NodePort& port = node.Ports[static_cast<uint64_t>(node.Outputs[output].Port)];
            getPortAnchor(node, static_cast<uint32_t>(node.Outputs[output].Port), port.Side != PortSide::LEFT, x, y);
            return;
        }
        x = node.X + node.Width;
        y = node.Compact ? node.Y + getPortOffset(node, findPort(node, "out")) : node.Y + NodeTitleHeight + NodeRowHeight * (static_cast<double>(output) + 0.5);
    }

    void getPortAnchor(const GraphNode& node, uint32_t port, bool right, double& x, double& y)
    {
        const NodePort& shown = node.Ports[port];
        const bool onRight = shown.Side == PortSide::RIGHT || (shown.Side == PortSide::BOTH && right);
        x = onRight ? node.X + node.Width : node.X;
        //(a full node's row as before, added in the same order: the same bits)
        y = node.Compact ? node.Y + getPortOffset(node, static_cast<int32_t>(port)) : node.Y + NodeTitleHeight + NodeRowHeight * (static_cast<double>(shown.Row) + 0.5);
    }

    double getPortOffset(const GraphNode& node, int32_t port)
    {
        const bool shown = port >= 0 && static_cast<uint64_t>(port) < node.Ports.size();
        if(!node.Compact)
        {
            return shown ? NodeTitleHeight + NodeRowHeight * (static_cast<double>(node.Ports[static_cast<uint64_t>(port)].Row) + 0.5) : 0.5 * NodeTitleHeight;
        }
        const double middle = 0.5 * getCompactSymbolHeight(node);
        if(!shown)
        {
            return middle;
        }
        // the pin's rank among its side's pins (by their rows), and how many there are
        const NodePort& pin = node.Ports[static_cast<uint64_t>(port)];
        uint32_t count = 0;
        uint32_t rank = 0;
        for(const NodePort& other : node.Ports)
        {
            if(other.Side == pin.Side)
            {
                ++count;
                rank += other.Row < pin.Row ? 1 : 0;
            }
        }
        return middle + CompactPinPitch * (static_cast<double>(rank) - 0.5 * static_cast<double>(count - 1));
    }

    bool isCompactBlockKind(std::string_view kind)
    {
        for(const char* compact : {"gain", "bias", "sum", "product", "divide", "abs", "min", "max", "constant", "combine"})
        {
            if(kind == compact)
            {
                return true;
            }
        }
        return false;
    }

    double getCompactSymbolHeight(const GraphNode& node)
    {
        if(!node.Compact)
        {
            return 0.0;
        }
        uint32_t left = 0;
        uint32_t right = 0;
        for(const NodePort& port : node.Ports)
        {
            left += port.Side == PortSide::LEFT ? 1 : 0;
            right += port.Side == PortSide::RIGHT ? 1 : 0;
        }
        return std::max(CompactSymbolHeight, CompactPinPitch * static_cast<double>(std::max(left, right)));
    }

    std::string getCompactValueText(const Scene& scene, const GraphNode& node)
    {
        const BlockComponent* block = node.Compact && node.Handle != NullEntity ? scene.TryGet<BlockComponent>(node.Handle) : nullptr;
        if(block == nullptr)
        {
            return {};
        }
        const auto number = [](double value)
        {
            char text[32];
            std::snprintf(text, sizeof(text), "%.6g", value);
            return std::string(text);
        };
        switch(block->Kind)
        {
        case BlockKind::GAIN:
            return number(block->Gain);
        case BlockKind::CONSTANT:
            return number(block->Value);
        case BlockKind::BIAS:
            return std::signbit(block->Bias) ? "- " + number(-block->Bias) : "+ " + number(block->Bias);
        default:
            break;
        }
        return {};
    }

    LinkCurve getLinkCurve(const NodeGraph& graph, const GraphLink& link)
    {
        LinkCurve curve;
        double from = 1.0;
        double to = -1.0;
        anchorOf(graph, link.FromNode, link.FromPort, link.FromRight, curve.X0, curve.Y0, from);
        if(link.GroundSymbol)
        {
            // a ground symbol's stem (docs/architecture.md, "Ground symbols"): from the element's port along its direction
            curve.X1 = curve.X0 + from * SymbolStem / 3.0;
            curve.X2 = curve.X0 + from * 2.0 * SymbolStem / 3.0;
            curve.X3 = curve.X0 + from * SymbolStem;
            curve.Y1 = curve.Y0;
            curve.Y2 = curve.Y0;
            curve.Y3 = curve.Y0;
            return curve;
        }
        anchorOf(graph, link.ToNode, link.ToPort, link.ToRight, curve.X3, curve.Y3, to);
        const double bend = getLinkBend(curve.X0, curve.Y0, from, curve.X3, curve.Y3, to);
        curve.X1 = curve.X0 + from * bend;
        curve.Y1 = curve.Y0;
        curve.X2 = curve.X3 + to * bend;
        curve.Y2 = curve.Y3;
        return curve;
    }

    bool getGroundSymbolBox(const NodeGraph& graph, const GraphLink& link, double& x0, double& y0, double& x1, double& y1)
    {
        if(!link.GroundSymbol)
        {
            return false;
        }
        double x = 0.0;
        double y = 0.0;
        double direction = 1.0;
        anchorOf(graph, link.FromNode, link.FromPort, link.FromRight, x, y, direction);
        x0 = std::min(x, x + direction * SymbolReach);
        x1 = std::max(x, x + direction * SymbolReach);
        y0 = y - SymbolTop;
        y1 = y - SymbolTop + SymbolHeight;
        return true;
    }

    void evaluateLinkCurve(const LinkCurve& curve, double t, double& x, double& y)
    {
        const double u = 1.0 - t;
        const double a = u * u * u;
        const double b = 3.0 * u * u * t;
        const double c = 3.0 * u * t * t;
        const double d = t * t * t;
        x = a * curve.X0 + b * curve.X1 + c * curve.X2 + d * curve.X3;
        y = a * curve.Y0 + b * curve.Y1 + c * curve.Y2 + d * curve.Y3;
    }

    const char* getPortKindName(PortKind kind)
    {
        switch(kind)
        {
        case PortKind::PHYSICAL:
            return "physical";
        case PortKind::FIELD:
            return "field";
        case PortKind::BLOCK_INPUT:
            return "block_input";
        case PortKind::BLOCK_OUTPUT:
            return "block_output";
        case PortKind::PARAMETER:
            return "parameter";
        case PortKind::SIGNAL:
            return "signal";
        case PortKind::SIGNAL_MENU:
            return "signals";
        case PortKind::GROUP:
            return "group";
        }
        return "?";
    }

    const char* getPortSideName(PortSide side)
    {
        switch(side)
        {
        case PortSide::LEFT:
            return "left";
        case PortSide::RIGHT:
            return "right";
        case PortSide::BOTH:
            return "both";
        }
        return "?";
    }

    std::string getPinName(const NodeOutput& output)
    {
        return output.Component + "." + output.Field;
    }

    std::string getInputPinName(const NodeInput& input)
    {
        if(!input.Field.empty())
        {
            return input.Field;
        }
        return input.Entity.IsNil() ? input.Component : input.Component + "/" + input.Label;
    }

    std::vector<std::string> getInputPinNames(const GraphNode& node)
    {
        std::vector<std::string> bases;
        std::vector<std::string> names;
        for(const NodeInput& input : node.Inputs)
        {
            const std::string base = getInputPinName(input);
            const uint32_t earlier = static_cast<uint32_t>(std::count(bases.begin(), bases.end(), base));
            bases.push_back(base);
            names.push_back(earlier > 0 ? base + "#" + std::to_string(earlier + 1) : base);
        }
        return names;
    }

    bool isPortComponent(const ComponentInfo& component)
    {
        for(const PortComponent& port : getPortComponents())
        {
            if(port.Port == &component)
            {
                return true;
            }
        }
        return false;
    }

    int32_t findInputRow(const GraphNode& node, const Uuid& point)
    {
        for(uint32_t i = 0; i < node.Inputs.size(); ++i)
        {
            if(!point.IsNil() && node.Inputs[i].Entity == point)
            {
                return static_cast<int32_t>(i);
            }
        }
        return -1;
    }

    bool nodesOverlap(const GraphNode& a, const GraphNode& b)
    {
        return a.X < b.X + b.Width && b.X < a.X + a.Width && a.Y < b.Y + b.Height && b.Y < a.Y + a.Height;
    }

    namespace
    {
        // An entity that is a node of the mechanism (a body, a joint, a spring-damper, a driver, a point of interest)
        // and no block.
        bool isMechanismEntity(const Scene& scene, Entity entity)
        {
            if(scene.TryGet<BlockComponent>(entity) != nullptr)
            {
                return false;
            }
            return scene.TryGet<BodyComponent>(entity) != nullptr || scene.TryGet<JointComponent>(entity) != nullptr || scene.TryGet<SpringDamperComponent>(entity) != nullptr || scene.TryGet<ForceComponent>(entity) != nullptr || scene.TryGet<DriverComponent>(entity) != nullptr || scene.TryGet<PointOfInterestComponent>(entity) != nullptr;
        }
    }

    std::vector<FoldedSource> findFoldedSources(const Scene& scene)
    {
        std::vector<FoldedSource> folded;
        std::unordered_map<Entity, std::vector<SignalProperty>> properties;
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
            if(block == nullptr || block->Kind != BlockKind::SOURCE || block->Source.IsNil())
            {
                continue;
            }
            if(const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity); layout != nullptr && layout->Placed)
            {
                continue;
            }
            const Entity owner = scene.FindEntity(block->Source);
            if(owner == NullEntity || owner == entity || !isMechanismEntity(scene, owner) || !scene.GetChildren(entity).empty())
            {
                continue;
            }
            auto found = properties.find(owner);
            if(found == properties.end())
            {
                found = properties.emplace(owner, getSignalProperties(scene, owner)).first;
            }
            std::string port = getSignalPortName(found->second, block->Quantity);
            if(!port.empty())
            {
                folded.push_back({entity, owner, std::move(port)});
            }
        }
        return folded;
    }

    std::string getSignalPortName(const std::vector<SignalProperty>& properties, std::string_view quantity)
    {
        const uint64_t dot = quantity.find('.');
        const SignalProperty* property = findSignalProperty(properties, quantity.substr(0, dot));
        if(property == nullptr || property->Variables.empty())
        {
            return {};
        }
        if(dot == std::string_view::npos)
        {
            return property->Variables.size() > 1 ? "signal/" + property->Name : "signal/" + property->Name + "." + property->Variables[0].Name;
        }
        for(const SignalVariable& variable : property->Variables)
        {
            if(quantity.substr(dot + 1) == variable.Name)
            {
                return "signal/" + std::string(quantity);
            }
        }
        return {};
    }

    int32_t offerPort(NodeGraph& graph, uint32_t index, std::string_view name)
    {
        GraphNode& node = graph.Nodes[index];
        const int32_t shown = findPort(node, name);
        if(shown >= 0)
        {
            return shown;
        }
        uint32_t row = 0;
        for(const NodePort& port : node.Ports)
        {
            row = std::max(row, port.Row + 1);
        }
        NodePort port;
        port.Name = std::string(name);
        port.Side = PortSide::RIGHT;
        port.Row = row;
        if(name.rfind("signal/", 0) == 0 && !node.Signals.empty() && getSignalPortName(node.Signals, name.substr(7)) == name)
        {
            port.Kind = PortKind::SIGNAL;
            port.Quantity = std::string(name.substr(7));
            const uint64_t dot = port.Quantity.find('.');
            //(an element's label: its variable, as assignPorts gives it where no other shown element shares it)
            port.Label = dot == std::string::npos ? getSignalPortLabel(port.Quantity) : port.Quantity.substr(dot + 1);
            const SignalProperty* property = findSignalProperty(node.Signals, std::string_view(port.Quantity).substr(0, dot));
            port.Width = dot == std::string::npos ? static_cast<uint32_t>(property->Variables.size()) : 1;
            for(uint32_t v = 0; dot != std::string::npos && v < property->Variables.size(); ++v)
            {
                port.VectorElement = property->Variables[v].Name == std::string_view(port.Quantity).substr(dot + 1) ? v + 1 : port.VectorElement;
            }
        }
        else if(!node.Block.empty() && node.HasOutput && !node.Folded && (name == "out" || (getElementPortElement(name) > 0 && isKnownWidth(node.SignalWidth) && getElementPortElement(name) <= node.SignalWidth && node.SignalWidth > 1)))
        {
            port.Kind = PortKind::BLOCK_OUTPUT;
            port.VectorElement = getElementPortElement(name);
            port.Width = port.VectorElement > 0 ? 1 : (isKnownWidth(node.SignalWidth) ? node.SignalWidth : 0);
            const std::string label = port.VectorElement > 0 && port.VectorElement <= node.ElementLabels.size() ? node.ElementLabels[port.VectorElement - 1] : std::string();
            port.Label = port.VectorElement > 0 ? "y[" + std::to_string(port.VectorElement) + "]" + (label.empty() ? "" : " " + label) : std::string("y");
        }
        else
        {
            return -1;
        }
        node.Ports.push_back(std::move(port));
        return static_cast<int32_t>(node.Ports.size() - 1);
    }

    std::string getSignalPortLabel(std::string_view quantity)
    {
        return std::string(quantity);
    }

    std::string getElementPortName(uint32_t element)
    {
        return "out[" + std::to_string(element) + "]";
    }

    uint32_t getElementPortElement(std::string_view port)
    {
        //"out[<e>]", e 1 ... MaxSignalWidth without leading zeros
        if(port.size() < 6 || port.size() > 7 || port.substr(0, 4) != "out[" || port.back() != ']' || port[4] == '0')
        {
            return 0;
        }
        uint32_t element = 0;
        for(const char c : port.substr(4, port.size() - 5))
        {
            if(c < '0' || c > '9')
            {
                return 0;
            }
            element = element * 10 + static_cast<uint32_t>(c - '0');
        }
        return element <= MaxSignalWidth ? element : 0;
    }

    int32_t getPinElement(std::string_view pin)
    {
        //"<Component>.<field>.<k>": the digits after the second dot
        const uint64_t dot = pin.find('.');
        const uint64_t second = dot == std::string_view::npos ? std::string_view::npos : pin.find('.', dot + 1);
        if(second == std::string_view::npos || second + 1 >= pin.size() || pin.size() - second > 4)
        {
            return -1;
        }
        int32_t element = 0;
        for(const char c : pin.substr(second + 1))
        {
            if(c < '0' || c > '9')
            {
                return -1;
            }
            element = element * 10 + (c - '0');
        }
        return element;
    }

    bool findPinField(const Scene& scene, Entity entity, std::string_view pin, const ComponentInfo*& component, const FieldInfo*& field, std::string& error)
    {
        const uint64_t dot = pin.find('.');
        const int32_t element = getPinElement(pin);
        //an element of a list: "Block.inputs.2" names the field "inputs"
        const std::string_view name = dot == std::string_view::npos ? std::string_view() : (element >= 0 ? pin.substr(dot + 1, pin.rfind('.') - dot - 1) : pin.substr(dot + 1));
        component = dot == std::string_view::npos ? nullptr : findComponent(pin.substr(0, dot));
        field = component == nullptr ? nullptr : findField(*component, name);
        if(field == nullptr || !isLinkField(*component, *field) || (element >= 0 && field->Type != FieldType::ENTITIES))
        {
            error = "there is no such pin; a pin is \"<Component>.<field>\" of a reference field, like \"Joint.body_i\", or \"<Component>.<field>.<k>\" of an element of a list, like \"Block.inputs.0\"";
            return false;
        }
        if(!scene.HasComponent(entity, *component))
        {
            error = "'" + scene.GetName(entity).substr(0, 64) + "' has no " + component->Name + " component";
            return false;
        }
        return true;
    }

    bool fitsReference(const Scene& scene, const FieldInfo& field, Entity target, std::string& reason)
    {
        if(field.RequiredComponent == nullptr)
        {
            return true;
        }
        const ComponentInfo* asked = findComponent(field.RequiredComponent);
        if(asked != nullptr && scene.HasComponent(target, *asked))
        {
            return true;
        }
        reason = "'" + scene.GetName(target).substr(0, 64) + "' has no " + field.RequiredComponent + " component";
        return false;
    }
    namespace
    {
        // What one end of a connection is (planConnection's cases).
        enum class EndKind : uint8_t
        {
            ELEMENT,
            BODY,
            ACTUATOR,
            SOURCE,
            BLOCK_IN,
            BLOCK_OUT,
            FIELD,
            VALUE,
            SIGNAL,
            SIGNALS_ROW,
            NONE
        };

        EndKind endKind(const GraphNode& node, const NodePort& port)
        {
            switch(port.Kind)
            {
            case PortKind::PHYSICAL:
                if(port.Input >= 0)
                {
                    return EndKind::BODY;
                }
                if(port.Output >= 0)
                {
                    return node.Outputs[static_cast<uint64_t>(port.Output)].Component == "Block" ? EndKind::ACTUATOR : EndKind::ELEMENT;
                }
                return EndKind::NONE;
            case PortKind::FIELD:
                return EndKind::FIELD;
            case PortKind::BLOCK_INPUT:
                return port.Name == "source" ? EndKind::SOURCE : EndKind::BLOCK_IN;
            case PortKind::BLOCK_OUTPUT:
                return EndKind::BLOCK_OUT;
            case PortKind::PARAMETER:
                return EndKind::VALUE;
            case PortKind::SIGNAL:
                return EndKind::SIGNAL;
            case PortKind::SIGNAL_MENU:
                return EndKind::SIGNALS_ROW;
            case PortKind::GROUP:
                return EndKind::NONE;
            }
            return EndKind::NONE;
        }

        const char* endWords(EndKind kind)
        {
            constexpr const char* Words[] = {"an element's port", "a body's port", "an actuator's target", "a source's entity port", "a block's input", "a block's output", "a field row", "a parameter's value", "a signal port", "the signals row (it lists the node's signals: drag from one of them)", "this port"};
            return Words[static_cast<uint32_t>(kind)];
        }
    }

    bool planConnection(const Scene& scene, const NodeGraph& graph, PortRef a, PortRef b, Connection& connection, std::string& reason)
    {
        connection = Connection();
        if(a.Node < 0 || b.Node < 0 || static_cast<uint64_t>(a.Node) >= graph.Nodes.size() || static_cast<uint64_t>(b.Node) >= graph.Nodes.size())
        {
            reason = "there is no such node";
            return false;
        }
        // a collapsed group's physical boundary port is the member's port it stands for; its other ports take no link
        // (docs/architecture.md, "Groups")
        for(PortRef* end : {&a, &b})
        {
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(end->Node)];
            if(node.Role != NodeRole::GROUP || node.Group < 0 || end->Port < 0 || static_cast<uint64_t>(end->Port) >= node.Ports.size())
            {
                continue;
            }
            const GraphGroup& group = graph.Groups[static_cast<uint64_t>(node.Group)];
            const uint64_t p = static_cast<uint64_t>(end->Port);
            if(group.PortKinds[p] != BoundaryKind::PHYSICAL || group.Inside[p].empty() || group.Inside[p][0].second < 0)
            {
                reason = "expand the group to connect inside it";
                return false;
            }
            *end = {static_cast<int32_t>(group.Inside[p][0].first), group.Inside[p][0].second};
        }
        const GraphNode* nodeA = &graph.Nodes[static_cast<uint64_t>(a.Node)];
        const GraphNode* nodeB = &graph.Nodes[static_cast<uint64_t>(b.Node)];
        if(a.Port < 0 || b.Port < 0 || static_cast<uint64_t>(a.Port) >= nodeA->Ports.size() || static_cast<uint64_t>(b.Port) >= nodeB->Ports.size())
        {
            reason = "there is no such port";
            return false;
        }
        if(a.Node == b.Node)
        {
            reason = "two ports of one node do not connect";
            return false;
        }
        EndKind kindA = endKind(*nodeA, nodeA->Ports[static_cast<uint64_t>(a.Port)]);
        EndKind kindB = endKind(*nodeB, nodeB->Ports[static_cast<uint64_t>(b.Port)]);
        // the end that holds the reference first: of two kinds of the list, the later one (an actuator's target and a
        // source's entity port also take an element's port)
        const auto order = [&](EndKind first)
        {
            if(kindB == first && kindA != first)
            {
                std::swap(a, b);
                std::swap(nodeA, nodeB);
                std::swap(kindA, kindB);
            }
        };
        for(const EndKind first : {EndKind::FIELD, EndKind::BLOCK_IN, EndKind::ELEMENT, EndKind::SOURCE, EndKind::ACTUATOR})
        {
            order(first);
        }
        const NodePort& portA = nodeA->Ports[static_cast<uint64_t>(a.Port)];
        const NodePort& portB = nodeB->Ports[static_cast<uint64_t>(b.Port)];
        // the other node's name, for a refusal (built only then: this runs for every port while a link is dragged)
        const auto nameOfB = [&nodeB]()
        {
            return "'" + nodeB->Name.substr(0, 64) + "'";
        };
        if(kindA == EndKind::ELEMENT && kindB == EndKind::BODY)
        {
            const NodeOutput& output = nodeA->Outputs[static_cast<uint64_t>(portA.Output)];
            const NodeInput& row = nodeB->Inputs[static_cast<uint64_t>(portB.Input)];
            connection.Kind = ConnectionKind::REFERENCE;
            connection.Element = a.Node;
            if(!row.Entity.IsNil())
            {
                if(output.PointField.empty())
                {
                    reason = getPinName(output) + " takes the " + (output.Asks.empty() ? std::string("entity") : output.Asks) + " itself, not a point: drop on the body's own row (its first)";
                    return false;
                }
                connection.Pin = output.Component + "." + output.PointField;
                connection.Target = row.Entity;
                return true;
            }
            const ComponentInfo* component = findComponent(output.Component);
            const FieldInfo* field = component != nullptr ? findField(*component, output.Field) : nullptr;
            if(field == nullptr || !fitsReference(scene, *field, nodeB->Handle, reason))
            {
                return false;
            }
            connection.Pin = getPinName(output);
            connection.Target = nodeB->Id;
            connection.ClearPoint = output.PointField.empty() ? std::string() : output.Component + "." + output.PointField;
            return true;
        }
        if(kindA == EndKind::ACTUATOR)
        {
            // an actuator's target: a body's frame, or a spring-damper's node (any of its ports or field rows), as its
            // quantity asks for
            const BlockComponent* block = scene.TryGet<BlockComponent>(nodeA->Handle);
            const bool spring = nodeB->Handle != NullEntity && scene.TryGet<SpringDamperComponent>(nodeB->Handle) != nullptr;
            const BodyComponent* body = nodeB->Handle != NullEntity ? scene.TryGet<BodyComponent>(nodeB->Handle) : nullptr;
            if(block == nullptr)
            {
                reason = "the actuator is gone";
                return false;
            }
            const std::string quantity(getActuatorQuantityName(block->TargetQuantity));
            switch(getActuatorTarget(block->TargetQuantity))
            {
            case ActuatorTarget::PARAMETER:
                reason = "the actuator sets a parameter (" + block->Parameter.substr(0, 64) + "): it takes no link";
                return false;
            case ActuatorTarget::BODY:
                if(body == nullptr || body->Ground || kindB != EndKind::BODY || !nodeB->Inputs[static_cast<uint64_t>(portB.Input)].Entity.IsNil())
                {
                    reason = body == nullptr ? nameOfB() + " is no body: " + quantity + " acts on a body" : (body->Ground ? nameOfB() + " is the ground: " + quantity + " acts on a body that moves" : quantity + " acts on the body as a whole: drop it on the body's frame");
                    return false;
                }
                break;
            case ActuatorTarget::SPRING_DAMPER:
                if(!spring)
                {
                    reason = nameOfB() + " is no spring-damper: " + quantity + " is a spring-damper's value";
                    return false;
                }
                break;
            }
            connection.Kind = ConnectionKind::REFERENCE;
            connection.Element = a.Node;
            connection.Pin = "Block.target";
            connection.Target = nodeB->Id;
            return true;
        }
        if(kindA == EndKind::SOURCE)
        {
            // what a source reads: a body (its frame), or a joint, driver, spring-damper or sensor (any of its ports)
            const bool element = nodeB->Block.empty() && nodeB->Parameter.empty() && nodeB->Role != NodeRole::BODY && (kindB == EndKind::ELEMENT || kindB == EndKind::FIELD);
            const bool frame = kindB == EndKind::BODY && nodeB->Inputs[static_cast<uint64_t>(portB.Input)].Entity.IsNil();
            if(!element && !frame)
            {
                reason = kindB == EndKind::BODY ? std::string("a source reads the body as a whole: drop it on the body's frame") : std::string("a source reads a body, a joint, a driver, a spring-damper or a sensor, not ") + endWords(kindB);
                return false;
            }
            connection.Kind = ConnectionKind::REFERENCE;
            connection.Element = a.Node;
            connection.Pin = "Block.source";
            connection.Target = nodeB->Id;
            return true;
        }
        if(kindA == EndKind::BLOCK_IN && kindB == EndKind::BLOCK_OUT)
        {
            // a block's output, or one element of it (out[<e>]: the input takes e)
            connection.Kind = ConnectionKind::BLOCK_INPUT;
            connection.Element = a.Node;
            connection.Pin = nodeA->Inputs[static_cast<uint64_t>(portA.Input)].Field;
            connection.Target = nodeB->Id;
            connection.Take = portB.VectorElement;
            return true;
        }
        if(kindA == EndKind::BLOCK_IN && kindB == EndKind::SIGNAL)
        {
            // a mechanism node's signal into a block: the folded source of that quantity (docs/architecture.md, "Signal ports and folded sources")
            connection.Kind = ConnectionKind::SIGNAL;
            connection.Element = a.Node;
            connection.Pin = nodeA->Inputs[static_cast<uint64_t>(portA.Input)].Field;
            connection.Owner = nodeB->Id;
            connection.Quantity = portB.Quantity;
            return true;
        }
        if(kindA == EndKind::FIELD && kindB == EndKind::VALUE)
        {
            connection.Kind = ConnectionKind::BINDING;
            connection.Element = a.Node;
            connection.Field = nodeA->Inputs[static_cast<uint64_t>(portA.Input)].Field;
            connection.Parameter = nodeB->Parameter;
            return true;
        }
        if(kindA == EndKind::BODY && kindB == EndKind::BODY)
        {
            reason = "two bodies connect through a joint: drop on empty canvas, or use node.create_linked with to";
            return false;
        }
        if(kindA == EndKind::ELEMENT && kindB == EndKind::ELEMENT)
        {
            reason = "two element ports do not connect: an element's port goes to a body's frame or point";
            return false;
        }
        reason = std::string(endWords(kindA)) + " does not connect to " + endWords(kindB);
        return false;
    }
}
