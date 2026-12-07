#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scene.h"
#include "mse/scene/signalports.h"

// The picture of a model that the diagram (the node editor) shows: entities as nodes with ports, and links between
// ports for the references of the model (docs/architecture.md, "The diagram: ports, links, chain layout").
// Nodes and their rows come from the reflection table: a component with a reference field (a joint's two bodies, a
// driver's body) gives its entity one output per such field (NodeOutput, "<Component>.<field>": the old pin names
// node.link takes), and a component that a reference field asks for (Body) gives its entity an input row (NodeInput).
// Point fields (FieldInfo::BodyField: Joint.point_i fixes Joint.body_i) are no outputs of their own: the entities they
// ask for (attachment points, "port components") are no nodes but rows of the node of the body they lie below, one
// row each after the body's own row, and an output's link ends at the point's row while its point field is set.
// Fields bound to a parameter (the Bindings component) or exposed (NodeLayout.exposed) are input rows too, after the
// node's other rows, in table order; while the graph has such a row, every number parameter of the settings is a node
// of its own (no entity: GraphNode::Parameter, after the entities' nodes) with one output, its value.
// An entity with a Block component is a block's node (GraphNode::Block): its inputs are rows on the left - one per
// element of Block.inputs ("Block.inputs.<k>"), then a free row to append ("Block.inputs") while the kind takes
// more, or a source's row ("Block.source") -, each linked from the node its value comes from; a block with an
// output has one output, drawn at the first row; an actuator has one output, its target (Block.target), whose link
// ends at the field row of what it writes on the target's node, or at a parameter's node.
// Ports (NodePort) are what the diagram draws and node.connect names: a body's "frame" and "point/<point>" (both
// edges of the node), an element's two ports ("base"/"follower" of a joint, "end_i"/"end_j" of a spring-damper: each
// on the side that faces its body in the chain), a driver's and a sensor's "body", an actuator's "target" (right),
// field rows "field/<key>" (left), a parameter's "value" (right), a block's "in/<k>", "in", "source" (left) and "out"
// (right). Which component and field a port stands for is the one table of nodegraph.cpp (PortRule); any other
// reference field would get a port named after the field, on the right. Links (GraphLink) join two ports.
// A node stands where its entity's NodeLayout component says (while Placed; a parameter's node where the editor data
// member "parameter_nodes" says); an entity without one is placed by the chain layout - the mechanism from the ground
// on the left along the kinematic chain to the right, blocks in a band below, parameters on the left -, which depends
// on the scene alone (its order and its references), never on addresses or hash order.
// Signals (docs/architecture.md, "Signal ports and folded sources", "Ground symbols"): a mechanism node - a body, the
// ground, a joint, a driver, an enabled spring-damper, a sensor - has signal ports on its right edge for the signal
// catalogue's properties: "signal/<property>" (the whole property, of more than one variable) and
// "signal/<property>.<variable>" (one element), shown while linked or enabled (NodeLayout.ports), then the row
// "signal" that opens the list of them. A link from a signal port into a block is a source block "folded" into the
// port (findFoldedSources): it stays a node of the graph (Folded, at the port's anchor, 0 wide and high) but is drawn
// as the port, and the links of the inputs that name it start there. A block whose output has more than one value has
// element ports "out[<e>]" below "out", shown while linked or enabled; "out" may be hidden while unlinked. A physical
// link to a ground body's frame or point is drawn as a ground symbol beside the element's port (GraphLink::GroundSymbol).
// Groups (docs/architecture.md, "Groups"; mse/editor/diagramgroups.h): the nodes of a group of the document's editor data are its
// members (GraphNode::Group). A collapsed group is a node of its own after every other (NodeRole::GROUP, its ports the
// boundary ports of 8.4: PortKind::GROUP), its members and their links are hidden (GraphNode::Hidden, GraphLink::Hidden)
// and the links that cross its boundary are drawn as boundary links (GraphLink::StandsFor: the model links each
// stands for); an expanded group is a frame around its members (GraphGroup). A model without groups gets exactly the
// graph it got before groups existed.
namespace mse::editor
{
    // Sizes in canvas units (pixels at zoom 1). A node is a header (its name and a line of detail) and one row per
    // port row. Widths by kind (docs/architecture.md, "The chain layout and link geometry"): a body's (and the ground's) node, an element's (joint,
    // spring-damper, driver, sensor), a block's, a parameter's.
    inline constexpr double BodyNodeWidth = 176.0;
    inline constexpr double ElementNodeWidth = 152.0;
    inline constexpr double BlockNodeWidth = 132.0;
    inline constexpr double ParameterNodeWidth = 120.0;
    // A field row that shares its row with a port on the right edge (a signal port, the "signals" row) holds its label,
    // its value and that port's label on one row: its node is at least as wide as they need, estimated at FieldCharWidth
    // per character of the rows' small text (the value as the diagram writes it: "= <parameter>" while bound, else its
    // number with 6 significant digits, a whole vector FieldNumberChars), rounded up to a multiple of 8 (Phase 28's
    // carry-over, D136; a node without such a row keeps its kind's width).
    inline constexpr double FieldCharWidth = 7.0;
    inline constexpr uint32_t FieldNumberChars = 6;
    // What the diagram writes as a field row's value: "= <parameter>" while it is bound, else its number with 6
    // significant digits (%.6g), a whole vector its three numbers.
    std::string getFieldRowText(const Scene& scene, Entity entity, const std::string& key, const std::string& parameter);
    inline constexpr double NodeTitleHeight = 30.0;
    inline constexpr double NodeRowHeight = 20.0;
    inline constexpr double NodePadding = 6.0;
    // Distances the chain layout leaves: between two columns (NodeColumnGap), between two nodes of a column
    // (NodeRowGap), between the bands of two parts of the mechanism that no joint connects (NodeBandGap), and between
    // the mechanism and the band of the blocks below it (SignalBandGap).
    inline constexpr double NodeColumnGap = 48.0;
    inline constexpr double NodeRowGap = 24.0;
    inline constexpr double NodeBandGap = 48.0;
    inline constexpr double SignalBandGap = 72.0;
    // A link is a cubic Bezier curve whose control points leave each end along the end's direction (a right edge: +x,
    // a left edge: -x) by max(LinkBendMin, min(LinkBendMax, LinkBendFactor |dx|)), or, when the link runs against both
    // directions (its end lies behind its start), by max(LinkBackBendMin, LinkBackBendFactor |dy|): an S around the
    // nodes instead of a loop (docs/architecture.md, "The chain layout and link geometry").
    inline constexpr double LinkBendMin = 32.0;
    inline constexpr double LinkBendMax = 160.0;
    inline constexpr double LinkBendFactor = 0.45;
    inline constexpr double LinkBackBendMin = 48.0;
    inline constexpr double LinkBackBendFactor = 0.5;
    // Most nodes a graph holds; a scene with more shows the first ones in scene order (Truncated says so).
    inline constexpr uint32_t MaxGraphNodes = 4096;
    // Most input rows of one node (a body's attachment points are rows of its node, one each): a node with more shows
    // the first ones (Truncated says so; rule 9).
    inline constexpr uint32_t MaxNodeInputs = 4096;
    // Rows of a block's node at least: room for its symbol (a scope's preview takes four).
    inline constexpr uint32_t BlockSymbolRows = 3;
    inline constexpr uint32_t ScopeSymbolRows = 4;
    // A compact block (docs/architecture.md, "Compact blocks": gain, bias, sum, product, divide, abs, min, max, constant,
    // combine) is its symbol and a caption, without a header or row labels: CompactNodeWidth wide at least (a gain's,
    // a bias's and a constant's value widen it at FieldCharWidth a character, rounded up to a multiple of 8;
    // CompactTagWidth more on a side that has an element port or an input taking one element, for its tag "[e]"); its
    // symbol area max(CompactSymbolHeight, CompactPinPitch n) high for the n pins of its fuller side, the pins of each
    // side CompactPinPitch apart about the area's middle; and the caption, its name, CompactCaptionHeight below it.
    inline constexpr double CompactNodeWidth = 64.0;
    inline constexpr double CompactSymbolHeight = 40.0;
    inline constexpr double CompactPinPitch = 16.0;
    inline constexpr double CompactCaptionHeight = 16.0;
    inline constexpr double CompactTagWidth = 24.0;
    // A ground symbol (docs/architecture.md, "Ground symbols"), in canvas units from the element's port anchor: a stem along the port's
    // direction, a drop straight down from its end, three bars below it; its box reaches SymbolReach along the
    // direction (the stem and half the widest bar) and is SymbolHeight high from SymbolTop above the anchor.
    inline constexpr double SymbolStem = 12.0;
    inline constexpr double SymbolDrop = 6.0;
    inline constexpr double SymbolReach = 19.0;
    inline constexpr double SymbolHeight = 14.0;
    inline constexpr double SymbolTop = 1.0;
    // Most entries of NodeLayout.ports (the model file's bound of a property list).
    inline constexpr uint32_t MaxShownPorts = 1024;
    // A group (docs/architecture.md, "Groups"): a collapsed group's node is GroupNodeWidth wide; an expanded group's frame leaves
    // GroupFrameMargin around its members and has a header of GroupHeaderHeight above them.
    inline constexpr double GroupNodeWidth = 176.0;
    inline constexpr double GroupFrameMargin = 16.0;
    inline constexpr double GroupHeaderHeight = 24.0;

    // What a port is (docs/architecture.md, "Diagram ports and port names"): a physical port (a body's frame and points, an element's ends), a field row
    // (bound or exposed: a binding's end), a block's input or output (its whole output "out" and its element ports
    // "out[<e>]"), a parameter's value, a mechanism node's signal port ("signal/<property>",
    // "signal/<property>.<variable>"; docs/architecture.md, "Signal ports and folded sources") and its "signals" row ("signal": no port of a link, it opens
    // the list of the node's signals).
    enum class PortKind : uint8_t
    {
        PHYSICAL,
        FIELD,
        BLOCK_INPUT,
        BLOCK_OUTPUT,
        PARAMETER,
        SIGNAL,
        SIGNAL_MENU,
        GROUP
    };
    // Where a port is drawn: on the left edge, on the right edge, or on both (a body's frame and points: two anchors,
    // a link uses the one facing its other end).
    enum class PortSide : uint8_t
    {
        LEFT,
        RIGHT,
        BOTH
    };
    // What a node stands for, by the component that makes it a node (the chain layout's roles).
    enum class NodeRole : uint8_t
    {
        BODY,
        JOINT,
        SPRING_DAMPER,
        FORCE,
        DRIVER,
        SENSOR,
        BLOCK,
        PARAMETER,
        GROUP,
        OTHER
    };

    struct NodeOutput
    {
        // The reference field: names of the reflection table. The pin's name in commands and items is
        // "<Component>.<field>".
        std::string Component;
        std::string Field;
        // The component the referenced entity must have; empty if any entity will do.
        std::string Asks;
        // What the field holds (nil: nothing), the node it leads to (-1: the entity does not exist or is no node),
        // and whether that entity has the component asked for.
        Uuid Target;
        int32_t TargetNode = -1;
        int32_t TargetInput = -1;
        bool Fits = false;
        // The point field that fixes this field (empty if the component has none) and what it holds. While a
        // point is set, TargetNode and TargetInput are the node and row of that point, and Fits also says that the
        // point is a row of the body the field names.
        std::string PointField;
        Uuid Point;
        // An actuator's target (Block.target): the key of the field pin it writes on the target's node
        // ("Body.force.x", "SpringDamper.stiffness"; TargetInput is that row), or the parameter whose node it sets
        // (TargetNode; Target is then whatever the field holds, unused).
        std::string TargetField;
        std::string Parameter;
        // The port that stands for this output (an index into the node's Ports).
        int32_t Port = -1;
    };

    // The prefix of a parameter node's name in items and commands ("parameter:omega"), and the member of the
    // document's editor data that holds the positions of parameter nodes placed by hand ({"<name>": [x, y]}).
    inline constexpr const char* ParameterNodePrefix = "parameter:";
    inline constexpr const char* ParameterNodesMember = "parameter_nodes";

    // An input row: the row of a component that reference fields ask for (Entity nil, Label the component's name),
    // the row of an attachment point below the node's body (Component the point's component, Entity the point,
    // Label its name), or a field's row (Field the binding key "<Component>.<field>[.<axis>]", Label the same).
    struct NodeInput
    {
        std::string Component;
        Uuid Entity;
        std::string Label;
        // A field pin: its key; empty for the other rows.
        std::string Field;
        // The parameter it is bound to (empty: exposed only), the node of that parameter (-1: there is none), and
        // whether the node exposes it (NodeLayout.exposed), and whether an actuator writes it.
        std::string Parameter;
        int32_t SourceNode = -1;
        bool Exposed = false;
        bool Actuated = false;
        // A block's pin: Field is its pin name ("Block.inputs.0", "Block.inputs" for the free pin, "Block.source"),
        // Entity what the element names, SourceNode the node of that entity (-1: none), Label "u1", "+ u1", ...; Take
        // the element of that signal it takes (Block.elements: 1-based; 0 the whole signal).
        bool Signal = false;
        uint32_t Take = 0;
        // The row it is drawn at, and the port that stands for it (an index into the node's Ports).
        uint32_t Row = 0;
        int32_t Port = -1;
    };

    // A port of a node: its name in commands and items, what it is, where it is drawn, and what stands behind it - one
    // of the node's outputs (an element's reference field, an actuator's target), one of its inputs (a body's own
    // row, a point's row, a field row, a block's row), or neither (a block's or a parameter's output).
    struct NodePort
    {
        std::string Name;
        PortKind Kind = PortKind::PHYSICAL;
        PortSide Side = PortSide::RIGHT;
        uint32_t Row = 0;
        // What the diagram writes next to it ("base", "frame", the point's name, "stiffness", "u1", "y[2] y", "position").
        std::string Label;
        int32_t Output = -1;
        int32_t Input = -1;
        // A signal port's quantity ("position": the whole property; "position.x": one element of it).
        std::string Quantity;
        // An element port's element (a block's "out[<e>]", a signal port of one variable of a property: e, 1-based);
        // 0 for every other port.
        uint32_t VectorElement = 0;
        // The values a signal port or a block's output carries in one pass: 1 ... 16, 0 while unknown; 0 for every
        // other port.
        uint32_t Width = 0;
        // Shown without a link because NodeLayout.ports enables it.
        bool Enabled = false;
    };

    // What a link stands for: a reference of an element to a body (physical: undirected, drawn without an arrow), a
    // value going into a block (signal: a block's output into another block's input, the entity a source reads, an
    // actuator's target), or a field bound to a parameter (binding).
    enum class LinkKind : uint8_t
    {
        PHYSICAL,
        SIGNAL,
        BINDING
    };

    // A link between two ports. "From" is the side that holds the reference (an element's port, an actuator's
    // target) or where a value comes from (a block's output, the entity a source reads, a parameter's value); "to" the
    // other. A port of -1 is the node as a whole: its header's edge (a source that reads a joint; a field that is not
    // a row of the node it names: a link that does not fit).
    struct GraphLink
    {
        LinkKind Kind = LinkKind::PHYSICAL;
        uint32_t FromNode = 0;
        int32_t FromPort = -1;
        uint32_t ToNode = 0;
        int32_t ToPort = -1;
        // The model holds what the link says (false: the field names an entity of the wrong kind, a point not on the
        // body, a parameter that has no node).
        bool Fits = true;
        // Which edge each end leaves from: a one-sided port's own; a two-sided port's (and a node's as a whole) the
        // one facing the other end's node, unless a node stands right next to that edge on the curve's way and
        // the other edge is free (set by the graph's build; see getLinkCurve).
        bool FromRight = true;
        bool ToRight = false;
        // A signal link: the values it carries (1 ... 16; 0 while unknown) and the element the input takes (0: the
        // whole signal). ElementPill: it takes an element that its start shows no port of (an unknown width, or an
        // element beyond it), so it starts at the whole port and carries "[<take>]" beside its input. WidthFault: the
        // input it goes into has a width error (docs/architecture.md, "Signal blocks: vector signals": E1, E2, E4, E5).
        uint32_t Width = 0;
        uint32_t Take = 0;
        bool ElementPill = false;
        bool WidthFault = false;
        // A physical link to a ground body's frame or point: drawn as a ground symbol beside the element's port (the
        // "from" end; docs/architecture.md, "Ground symbols") instead of a curve to the ground's node.
        bool GroundSymbol = false;
        // A link of the model that is not drawn: an end is a member of a collapsed group (both ends inside it, or a
        // boundary link stands for it).
        bool Hidden = false;
        // A boundary link of a collapsed group (docs/architecture.md, "Groups"): one of its ends is the group's node at a boundary
        // port, and it stands for these links of the model (indices into NodeGraph::Links, in their order); empty for
        // every link of the model.
        std::vector<uint32_t> StandsFor;
    };

    struct GraphNode
    {
        // A parameter's node: the parameter's name (Id nil, Handle NullEntity, no inputs and outputs: its one output
        // pin is drawn at the first row); empty for an entity's node.
        std::string Parameter;
        // A block's node: the kind's name ("gain"); empty for every other node. HasOutput: the block's kind has an
        // output pin (every kind but scope and actuator), drawn at the first row unless hidden (NodeLayout.ports).
        // SignalWidth: the values of its output (mse/scene/blockwidths.h: 1 ... 16, UnknownWidth, OverflowWidth,
        // InvalidWidth), with the labels of its elements.
        std::string Block;
        bool HasOutput = false;
        // A block of a compact kind (isCompactBlockKind): its symbol and caption, no header (CompactNodeWidth ...).
        bool Compact = false;
        uint32_t SignalWidth = 0;
        std::vector<std::string> ElementLabels;
        // A source block folded into its owner's signal port (findFoldedSources): FoldNode is the owner's node and
        // FoldPort the port; the node stands at the port's anchor, 0 wide and 0 high, and is not drawn as a node.
        bool Folded = false;
        int32_t FoldNode = -1;
        int32_t FoldPort = -1;
        Uuid Id;
        Entity Handle = NullEntity;
        std::string Name;
        // What the entity is, in words: "ground", "body", "revolute joint", "driver", ...
        std::string Kind;
        NodeRole Role = NodeRole::OTHER;
        bool Ground = false;
        // Components of the entity that reference fields ask for: one input row each, then one per attachment
        // point below the entity, in scene order, then the field rows.
        std::vector<NodeInput> Inputs;
        std::vector<NodeOutput> Outputs;
        std::vector<NodePort> Ports;
        // A mechanism node's signals: the catalogue's properties of its entity (getSignalProperties); empty for the
        // other nodes and a disabled spring-damper.
        std::vector<SignalProperty> Signals;
        // The chain layout's place: the part of the mechanism (0: the ground's; -1: a block or a parameter) and, for a
        // body, its depth in the search from the part's first body (the ground); -1 where there is none.
        int32_t Band = -1;
        int32_t Depth = -1;
        int32_t Column = 0;
        // The top left corner; Stored: from the entity's NodeLayout, else from the automatic layout.
        double X = 0.0;
        double Y = 0.0;
        double Width = BodyNodeWidth;
        double Height = 0.0;
        bool Stored = false;
        // The group it is a member of (an index into NodeGraph::Groups; a collapsed group's own node: its group), or
        // -1. Hidden: a member of a collapsed group (or a folded source of one), not drawn: it stands at its group's
        // place.
        int32_t Group = -1;
        bool Hidden = false;
    };

    // What a boundary port of a collapsed group is (docs/architecture.md, "Groups"): a physical port of a member that a link from
    // outside reaches; a port of the ground that members' ports link to (drawn with a ground symbol); a value that
    // comes in from outside; a member's value that goes out.
    enum class BoundaryKind : uint8_t
    {
        PHYSICAL,
        GROUND,
        VALUE_IN,
        VALUE_OUT
    };

    // A group of the diagram as drawn: its name, whether it is collapsed, the nodes it holds (indices into
    // NodeGraph::Nodes: entities' and parameters' nodes in the order of the graph) and its box - a collapsed group's
    // node (Node), or an expanded group's frame (its members' bounding box with their ground symbols, GroupFrameMargin on
    // every side and GroupHeaderHeight above for its header). Stored: placed by hand (its record's place). A group
    // whose members are all gone has no node and no box. Per port of a collapsed group's node: what it is and the ports
    // of members it stands for (Inside: their node and port; a port of -1 is the member as a whole).
    struct GraphGroup
    {
        std::string Name;
        bool Collapsed = false;
        bool Stored = false;
        std::vector<uint32_t> Members;
        int32_t Node = -1;
        double X = 0.0;
        double Y = 0.0;
        double Width = 0.0;
        double Height = 0.0;
        // The place its members' automatic places start from (its stored place, or the automatic one): an expanded
        // group's frame (X, Y) is its members' box, which a member placed by hand left of or above the others moves
        // away from this place. node.move stores a group's new place as this place moved by the frame's offset.
        double PlaceX = 0.0;
        double PlaceY = 0.0;
        std::vector<BoundaryKind> PortKinds;
        std::vector<std::vector<std::pair<uint32_t, int32_t>>> Inside;
    };

    struct NodeGraph
    {
        // In scene order.
        std::vector<GraphNode> Nodes;
        // Every link drawn: the physical ones in the order of the nodes and their outputs, then the bindings, then the
        // blocks' inputs, then the actuators' targets. Bounded by the outputs and inputs of the nodes.
        std::vector<GraphLink> Links;
        // The groups of the document's editor data, in its order (those left out with a warning are not here).
        std::vector<GraphGroup> Groups;
        // The scene has more nodes than MaxGraphNodes, or a node more input rows than MaxNodeInputs (a collapsed group
        // more boundary ports than MaxNodeInputs).
        bool Truncated = false;
    };

    NodeGraph buildNodeGraph(const Scene& scene);
    // The same with every node at its automatic place, whatever its entity stores.
    NodeGraph buildAutomaticNodeGraph(const Scene& scene);
    // The nodes, their ports and the links without a layout (every node at 0, 0; the groups with their members, none
    // collapsed into a node): what Properties reads of ports and the model tree of groups.
    NodeGraph buildNodePorts(const Scene& scene);

    // Index of the node of an entity, or -1.
    int32_t findGraphNode(const NodeGraph& graph, const Uuid& id);
    // Index of a group by its name, or -1.
    int32_t findGraphGroup(const NodeGraph& graph, std::string_view name);
    // The names of the nodes as items and boundary ports name them: an entity's name ("#<k>" from the second node of a
    // name on, in the graph's order), "parameter:<name>", a collapsed group's node "group:<name>".
    std::vector<std::string> getNodeNames(const NodeGraph& graph);
    // The name of a boundary kind in commands ("physical", "ground", "value_in", "value_out").
    const char* getBoundaryKindName(BoundaryKind kind);
    // Index of the node of a parameter, or -1.
    int32_t findParameterNode(const NodeGraph& graph, std::string_view parameter);
    // True if a node has an input that is a component's own row (a body's): the bodies of the chain layout.
    bool hasComponentInput(const GraphNode& node);
    // Index of a field pin's row on a node, or -1.
    int32_t findFieldRow(const GraphNode& node, std::string_view key);
    // Index of a port of a node by its name, or -1.
    int32_t findPort(const GraphNode& node, std::string_view name);
    // Where an input row's and an output's port is on the canvas (an input on the left edge, an output on its port's
    // side; a body's row: its left anchor); an output past the node's outputs (a block's or a parameter's value) at
    // the right edge of its row.
    void getInputPinPosition(const GraphNode& node, uint32_t input, double& x, double& y);
    void getOutputPinPosition(const GraphNode& node, uint32_t output, double& x, double& y);
    // Where a port's anchor is: `right` chooses the right edge of a two-sided port (the other sides have one).
    void getPortAnchor(const GraphNode& node, uint32_t port, bool right, double& x, double& y);
    // How far below its node's top a port's anchor is: the middle of its row (NodeTitleHeight + NodeRowHeight (row +
    // 0.5)), on a compact block its pin's place on its side (CompactPinPitch apart about the symbol area's middle, in
    // the order of the side's rows). A port of -1 (the node as a whole): the header's middle, a compact block's symbol's.
    double getPortOffset(const GraphNode& node, int32_t port);
    // The block kinds drawn compact (docs/architecture.md, "Compact blocks"): gain, bias, sum, product, divide, abs, min, max,
    // constant, combine.
    bool isCompactBlockKind(std::string_view kind);
    // The height of a compact block's symbol area (its node's height without the caption); 0 for any other node.
    double getCompactSymbolHeight(const GraphNode& node);
    // The value a compact block's symbol writes: a gain's factor and a constant's value (6 significant digits, "%.6g"),
    // a bias's "+ <b>" ("- <b>" for a negative b); empty for the other kinds.
    std::string getCompactValueText(const Scene& scene, const GraphNode& node);
    // A ground symbol's box (docs/architecture.md, "Ground symbols") for a link with GroundSymbol: from the element's port anchor along its
    // direction. False for any other link.
    bool getGroundSymbolBox(const NodeGraph& graph, const GraphLink& link, double& x0, double& y0, double& x1, double& y1);
    // The curve of a link: its two ends and the two control points (docs/architecture.md, "The chain layout and link geometry"), in canvas units, from the
    // edges GraphLink::FromRight and ToRight say.
    struct LinkCurve
    {
        double X0 = 0.0;
        double Y0 = 0.0;
        double X1 = 0.0;
        double Y1 = 0.0;
        double X2 = 0.0;
        double Y2 = 0.0;
        double X3 = 0.0;
        double Y3 = 0.0;
    };
    LinkCurve getLinkCurve(const NodeGraph& graph, const GraphLink& link);
    // The point of the curve at t in [0, 1].
    void evaluateLinkCurve(const LinkCurve& curve, double t, double& x, double& y);
    // "<Component>.<field>"
    std::string getPinName(const NodeOutput& output);
    // True if two nodes' rectangles overlap (touching edges do not count).
    bool nodesOverlap(const GraphNode& a, const GraphNode& b);
    // Names of the kinds and sides in commands ("physical", "field", "block_input", "block_output", "parameter",
    // "signal", "signals"; "left", "right", "both").
    const char* getPortKindName(PortKind kind);
    const char* getPortSideName(PortSide side);

    // The name of an input pin in items: "<Component>" for a component's row, "<Component>/<point name>" for a
    // point's row, the key for a field's row ("SpringDamper.stiffness").
    std::string getInputPinName(const NodeInput& input);
    // The names of a node's input pins as items and node.get name them: getInputPinName, with a number from the
    // second on for equal names ("AttachmentPoint/eye#2").
    std::vector<std::string> getInputPinNames(const GraphNode& node);
    // True for a component whose entities are rows of a body's node and no nodes of their own: one that only point
    // fields ask for (AttachmentPoint).
    bool isPortComponent(const ComponentInfo& component);
    // Index of the input row of a point on a node, or -1.
    int32_t findInputRow(const GraphNode& node, const Uuid& point);

    // A source block that the diagram draws as its owner's signal port (docs/architecture.md, "Signal ports and folded sources", docs/architecture.md, "Signal ports and folded sources"): its
    // kind is source; its entity is a mechanism node's (a body, a joint, a driver, an enabled spring-damper, a sensor)
    // and has a signal port for its quantity; it has no NodeLayout placed by hand and no children. Port: the port it
    // stands at - "signal/<quantity>" for an element or for a whole property of more than one variable, the one
    // element's port for a whole property of one variable.
    struct FoldedSource
    {
        Entity Source = NullEntity;
        Entity Owner = NullEntity;
        std::string Port;
    };
    std::vector<FoldedSource> findFoldedSources(const Scene& scene);
    // The signal port a quantity stands at among a node's properties ("position" -> "signal/position", "position.x"
    // -> "signal/position.x", a whole property of one variable -> its element's port); empty if there is none.
    std::string getSignalPortName(const std::vector<SignalProperty>& properties, std::string_view quantity);
    // The label of a signal port ("position", "position.x").
    std::string getSignalPortLabel(std::string_view quantity);
    // Index of a port a node offers by its name: one it shows (findPort), else - appended to the node's ports, on a
    // row after the others, as commands address ports that are not shown yet - a signal port of its signals, an
    // element port out[<e>] of a block whose width is known and at least e, or a block's hidden "out". -1 if the
    // node has no such port.
    int32_t offerPort(NodeGraph& graph, uint32_t index, std::string_view name);
    // The name of a block's element port: "out[<e>]"; and its element from a port name (0 if it is none).
    std::string getElementPortName(uint32_t element);
    uint32_t getElementPortElement(std::string_view port);

    // The element a pin names of a list field: k of "Block.inputs.<k>"; -1 for a pin without one ("Block.inputs",
    // "Joint.body_i").
    int32_t getPinElement(std::string_view pin);
    // The reference field a pin name means on an entity: the entity has the component, and the field is a
    // reference that commands may write (a point field too: "Joint.point_i"), or a list of references
    // ("Block.inputs", and an element of it, "Block.inputs.<k>"). Returns false and says why not.
    bool findPinField(const Scene& scene, Entity entity, std::string_view pin, const ComponentInfo*& component, const FieldInfo*& field, std::string& error);
    // Whether an entity can be what a reference field refers to; `reason` says why not ("'crank pin' has no Body
    // component").
    bool fitsReference(const Scene& scene, const FieldInfo& field, Entity target, std::string& reason);

    // One end of a link in node.connect's terms: a node and one of its ports.
    struct PortRef
    {
        int32_t Node = -1;
        int32_t Port = -1;
    };
    // What node.connect writes for a pair of ports (docs/architecture.md, "Diagram ports and port names"), or why it refuses the pair. The
    // element is the entity whose fields change; Pin the old pin name (node.link's) and Target the entity it names, or
    // for a binding Field the key and Parameter the parameter. Shared by node.connect and the diagram's highlighting
    // of compatible ports, so the two cannot disagree.
    enum class ConnectionKind : uint8_t
    {
        // an element's reference (a joint's, spring-damper's, driver's, sensor's, an actuator's target, a source's
        // entity): node.link of Pin with Target; a frame link also clears the point field (ClearPoint)
        REFERENCE,
        // a block's output into another block's input: node.link of Pin ("Block.inputs" or "Block.inputs.<k>"), with
        // Take the element of an element port out[<e>] (0: the whole output)
        BLOCK_INPUT,
        // a parameter's value onto a field row: field.bind
        BINDING,
        // a mechanism node's signal port into a block's input (docs/architecture.md, "Signal ports and folded sources"): the folded source of Owner and
        // Quantity (made if there is none) linked to Pin of the block Element
        SIGNAL
    };
    struct Connection
    {
        ConnectionKind Kind = ConnectionKind::REFERENCE;
        int32_t Element = -1;
        std::string Pin;
        Uuid Target;
        std::string ClearPoint;
        std::string Field;
        std::string Parameter;
        uint32_t Take = 0;
        Uuid Owner;
        std::string Quantity;
    };
    bool planConnection(const Scene& scene, const NodeGraph& graph, PortRef a, PortRef b, Connection& connection, std::string& reason);
}
