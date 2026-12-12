#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mse/core/expression.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"
#include "mse/sim/recording.h"

// The evaluation plan of a scene's signal blocks (the Block component; docs/architecture.md, "Signal blocks: the list field, the pass, the results file"): which
// blocks there are, in which order a step evaluates them, where each source's signal comes from, and which output
// goes into which channel of the frames. Made once when a run starts (BlockRun, mse/analysis/blockrun.h) and by
// sim.validate; it depends on the scene and the model's description alone, so the editor and the exported program
// evaluate the same plan.
namespace mse
{
    // Most blocks a plan takes; a scene with more is refused.
    inline constexpr uint32_t MaxBlocks = MaxRecordedBlocks;
    // Most buffered samples one time_delay block may allocate (rule 9).
    inline constexpr uint32_t MaxDelaySamples = 65536;

    // Where a source block's value comes from at a state.
    enum class BlockSourceKind : uint8_t
    {
        // a value of the frame (Index into the frame), or minus it
        FRAME,
        NEGATED_FRAME,
        // a coordinate or a velocity of the model's state (Index into SimModel::GetPositions / GetVelocities): the
        // frame's value at the same index, without evaluating the frame (a dynamic model only)
        POSITION,
        VELOCITY,
        // a point of interest (Index the point; Component 0..2 position, 3..5 velocity, 6..8 acceleration), from the
        // state for 0..5 in a dynamic model (FromState), from the frame otherwise
        POINT,
        // a spring-damper's elastic energy (Component 0) or dissipated power (1): Index the spring-damper
        SPRING,
        // a driver's expression, its rate or acceleration (Component 0..2) at the state's time: Index the constraint
        DRIVER_TARGET,
        // Euclidean magnitude of a recorded Force element: Index the force in SimModelInfo::Forces
        FORCE_MAGNITUDE
    };

    // One value of a source: where it comes from (the fields of PlannedBlock below, for one element).
    struct PlannedSourceElement
    {
        BlockSourceKind Source = BlockSourceKind::FRAME;
        std::string Signal;
        uint32_t Index = 0;
        uint32_t Component = 0;
        bool FromState = false;
    };

    struct PlannedBlock
    {
        Uuid Id;
        std::string Name;
        BlockKind Kind = BlockKind::CONSTANT;
        // The blocks of the inputs, as indices into BlockPlan::Blocks, in order; for a sum the sign of each (+1, -1).
        std::vector<uint32_t> Inputs;
        std::vector<double> Signs;
        // The kind's parameters, as the component holds them.
        double Value = 0.0;
        double Gain = 1.0;
        double Bias = 0.0;
        double Lower = -1.0;
        double Upper = 1.0;
        bool Limited = false;
        double Initial = 0.0;
        double TimeConstant = 1.0;
        double Span = 0.0;
        double Kp = 1.0;
        double Ki = 0.0;
        double Kd = 0.0;
        double Amplitude = 1.0;
        double Frequency = 1.0;
        double Phase = 0.0;
        double DutyCycle = 0.5;
        double DelayTime = 0.1;
        double SampleTime = 0.05;
        double Threshold = 0.0;
        double OutputLow = 0.0;
        double OutputHigh = 1.0;
        std::string ScriptCode;
        std::string ScriptAsset;
        int32_t OutputWidth = 1;
        // External signal output fields (file_output, ...).
        double OutputInterval = 0.0;
        BlockOutputFormat OutputFormat = BlockOutputFormat::CSV;
        bool IncludeTime = true;
        BlockIoErrorPolicy OnError = BlockIoErrorPolicy::WARN_DROP;
        std::string FilePath;
        bool FileAppend = false;
        bool WriteHeader = true;
        bool FlushEachStep = false;
        std::string Host = "127.0.0.1";
        int32_t Port = 0;
        SocketProtocol SocketProto = SocketProtocol::UDP;
        std::string Delimiter = "\\n";
        std::string Topic = "msim/signals";
        std::string ClientId = "msim";
        int32_t Qos = 0;
        bool Retain = false;
        std::string Username;
        std::string Password;
        Ros2Transport Ros2Proto = Ros2Transport::ROSBRIDGE;
        Ros2MessageType Ros2MsgType = Ros2MessageType::FLOAT64_MULTI_ARRAY;
        std::string FrameId = "world";
        std::vector<std::string> OutputChannels;
        std::string Parameter;
        // An expression block: its compiled text (variables u1 ... u<inputs>, then the parameters named in
        // ExpressionParameters, whose current values are read at every pass).
        std::optional<Expression> Compiled;
        std::vector<std::string> ExpressionParameters;
        // A source: where its value comes from (BlockSourceKind), the signal's name, and what the kind needs - of its
        // first element; SourceElements has every element (a whole property: its variables in order).
        BlockSourceKind Source = BlockSourceKind::FRAME;
        std::string Signal;
        uint32_t Index = 0;
        uint32_t Component = 0;
        bool FromState = false;
        // POINT: the body and the point in its coordinates; DRIVER_TARGET: the driver's expression as the model was
        // built (the parameters' values at the start, as the recorded signal driver_target).
        uint32_t Body = 0;
        Vec3 Point = Vec3(0.0);
        std::optional<Expression> Target;
        std::vector<PlannedSourceElement> SourceElements;
        // The values of its output (its width, mse/scene/blockwidths.h; 0 for a scope or an actuator), and the first
        // of them among the values of a pass (BlockRun::GetOutputs: the blocks' values one after the other in scene
        // order, which the frame's block part holds too).
        uint32_t Width = 1;
        uint32_t Offset = 0;
        // Per input: the element it takes of the block it names (1-based; 0: the whole signal, Block.elements), the
        // value it reads for element 1 of this block and the step to the value of the next element (0: the same
        // value for every element - an input of width 1, or an element taken: scalar expansion). Element i of this
        // block reads InputValues[k] + i * InputSteps[k].
        std::vector<uint32_t> InputElements;
        std::vector<uint32_t> InputValues;
        std::vector<uint32_t> InputSteps;
        std::vector<uint32_t> InputWidths;
        // The block's channel: its index among the block outputs of the frame; -1 for a scope or an actuator (no
        // output).
        int32_t Channel = -1;
        // An actuator: what its input is written into (mse/scene/blockrules.h getActuatorTarget), the target's index
        // - a body of the model (SimModelInfo::Bodies) for a force or torque component, a spring-damper
        // (SimModelInfo::SpringDampers) for one of its values; the parameter is Parameter - and, for a body, the
        // body's slot among BlockPlan::ActuatedBodies.
        ActuatorQuantity Quantity = ActuatorQuantity::FORCE_X;
        uint32_t TargetIndex = 0;
        uint32_t Slot = 0;
    };

    struct BlockPlan
    {
        // Every block of the scene, in scene order (Scene::GetEntitiesInOrder).
        std::vector<PlannedBlock> Blocks;
        // The order of a pass: indices into Blocks. Kahn's sort over the links input -> block, without the links into
        // an integrator or a low-pass (their output is their state); among the blocks that are ready, the first in
        // scene order goes first.
        std::vector<uint32_t> Order;
        // The channels, in frame order (the blocks with an output, in scene order), each with its width.
        std::vector<SimBlockInfo> Channels;
        // The values of a pass: the widths of the blocks together.
        uint32_t ValueCount = 0;
        // A source needs the evaluated frame of every step (accelerations, forces, ... or any value of a kinematic
        // model); else the pass reads the model's state and evaluates nothing.
        bool NeedsFrame = false;
        // The actuators, as indices into Blocks in the order of a pass (Order), and the bodies they put a force or
        // torque on (indices into SimModelInfo::Bodies, in the order the actuators first name them).
        std::vector<uint32_t> Actuators;
        std::vector<uint32_t> ActuatedBodies;
        // The external signal output blocks (file_output, ...), as indices into Blocks in the order of a pass.
        std::vector<uint32_t> ExternalOutputs;
    };

    // True if the scene has an entity with a Block component.
    bool hasBlocks(const Scene& scene);

    // Builds the plan of the scene's blocks for the model `info` describes (the model built from that scene).
    // Errors, each with the block's entity: more than MaxBlocks blocks; a loop of links without an integrator or a
    // low-pass on it ("the blocks 'a' -> 'b' -> 'a' form a loop ..."); a source whose entity is not part of the model
    // or has no such signal (or, for a whole quantity, no such property); the widths' errors (inferBlockWidths,
    // mse/scene/blockwidths.h: E1-E6) and the bad entries of Block.elements (checkBlockElements), each added only if
    // `issues` does not hold an equal one already (validateScene reports them too); an input that is not a block of the plan, or a number of inputs the kind does not take
    // (validateScene says so too, mse/scene/blockrules.h; the plan checks it again so that a pass never reads beyond
    // a block's inputs); an actuator whose target is not part of the model (a disabled spring-damper, the ground),
    // a force or torque in a kinematic model, a component a planar model does not have (force_z, torque_x,
    // torque_y), a parameter the model does not have, or a spring-damper value or parameter that another actuator
    // writes (validateScene says so too). Returns false if there is an error; the plan is then incomplete.
    bool buildBlockPlan(const Scene& scene, const SimModelInfo& info, BlockPlan& plan, std::vector<SceneIssue>& issues);
}
