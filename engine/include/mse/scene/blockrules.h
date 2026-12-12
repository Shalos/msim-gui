#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mse/scene/components.h"
#include "mse/scene/scene.h"

// The rules of signal blocks (the Block component, docs/architecture.md, "Signal blocks: the list field, the pass, the results file") that need no model: how
// many inputs each kind takes, which kinds have an output and which delay by a step, the names an expression block
// may use, and the checks of one block that validateScene reports. The evaluation plan (mse/analysis/blockplan.h)
// adds what needs the model: the order of the links, loops, the signals of sources.
namespace mse
{
    // The number of inputs a kind takes: gain, bias, abs, saturation, dead_zone, derivative, integrator, low_pass,
    // actuator exactly 1; divide exactly 2; sum, product, min, max, expression, scope, combine 1 to MaxBlockInputs;
    // source, constant, parameter none.
    struct BlockInputCount
    {
        uint32_t Min = 0;
        uint32_t Max = 0;
    };
    BlockInputCount getBlockInputCount(BlockKind kind);
    // True for external signal output sink blocks (file_output, ...).
    bool isExternalOutputBlock(BlockKind kind);
    // Every kind except sinks (scope, actuator, external outputs) has an output (a channel of the run).
    bool hasBlockOutput(BlockKind kind);
    // Short phrase for an error message when a block tries to take an input from a sink block ("a scope", "an
    // actuator", "a file output block", ...).
    std::string describeNoOutputBlock(BlockKind kind);
    // integrator and low_pass: their output is their state, so a loop through them is not algebraic.
    bool isDelayingBlock(BlockKind kind);
    // "gain", "low_pass", ... as files name the kind.
    std::string_view getBlockKindName(BlockKind kind);
    // "a gain block", "an abs block": the kind's name with its article, as messages name a block of the kind.
    std::string describeBlockKind(BlockKind kind);

    // The variables of an expression block, in the order Evaluate takes their values: u1 ... u<inputs>, then the
    // settings' number parameters in their order, except one named like an input (the input hides it). The
    // parameters are variables, not constants, so that the block reads their current values during a run.
    std::vector<std::string> getBlockExpressionVariables(const SimSettings& settings, uint32_t inputs);

    // What an actuator's target quantity acts on (docs/architecture.md, "Actuators"): a component of a body's
    // force or torque, a value of a spring-damper, or a parameter of the settings.
    enum class ActuatorTarget : uint8_t
    {
        BODY,
        SPRING_DAMPER,
        PARAMETER
    };
    ActuatorTarget getActuatorTarget(ActuatorQuantity quantity);
    // A body's quantity: 0, 1, 2 the force's x, y, z; 3, 4, 5 the torque's.
    uint32_t getActuatorAxis(ActuatorQuantity quantity);
    // "force_x", "spring_stiffness", ... as files name the quantity.
    std::string_view getActuatorQuantityName(ActuatorQuantity quantity);

    // The names of the drivers whose expression uses the parameter, sorted by name (an expression that does not
    // compile is not counted). An actuator on such a parameter changes their targets at every step.
    std::vector<std::string> findDriversUsingParameter(const Scene& scene, std::string_view parameter);

    struct BlockIssue
    {
        // The field ("inputs", "signs", ...; "inputs/<k>" for one element), and what is wrong.
        std::string Field;
        std::string Message;
        // A warning, not an error: the run starts.
        bool Warning = false;
    };

    // The checks of one block that need no model, for validateScene (errors all): the number of inputs of its kind;
    // an input that is a scope (it has no output); a sum's signs (one '+' or '-' per input, or none); lower not
    // above upper where the kind uses them; a parameter block's parameter is a number parameter of the settings; an
    // expression that parses with its variables; a source's entity is one with signals (a body, a joint, a driver, a
    // spring-damper or a point of interest) and its quantity is not empty; the entries of Block.elements
    // (checkBlockElements); an actuator's target: a body that is not
    // the ground for a force or torque (and the model not kinematic: "a kinematic model's motion is prescribed: a
    // force cannot act on it"), a spring-damper for its values, a number parameter for a parameter. References
    // that do not exist or are no blocks are the general reference check's.
    std::vector<BlockIssue> checkBlock(const Scene& scene, const BlockComponent& block);

    // The element input `input` (0-based: u<input + 1>) takes of the block it names, by Block.elements: 1 ...
    // MaxSignalWidth, or 0 for the whole signal (no entry, or an entry checkBlockElements refuses).
    uint32_t getInputElement(const BlockComponent& block, uint32_t input);
    // The checks of Block.elements (E7 of docs/architecture.md, "Signal blocks: vector signals"; part of checkBlock), one issue per bad entry, at most
    // MaxBlockInputs: a key that is not exactly "u" and 1 ... the number of inputs without leading zeros; a value that
    // is not a whole number 1 ... MaxSignalWidth; a value that is no number.
    void checkBlockElements(const BlockComponent& block, std::vector<BlockIssue>& issues);

    // The check across blocks: a value of a spring-damper or a parameter that two actuators write (the later one
    // in scene order is refused: each pass would overwrite the other's value) - also where one writes the value
    // directly and the other through a parameter that the value is run-bound to (Bindings); and a warning, at the
    // first actuator that sets a parameter, when drivers use that parameter (their targets then follow the actuator's
    // value, jumps included). Several actuators on one body's force add up and are not refused. Linear in the
    // entities and the actuators (the drivers looked up once per actuated parameter).
    struct ActuatorIssue
    {
        Entity Block = NullEntity;
        BlockIssue Issue;
    };
    std::vector<ActuatorIssue> checkActuators(const Scene& scene);
}
