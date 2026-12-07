#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mse/core/expression.h"
#include "mse/core/uuid.h"
#include "mse/scene/scene.h"

namespace mse
{
    enum class IssueSeverity : uint8_t
    {
        WARNING,
        ERROR
    };

    // Something in a scene that is wrong (ERROR: the scene cannot be simulated as it is) or suspicious (WARNING).
    struct SceneIssue
    {
        IssueSeverity Severity = IssueSeverity::ERROR;
        // The entity the issue is on; nil for the settings.
        Uuid Entity;
        // Names of the reflection table; Field may be empty for an issue with the component as a whole.
        std::string Component;
        std::string Field;
        std::string Message;
    };

    // Most issues validateScene returns; if there are more, the last entry says so.
    inline constexpr uint32_t MaxSceneIssues = 1000;

    // Checks what the reflection table can say about a scene, in entity order:
    //   - every field value against its range;
    //   - every reference: it names an existing entity, that entity has the component the field asks for, and a
    //     reference that is needed is set;
    //   - every enumeration value can be used in the scene's model kind (no spherical joint in a planar model);
    //   - every expression parses with the parameters of the settings, and the parameters have valid names;
    //   - a joint does not connect a body with itself;
    //   - an element's attachment points (mse/scene/attachment.h): each lies below a body, on the body its body field
    //     names, and two points of one element are on two bodies; an entity with an AttachmentPoint has no Body;
    //   - every binding of a Bindings component (mse/scene/fieldbinding.h, checkBindings), field "fields/<key>";
    //   - every signal block (mse/scene/blockrules.h, checkBlock), the actuators together (checkActuators) and the
    //     widths of the blocks' signals (mse/scene/blockwidths.h: E1-E6, after everything else).
    // Whether the model can be assembled and how many degrees of freedom it has is the simulation's check.
    std::vector<SceneIssue> validateScene(const Scene& scene);

    // The number-valued parameters of the settings, as Expression::Parse takes them.
    std::vector<ExpressionParameter> getExpressionParameters(const SimSettings& settings);
}
