#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"
#include "mse/scene/signalports.h"

namespace mse
{
    // What the simulation makes of a scene, before anything is built: whether it is a model msim-core can simulate,
    // what is wrong with it if not, and how many degrees of freedom it has.
    struct ModelReport
    {
        // No issue of severity ERROR: the model can be built and run.
        bool Valid = false;
        // The issues of validateScene and of the model rules below, in that order.
        std::vector<SceneIssue> Issues;
        // Bodies, the ground included.
        uint32_t Bodies = 0;
        // Coordinates in which the degrees of freedom are counted: 3 per body in a planar model (x, y, the angle),
        // 6 in a spatial one (the position and three rotations).
        uint32_t Coordinates = 0;
        uint32_t Joints = 0;
        uint32_t Drivers = 0;
        // Enabled spring-dampers (a disabled one is left out of the model).
        uint32_t SpringDampers = 0;
        uint32_t Points = 0;
        // Constraint equations: the ground's (it is held by a fixed joint), the joints' and the drivers'.
        uint32_t ConstraintEquations = 0;
        // Coordinates minus constraint equations. Negative: more equations than coordinates.
        int32_t DegreesOfFreedom = 0;
        // The count in words: what was counted and what the number means for the kind of analysis.
        std::string Explanation;
        // Set by SimModel::Create for a model that was built: the largest constraint violation and the largest
        // violation of the velocity constraints at the start (0 if not evaluated).
        double InitialConstraintError = 0.0;
        double InitialVelocityError = 0.0;
    };

    // The model rules, on top of validateScene (an error there is an error here):
    //   - exactly one body is the ground; msim-core's first body must be the fixed ground (its bug B43), and the
    //     model is built that way;
    //   - a spatial kinematic analysis is refused: msim-core's 3-D kinematic solver is unfinished (its bug B24);
    //   - a kinematic model has exactly as many constraint equations as coordinates, a dynamic one not more;
    //   - a fixed joint holds its body i to the ground: its body j must be the ground, its body i not;
    //   - a joint that needs an axis has one (qi differs from pi; in a spatial model also qj from pj), and a
    //     distance joint has a length above 0;
    //   - a driver does not drive the ground, and no coordinate of a body is driven twice; a driver's expression is
    //     finite at t = 0;
    //   - the bodies of a planar model are not rotated out of the XY plane (and a warning, not an error: Body.angle,
    //     where it is used, and the transform's rotation show the same direction);
    //   - the kinematic tolerance of a planar kinematic model is below 5 (msim-core's limit).
    // The report is complete (counts and explanation) even when the model is not valid, as far as the scene's
    // references allow.
    ModelReport checkModel(const Scene& scene);
}
