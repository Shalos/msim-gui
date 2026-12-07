#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/scene/components.h"
#include "mse/scene/scene.h"

// The signals an entity of a model offers, from its components alone - no model is built: the same properties and
// variables, in the same order, as the signal catalogue of a run (mse/analysis/signals.h) lists for the entity
// (signalport_test holds the two equal). Signal blocks (mse/scene/blockwidths.h) take a source's width from it, and
// the node diagram its signal ports.
namespace mse
{
    // Most signal ports one mechanism node shows: its whole properties of more than one variable and every variable
    // on its own. The most is the spatial ground's: 9 whole ports and 55 element ports.
    inline constexpr uint32_t MaxSignalPorts = 64;

    struct SignalVariable
    {
        // "x", "phi", "c1", "value", ...
        std::string Name;
        // As SignalInfo::Unit: "length", "angle", "velocity", "force", "none", ...
        std::string Unit;
    };

    // A property of the catalogue ("position") with its variables in the catalogue's order (x, y, phi).
    struct SignalProperty
    {
        std::string Name;
        std::vector<SignalVariable> Variables;
    };

    // Constraint equations of a joint type: revolute 2 (planar) or 5, prismatic 2 or 5, fixed 3 or 6, spherical 3,
    // cylindrical 4, distance 1, universal 4. A driver has 1.
    uint32_t getJointEquationCount(JointType type, ModelDimension dimension);

    // The properties of the entity's signals, in catalogue order: a body's position, velocity, acceleration,
    // applied_force, constraint_force (the ground's also ground_error, ground_velocity_error, ground_multiplier,
    // ground_force), a joint's joint_error, joint_velocity_error, joint_multiplier (one variable per constraint
    // equation of its type), joint_force_i, joint_force_j, a driver's driver_error, driver_velocity_error,
    // driver_multiplier, driver_effort, driver_target, an enabled spring-damper's spring_damper, a point of
    // interest's point_position, point_velocity, point_acceleration - by the settings' dimension. Empty for an entity
    // without signals (a disabled spring-damper, a block, an entity that does not exist).
    std::vector<SignalProperty> getSignalProperties(const Scene& scene, Entity entity);

    // The property `name` of a list, or nullptr.
    const SignalProperty* findSignalProperty(std::span<const SignalProperty> properties, std::string_view name);

    // The signal ports of a node with these properties: one per property of more than one variable, one per variable.
    uint32_t getSignalPortCount(std::span<const SignalProperty> properties);
}
