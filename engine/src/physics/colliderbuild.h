#pragma once

#include <cstdint>
#include <vector>

#include "collidershape.h"
#include "mse/asset/assetregistry.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"

// From a scene to the colliders of a world: which entities, on which bodies, at which poses, with which shapes,
// and what is wrong with them. PhysicsWorld::Create and checkColliders both run this.
namespace mse
{
    struct BuiltCollider
    {
        ColliderInfo Info;
        ColliderShapeData Shape;
        // Index into BuiltWorld::Owners of the entity with the Body it belongs to, or NoBody.
        uint32_t Owner = NoBody;
        // The shape's pose relative to its moving body; for a static collider its world pose.
        ShapePose Local;
        // The shape's world pose in the scene.
        ShapePose World;
    };

    struct BuiltBody
    {
        Uuid Id;
        ShapePose Pose;
    };

    struct BuiltWorld
    {
        std::vector<BuiltCollider> Colliders;
        // The moving bodies that carry colliders, in scene order; ColliderInfo::Body is an index into it.
        std::vector<BuiltBody> Bodies;
        // Every entity with a Body, ground or not.
        std::vector<Uuid> Owners;
        // Pairs of owners that a joint connects: (smaller index << 32) | larger index, sorted.
        std::vector<uint64_t> Connections;
    };

    // Returns false if an error was added to `issues` (the world is then not usable).
    bool buildColliders(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues, BuiltWorld& world);

    // The rules for a pair, except the kinds of the two shapes: one of them moves, different bodies, layers and
    // masks, joints.
    bool pairPassesFilter(const BuiltWorld& world, const BuiltCollider& first, const BuiltCollider& second);
    // Whether the collision library has a test for the two kinds of shape: one of them must be convex.
    bool pairHasTest(const BuiltCollider& first, const BuiltCollider& second);
}
