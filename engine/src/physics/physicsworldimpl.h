#pragma once

#include <string>
#include <unordered_map>
#include <vector>

#include "colliderbuild.h"
#include "mse/physics/physicsworld.h"

namespace mse
{
    // What a PhysicsWorld holds. All storage that Update writes is sized when the world is created.
    struct PhysicsWorld::Impl
    {
        PhysicsLimits Limits;
        // The colliders (their World pose is the current one), the bodies' identifiers, the joints' connections.
        BuiltWorld Built;
        // Per collider: the current world box.
        std::vector<ColliderBounds> Bounds;
        // Per body: the current pose and velocity, and its colliders.
        std::vector<ShapePose> BodyPoses;
        std::vector<Vec3> Linear;
        std::vector<Vec3> Angular;
        std::vector<std::vector<uint32_t>> BodyColliders;
        // The colliders that have a box, kept in the order of the boxes' lower x between steps, and the planes.
        std::vector<uint32_t> Sorted;
        std::vector<uint32_t> Planes;
        // The contacts of the last Update are Contacts[Current]; the other vector holds the ones before.
        std::vector<Contact> Contacts[2];
        uint32_t Current = 0;
        std::vector<ContactEvent> Events;
        std::string Error;
        std::unordered_map<Uuid, uint32_t> ColliderOf;
        std::unordered_map<Uuid, uint32_t> BodyOf;
    };
}
