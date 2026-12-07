#pragma once

#include <string>
#include <vector>

#include "mse/asset/assetregistry.h"
#include "mse/asset/meshdata.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"

namespace mse
{
    // What PhysicsWorld::Create would say about the colliders of a scene, without keeping a world: the same code
    // runs, so the issues are the same, in the same order. Every issue names the entity, the component "Collider"
    // and, where one field is at fault, the field. Returns false if there is an error (a world could not be built).
    // `assets` may be nullptr; a convex hull or mesh collider is then an error.
    bool checkColliders(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues);

    // What a convex hull (ColliderShape::CONVEX_HULL) or mesh (ColliderShape::MESH) collider would make of a
    // geometry: all parts of `mesh`, scaled by `scale`. Returns false and sets `error` if no shape can be built
    // from it; `warnings` gets what was changed on the way (a hull reduced to fewer vertices, triangles dropped).
    // For importers and tests; a scene's colliders go through checkColliders.
    bool checkColliderGeometry(const MeshData& mesh, ColliderShape shape, const Vec3& scale, const PhysicsLimits& limits, std::string& error, std::vector<std::string>& warnings);
}
