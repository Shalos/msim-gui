#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "mse/core/json.h"
#include "mse/editor/session.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"

// What the commands of the simulation (simcommands.cpp) and of the collision world (physicscommands.cpp) share, so
// that sim.validate and physics.validate say the same about the same colliders. Private to the editor library.
namespace mse::editor
{
    // The collision world of the session's document: every enabled Collider at the document's transforms, with
    // hull and mesh shapes from the session's asset registry and the limits a run has. `issues` gets what the
    // world says about the colliders - PhysicsWorld::Create's issues, which are checkColliders': the same code
    // builds the shapes, and it runs once. Returns nullptr if there is an error. Asking loads mesh assets into the
    // registry's cache (as asset.list does) and changes nothing else of the session.
    std::unique_ptr<PhysicsWorld> buildDocumentWorld(EditorSession& session, std::vector<SceneIssue>& issues);

    // Issues as sim.validate and physics.validate return them: severity, entity (identifier or null), component,
    // field, message and the entity's name in `scene` (null if it has none there). Counts the errors and warnings.
    Json sceneIssuesJson(const Scene& scene, std::span<const SceneIssue> issues, uint32_t& errors, uint32_t& warnings);
}
