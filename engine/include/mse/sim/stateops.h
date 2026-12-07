#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/scene/scene.h"
#include "mse/scene/state.h"
#include "mse/sim/recording.h"

namespace mse
{
    // Result of matching a SimStateSnapshot's body entries against a target Scene's non-ground bodies.
    struct StateMatchReport
    {
        uint32_t ModelBodyCount = 0;
        uint32_t SnapshotBodyCount = 0;
        uint32_t MatchedById = 0;
        uint32_t MatchedByName = 0;
        std::vector<std::string> MissingInSnapshot;
        std::vector<std::string> ExtraInSnapshot;
        bool DimensionMismatch = false;
    };

    // Result of checking constraint assembly and velocity consistency of a SimStateSnapshot against a Scene at t = 0.
    struct StateAssemblyReport
    {
        bool Checked = false;
        bool Valid = false;
        double MaxConstraintError = 0.0;
        double MaxVelocityError = 0.0;
        std::string WorstConstraint;
        std::string Message;
        StateMatchReport Match;
    };

    // Captures non-ground body poses (and initial velocities when dynamic) from `scene` at t = 0.
    SimStateSnapshot captureStateFromScene(const Scene& scene, const Uuid& id, std::string name, std::string notes = {});

    // Captures non-ground body poses and raw velocities (body-local omega' in 3D, (0, 0, omega_z) in 2D) from one
    // sample of `recording`, preserving planar Z coordinates from `scene` when bodies exist there.
    bool captureStateFromRecording(const Scene& scene, const SimRecording& recording, uint32_t sample, const Uuid& id, std::string name, std::string notes, SimStateSnapshot& out, std::string& error);

    // Applies `state` onto `scene` in hierarchy order (parents before children), skipping ground bodies, matching by
    // EntityId then unique Name, preserving planar Z and Transform.Scale, and syncing Body.UseAngle/Body.Angle in 2D.
    bool applyStateToScene(Scene& scene, const SimStateSnapshot& state, bool applyVelocities, StateMatchReport* report, std::string& error);

    // Prepares a cloned start scene for simulation/validation/Jacobian: applies parameter bindings first, then applies
    // `overrideState` (if provided) or `scene.GetStartState()` when non-nil.
    bool prepareStartScene(Scene& scene, const std::optional<Uuid>& overrideState, StateMatchReport* report, std::string& error);

    // Evaluates assembly (||C||_inf and ||Cq*qd + Ct||_inf at t = 0) of `state` on a bound clone of `scene`.
    StateAssemblyReport evaluateStateAssembly(const Scene& scene, const SimStateSnapshot& state);
}
