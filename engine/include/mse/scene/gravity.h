#pragma once

#include <cstdint>

#include "mse/core/uuid.h"
#include "mse/scene/components.h"

namespace mse
{
    class Scene;

    // Effective gravitational acceleration of a scene. When one or more Force entities of type GRAVITY exist in the
    // scene, their enabled accelerations are summed (so a single disabled Gravity entity yields zero rather than
    // falling back to SimSettings.gravity). Otherwise SimSettings.gravity is used. In planar models the z component
    // is always masked to 0.
    struct GravitySummary
    {
        Vec3 Effective = Vec3(0.0);
        bool FromEntities = false;
        uint32_t EntityCount = 0;
        uint32_t EnabledCount = 0;
        Uuid PrimaryEntity;
    };

    GravitySummary resolveSceneGravity(const Scene& scene);
}
