#include "gravity.h"

#include "mse/scene/components.h"
#include "mse/scene/scene.h"

namespace mse
{
    GravitySummary resolveSceneGravity(const Scene& scene)
    {
        GravitySummary summary;
        Uuid firstEntity;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const ForceComponent* force = scene.TryGet<ForceComponent>(entity);
            if(force == nullptr || force->Type != ForceType::GRAVITY)
            {
                continue;
            }
            const Uuid id = scene.GetId(entity);
            if(firstEntity.IsNil())
            {
                firstEntity = id;
            }
            ++summary.EntityCount;
            if(force->Enabled)
            {
                if(summary.PrimaryEntity.IsNil())
                {
                    summary.PrimaryEntity = id;
                }
                ++summary.EnabledCount;
                summary.Effective += force->Acceleration;
            }
        }
        if(summary.EntityCount > 0)
        {
            summary.FromEntities = true;
            if(summary.PrimaryEntity.IsNil())
            {
                summary.PrimaryEntity = firstEntity;
            }
        }
        else
        {
            summary.FromEntities = false;
            summary.Effective = scene.GetSettings().Gravity;
        }
        if(scene.GetSettings().Dimension == ModelDimension::PLANAR)
        {
            summary.Effective.z = 0.0;
        }
        return summary;
    }
}
