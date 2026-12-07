#include "contactresponse.h"

#include <algorithm>
#include <cmath>

#include "mse/core/json.h"

namespace mse
{
    namespace
    {
        const char* const ComponentName = "Collider";

        void warn(std::vector<SceneIssue>& issues, const Uuid& entity, const char* field, std::string message)
        {
            if(issues.size() < MaxSceneIssues)
            {
                issues.push_back({IssueSeverity::WARNING, entity, ComponentName, field, std::move(message)});
            }
        }

        Vec3 velocityAt(uint32_t body, const Vec3& point, std::span<const Vec3> positions, std::span<const Vec3> linear, std::span<const Vec3> angular)
        {
            if(body == NoBody)
            {
                return Vec3(0.0);
            }
            return linear[body] + glm::cross(angular[body], point - positions[body]);
        }
    }

    double combineInSeries(double first, double second)
    {
        if(!(first > 0.0) || !(second > 0.0))
        {
            return 0.0;
        }
        return first * second / (first + second);
    }

    double computePenaltyForce(double stiffness, double damping, double depth, double rate, double stepSize, double prediction)
    {
        return std::max(0.0, stiffness * (depth + prediction * stepSize * rate) + damping * rate);
    }

    bool mapPhysicsBodies(const PhysicsWorld& world, const SimModelInfo& info, std::vector<uint32_t>& modelBodies)
    {
        modelBodies.assign(world.GetBodyCount(), NoBody);
        for(uint32_t body = 0; body < world.GetBodyCount(); ++body)
        {
            for(uint32_t index = 0; index < info.Bodies.size(); ++index)
            {
                if(info.Bodies[index].Id == world.GetBodyId(body))
                {
                    modelBodies[body] = index;
                    break;
                }
            }
            if(modelBodies[body] == NoBody)
            {
                return false;
            }
        }
        return true;
    }

    void collectPenaltyColliders(const Scene& scene, const PhysicsWorld& world, std::span<const uint32_t> modelBodies, std::vector<PenaltyCollider>& colliders)
    {
        colliders.assign(world.GetColliderCount(), PenaltyCollider());
        for(uint32_t index = 0; index < world.GetColliderCount(); ++index)
        {
            const ColliderInfo& collider = world.GetCollider(index);
            PenaltyCollider& out = colliders[index];
            out.Body = collider.Body < modelBodies.size() ? modelBodies[collider.Body] : NoBody;
            const ColliderComponent* component = scene.TryGet<ColliderComponent>(scene.FindEntity(collider.Entity));
            if(component != nullptr && component->Response == ColliderResponse::PENALTY)
            {
                out.Responds = true;
                out.Stiffness = component->Stiffness;
                out.Damping = component->Damping;
            }
        }
    }

    bool addPenaltyForces(const Contact& contact, std::span<const PenaltyCollider> colliders, std::span<const Vec3> positions, std::span<const Vec3> linear, std::span<const Vec3> angular, double stepSize, std::span<BodyWrench> wrenches)
    {
        const PenaltyCollider& a = colliders[contact.ColliderA];
        const PenaltyCollider& b = colliders[contact.ColliderB];
        if(!a.Responds || !b.Responds || contact.PointCount == 0)
        {
            return false;
        }
        //every point is a spring and a damper of its own: the pair's values are not shared out among the points
        //(contactresponse.h says why)
        const double stiffness = combineInSeries(a.Stiffness, b.Stiffness);
        const double damping = combineInSeries(a.Damping, b.Damping);
        if(!(stiffness > 0.0) && !(damping > 0.0))
        {
            return false;
        }
        for(uint32_t i = 0; i < contact.PointCount; ++i)
        {
            const ContactPoint& point = contact.Points[i];
            const double rate = glm::dot(velocityAt(a.Body, point.Position, positions, linear, angular) - velocityAt(b.Body, point.Position, positions, linear, angular), point.Normal);
            const Vec3 force = computePenaltyForce(stiffness, damping, point.Depth, rate, stepSize) * point.Normal;
            if(b.Body != NoBody)
            {
                wrenches[b.Body].Force += force;
                wrenches[b.Body].Torque += glm::cross(point.Position - positions[b.Body], force);
                wrenches[b.Body].Touched = true;
            }
            if(a.Body != NoBody)
            {
                wrenches[a.Body].Force -= force;
                wrenches[a.Body].Torque -= glm::cross(point.Position - positions[a.Body], force);
                wrenches[a.Body].Touched = true;
            }
        }
        return true;
    }

    void checkPenaltyResponse(const PhysicsWorld& world, const SimModelInfo& info, std::span<const PenaltyCollider> colliders, std::vector<SceneIssue>& issues)
    {
        //a kinematic model applies no response (and the scene's validation refuses the value there)
        if(info.Analysis != AnalysisType::DYNAMIC)
        {
            return;
        }
        for(uint32_t index = 0; index < colliders.size(); ++index)
        {
            const PenaltyCollider& collider = colliders[index];
            if(!collider.Responds)
            {
                continue;
            }
            const ColliderInfo& named = world.GetCollider(index);
            if(!(collider.Stiffness > 0.0) && !(collider.Damping > 0.0))
            {
                warn(issues, named.Entity, "stiffness", "the collider '" + named.Name + "' has a penalty response with stiffness 0 and damping 0: its contacts are reported, and no force acts");
                continue;
            }
            //a static collider has no mass to compare with: the other collider of each of its pairs is checked
            if(collider.Body == NoBody || !(info.Bodies[collider.Body].Mass > 0.0))
            {
                continue;
            }
            const double mass = info.Bodies[collider.Body].Mass;
            const double stiffnessRate = std::sqrt(collider.Stiffness / mass) * info.StepSize;
            if(stiffnessRate > MaxPenaltyStiffnessRate)
            {
                const double largest = mass * (MaxPenaltyStiffnessRate / info.StepSize) * (MaxPenaltyStiffnessRate / info.StepSize);
                warn(issues, named.Entity, "stiffness",
                     "the contact stiffness " + formatDouble(collider.Stiffness) + " of the collider '" + named.Name + "' is too high for the step size: sqrt(stiffness / mass) * step size is " + formatDouble(stiffnessRate) + ", above " + formatDouble(MaxPenaltyStiffnessRate)
                         + ", where a contact can gain energy; with the mass " + formatDouble(mass) + " and the step size " + formatDouble(info.StepSize) + " a stiffness up to " + formatDouble(largest) + " stays below it, or a smaller step size");
            }
            const double dampingRate = collider.Damping * info.StepSize / mass;
            if(dampingRate > MaxPenaltyDampingRate)
            {
                warn(issues, named.Entity, "damping",
                     "the contact damping " + formatDouble(collider.Damping) + " of the collider '" + named.Name + "' is too high for the step size: damping * step size / mass is " + formatDouble(dampingRate) + ", above " + formatDouble(MaxPenaltyDampingRate)
                         + ", where a contact can gain energy; with the mass " + formatDouble(mass) + " and the step size " + formatDouble(info.StepSize) + " a damping up to " + formatDouble(MaxPenaltyDampingRate * mass / info.StepSize) + " stays below it, or a smaller step size");
            }
        }
    }
}
