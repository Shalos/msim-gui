#include <string>

#include "mse/physics/physicsworld.h"
#include "mse/sim/simrunner.h"

#include "binding.h"
#include "luastate.h"
#include "runstate.h"

// The physics group of the script API: questions to the collision world of the run (rays, overlaps, sweeps) and
// the pairs that touch at the current step. The world is the run's; the queries do not change it.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        bool getWorld(ScriptCall& call, const PhysicsWorld*& world)
        {
            const SimRunner* runner = call.GetEnvironment().Runner;
            world = runner != nullptr ? runner->GetPhysicsWorld() : nullptr;
            if(world == nullptr)
            {
                return call.Fail("{}: the run has no collision world", call.GetFunction().Name);
            }
            return true;
        }

        template <typename Hit>
        void addHit(std::vector<ScriptRecordField>& fields, const Hit& hit)
        {
            fields.push_back(scriptRecordEntity("entity", hit.Entity));
            fields.push_back(scriptRecordNumber("distance", hit.Distance));
            fields.push_back(scriptRecordVec3("position", hit.Position));
            fields.push_back(scriptRecordVec3("normal", hit.Normal));
        }

        constexpr uint32_t FieldsPerHit = 4;

        bool castRay(ScriptCall& call, bool all)
        {
            const PhysicsWorld* world = nullptr;
            if(!getWorld(call, world))
            {
                return false;
            }
            std::vector<RayHit> hits;
            bool truncated = false;
            std::string reason;
            chargeScriptInstructions(call.GetHost(), world->GetColliderCount());
            if(!world->CastRay(call.GetVec3(0), call.GetVec3(1), call.GetNumber(2), QueryFilter(), all ? MaxQueryHits : 1, hits, truncated, reason))
            {
                return call.Fail("{}: {}", call.GetFunction().Name, reason);
            }
            if(all)
            {
                std::vector<ScriptRecordField>& fields = call.ReturnRecordList(FieldsPerHit);
                for(const RayHit& hit : hits)
                {
                    addHit(fields, hit);
                }
            }
            else if(hits.empty())
            {
                call.ReturnNil();
            }
            else
            {
                addHit(call.ReturnRecord(), hits.front());
            }
            return true;
        }

        bool runPhysicsRaycast(ScriptCall& call)
        {
            return castRay(call, false);
        }

        bool runPhysicsRaycastAll(ScriptCall& call)
        {
            return castRay(call, true);
        }

        bool overlap(ScriptCall& call, const QueryShape& shape)
        {
            const PhysicsWorld* world = nullptr;
            if(!getWorld(call, world))
            {
                return false;
            }
            std::vector<OverlapHit> hits;
            bool truncated = false;
            std::string reason;
            chargeScriptInstructions(call.GetHost(), world->GetColliderCount());
            if(!world->Overlap(shape, QueryFilter(), MaxQueryHits, hits, truncated, reason))
            {
                return call.Fail("{}: {}", call.GetFunction().Name, reason);
            }
            // an entity once, in the order of the colliders
            std::vector<Uuid>& entities = call.ReturnEntityList();
            for(const OverlapHit& hit : hits)
            {
                if(entities.empty() || entities.back() != hit.Entity)
                {
                    entities.push_back(hit.Entity);
                }
            }
            return true;
        }

        bool runPhysicsOverlapSphere(ScriptCall& call)
        {
            QueryShape shape;
            shape.Shape = ColliderShape::SPHERE;
            shape.Size = Vec3(call.GetNumber(1));
            shape.Position = call.GetVec3(0);
            return overlap(call, shape);
        }

        bool runPhysicsOverlapBox(ScriptCall& call)
        {
            QueryShape shape;
            shape.Shape = ColliderShape::BOX;
            shape.Size = call.GetVec3(1);
            shape.Position = call.GetVec3(0);
            if(!call.IsNil(2))
            {
                shape.Rotation = call.GetQuat(2);
            }
            return overlap(call, shape);
        }

        bool runPhysicsSweepSphere(ScriptCall& call)
        {
            const PhysicsWorld* world = nullptr;
            if(!getWorld(call, world))
            {
                return false;
            }
            QueryShape shape;
            shape.Shape = ColliderShape::SPHERE;
            shape.Size = Vec3(call.GetNumber(1));
            shape.Position = call.GetVec3(0);
            std::vector<SweepHit> hits;
            bool truncated = false;
            std::string reason;
            chargeScriptInstructions(call.GetHost(), world->GetColliderCount());
            if(!world->Sweep(shape, call.GetVec3(2), call.GetNumber(3), QueryFilter(), 1, hits, truncated, reason))
            {
                return call.Fail("physics.sweep_sphere: {}", reason);
            }
            if(hits.empty())
            {
                call.ReturnNil();
            }
            else
            {
                addHit(call.ReturnRecord(), hits.front());
            }
            return true;
        }

        bool runPhysicsContacts(ScriptCall& call)
        {
            const PhysicsWorld* world = nullptr;
            if(!getWorld(call, world))
            {
                return false;
            }
            const std::span<const Contact> contacts = world->GetContacts();
            chargeScriptInstructions(call.GetHost(), contacts.size() * 4);
            constexpr uint32_t FieldsPerContact = 6;
            std::vector<ScriptRecordField>& fields = call.ReturnRecordList(FieldsPerContact);
            for(const Contact& contact : contacts)
            {
                fields.push_back(scriptRecordEntity("a", world->GetCollider(contact.ColliderA).Entity));
                fields.push_back(scriptRecordEntity("b", world->GetCollider(contact.ColliderB).Entity));
                fields.push_back(scriptRecordVec3("position", contact.Position));
                fields.push_back(scriptRecordVec3("normal", contact.Normal));
                fields.push_back(scriptRecordNumber("depth", contact.Depth));
                fields.push_back(scriptRecordNumber("approach_speed", contact.ApproachSpeed));
            }
            return true;
        }
    }

    void registerScriptPhysicsApi(std::vector<ScriptApiFunction>& api)
    {
        const ScriptApiParam hit = {"hit", T::TABLE | T::NIL, "`entity`, `distance`, `position` (Vec3), `normal` (Vec3); nil if nothing is hit"};
        api.push_back({.Name = "physics.raycast",
                       .Doc = "Where a ray first meets a collider of the run's collision world, at the current state. The normal is the surface's outward normal at the hit. Every function of `physics` needs a run with colliders and raises `the run has no collision world` otherwise.",
                       .Params = {{"origin", T::VEC3, "where the ray starts, world coordinates"}, {"direction", T::VEC3, "its direction (any length above 0)"}, {"max_distance", T::NUMBER, "how far it reaches (above 0)"}},
                       .Returns = {hit},
                       .Example = "local hit = physics.raycast(vec3(0, 5, 0), vec3(0, -1, 0), 100)\nif hit then print(hit.entity:name(), hit.distance) end",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsRaycast});
        api.push_back({.Name = "physics.raycast_all",
                       .Doc = "Every collider a ray meets, each at its first point, nearest first; at most 256 hits.",
                       .Params = {{"origin", T::VEC3, "where the ray starts, world coordinates"}, {"direction", T::VEC3, "its direction (any length above 0)"}, {"max_distance", T::NUMBER, "how far it reaches (above 0)"}},
                       .Returns = {{"hits", T::TABLE, "an array of hit tables as `physics.raycast` returns"}},
                       .Example = "for _, hit in ipairs(physics.raycast_all(vec3(0, 5, 0), vec3(0, -1, 0), 100)) do\n    print(hit.entity:name(), hit.position.y)\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsRaycastAll});
        api.push_back({.Name = "physics.overlap_sphere",
                       .Doc = "The entities whose colliders a sphere overlaps, in the order of the colliders; at most 256.",
                       .Params = {{"center", T::VEC3, "the sphere's centre, world coordinates"}, {"radius", T::NUMBER, "its radius (above 0)"}},
                       .Returns = {{"entities", T::TABLE, "an array of entities"}},
                       .Example = "for _, near in ipairs(physics.overlap_sphere(vec3(0, 0, 0), 2)) do\n    print(near:name())\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsOverlapSphere});
        api.push_back({.Name = "physics.overlap_box",
                       .Doc = "The entities whose colliders a box overlaps, in the order of the colliders; at most 256.",
                       .Params = {{"center", T::VEC3, "the box's centre, world coordinates"}, {"half_extents", T::VEC3, "half its size along its own axes (each above 0)"}, {"rotation", T::QUAT, "its orientation; default: the world's axes", true}},
                       .Returns = {{"entities", T::TABLE, "an array of entities"}},
                       .Example = "local inside = physics.overlap_box(vec3(0, 0.5, 0), vec3(1, 0.5, 1))\nprint(#inside)",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsOverlapBox});
        api.push_back({.Name = "physics.sweep_sphere",
                       .Doc = "Where a sphere that is moved along a direction first touches a collider: the distance it travels, the point of contact and the normal from the sphere to the collider. A collider the sphere overlaps at the start is hit at distance 0.",
                       .Params = {{"origin", T::VEC3, "the sphere's centre at the start"}, {"radius", T::NUMBER, "its radius (above 0)"}, {"direction", T::VEC3, "the direction it moves in (any length above 0)"}, {"max_distance", T::NUMBER, "how far it moves (above 0)"}},
                       .Returns = {hit},
                       .Example = "local hit = physics.sweep_sphere(vec3(0, 5, 0), 0.25, vec3(0, -1, 0), 100)\nif hit then print(hit.distance) end",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsSweepSphere});
        api.push_back({.Name = "physics.contacts",
                       .Doc = "The pairs of colliders that touch at the current step: tables with `a` and `b` (the entities), `position` and `normal` (Vec3, of the deepest point; the normal points from a to b), `depth` and `approach_speed` (above 0 while the two close in).",
                       .Params = {},
                       .Returns = {{"contacts", T::TABLE, "an array of tables"}},
                       .Example = "for _, contact in ipairs(physics.contacts()) do\n    print(contact.a:name(), contact.b:name(), contact.depth)\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runPhysicsContacts});
    }
}
