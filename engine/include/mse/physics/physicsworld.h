#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mse/asset/assetregistry.h"
#include "mse/core/uuid.h"
#include "mse/physics/contact.h"
#include "mse/scene/components.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"

// The collision world of a scene: its colliders as shapes at poses, the pairs that touch, what changed since the
// step before, and questions about the geometry (rays, overlaps, sweeps). docs/architecture.md, "physics", has the
// rules in full; in short:
//   - Colliders are the enabled Collider components in scene order; a collider's index is its place among them.
//   - A collider belongs to the nearest entity with a Body on the way up to the root (itself included) and moves
//     rigidly with it. Under the ground body or under no body it is static.
//   - The shape is Collider.size scaled by the entity's world scale, at the entity's world transform, then
//     Collider.offset (in the entity's axes, scaled), then Collider.rotation.
//   - Two colliders are tested only if at least one moves, they are on different bodies, each has the other's
//     layer in its mask, their bodies are not connected by a joint (unless both say collide_connected), and one
//     of them is convex (mesh against mesh, mesh against plane and plane against plane are not tested).
//   - A contact is an overlap: there is nothing before the shapes touch, and nothing between two steps.
// Everything is single-threaded and deterministic: the same scene and the same poses give the same bits.
namespace mse
{
    // NoBody is defined in mse/physics/contact.h.
    inline constexpr uint32_t NoCollider = 0xffffffffu;
    // Most hits a query returns, whatever it is asked for.
    inline constexpr uint32_t MaxQueryHits = 256;

    // Bounds of a world. Going beyond one is an error with its message, never a silent cut.
    struct PhysicsLimits
    {
        uint32_t MaxColliders = 4096;
        // Pairs that touch in one step.
        uint32_t MaxContacts = 4096;
        // Vertices of the mesh a convex hull is made of.
        uint32_t MaxHullPoints = 100000;
        uint32_t MaxMeshTriangles = 1000000;
    };

    struct ColliderInfo
    {
        Uuid Entity;
        std::string Name;
        ColliderShape Shape = ColliderShape::BOX;
        // Index of the moving body it belongs to (GetBodyId), or NoBody for a static collider.
        uint32_t Body = NoBody;
        // The entity with the Body component it belongs to (the ground body for a static collider under it); nil
        // if there is none.
        Uuid BodyEntity;
        int32_t Layer = 0;
        int32_t Mask = 65535;
        bool CollideConnected = false;
        ColliderResponse Response = ColliderResponse::NONE;
        // Collider.size times the entity's world scale, with the meaning it has for the shape. For a convex hull
        // and a mesh: the half extents of the box around the geometry in the shape's own axes.
        Vec3 Size = Vec3(0.0);
        // Convex hull: vertices of the hull; mesh: triangles of the mesh; otherwise 0.
        uint32_t Elements = 0;
    };

    // An axis-aligned box in world coordinates. A plane has none: Infinite is set and the box is empty.
    struct ColliderBounds
    {
        Vec3 Min = Vec3(0.0);
        Vec3 Max = Vec3(0.0);
        bool Infinite = false;
    };

    // Which colliders a query looks at. Disabled colliders are not in the world; static ones are always looked at;
    // the rules for pairs (bodies, joints) do not apply to queries.
    struct QueryFilter
    {
        // Bit i: colliders of layer i.
        uint32_t Layers = 0xffffu;
        // Colliders of this entity are skipped; nil: none.
        Uuid Ignore;
    };

    // The shape of an overlap or sweep query: SPHERE, BOX, CAPSULE or CYLINDER with Size as a Collider's.
    struct QueryShape
    {
        ColliderShape Shape = ColliderShape::SPHERE;
        Vec3 Size = Vec3(0.5);
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
    };

    // Where a ray meets a collider first. Normal is the surface's outward normal there (for a mesh: of the
    // triangle's front side; triangles are hit from the front only). A ray that starts inside a convex shape or
    // below a plane hits at Distance 0 with Normal against the ray's direction.
    struct RayHit
    {
        uint32_t Collider = NoCollider;
        Uuid Entity;
        double Distance = 0.0;
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
    };

    // A collider the query shape overlaps. Normal points from the query shape to the collider; Depth and Position
    // are those of the deepest point, as in a Contact.
    struct OverlapHit
    {
        uint32_t Collider = NoCollider;
        Uuid Entity;
        double Depth = 0.0;
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
    };

    // Where the moved query shape first touches a collider: Distance along the direction, the point of contact and
    // the normal from the query shape to the collider. A collider the shape overlaps at the start is hit at
    // Distance 0.
    struct SweepHit
    {
        uint32_t Collider = NoCollider;
        Uuid Entity;
        double Distance = 0.0;
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
    };

    class PhysicsWorld
    {
        public:
        struct Impl;

        // Builds the world of a scene: every enabled collider, bodies at the scene's transforms. `assets` may be
        // nullptr (a convex hull or mesh collider is then an error). Errors and warnings go to `issues` (at most
        // MaxSceneIssues; they name the entity, "Collider" and the field). Returns nullptr if there is an error.
        // A scene without colliders gives a world with none.
        static std::unique_ptr<PhysicsWorld> Create(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues);
        ~PhysicsWorld();
        PhysicsWorld(const PhysicsWorld&) = delete;
        PhysicsWorld& operator=(const PhysicsWorld&) = delete;

        const PhysicsLimits& GetLimits() const;
        uint32_t GetColliderCount() const;
        const ColliderInfo& GetCollider(uint32_t collider) const;
        // The first collider of an entity, or NoCollider.
        uint32_t FindCollider(const Uuid& entity) const;
        // World position and orientation of the shape's origin at the current pose of its body.
        void GetColliderPose(uint32_t collider, Vec3& position, Quat& rotation) const;
        ColliderBounds GetColliderBounds(uint32_t collider) const;

        // The moving bodies that carry colliders, in scene order.
        uint32_t GetBodyCount() const;
        const Uuid& GetBodyId(uint32_t body) const;
        // NoBody if the entity is no such body.
        uint32_t FindBody(const Uuid& entity) const;
        // World position and orientation of the body's origin. The rotation is normalized; a rotation of length 0
        // or a value that is not finite is refused (false, nothing changes).
        bool SetBodyPose(uint32_t body, const Vec3& position, const Quat& rotation);
        void GetBodyPose(uint32_t body, Vec3& position, Quat& rotation) const;
        // World frame, at the body's origin. Used for Contact::ApproachSpeed only. False if not finite.
        bool SetBodyVelocity(uint32_t body, const Vec3& linear, const Vec3& angular);

        // Finds the contacts at the current poses and the events against the previous Update. Returns false if
        // there are more touching pairs than PhysicsLimits::MaxContacts (GetError says so); the contacts and events
        // are then empty and the next Update begins every contact anew. Allocates nothing.
        bool Update(uint64_t step, double time);
        const std::string& GetError() const;
        // Forgets the previous step: the next Update reports every touching pair as BEGIN.
        void ResetContacts();
        // The touching pairs of the last Update, ordered by (ColliderA, ColliderB).
        std::span<const Contact> GetContacts() const;
        // BEGIN, PERSIST and END of the last Update, ordered by (ColliderA, ColliderB).
        std::span<const ContactEvent> GetEvents() const;

        // The queries do not change the world. Each returns false and sets `error` on wrong input: a value that is
        // not finite, a direction of length 0, a distance or size that is not greater than 0, a shape that is no
        // query shape, maxHits 0. `maxHits` is clamped to MaxQueryHits; `truncated` says that there were more hits
        // than were returned.

        // The colliders a ray meets, each at its first point, nearest first (equal distances: by collider index).
        bool CastRay(const Vec3& origin, const Vec3& direction, double maxDistance, const QueryFilter& filter, uint32_t maxHits, std::vector<RayHit>& hits, bool& truncated, std::string& error) const;
        // The colliders the shape overlaps, by collider index.
        bool Overlap(const QueryShape& shape, const QueryFilter& filter, uint32_t maxHits, std::vector<OverlapHit>& hits, bool& truncated, std::string& error) const;
        // The colliders the shape touches when it is moved along the direction without turning, nearest first
        // (equal distances: by collider index).
        bool Sweep(const QueryShape& shape, const Vec3& direction, double maxDistance, const QueryFilter& filter, uint32_t maxHits, std::vector<SweepHit>& hits, bool& truncated, std::string& error) const;

        // For the module's own sources (engine/src/physics); the type is not defined outside them.
        const Impl& GetImpl() const;

        private:
        PhysicsWorld();

        std::unique_ptr<Impl> mImpl;
    };

    // Counters for tests, over the life of the process: the allocations the collision library made through its own
    // allocator (it does not use operator new), and how often it reported a failed assertion or wrote a trace line
    // (both are logged as errors; neither may happen).
    uint64_t getPhysicsAllocationCount();
    uint32_t getPhysicsAssertCount();
    uint32_t getPhysicsTraceCount();
}
