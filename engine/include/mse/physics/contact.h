#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/scene/components.h"

// What the collision world (physicsworld.h) reports about two colliders that touch, and the bounded list of such
// events that a simulation run records. Lengths are in the model's units, positions and directions in world
// coordinates. A collider is named by its index in the world it belongs to (PhysicsWorld::GetCollider).
namespace mse
{
    // Sentinel for an unset body index (static collider or optional reaction body of a force element).
    inline constexpr uint32_t NoBody = 0xffffffffu;

    // Most contact points kept for one pair of colliders.
    inline constexpr uint32_t MaxContactPoints = 4;

    enum class ContactPhase : uint8_t
    {
        BEGIN,
        PERSIST,
        END
    };

    // One point of a contact. Position lies midway between the two surfaces; Normal has length 1 and points from
    // collider A to collider B; Depth is how far the two shapes overlap there along the normal (greater than 0).
    struct ContactPoint
    {
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
        double Depth = 0.0;
    };

    // Two colliders that touch at a step.
    struct Contact
    {
        // ColliderA < ColliderB.
        uint32_t ColliderA = 0;
        uint32_t ColliderB = 0;
        // BEGIN at the first step of the contact, PERSIST afterwards.
        ContactPhase Phase = ContactPhase::BEGIN;
        // The deepest point's.
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
        double Depth = 0.0;
        // Velocity of A's body relative to B's at Position along the normal: greater than 0 while they close in.
        // From the velocities given with PhysicsWorld::SetBodyVelocity (0 until they are set).
        double ApproachSpeed = 0.0;
        // The deepest points of the pair, deepest first; Points[0] is the point above.
        uint32_t PointCount = 0;
        ContactPoint Points[MaxContactPoints];
        // The deepest the pair has been since the contact began.
        double MaxDepth = 0.0;
        // Step and time of the contact's BEGIN.
        uint64_t BeginStep = 0;
        double BeginTime = 0.0;
    };

    // What happened to a pair of colliders at a step: its contact began, went on, or ended.
    struct ContactEvent
    {
        uint64_t Step = 0;
        double Time = 0.0;
        ContactPhase Phase = ContactPhase::BEGIN;
        uint32_t ColliderA = 0;
        uint32_t ColliderB = 0;
        // Of the step's deepest point; for END the values of the last step at which the pair touched.
        Vec3 Position = Vec3(0.0);
        Vec3 Normal = Vec3(0.0);
        double Depth = 0.0;
        double ApproachSpeed = 0.0;
        // The deepest so far in this contact (END: of the whole contact).
        double MaxDepth = 0.0;
        uint64_t BeginStep = 0;
        double BeginTime = 0.0;
    };

    // Events a ContactLog holds unless told otherwise, and the most it can be told to hold (an event is 120 bytes).
    inline constexpr uint32_t DefaultContactEventLimit = 262144;
    inline constexpr uint32_t MaxContactEventLimit = 4194304;

    // A collider as a log remembers it: enough to name the entity when the world it came from is gone.
    struct ContactLogCollider
    {
        Uuid Entity;
        std::string Name;
    };

    // The contact events of a run: a list with a capacity that never grows beyond it, and the table of the colliders
    // the events' indices refer to. A run records the BEGIN and END events (PERSIST happens at every step in
    // between and would grow with the length of the run); the log itself takes whatever it is given.
    class ContactLog
    {
        public:
        // `capacity` is clamped to MaxContactEventLimit.
        explicit ContactLog(uint32_t capacity = DefaultContactEventLimit);

        // The colliders by index; replaces the table.
        void SetColliders(std::vector<ContactLogCollider> colliders);
        std::span<const ContactLogCollider> GetColliders() const;

        // Makes room for `count` events (at most the capacity) now, so that appending them does not allocate.
        void Reserve(uint32_t count);
        // Adds an event at the end. Returns false, and adds nothing, if the log is full.
        bool Append(const ContactEvent& event);
        std::span<const ContactEvent> GetEvents() const;
        uint32_t GetCapacity() const;
        bool IsFull() const;
        // Forgets the events; the capacity and the colliders stay.
        void Clear();

        private:
        uint32_t mCapacity;
        std::vector<ContactEvent> mEvents;
        std::vector<ContactLogCollider> mColliders;
    };
}
