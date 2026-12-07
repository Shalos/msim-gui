#include "physicsworld.h"

#include <algorithm>
#include <cmath>
#include <format>

#include "physicsworldimpl.h"

namespace mse
{
    namespace
    {
        bool isFinite(const Vec3& v)
        {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        bool before(const Contact& first, const Contact& second)
        {
            return first.ColliderA != second.ColliderA ? first.ColliderA < second.ColliderA : first.ColliderB < second.ColliderB;
        }

        ContactEvent makeEvent(const Contact& contact, ContactPhase phase, uint64_t step, double time)
        {
            ContactEvent event;
            event.Step = step;
            event.Time = time;
            event.Phase = phase;
            event.ColliderA = contact.ColliderA;
            event.ColliderB = contact.ColliderB;
            event.Position = contact.Position;
            event.Normal = contact.Normal;
            event.Depth = contact.Depth;
            event.ApproachSpeed = contact.ApproachSpeed;
            event.MaxDepth = contact.MaxDepth;
            event.BeginStep = contact.BeginStep;
            event.BeginTime = contact.BeginTime;
            return event;
        }

        // Whether the boxes of two colliders overlap; a plane's "box" is its half-space.
        bool boundsOverlap(const PhysicsWorld::Impl& world, uint32_t first, uint32_t second)
        {
            const ColliderBounds& a = world.Bounds[first];
            const ColliderBounds& b = world.Bounds[second];
            if(a.Infinite || b.Infinite)
            {
                if(a.Infinite && b.Infinite)
                {
                    return true;
                }
                const ShapePose& plane = world.Built.Colliders[a.Infinite ? first : second].World;
                const ColliderBounds& box = a.Infinite ? b : a;
                const Vec3 normal = getPlaneNormal(plane);
                const Vec3 center = 0.5 * (box.Min + box.Max);
                const Vec3 half = 0.5 * (box.Max - box.Min);
                return glm::dot(normal, center - plane.Position) - glm::dot(glm::abs(normal), half) <= 0.0;
            }
            return a.Min.x <= b.Max.x && b.Min.x <= a.Max.x && a.Min.y <= b.Max.y && b.Min.y <= a.Max.y && a.Min.z <= b.Max.z && b.Min.z <= a.Max.z;
        }

        Vec3 velocityAt(const PhysicsWorld::Impl& world, uint32_t body, const Vec3& point)
        {
            if(body == NoBody)
            {
                return Vec3(0.0);
            }
            return world.Linear[body] + glm::cross(world.Angular[body], point - world.BodyPoses[body].Position);
        }

        void placeColliders(PhysicsWorld::Impl& world, uint32_t body)
        {
            const ShapePose& pose = world.BodyPoses[body];
            for(const uint32_t index : world.BodyColliders[body])
            {
                BuiltCollider& collider = world.Built.Colliders[index];
                collider.World.Position = pose.Position + pose.Rotation * collider.Local.Position;
                collider.World.Rotation = glm::normalize(pose.Rotation * collider.Local.Rotation);
                world.Bounds[index] = computeShapeBounds(collider.Shape, collider.World);
            }
        }
    }

    PhysicsWorld::PhysicsWorld()
        : mImpl(std::make_unique<Impl>())
    {
    }

    PhysicsWorld::~PhysicsWorld() = default;

    std::unique_ptr<PhysicsWorld> PhysicsWorld::Create(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues)
    {
        std::unique_ptr<PhysicsWorld> result(new PhysicsWorld());
        Impl& world = *result->mImpl;
        world.Limits = limits;
        if(!buildColliders(scene, assets, limits, issues, world.Built))
        {
            return nullptr;
        }
        const uint32_t colliderCount = static_cast<uint32_t>(world.Built.Colliders.size());
        const uint32_t bodyCount = static_cast<uint32_t>(world.Built.Bodies.size());
        world.Bounds.resize(colliderCount);
        world.BodyPoses.resize(bodyCount);
        world.Linear.assign(bodyCount, Vec3(0.0));
        world.Angular.assign(bodyCount, Vec3(0.0));
        world.BodyColliders.resize(bodyCount);
        for(uint32_t body = 0; body < bodyCount; body++)
        {
            world.BodyPoses[body] = world.Built.Bodies[body].Pose;
            world.BodyOf.emplace(world.Built.Bodies[body].Id, body);
        }
        for(uint32_t index = 0; index < colliderCount; index++)
        {
            const BuiltCollider& collider = world.Built.Colliders[index];
            world.Bounds[index] = computeShapeBounds(collider.Shape, collider.World);
            world.ColliderOf.emplace(collider.Info.Entity, index);
            (collider.Shape.Class == ShapeClass::PLANE ? world.Planes : world.Sorted).push_back(index);
            if(collider.Info.Body != NoBody)
            {
                world.BodyColliders[collider.Info.Body].push_back(index);
            }
        }
        world.Contacts[0].reserve(limits.MaxContacts);
        world.Contacts[1].reserve(limits.MaxContacts);
        world.Events.reserve(2ull * limits.MaxContacts);
        // Longer than any message Update writes about a pair, so that not even a failing Update allocates.
        world.Error.reserve(1024);
        return result;
    }

    const PhysicsWorld::Impl& PhysicsWorld::GetImpl() const
    {
        return *mImpl;
    }

    const PhysicsLimits& PhysicsWorld::GetLimits() const
    {
        return mImpl->Limits;
    }

    uint32_t PhysicsWorld::GetColliderCount() const
    {
        return static_cast<uint32_t>(mImpl->Built.Colliders.size());
    }

    const ColliderInfo& PhysicsWorld::GetCollider(uint32_t collider) const
    {
        static const ColliderInfo none;
        return collider < mImpl->Built.Colliders.size() ? mImpl->Built.Colliders[collider].Info : none;
    }

    uint32_t PhysicsWorld::FindCollider(const Uuid& entity) const
    {
        const auto found = mImpl->ColliderOf.find(entity);
        return found != mImpl->ColliderOf.end() ? found->second : NoCollider;
    }

    void PhysicsWorld::GetColliderPose(uint32_t collider, Vec3& position, Quat& rotation) const
    {
        if(collider < mImpl->Built.Colliders.size())
        {
            position = mImpl->Built.Colliders[collider].World.Position;
            rotation = mImpl->Built.Colliders[collider].World.Rotation;
        }
    }

    ColliderBounds PhysicsWorld::GetColliderBounds(uint32_t collider) const
    {
        return collider < mImpl->Bounds.size() ? mImpl->Bounds[collider] : ColliderBounds();
    }

    uint32_t PhysicsWorld::GetBodyCount() const
    {
        return static_cast<uint32_t>(mImpl->Built.Bodies.size());
    }

    const Uuid& PhysicsWorld::GetBodyId(uint32_t body) const
    {
        static const Uuid none;
        return body < mImpl->Built.Bodies.size() ? mImpl->Built.Bodies[body].Id : none;
    }

    uint32_t PhysicsWorld::FindBody(const Uuid& entity) const
    {
        const auto found = mImpl->BodyOf.find(entity);
        return found != mImpl->BodyOf.end() ? found->second : NoBody;
    }

    bool PhysicsWorld::SetBodyPose(uint32_t body, const Vec3& position, const Quat& rotation)
    {
        const double length = glm::length(rotation);
        if(body >= mImpl->BodyPoses.size() || !isFinite(position) || !std::isfinite(length) || !(length > 0.0))
        {
            return false;
        }
        mImpl->BodyPoses[body].Position = position;
        mImpl->BodyPoses[body].Rotation = rotation / length;
        placeColliders(*mImpl, body);
        return true;
    }

    void PhysicsWorld::GetBodyPose(uint32_t body, Vec3& position, Quat& rotation) const
    {
        if(body < mImpl->BodyPoses.size())
        {
            position = mImpl->BodyPoses[body].Position;
            rotation = mImpl->BodyPoses[body].Rotation;
        }
    }

    bool PhysicsWorld::SetBodyVelocity(uint32_t body, const Vec3& linear, const Vec3& angular)
    {
        if(body >= mImpl->Linear.size() || !isFinite(linear) || !isFinite(angular))
        {
            return false;
        }
        mImpl->Linear[body] = linear;
        mImpl->Angular[body] = angular;
        return true;
    }

    bool PhysicsWorld::Update(uint64_t step, double time)
    {
        Impl& world = *mImpl;
        world.Current = 1 - world.Current;
        std::vector<Contact>& contacts = world.Contacts[world.Current];
        std::vector<Contact>& previous = world.Contacts[1 - world.Current];
        contacts.clear();
        world.Events.clear();
        world.Error.clear();
        const std::vector<BuiltCollider>& colliders = world.Built.Colliders;

        // Broad phase: the boxes in the order of their lower x. The order of the step before is nearly right, so
        // an insertion sort moves little; equal values keep the order of the indices apart.
        std::vector<uint32_t>& sorted = world.Sorted;
        for(uint64_t i = 1; i < sorted.size(); i++)
        {
            const uint32_t moved = sorted[i];
            const double key = world.Bounds[moved].Min.x;
            uint64_t place = i;
            while(place > 0 && (world.Bounds[sorted[place - 1]].Min.x > key || (world.Bounds[sorted[place - 1]].Min.x == key && sorted[place - 1] > moved)))
            {
                sorted[place] = sorted[place - 1];
                place--;
            }
            sorted[place] = moved;
        }

        bool tooMany = false;
        uint32_t unequalFirst = NoCollider;
        uint32_t unequalSecond = NoCollider;
        // Tests one candidate pair and keeps its contact. Returns false when the run over the pairs must stop.
        const auto test = [&](uint32_t one, uint32_t other) -> bool
        {
            const uint32_t first = std::min(one, other);
            const uint32_t second = std::max(one, other);
            const BuiltCollider& a = colliders[first];
            const BuiltCollider& b = colliders[second];
            if(!pairHasTest(a, b) || !pairPassesFilter(world.Built, a, b) || !boundsOverlap(world, first, second))
            {
                return true;
            }
            PairResult result;
            const PairStatus status = collideShapes(a.Shape, a.World, b.Shape, b.World, result);
            if(status == PairStatus::SIZES_TOO_DIFFERENT)
            {
                unequalFirst = first;
                unequalSecond = second;
                return false;
            }
            if(status != PairStatus::TOUCHING)
            {
                return true;
            }
            if(contacts.size() >= world.Limits.MaxContacts)
            {
                tooMany = true;
                return false;
            }
            Contact& contact = contacts.emplace_back();
            contact.ColliderA = first;
            contact.ColliderB = second;
            contact.PointCount = result.PointCount;
            for(uint32_t i = 0; i < result.PointCount; i++)
            {
                contact.Points[i] = result.Points[i];
            }
            contact.Position = result.Points[0].Position;
            contact.Normal = result.Points[0].Normal;
            contact.Depth = result.Points[0].Depth;
            contact.ApproachSpeed = glm::dot(velocityAt(world, a.Info.Body, contact.Position) - velocityAt(world, b.Info.Body, contact.Position), contact.Normal);
            return true;
        };

        bool running = true;
        for(uint64_t i = 0; i < sorted.size() && running; i++)
        {
            const double reach = world.Bounds[sorted[i]].Max.x;
            for(uint64_t j = i + 1; j < sorted.size() && running && world.Bounds[sorted[j]].Min.x <= reach; j++)
            {
                running = test(sorted[i], sorted[j]);
            }
        }
        for(uint64_t i = 0; i < world.Planes.size() && running; i++)
        {
            for(uint64_t j = 0; j < sorted.size() && running; j++)
            {
                running = test(world.Planes[i], sorted[j]);
            }
        }
        if(!running)
        {
            contacts.clear();
            previous.clear();
            if(tooMany)
            {
                std::format_to(std::back_inserter(world.Error), "more than {} pairs of colliders touch at step {}: the limit of contacts in one step is exceeded", world.Limits.MaxContacts, step);
            }
            else
            {
                std::format_to(std::back_inserter(world.Error), "the colliders '{:.200}' and '{:.200}' overlap in their bounds and differ in size by more than a factor of a million ({:.6g} and {:.6g}): the pair cannot be tested", colliders[unequalFirst].Info.Name,
                               colliders[unequalSecond].Info.Name, glm::length(colliders[unequalFirst].Shape.HalfExtents), glm::length(colliders[unequalSecond].Shape.HalfExtents));
            }
            return false;
        }

        // The contacts in the order of the pairs, then the events against the step before (both lists are in
        // that order): a pair in both persists, a pair only in the new one begins, a pair only in the old one ends.
        std::sort(contacts.begin(), contacts.end(), before);
        uint64_t old = 0;
        for(Contact& contact : contacts)
        {
            while(old < previous.size() && before(previous[old], contact))
            {
                world.Events.push_back(makeEvent(previous[old], ContactPhase::END, step, time));
                old++;
            }
            if(old < previous.size() && !before(contact, previous[old]))
            {
                contact.Phase = ContactPhase::PERSIST;
                contact.BeginStep = previous[old].BeginStep;
                contact.BeginTime = previous[old].BeginTime;
                contact.MaxDepth = std::max(previous[old].MaxDepth, contact.Depth);
                old++;
            }
            else
            {
                contact.Phase = ContactPhase::BEGIN;
                contact.BeginStep = step;
                contact.BeginTime = time;
                contact.MaxDepth = contact.Depth;
            }
            world.Events.push_back(makeEvent(contact, contact.Phase, step, time));
        }
        for(; old < previous.size(); old++)
        {
            world.Events.push_back(makeEvent(previous[old], ContactPhase::END, step, time));
        }
        return true;
    }

    const std::string& PhysicsWorld::GetError() const
    {
        return mImpl->Error;
    }

    void PhysicsWorld::ResetContacts()
    {
        mImpl->Contacts[0].clear();
        mImpl->Contacts[1].clear();
        mImpl->Events.clear();
    }

    std::span<const Contact> PhysicsWorld::GetContacts() const
    {
        return mImpl->Contacts[mImpl->Current];
    }

    std::span<const ContactEvent> PhysicsWorld::GetEvents() const
    {
        return mImpl->Events;
    }
}
