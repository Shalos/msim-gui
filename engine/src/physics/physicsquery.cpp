#include <algorithm>
#include <cmath>
#include <format>

#include "physicsworldimpl.h"

// The queries of PhysicsWorld: every collider that passes the filter is asked, after a test of its box.
namespace mse
{
    namespace
    {
        bool isFinite(const Vec3& v)
        {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        bool passes(const QueryFilter& filter, const ColliderInfo& info)
        {
            return ((filter.Layers >> info.Layer) & 1u) != 0 && (filter.Ignore.IsNil() || filter.Ignore != info.Entity);
        }

        // A direction of length 1 from one that is finite and not 0.
        bool unitDirection(const Vec3& direction, Vec3& unit, std::string& error)
        {
            const double largest = std::max(std::abs(direction.x), std::max(std::abs(direction.y), std::abs(direction.z)));
            if(!isFinite(direction) || !(largest > 0.0))
            {
                error = "the direction must be finite and not of length 0";
                return false;
            }
            // Divided by the largest component first, so that very long and very short directions keep their bits.
            unit = glm::normalize(direction / largest);
            return true;
        }

        bool checkCommon(double maxDistance, uint32_t maxHits, std::string& error)
        {
            if(!std::isfinite(maxDistance) || !(maxDistance > 0.0))
            {
                error = "the distance must be finite and greater than 0";
                return false;
            }
            if(maxHits == 0)
            {
                error = "the number of hits asked for must be at least 1";
                return false;
            }
            return true;
        }

        bool makeQueryShape(const QueryShape& query, ColliderShapeData& shape, ShapePose& pose, std::string& error)
        {
            if(query.Shape != ColliderShape::SPHERE && query.Shape != ColliderShape::BOX && query.Shape != ColliderShape::CAPSULE && query.Shape != ColliderShape::CYLINDER)
            {
                error = "the shape of a query is a sphere, box, capsule or cylinder";
                return false;
            }
            const double length = glm::length(query.Rotation);
            if(!isFinite(query.Position) || !std::isfinite(length) || !(length > 0.0))
            {
                error = "the position must be finite and the rotation a quaternion of a length greater than 0";
                return false;
            }
            pose.Position = query.Position;
            pose.Rotation = query.Rotation / length;
            return makePrimitiveShape(query.Shape, query.Shape == ColliderShape::SPHERE ? Vec3(query.Size.x) : query.Size, shape, error);
        }

        std::string unequal(const BuiltCollider& collider)
        {
            return std::format("the query shape and the collider '{}' differ in size by more than a factor of a million: the pair cannot be tested", collider.Info.Name);
        }

        // Sorts by distance, then collider, and cuts to the number asked for.
        template <typename Hit>
        void finish(std::vector<Hit>& hits, uint32_t maxHits, bool& truncated)
        {
            std::sort(hits.begin(), hits.end(), [](const Hit& first, const Hit& second)
                      {
                          return first.Distance != second.Distance ? first.Distance < second.Distance : first.Collider < second.Collider;
                      });
            const uint32_t limit = std::min(maxHits, MaxQueryHits);
            truncated = hits.size() > limit;
            if(truncated)
            {
                hits.resize(limit);
            }
        }
    }

    bool PhysicsWorld::CastRay(const Vec3& origin, const Vec3& direction, double maxDistance, const QueryFilter& filter, uint32_t maxHits, std::vector<RayHit>& hits, bool& truncated, std::string& error) const
    {
        hits.clear();
        truncated = false;
        Vec3 unit;
        if(!isFinite(origin))
        {
            error = "the origin must be finite";
            return false;
        }
        if(!unitDirection(direction, unit, error) || !checkCommon(maxDistance, maxHits, error))
        {
            return false;
        }
        const std::vector<BuiltCollider>& colliders = mImpl->Built.Colliders;
        for(uint32_t index = 0; index < colliders.size(); index++)
        {
            const BuiltCollider& collider = colliders[index];
            RayResult result;
            if(passes(filter, collider.Info) && castRayAtShape(collider.Shape, collider.World, origin, unit, maxDistance, result))
            {
                hits.push_back({index, collider.Info.Entity, result.Distance, origin + unit * result.Distance, result.Normal});
            }
        }
        finish(hits, maxHits, truncated);
        return true;
    }

    bool PhysicsWorld::Overlap(const QueryShape& shape, const QueryFilter& filter, uint32_t maxHits, std::vector<OverlapHit>& hits, bool& truncated, std::string& error) const
    {
        hits.clear();
        truncated = false;
        ColliderShapeData query;
        ShapePose pose;
        if(!makeQueryShape(shape, query, pose, error) || !checkCommon(1.0, maxHits, error))
        {
            return false;
        }
        const ColliderBounds box = computeShapeBounds(query, pose);
        const uint32_t limit = std::min(maxHits, MaxQueryHits);
        const std::vector<BuiltCollider>& colliders = mImpl->Built.Colliders;
        for(uint32_t index = 0; index < colliders.size(); index++)
        {
            const BuiltCollider& collider = colliders[index];
            const ColliderBounds& other = mImpl->Bounds[index];
            if(!passes(filter, collider.Info))
            {
                continue;
            }
            if(!other.Infinite && (box.Min.x > other.Max.x || other.Min.x > box.Max.x || box.Min.y > other.Max.y || other.Min.y > box.Max.y || box.Min.z > other.Max.z || other.Min.z > box.Max.z))
            {
                continue;
            }
            PairResult result;
            const PairStatus status = collideShapes(query, pose, collider.Shape, collider.World, result);
            if(status == PairStatus::SIZES_TOO_DIFFERENT)
            {
                hits.clear();
                error = unequal(collider);
                return false;
            }
            if(status == PairStatus::TOUCHING)
            {
                if(hits.size() == limit)
                {
                    truncated = true;
                    break;
                }
                hits.push_back({index, collider.Info.Entity, result.Points[0].Depth, result.Points[0].Position, result.Points[0].Normal});
            }
        }
        return true;
    }

    bool PhysicsWorld::Sweep(const QueryShape& shape, const Vec3& direction, double maxDistance, const QueryFilter& filter, uint32_t maxHits, std::vector<SweepHit>& hits, bool& truncated, std::string& error) const
    {
        hits.clear();
        truncated = false;
        ColliderShapeData query;
        ShapePose pose;
        Vec3 unit;
        if(!makeQueryShape(shape, query, pose, error) || !unitDirection(direction, unit, error) || !checkCommon(maxDistance, maxHits, error))
        {
            return false;
        }
        const std::vector<BuiltCollider>& colliders = mImpl->Built.Colliders;
        for(uint32_t index = 0; index < colliders.size(); index++)
        {
            const BuiltCollider& collider = colliders[index];
            if(!passes(filter, collider.Info))
            {
                continue;
            }
            SweepResult result;
            const PairStatus status = sweepShapes(query, pose, unit, maxDistance, collider.Shape, collider.World, result);
            if(status == PairStatus::SIZES_TOO_DIFFERENT)
            {
                hits.clear();
                error = unequal(collider);
                return false;
            }
            if(status == PairStatus::TOUCHING)
            {
                hits.push_back({index, collider.Info.Entity, result.Distance, result.Position, result.Normal});
            }
        }
        finish(hits, maxHits, truncated);
        return true;
    }
}
