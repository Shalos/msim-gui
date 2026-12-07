#include "collidershape.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>
#include <unordered_map>

#include <Jolt/Geometry/IndexedTriangle.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/ManifoldBetweenTwoFaces.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/PlaneShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>

#include "joltsetup.h"

namespace mse
{
    namespace
    {
        // Two shapes whose units differ by more than this power of two are not tested: at a ratio of 2^20 single
        // precision resolves a tenth of the smaller shape.
        constexpr int32_t MaxExponentDifference = 20;
        // No part of a pair may be further from the pair's origin than this in the pair's unit; beyond it the shapes
        // (of size 1 and at most 2^20) cannot touch.
        constexpr double MaxPairCoordinate = 16777216.0;
        // A primitive's smallest dimension over its size. Below it single precision no longer tells the two faces of
        // a plate, or the two ends of a needle's cross-section, apart from each other at the needle's far end.
        constexpr double MinRelativeDimension = 1.0e-6;
        // What Jolt's own PhysicsSystem adds as the distance up to which a point of one face counts as touching
        // the other when it builds a manifold (PhysicsSettings::mManifoldTolerance), in the pair's unit.
        constexpr float ManifoldTolerance = 1.0e-3f;
        // A manifold whose deepest point is shallower than this part of the depth the narrow phase found does not
        // contain the deepest point; the narrow phase's own point is then added.
        constexpr float ManifoldDepthShare = 0.99f;
        // The built hull's volume over the volume of the box around the points below which the points are taken to
        // lie in a plane.
        constexpr double MinHullVolumeShare = 1.0e-9;
        // Jolt's ConvexHullShapeSettings::mHullTolerance: points this close to the hull of the others (in the
        // shape's unit) are left out.
        constexpr double HullTolerance = 1.0e-3;
        // The bounds are larger than the shape by this part of its size.
        constexpr double BoundsMargin = 1.0e-6;

        bool isFinite(const Vec3& v)
        {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        JPH::Vec3 toJolt(const Vec3& v)
        {
            return JPH::Vec3(static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z));
        }

        JPH::Quat toJolt(const Quat& q)
        {
            return JPH::Quat(static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z), static_cast<float>(q.w)).Normalized();
        }

        Vec3 toModel(JPH::Vec3Arg v)
        {
            return Vec3(static_cast<double>(v.GetX()), static_cast<double>(v.GetY()), static_cast<double>(v.GetZ()));
        }

        // The exponent of the power of two nearest to a size (finite, greater than 0).
        int32_t exponentOf(double size)
        {
            return static_cast<int32_t>(std::lround(std::log2(size)));
        }

        // Takes the shape a settings object makes; fills the unit-dependent members from it. `base` is where the
        // origin the shape was built around lies in the collider's shape coordinates.
        bool finishShape(const JPH::ShapeSettings& settings, const Vec3& base, ColliderShapeData& shape, std::string& error)
        {
            const JPH::ShapeSettings::ShapeResult result = settings.Create();
            if(result.HasError())
            {
                error = result.GetError();
                return false;
            }
            shape.Shape = result.Get();
            const JPH::AABox bounds = shape.Shape->GetLocalBounds();
            shape.Origin = base + toModel(shape.Shape->GetCenterOfMass()) * shape.Unit;
            shape.Center = shape.Origin + toModel(bounds.GetCenter()) * shape.Unit;
            shape.HalfExtents = toModel(bounds.GetExtent()) * shape.Unit;
            return true;
        }

        bool checkDimension(double value, double size, const char* name, std::string& error)
        {
            if(!std::isfinite(value) || !(value > 0.0))
            {
                error = std::format("the {} is {}: it must be greater than 0 and finite", name, value);
                return false;
            }
            if(value < MinRelativeDimension * size)
            {
                error = std::format("the {} ({}) is less than a millionth of the shape's size ({}): single precision cannot hold such a shape", name, value, size);
                return false;
            }
            return true;
        }

        struct PointKey
        {
            uint32_t X;
            uint32_t Y;
            uint32_t Z;

            friend bool operator==(const PointKey&, const PointKey&) = default;
        };

        struct PointKeyHash
        {
            // The standard's signature.
            std::size_t operator()(const PointKey& key) const
            {
                uint64_t hash = key.X;
                hash = hash * 0x9e3779b97f4a7c15ull + key.Y;
                hash = hash * 0x9e3779b97f4a7c15ull + key.Z;
                return static_cast<std::size_t>(hash ^ (hash >> 29));
            }
        };

        // The vertex ranges of a mesh's parts are inside its vertex array. Returns the number of vertices in parts.
        bool checkParts(const MeshData& mesh, uint64_t& vertexCount, std::string& error)
        {
            vertexCount = 0;
            for(uint64_t part = 0; part < mesh.Submeshes.size(); part++)
            {
                const Submesh& submesh = mesh.Submeshes[part];
                if(static_cast<uint64_t>(submesh.FirstVertex) + submesh.VertexCount > mesh.Vertices.size())
                {
                    error = std::format("part {} of the mesh names vertices {} to {}, the mesh has {}", part, submesh.FirstVertex, static_cast<uint64_t>(submesh.FirstVertex) + submesh.VertexCount, mesh.Vertices.size());
                    return false;
                }
                vertexCount += submesh.VertexCount;
            }
            return true;
        }

        // The box around the scaled vertices of all parts; false if a coordinate is not finite or there is no size.
        bool measure(const MeshData& mesh, const Vec3& scale, Vec3& center, Vec3& half, std::string& error)
        {
            Vec3 low(std::numeric_limits<double>::infinity());
            Vec3 high(-std::numeric_limits<double>::infinity());
            for(const Submesh& submesh : mesh.Submeshes)
            {
                for(uint32_t i = 0; i < submesh.VertexCount; i++)
                {
                    const float* position = mesh.Vertices[submesh.FirstVertex + i].Position;
                    const Vec3 point = Vec3(position[0], position[1], position[2]) * scale;
                    if(!isFinite(point))
                    {
                        error = "a vertex of the mesh is not finite";
                        return false;
                    }
                    low = glm::min(low, point);
                    high = glm::max(high, point);
                }
            }
            center = 0.5 * (low + high);
            half = 0.5 * (high - low);
            if(!isFinite(center) || !isFinite(half) || !(glm::length(half) > 0.0) || !std::isfinite(glm::length(half)))
            {
                error = "all vertices of the mesh are in one point, or too far apart for a shape";
                return false;
            }
            return true;
        }

        bool makeHull(const MeshData& mesh, const Vec3& scale, const PhysicsLimits& limits, ColliderShapeData& shape, std::string& error, std::vector<std::string>& warnings)
        {
            uint64_t vertexCount = 0;
            if(!checkParts(mesh, vertexCount, error))
            {
                return false;
            }
            if(vertexCount > limits.MaxHullPoints)
            {
                error = std::format("the mesh has {} vertices; a convex hull takes at most {}", vertexCount, limits.MaxHullPoints);
                return false;
            }
            if(vertexCount < 4)
            {
                error = std::format("the mesh has {} vertices; a convex hull needs at least 4 that span a volume", vertexCount);
                return false;
            }
            Vec3 center;
            Vec3 half;
            if(!measure(mesh, scale, center, half, error))
            {
                return false;
            }
            shape.Class = ShapeClass::CONVEX;
            shape.Exponent = exponentOf(glm::length(half));
            shape.Unit = std::ldexp(1.0, shape.Exponent);
            JPH::Array<JPH::Vec3> points;
            points.reserve(static_cast<JPH::Array<JPH::Vec3>::size_type>(vertexCount));
            for(const Submesh& submesh : mesh.Submeshes)
            {
                for(uint32_t i = 0; i < submesh.VertexCount; i++)
                {
                    const float* position = mesh.Vertices[submesh.FirstVertex + i].Position;
                    points.push_back(toJolt((Vec3(position[0], position[1], position[2]) * scale - center) / shape.Unit));
                }
            }
            JPH::ConvexHullShapeSettings settings(points, 0.0f);
            settings.SetEmbedded();
            settings.mHullTolerance = static_cast<float>(HullTolerance);
            std::string joltError;
            if(!finishShape(settings, center, shape, joltError))
            {
                const bool onLine = joltError.find("initial triangle") != std::string::npos || joltError.find("at least 3") != std::string::npos;
                error = std::format("{} (collision library: {})", onLine ? "the vertices of the mesh lie on a line: a convex hull needs 4 that span a volume" : "no convex hull could be built from the vertices of the mesh", joltError);
                return false;
            }
            const JPH::ConvexHullShape* hull = static_cast<const JPH::ConvexHullShape*>(shape.Shape.GetPtr());
            const double boxVolume = 8.0 * (half.x / shape.Unit) * (half.y / shape.Unit) * (half.z / shape.Unit);
            if(!(static_cast<double>(hull->GetVolume()) > MinHullVolumeShare * boxVolume) || !(boxVolume > 0.0))
            {
                error = "the vertices of the mesh lie in a plane: a convex hull needs 4 that span a volume";
                shape.Shape = nullptr;
                return false;
            }
            shape.Size = shape.HalfExtents;
            shape.Elements = hull->GetNumPoints();
            if(hull->GetNumPoints() >= static_cast<JPH::uint>(JPH::ConvexHullShape::cMaxPointsInHull))
            {
                // The library keeps at most that many vertices. How far the input reaches out of what it kept:
                float outside = 0.0f;
                const JPH::Vec3 centerOfMass = hull->GetCenterOfMass();
                for(const JPH::Vec3& point : points)
                {
                    for(const JPH::Plane& plane : hull->GetPlanes())
                    {
                        outside = std::max(outside, plane.SignedDistance(point - centerOfMass));
                    }
                }
                if(static_cast<double>(outside) > HullTolerance)
                {
                    warnings.push_back(std::format("the convex hull was reduced to {} vertices (the mesh has {}); a vertex of the mesh lies up to {} outside it", hull->GetNumPoints(), vertexCount, static_cast<double>(outside) * shape.Unit));
                }
            }
            return true;
        }

        bool makeMesh(const MeshData& mesh, const Vec3& scale, const PhysicsLimits& limits, ColliderShapeData& shape, std::string& error, std::vector<std::string>& warnings)
        {
            uint64_t vertexCount = 0;
            if(!checkParts(mesh, vertexCount, error))
            {
                return false;
            }
            // The library reads a triangle's vertices before it checks the indices: they are checked here.
            uint64_t triangleCount = 0;
            for(uint64_t part = 0; part < mesh.Submeshes.size(); part++)
            {
                const Submesh& submesh = mesh.Submeshes[part];
                if(submesh.IndexCount % 3 != 0 || static_cast<uint64_t>(submesh.FirstIndex) + submesh.IndexCount > mesh.Indices.size())
                {
                    error = std::format("part {} of the mesh names {} indices from {} on, the mesh has {}: not a list of triangles", part, submesh.IndexCount, submesh.FirstIndex, mesh.Indices.size());
                    return false;
                }
                for(uint32_t i = 0; i < submesh.IndexCount; i++)
                {
                    if(mesh.Indices[submesh.FirstIndex + i] >= submesh.VertexCount)
                    {
                        error = std::format("part {} of the mesh has the vertex index {}, with {} vertices", part, mesh.Indices[submesh.FirstIndex + i], submesh.VertexCount);
                        return false;
                    }
                }
                triangleCount += submesh.IndexCount / 3;
            }
            if(triangleCount == 0)
            {
                error = "the mesh has no triangles";
                return false;
            }
            if(triangleCount > limits.MaxMeshTriangles)
            {
                error = std::format("the mesh has {} triangles; a mesh collider takes at most {}", triangleCount, limits.MaxMeshTriangles);
                return false;
            }
            Vec3 center;
            Vec3 half;
            if(!measure(mesh, scale, center, half, error))
            {
                return false;
            }
            shape.Class = ShapeClass::MESH;
            shape.Exponent = exponentOf(glm::length(half));
            shape.Unit = std::ldexp(1.0, shape.Exponent);
            // Vertices at the same place (to the last bit, after scaling) become one, so that the library sees which
            // triangles share an edge: a mesh for drawing repeats a vertex for every normal it has there.
            JPH::VertexList vertices;
            JPH::IndexedTriangleList triangles;
            triangles.reserve(static_cast<JPH::IndexedTriangleList::size_type>(triangleCount));
            std::unordered_map<PointKey, uint32_t, PointKeyHash> welded;
            std::vector<uint32_t> remap;
            for(const Submesh& submesh : mesh.Submeshes)
            {
                remap.assign(submesh.VertexCount, 0);
                for(uint32_t i = 0; i < submesh.VertexCount; i++)
                {
                    const float* position = mesh.Vertices[submesh.FirstVertex + i].Position;
                    const JPH::Vec3 point = toJolt((Vec3(position[0], position[1], position[2]) * scale - center) / shape.Unit);
                    // Adding 0 turns -0 into +0, so that the two are one place.
                    const PointKey key{std::bit_cast<uint32_t>(point.GetX() + 0.0f), std::bit_cast<uint32_t>(point.GetY() + 0.0f), std::bit_cast<uint32_t>(point.GetZ() + 0.0f)};
                    const auto [entry, added] = welded.try_emplace(key, static_cast<uint32_t>(vertices.size()));
                    if(added)
                    {
                        vertices.push_back(JPH::Float3(point.GetX(), point.GetY(), point.GetZ()));
                    }
                    remap[i] = entry->second;
                }
                for(uint32_t i = 0; i + 2 < submesh.IndexCount; i += 3)
                {
                    const uint32_t* indices = &mesh.Indices[submesh.FirstIndex + i];
                    triangles.push_back(JPH::IndexedTriangle(remap[indices[0]], remap[indices[1]], remap[indices[2]], 0));
                }
            }
            // The constructor drops triangles without area and triangles that are in the mesh twice.
            JPH::MeshShapeSettings settings(std::move(vertices), std::move(triangles));
            settings.SetEmbedded();
            const uint64_t kept = settings.mIndexedTriangles.size();
            if(kept == 0)
            {
                error = std::format("none of the {} triangles of the mesh has an area at single precision", triangleCount);
                return false;
            }
            std::string joltError;
            if(!finishShape(settings, center, shape, joltError))
            {
                error = std::format("no mesh shape could be built (collision library: {})", joltError);
                return false;
            }
            if(kept < triangleCount)
            {
                warnings.push_back(std::format("{} of the {} triangles of the mesh were left out: they have no area at single precision, or are in the mesh twice", triangleCount - kept, triangleCount));
            }
            shape.Size = shape.HalfExtents;
            shape.Elements = static_cast<uint32_t>(kept);
            return true;
        }

        // A pair as Jolt gets it: both shapes in a frame at `Origin` (world), lengths multiplied by `PerModel`.
        struct PairFrame
        {
            Vec3 Origin = Vec3(0.0);
            double PerModel = 1.0;
            JPH::Mat44 First = JPH::Mat44::sIdentity();
            JPH::Mat44 Second = JPH::Mat44::sIdentity();
            JPH::Vec3 FirstScale = JPH::Vec3::sOne();
            JPH::Vec3 SecondScale = JPH::Vec3::sOne();
        };

        // TOUCHING stands for "the frame is made".
        PairStatus makeFrame(const ColliderShapeData& first, const ShapePose& firstPose, const ColliderShapeData& second, const ShapePose& secondPose, PairFrame& frame)
        {
            const bool firstPlane = first.Class == ShapeClass::PLANE;
            const bool secondPlane = second.Class == ShapeClass::PLANE;
            if((firstPlane || first.Class == ShapeClass::MESH) && (secondPlane || second.Class == ShapeClass::MESH))
            {
                return PairStatus::APART;
            }
            Vec3 firstOrigin = firstPose.Position + firstPose.Rotation * first.Origin;
            Vec3 secondOrigin = secondPose.Position + secondPose.Rotation * second.Origin;
            int32_t exponent = 0;
            if(firstPlane)
            {
                // A plane has no place of its own: it is given the point of it nearest to the other shape.
                const Vec3 normal = getPlaneNormal(firstPose);
                exponent = second.Exponent;
                frame.Origin = secondOrigin;
                firstOrigin = secondOrigin - normal * glm::dot(normal, secondOrigin - firstPose.Position);
            }
            else if(secondPlane)
            {
                const Vec3 normal = getPlaneNormal(secondPose);
                exponent = first.Exponent;
                frame.Origin = firstOrigin;
                secondOrigin = firstOrigin - normal * glm::dot(normal, firstOrigin - secondPose.Position);
            }
            else
            {
                if(std::abs(first.Exponent - second.Exponent) > MaxExponentDifference)
                {
                    return PairStatus::SIZES_TOO_DIFFERENT;
                }
                exponent = std::min(first.Exponent, second.Exponent);
                frame.Origin = first.Exponent <= second.Exponent ? firstOrigin : secondOrigin;
            }
            frame.PerModel = std::ldexp(1.0, -exponent);
            const Vec3 firstOffset = (firstOrigin - frame.Origin) * frame.PerModel;
            const Vec3 secondOffset = (secondOrigin - frame.Origin) * frame.PerModel;
            const Vec3 farthest = glm::max(glm::abs(firstOffset), glm::abs(secondOffset));
            const double reach = std::max(farthest.x, std::max(farthest.y, farthest.z));
            if(!(reach < MaxPairCoordinate))
            {
                return PairStatus::APART;
            }
            frame.First = JPH::Mat44::sRotationTranslation(toJolt(firstPose.Rotation), toJolt(firstOffset));
            frame.Second = JPH::Mat44::sRotationTranslation(toJolt(secondPose.Rotation), toJolt(secondOffset));
            frame.FirstScale = JPH::Vec3::sReplicate(firstPlane ? 1.0f : static_cast<float>(std::ldexp(1.0, first.Exponent - exponent)));
            frame.SecondScale = JPH::Vec3::sReplicate(secondPlane ? 1.0f : static_cast<float>(std::ldexp(1.0, second.Exponent - exponent)));
            return PairStatus::TOUCHING;
        }

        // Called by Jolt for every hit of a pair (one for two convex shapes, one per touched triangle of a mesh).
        // Hits whose normals agree are one patch of contact: the points of their manifolds are gathered, and a
        // patch is reduced to the points that span it. Everything is in fixed storage: nothing here may allocate
        // or throw.
        class ManifoldCollector final : public JPH::CollideShapeCollector
        {
            public:
            void AddHit(const JPH::CollideShapeResult& hit) override
            {
                const float length = hit.mPenetrationAxis.Length();
                if(!(hit.mPenetrationDepth > 0.0f) || !(length > 0.0f) || !std::isfinite(length) || !std::isfinite(hit.mPenetrationDepth))
                {
                    return;
                }
                const JPH::Vec3 normal = hit.mPenetrationAxis / length;
                Patch* patch = nullptr;
                for(uint32_t i = 0; i < PatchCount && patch == nullptr; i++)
                {
                    if(normal.Dot(Patches[i].FirstNormal) >= SamePatchCosine)
                    {
                        patch = &Patches[i];
                    }
                }
                if(patch == nullptr)
                {
                    if(PatchCount < MaxPatches)
                    {
                        patch = &Patches[PatchCount++];
                    }
                    else
                    {
                        // All patches are taken: the shallowest one gives way to a deeper hit.
                        patch = &Patches[0];
                        for(uint32_t i = 1; i < MaxPatches; i++)
                        {
                            if(Patches[i].Depth < patch->Depth)
                            {
                                patch = &Patches[i];
                            }
                        }
                        if(hit.mPenetrationDepth <= patch->Depth)
                        {
                            return;
                        }
                    }
                    patch->FirstNormal = normal;
                    patch->Normal = JPH::Vec3::sZero();
                    patch->Depth = 0.0f;
                    patch->OnFirst.clear();
                    patch->OnSecond.clear();
                }
                patch->Normal += normal;
                patch->Depth = std::max(patch->Depth, hit.mPenetrationDepth);
                const JPH::uint before = patch->OnFirst.size();
                JPH::ManifoldBetweenTwoFaces(hit.mContactPointOn1, hit.mContactPointOn2, hit.mPenetrationAxis, ManifoldTolerance, hit.mShape1Face, hit.mShape2Face, patch->OnFirst, patch->OnSecond);
                // A point that the patch already has (the same place on two triangles that meet there) is not
                // taken again.
                float deepest = 0.0f;
                JPH::uint kept = before;
                for(JPH::uint i = before; i < patch->OnFirst.size(); i++)
                {
                    deepest = std::max(deepest, (patch->OnFirst[i] - patch->OnSecond[i]).Dot(normal));
                    bool known = false;
                    for(JPH::uint j = 0; j < kept && !known; j++)
                    {
                        known = (patch->OnFirst[i] - patch->OnFirst[j]).LengthSq() <= SamePointDistance * SamePointDistance;
                    }
                    if(!known)
                    {
                        patch->OnFirst[kept] = patch->OnFirst[i];
                        patch->OnSecond[kept] = patch->OnSecond[i];
                        kept++;
                    }
                }
                patch->OnFirst.resize(kept);
                patch->OnSecond.resize(kept);
                if(deepest < ManifoldDepthShare * hit.mPenetrationDepth && patch->OnFirst.size() < patch->OnFirst.capacity())
                {
                    patch->OnFirst.push_back(hit.mContactPointOn1);
                    patch->OnSecond.push_back(hit.mContactPointOn2);
                }
                // Room for the next hit's points (a face has at most 32).
                if(patch->OnFirst.size() > MaxGatheredPoints)
                {
                    JPH::PruneContactPoints(patch->FirstNormal, patch->OnFirst, patch->OnSecond);
                }
            }

            struct Point
            {
                JPH::Vec3 OnFirst;
                JPH::Vec3 OnSecond;
                JPH::Vec3 Normal;
                float Depth;
            };

            // The points of the pair, deepest first: every patch reduced to at most MaxContactPoints points; with
            // several patches the deepest of each first, then the second deepest of each, until there are
            // MaxContactPoints. Of two equally deep points the one found first stays in front.
            uint32_t Finish(Point* points)
            {
                Point perPatch[MaxPatches][MaxContactPoints];
                uint32_t counts[MaxPatches] = {};
                for(uint32_t p = 0; p < PatchCount; p++)
                {
                    Patch& patch = Patches[p];
                    const float length = patch.Normal.Length();
                    const JPH::Vec3 normal = length > 0.0f && std::isfinite(length) ? patch.Normal / length : patch.FirstNormal;
                    if(patch.OnFirst.size() > MaxContactPoints)
                    {
                        JPH::PruneContactPoints(normal, patch.OnFirst, patch.OnSecond);
                    }
                    for(JPH::uint i = 0; i < patch.OnFirst.size() && i < patch.OnSecond.size(); i++)
                    {
                        counts[p] = insert(perPatch[p], counts[p], Point{patch.OnFirst[i], patch.OnSecond[i], normal, (patch.OnFirst[i] - patch.OnSecond[i]).Dot(normal)});
                    }
                }
                uint32_t count = 0;
                for(uint32_t rank = 0; rank < MaxContactPoints; rank++)
                {
                    // Insertion keeps the patches' ranks in the order of their depths.
                    Point ranked[MaxPatches];
                    uint32_t rankedCount = 0;
                    for(uint32_t p = 0; p < PatchCount; p++)
                    {
                        if(rank < counts[p])
                        {
                            rankedCount = insert(ranked, rankedCount, perPatch[p][rank], MaxPatches);
                        }
                    }
                    for(uint32_t i = 0; i < rankedCount && count < MaxContactPoints; i++)
                    {
                        count = insert(points, count, ranked[i]);
                    }
                }
                return count;
            }

            private:
            // Patches of one pair that are told apart; a ninth normal replaces the shallowest patch.
            static constexpr uint32_t MaxPatches = 8;
            // Jolt's own value for "the same normal" when it merges manifolds: the cosine of 5 degrees.
            static constexpr float SamePatchCosine = 0.996195f;
            // Two points of a patch closer than this, in the pair's unit (a thousandth of the smaller shape's size),
            // are one point.
            static constexpr float SamePointDistance = 1.0e-3f;
            // Points gathered in a patch before it is reduced: half of what the arrays hold.
            static constexpr JPH::uint MaxGatheredPoints = 32;

            struct Patch
            {
                JPH::Vec3 FirstNormal = JPH::Vec3::sZero();
                JPH::Vec3 Normal = JPH::Vec3::sZero();
                float Depth = 0.0f;
                JPH::ContactPoints OnFirst;
                JPH::ContactPoints OnSecond;
            };

            // Puts a point into a list that is ordered deepest first and holds at most `capacity`. Returns the new
            // count. Points that are not deeper than 0 are left out.
            static uint32_t insert(Point* list, uint32_t count, const Point& point, uint32_t capacity = MaxContactPoints)
            {
                if(!(point.Depth > 0.0f) || !std::isfinite(point.Depth))
                {
                    return count;
                }
                uint32_t place = count;
                while(place > 0 && point.Depth > list[place - 1].Depth)
                {
                    place--;
                }
                if(place >= capacity)
                {
                    return count;
                }
                for(uint32_t i = std::min(count, capacity - 1); i > place; i--)
                {
                    list[i] = list[i - 1];
                }
                list[place] = point;
                return std::min(count + 1, capacity);
            }

            Patch Patches[MaxPatches];
            uint32_t PatchCount = 0;
        };

        class ClosestSweepCollector final : public JPH::CastShapeCollector
        {
            public:
            void AddHit(const JPH::ShapeCastResult& hit) override
            {
                if(!Hit || hit.mFraction < Result.mFraction)
                {
                    Result = hit;
                    Hit = true;
                    UpdateEarlyOutFraction(hit.mFraction);
                }
            }

            JPH::ShapeCastResult Result;
            bool Hit = false;
        };

        class ClosestRayCollector final : public JPH::CastRayCollector
        {
            public:
            void AddHit(const JPH::RayCastResult& hit) override
            {
                if(!Hit || hit.mFraction < Result.mFraction)
                {
                    Result = hit;
                    Hit = true;
                    UpdateEarlyOutFraction(hit.mFraction);
                }
            }

            JPH::RayCastResult Result;
            bool Hit = false;
        };

        // The part [enter, exit] of the path center + t * direction, 0 <= t <= maxDistance, on which a box of half
        // extents `half` around the moving point overlaps the bounds. False if there is none.
        bool clipPath(const ColliderBounds& bounds, const Vec3& center, const Vec3& half, const Vec3& direction, double maxDistance, double& enter, double& exit)
        {
            enter = 0.0;
            exit = maxDistance;
            for(int32_t axis = 0; axis < 3; axis++)
            {
                const double low = bounds.Min[axis] - half[axis] - center[axis];
                const double high = bounds.Max[axis] + half[axis] - center[axis];
                if(direction[axis] == 0.0)
                {
                    if(low > 0.0 || high < 0.0)
                    {
                        return false;
                    }
                    continue;
                }
                const double first = low / direction[axis];
                const double second = high / direction[axis];
                enter = std::max(enter, std::min(first, second));
                exit = std::min(exit, std::max(first, second));
            }
            return enter <= exit;
        }
    }

    bool makePrimitiveShape(ColliderShape kind, const Vec3& size, ColliderShapeData& shape, std::string& error)
    {
        ensureJoltReady();
        shape = ColliderShapeData();
        if(kind == ColliderShape::PLANE)
        {
            JPH::PlaneShapeSettings settings(JPH::Plane(JPH::Vec3::sAxisY(), 0.0f));
            settings.SetEmbedded();
            shape.Class = ShapeClass::PLANE;
            return finishShape(settings, Vec3(0.0), shape, error);
        }
        const double radius = size.x;
        const double halfHeight = size.y;
        Vec3 half(0.0);
        switch(kind)
        {
        case ColliderShape::SPHERE:
            half = Vec3(radius);
            break;
        case ColliderShape::BOX:
            half = size;
            break;
        case ColliderShape::CAPSULE:
            half = Vec3(radius, halfHeight + radius, radius);
            break;
        case ColliderShape::CYLINDER:
            half = Vec3(radius, halfHeight, radius);
            break;
        default:
            error = "a convex hull or mesh shape needs a mesh";
            return false;
        }
        const double extent = glm::length(half);
        if(!isFinite(size) || !std::isfinite(extent))
        {
            error = std::format("the size [{}, {}, {}] is not finite, or too large for a shape", size.x, size.y, size.z);
            return false;
        }
        bool usable = true;
        if(kind == ColliderShape::BOX)
        {
            usable = checkDimension(size.x, extent, "half extent in x", error) && checkDimension(size.y, extent, "half extent in y", error) && checkDimension(size.z, extent, "half extent in z", error);
        }
        else
        {
            usable = checkDimension(radius, extent, "radius (size x)", error);
            if(usable && kind == ColliderShape::CYLINDER)
            {
                usable = checkDimension(halfHeight, extent, "half height (size y)", error);
            }
            if(usable && kind == ColliderShape::CAPSULE && (!std::isfinite(halfHeight) || halfHeight < 0.0))
            {
                error = std::format("the half height (size y) is {}: it must be at least 0", halfHeight);
                usable = false;
            }
        }
        if(!usable)
        {
            return false;
        }
        shape.Class = ShapeClass::CONVEX;
        shape.Exponent = exponentOf(extent);
        shape.Unit = std::ldexp(1.0, shape.Exponent);
        shape.Size = kind == ColliderShape::BOX ? size : (kind == ColliderShape::SPHERE ? Vec3(radius, 0.0, 0.0) : Vec3(radius, halfHeight, 0.0));
        const float joltRadius = static_cast<float>(radius / shape.Unit);
        const float joltHalfHeight = static_cast<float>(halfHeight / shape.Unit);
        std::string joltError;
        bool made = false;
        if(kind == ColliderShape::SPHERE || (kind == ColliderShape::CAPSULE && !(joltHalfHeight > 0.0f)))
        {
            JPH::SphereShapeSettings settings(joltRadius);
            settings.SetEmbedded();
            made = finishShape(settings, Vec3(0.0), shape, joltError);
        }
        else if(kind == ColliderShape::BOX)
        {
            JPH::BoxShapeSettings settings(toJolt(size / shape.Unit), 0.0f);
            settings.SetEmbedded();
            made = finishShape(settings, Vec3(0.0), shape, joltError);
        }
        else if(kind == ColliderShape::CAPSULE)
        {
            JPH::CapsuleShapeSettings settings(joltHalfHeight, joltRadius);
            settings.SetEmbedded();
            made = finishShape(settings, Vec3(0.0), shape, joltError);
        }
        else
        {
            JPH::CylinderShapeSettings settings(joltHalfHeight, joltRadius, 0.0f);
            settings.SetEmbedded();
            made = finishShape(settings, Vec3(0.0), shape, joltError);
        }
        if(!made)
        {
            error = std::format("the shape could not be built (collision library: {})", joltError);
        }
        return made;
    }

    bool makeGeometryShape(const MeshData& mesh, ColliderShape kind, const Vec3& scale, const PhysicsLimits& limits, ColliderShapeData& shape, std::string& error, std::vector<std::string>& warnings)
    {
        ensureJoltReady();
        shape = ColliderShapeData();
        if(!isFinite(scale) || !(scale.x > 0.0) || !(scale.y > 0.0) || !(scale.z > 0.0))
        {
            error = std::format("the scale [{}, {}, {}] must be greater than 0 and finite", scale.x, scale.y, scale.z);
            return false;
        }
        if(kind == ColliderShape::CONVEX_HULL)
        {
            return makeHull(mesh, scale, limits, shape, error, warnings);
        }
        if(kind == ColliderShape::MESH)
        {
            return makeMesh(mesh, scale, limits, shape, error, warnings);
        }
        error = "only a convex hull or a mesh shape is made from a mesh";
        return false;
    }

    Vec3 getPlaneNormal(const ShapePose& pose)
    {
        return pose.Rotation * Vec3(0.0, 1.0, 0.0);
    }

    ColliderBounds computeShapeBounds(const ColliderShapeData& shape, const ShapePose& pose)
    {
        ColliderBounds bounds;
        if(shape.Class == ShapeClass::PLANE)
        {
            bounds.Infinite = true;
            return bounds;
        }
        const glm::dmat3 rotation = glm::mat3_cast(pose.Rotation);
        const Vec3 center = pose.Position + rotation * shape.Center;
        Vec3 half(BoundsMargin * glm::length(shape.HalfExtents));
        for(int32_t column = 0; column < 3; column++)
        {
            half += glm::abs(rotation[column]) * shape.HalfExtents[column];
        }
        bounds.Min = center - half;
        bounds.Max = center + half;
        return bounds;
    }

    PairStatus collideShapes(const ColliderShapeData& first, const ShapePose& firstPose, const ColliderShapeData& second, const ShapePose& secondPose, PairResult& result)
    {
        result.PointCount = 0;
        PairFrame frame;
        const PairStatus status = makeFrame(first, firstPose, second, secondPose, frame);
        if(status != PairStatus::TOUCHING)
        {
            return status;
        }
        // No separation distance: a contact is an overlap. Faces are collected for the manifold. A hit on an edge
        // that two triangles of a mesh share without a bend takes the triangle's normal (active edges only).
        JPH::CollideShapeSettings settings;
        settings.mCollectFacesMode = JPH::ECollectFacesMode::CollectFaces;
        ManifoldCollector collector;
        JPH::CollisionDispatch::sCollideShapeVsShape(first.Shape, second.Shape, frame.FirstScale, frame.SecondScale, frame.First, frame.Second, JPH::SubShapeIDCreator(), JPH::SubShapeIDCreator(), settings, collector);
        ManifoldCollector::Point points[MaxContactPoints];
        const uint32_t count = collector.Finish(points);
        for(uint32_t i = 0; i < count; i++)
        {
            const ManifoldCollector::Point& point = points[i];
            const Vec3 normal = toModel(point.Normal);
            const double length = glm::length(normal);
            const Vec3 middle = 0.5 * (toModel(point.OnFirst) + toModel(point.OnSecond));
            ContactPoint& out = result.Points[result.PointCount];
            out.Position = frame.Origin + middle / frame.PerModel;
            out.Normal = normal / length;
            out.Depth = static_cast<double>(point.Depth) / frame.PerModel;
            if(isFinite(out.Position) && isFinite(out.Normal) && std::isfinite(out.Depth) && out.Depth > 0.0)
            {
                result.PointCount++;
            }
        }
        return result.PointCount > 0 ? PairStatus::TOUCHING : PairStatus::APART;
    }

    PairStatus sweepShapes(const ColliderShapeData& first, const ShapePose& firstPose, const Vec3& direction, double maxDistance, const ColliderShapeData& second, const ShapePose& secondPose, SweepResult& result)
    {
        if(first.Class != ShapeClass::CONVEX)
        {
            return PairStatus::APART;
        }
        const ColliderBounds moving = computeShapeBounds(first, firstPose);
        const Vec3 center = 0.5 * (moving.Min + moving.Max);
        const Vec3 half = 0.5 * (moving.Max - moving.Min);
        const double margin = glm::length(half);
        // The part of the path on which the two can touch at all; Jolt gets that part only, so that the numbers
        // it sees are of the size of the shapes and not of the length of the path.
        double enter = 0.0;
        double exit = maxDistance;
        if(second.Class == ShapeClass::PLANE)
        {
            const Vec3 normal = getPlaneNormal(secondPose);
            const double height = glm::dot(normal, center - secondPose.Position) - glm::dot(glm::abs(normal), half);
            if(height > 0.0)
            {
                const double approach = -glm::dot(normal, direction);
                if(!(approach > 0.0) || !(height / approach <= maxDistance))
                {
                    return PairStatus::APART;
                }
                enter = height / approach;
            }
            exit = std::min(maxDistance, enter + 2.0 * margin);
        }
        else if(!clipPath(computeShapeBounds(second, secondPose), center, half, direction, maxDistance, enter, exit))
        {
            return PairStatus::APART;
        }
        const double start = std::max(0.0, enter - margin);
        const double end = std::min(maxDistance, exit + margin);
        ShapePose startPose = firstPose;
        startPose.Position += direction * start;
        PairFrame frame;
        const PairStatus status = makeFrame(first, startPose, second, secondPose, frame);
        if(status != PairStatus::TOUCHING)
        {
            return status;
        }
        const JPH::Vec3 travel = toJolt(direction * ((end - start) * frame.PerModel));
        if(!(travel.Length() > 0.0f) || !std::isfinite(travel.Length()))
        {
            // No path left at single precision: only an overlap at the start can be a hit.
            PairResult overlap;
            if(start > 0.0 || collideShapes(first, startPose, second, secondPose, overlap) != PairStatus::TOUCHING)
            {
                return PairStatus::APART;
            }
            result.Distance = 0.0;
            result.Position = overlap.Points[0].Position;
            result.Normal = overlap.Points[0].Normal;
            return PairStatus::TOUCHING;
        }
        // A convex shape that already overlaps the other at the start is a hit at 0 whichever way it moves, with
        // the deepest point; triangles are hit from the front only.
        JPH::ShapeCastSettings settings;
        settings.mBackFaceModeConvex = JPH::EBackFaceMode::CollideWithBackFaces;
        settings.mReturnDeepestPoint = true;
        const JPH::ShapeCast cast(first.Shape, frame.FirstScale, frame.First, travel);
        ClosestSweepCollector collector;
        JPH::CollisionDispatch::sCastShapeVsShapeWorldSpace(cast, settings, second.Shape, frame.SecondScale, JPH::ShapeFilter(), frame.Second, JPH::SubShapeIDCreator(), JPH::SubShapeIDCreator(), collector);
        if(!collector.Hit)
        {
            return PairStatus::APART;
        }
        const double fraction = std::clamp(static_cast<double>(collector.Result.mFraction), 0.0, 1.0);
        const Vec3 normal = toModel(collector.Result.mPenetrationAxis);
        const double length = glm::length(normal);
        result.Distance = std::min(maxDistance, start + fraction * (end - start));
        result.Position = frame.Origin + toModel(collector.Result.mContactPointOn2) / frame.PerModel;
        result.Normal = length > 0.0 && std::isfinite(length) ? normal / length : direction;
        if(!isFinite(result.Position) || !std::isfinite(result.Distance))
        {
            return PairStatus::APART;
        }
        return PairStatus::TOUCHING;
    }

    bool castRayAtShape(const ColliderShapeData& shape, const ShapePose& pose, const Vec3& origin, const Vec3& direction, double maxDistance, RayResult& result)
    {
        if(shape.Class == ShapeClass::PLANE)
        {
            const Vec3 normal = getPlaneNormal(pose);
            const double height = glm::dot(normal, origin - pose.Position);
            if(height <= 0.0)
            {
                result.Distance = 0.0;
                result.Normal = -direction;
                return true;
            }
            const double approach = -glm::dot(normal, direction);
            if(!(approach > 0.0) || !(height / approach <= maxDistance))
            {
                return false;
            }
            result.Distance = height / approach;
            result.Normal = normal;
            return true;
        }
        double enter = 0.0;
        double exit = maxDistance;
        if(!clipPath(computeShapeBounds(shape, pose), origin, Vec3(0.0), direction, maxDistance, enter, exit))
        {
            return false;
        }
        // The ray in the shape's own axes and unit, starting a little before its bounds.
        const double margin = 0.25 * glm::length(shape.HalfExtents);
        const double start = std::max(0.0, enter - margin);
        const double end = std::min(maxDistance, exit + margin);
        const Quat inverse = glm::conjugate(pose.Rotation);
        const Vec3 shapeOrigin = pose.Position + pose.Rotation * shape.Origin;
        const JPH::Vec3 from = toJolt(inverse * (origin + direction * start - shapeOrigin) / shape.Unit);
        const JPH::Vec3 along = toJolt(inverse * direction * ((end - start) / shape.Unit));
        if(!(along.Length() > 0.0f) || !std::isfinite(along.Length()) || from.IsNaN())
        {
            return false;
        }
        const JPH::RayCast ray(from, along);
        const JPH::RayCastSettings settings;
        ClosestRayCollector collector;
        shape.Shape->CastRay(ray, settings, JPH::SubShapeIDCreator(), collector);
        if(!collector.Hit)
        {
            return false;
        }
        const double fraction = std::clamp(static_cast<double>(collector.Result.mFraction), 0.0, 1.0);
        result.Distance = std::min(maxDistance, start + fraction * (end - start));
        if(shape.Class == ShapeClass::CONVEX && start == 0.0 && fraction == 0.0)
        {
            // The ray starts inside the solid.
            result.Normal = -direction;
            return true;
        }
        const Vec3 normal = pose.Rotation * toModel(shape.Shape->GetSurfaceNormal(collector.Result.mSubShapeID2, ray.GetPointOnRay(collector.Result.mFraction)));
        const double length = glm::length(normal);
        result.Normal = length > 0.0 && std::isfinite(length) ? normal / length : -direction;
        return std::isfinite(result.Distance);
    }
}
