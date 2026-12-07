#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/Shape.h>

#include "mse/asset/meshdata.h"
#include "mse/physics/contact.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/components.h"

// Shapes of the collision library (Jolt Physics, single precision) behind numbers in the model's units and double
// precision, and the three things the module asks of two shapes: do they overlap, when does one moved along a line
// touch the other, where does a ray meet one.
//
// Jolt never sees a model coordinate. Every shape is built at a size of about 1: its lengths are divided by a
// power of two, the shape's unit (2^Exponent), so that neither a model in millimetres nor one in kilometres meets
// the absolute thresholds inside Jolt. A pair is handed over in a frame of its own: the origin at the smaller
// shape (the subtraction is done in double), lengths in the smaller shape's unit; the larger shape gets the ratio
// of the units, a power of two, as Jolt's scale. Results are brought back the same way. The accuracy of a pair is
// therefore single precision relative to the larger of the two shapes: about 1e-7 times the ratio of their sizes,
// relative to the smaller one. Sizes that differ by more than 2^20 are refused.
namespace mse
{
    // Position and orientation (unit quaternion) of a shape's own origin in world coordinates.
    struct ShapePose
    {
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
    };

    enum class ShapeClass : uint8_t
    {
        CONVEX,
        MESH,
        PLANE
    };

    struct ColliderShapeData
    {
        JPH::RefConst<JPH::Shape> Shape;
        ShapeClass Class = ShapeClass::CONVEX;
        // One Jolt length is Unit = 2^Exponent model lengths. Not used by a plane.
        int32_t Exponent = 0;
        double Unit = 1.0;
        // Where Jolt's origin of the shape (its centre of mass) is, in the shape's own axes and model units.
        Vec3 Origin = Vec3(0.0);
        // The box around the shape in its own axes, model units. Not used by a plane.
        Vec3 Center = Vec3(0.0);
        Vec3 HalfExtents = Vec3(0.0);
        // ColliderInfo::Size and ColliderInfo::Elements.
        Vec3 Size = Vec3(0.0);
        uint32_t Elements = 0;
    };

    // A sphere, box, capsule, cylinder or plane of the given size (Collider.size times the scale; a plane takes
    // none). Returns false and sets `error` (a sentence without the entity's name) if the size cannot be used.
    bool makePrimitiveShape(ColliderShape kind, const Vec3& size, ColliderShapeData& shape, std::string& error);
    // The convex hull of the vertices of a mesh, or the surface of its triangles, each coordinate multiplied by
    // `scale`. Returns false and sets `error`; `warnings` gets what was changed (a reduced hull, dropped triangles).
    bool makeGeometryShape(const MeshData& mesh, ColliderShape kind, const Vec3& scale, const PhysicsLimits& limits, ColliderShapeData& shape, std::string& error, std::vector<std::string>& warnings);

    // The world box around a shape at a pose, a little larger than the shape (by a millionth of its size), so that
    // rounding never hides a pair that touches. A plane: Infinite.
    ColliderBounds computeShapeBounds(const ColliderShapeData& shape, const ShapePose& pose);
    // The unit normal of a plane shape at a pose, pointing out of the solid half-space.
    Vec3 getPlaneNormal(const ShapePose& pose);

    enum class PairStatus : uint8_t
    {
        APART,
        TOUCHING,
        // The two sizes differ by more than 2^20: single precision cannot hold the pair.
        SIZES_TOO_DIFFERENT
    };

    // The points of an overlap, deepest first; normals point from the first shape to the second.
    struct PairResult
    {
        uint32_t PointCount = 0;
        ContactPoint Points[MaxContactPoints];
    };

    // Whether two shapes overlap, and where. Mesh against mesh, mesh against plane and plane against plane are
    // never asked (the caller's rule); they give APART. Allocates nothing.
    PairStatus collideShapes(const ColliderShapeData& first, const ShapePose& firstPose, const ColliderShapeData& second, const ShapePose& secondPose, PairResult& result);

    struct SweepResult
    {
        double Distance = 0.0;
        // On the second shape.
        Vec3 Position = Vec3(0.0);
        // From the first shape to the second.
        Vec3 Normal = Vec3(0.0);
    };

    // The first shape (convex) moved from its pose along `direction` (unit) for at most `maxDistance`: where it
    // first touches the second. TOUCHING with Distance 0 if they overlap at the start.
    PairStatus sweepShapes(const ColliderShapeData& first, const ShapePose& firstPose, const Vec3& direction, double maxDistance, const ColliderShapeData& second, const ShapePose& secondPose, SweepResult& result);

    struct RayResult
    {
        double Distance = 0.0;
        Vec3 Normal = Vec3(0.0);
    };

    // Where the ray from `origin` along `direction` (unit) first meets the shape within `maxDistance`.
    bool castRayAtShape(const ColliderShapeData& shape, const ShapePose& pose, const Vec3& origin, const Vec3& direction, double maxDistance, RayResult& result);
}
