#include "debuglines.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>

#include "physicsworldimpl.h"

namespace mse
{
    namespace
    {
        constexpr uint32_t MinCircleSegments = 4;
        constexpr uint32_t MaxCircleSegments = 256;
        // Triangles fetched from a mesh shape at a time.
        constexpr uint32_t TriangleBatch = 256;

        // Collects the lines of one collider in the shape's own axes and puts them into the world.
        struct Wireframe
        {
            const ShapePose& Pose;
            const Uuid& Entity;
            std::vector<DebugLine>& Lines;
            uint64_t Limit = 0;
            bool Full = false;

            void Line(const Vec3& from, const Vec3& to)
            {
                if(Lines.size() >= Limit)
                {
                    Full = true;
                    return;
                }
                Lines.push_back({Pose.Position + Pose.Rotation * from, Pose.Position + Pose.Rotation * to, Entity, DebugLineKind::COLLIDER});
            }

            // Part of a circle around `center` in the plane of the unit vectors u and v, from angle 0 on.
            void Arc(const Vec3& center, const Vec3& u, const Vec3& v, double radius, double sweep, uint32_t segments)
            {
                Vec3 previous = center + u * radius;
                for(uint32_t i = 1; i <= segments; i++)
                {
                    const double angle = sweep * static_cast<double>(i) / static_cast<double>(segments);
                    const Vec3 next = center + (u * std::cos(angle) + v * std::sin(angle)) * radius;
                    Line(previous, next);
                    previous = next;
                }
            }
        };

        void drawCollider(const BuiltCollider& collider, const DebugLineOptions& options, Wireframe& wire)
        {
            const uint32_t segments = std::clamp(options.CircleSegments, MinCircleSegments, MaxCircleSegments);
            const double turn = 2.0 * std::numbers::pi;
            const Vec3 x(1.0, 0.0, 0.0);
            const Vec3 y(0.0, 1.0, 0.0);
            const Vec3 z(0.0, 0.0, 1.0);
            const Vec3 size = collider.Info.Size;
            // A capsule of half height 0 is a sphere and is drawn as a capsule without sides.
            switch(collider.Info.Shape)
            {
            case ColliderShape::SPHERE:
                wire.Arc(Vec3(0.0), x, y, size.x, turn, segments);
                wire.Arc(Vec3(0.0), y, z, size.x, turn, segments);
                wire.Arc(Vec3(0.0), z, x, size.x, turn, segments);
                break;
            case ColliderShape::BOX:
                for(int32_t axis = 0; axis < 3; axis++)
                {
                    const int32_t second = (axis + 1) % 3;
                    const int32_t third = (axis + 2) % 3;
                    for(double a : {-1.0, 1.0})
                    {
                        for(double b : {-1.0, 1.0})
                        {
                            Vec3 from(0.0);
                            from[axis] = -size[axis];
                            from[second] = a * size[second];
                            from[third] = b * size[third];
                            Vec3 to = from;
                            to[axis] = size[axis];
                            wire.Line(from, to);
                        }
                    }
                }
                break;
            case ColliderShape::CAPSULE:
            case ColliderShape::CYLINDER:
                for(double end : {-1.0, 1.0})
                {
                    wire.Arc(y * (end * size.y), x, z, size.x, turn, segments);
                    if(collider.Info.Shape == ColliderShape::CAPSULE)
                    {
                        wire.Arc(y * (end * size.y), x, y * end, size.x, 0.5 * turn, std::max(segments / 2, 2u));
                        wire.Arc(y * (end * size.y), z, y * end, size.x, 0.5 * turn, std::max(segments / 2, 2u));
                    }
                }
                for(const Vec3& side : {x, -x, z, -z})
                {
                    wire.Line(side * size.x - y * size.y, side * size.x + y * size.y);
                }
                break;
            case ColliderShape::PLANE:
            {
                const double half = options.PlaneHalfSize;
                const uint32_t lines = std::clamp(options.PlaneGridLines, 2u, MaxCircleSegments);
                for(uint32_t i = 0; i < lines; i++)
                {
                    const double at = -half + 2.0 * half * static_cast<double>(i) / static_cast<double>(lines - 1);
                    wire.Line(Vec3(at, 0.0, -half), Vec3(at, 0.0, half));
                    wire.Line(Vec3(-half, 0.0, at), Vec3(half, 0.0, at));
                }
                wire.Line(Vec3(0.0), y * (0.25 * half));
                break;
            }
            case ColliderShape::CONVEX_HULL:
            {
                const JPH::ConvexHullShape* hull = static_cast<const JPH::ConvexHullShape*>(collider.Shape.Shape.GetPtr());
                const auto point = [&](JPH::uint index)
                {
                    const JPH::Vec3 p = hull->GetPoint(index);
                    return collider.Shape.Origin + Vec3(p.GetX(), p.GetY(), p.GetZ()) * collider.Shape.Unit;
                };
                JPH::uint face[JPH::ConvexHullShape::cMaxPointsInHull];
                for(JPH::uint f = 0; f < hull->GetNumFaces() && !wire.Full; f++)
                {
                    const JPH::uint count = hull->GetFaceVertices(f, JPH::ConvexHullShape::cMaxPointsInHull, face);
                    for(JPH::uint i = 0; i < count; i++)
                    {
                        // Every edge belongs to two faces, which run through it in opposite directions.
                        const JPH::uint from = face[i];
                        const JPH::uint to = face[(i + 1) % count];
                        if(from < to)
                        {
                            wire.Line(point(from), point(to));
                        }
                    }
                }
                break;
            }
            case ColliderShape::MESH:
            {
                JPH::Shape::GetTrianglesContext context{};
                collider.Shape.Shape->GetTrianglesStart(context, JPH::AABox::sBiggest(), JPH::Vec3::sZero(), JPH::Quat::sIdentity(), JPH::Vec3::sOne());
                JPH::Float3 vertices[3 * TriangleBatch];
                const auto point = [&](const JPH::Float3& p)
                {
                    return collider.Shape.Origin + Vec3(p.x, p.y, p.z) * collider.Shape.Unit;
                };
                // At most one batch more than the mesh has triangles: the loop ends with the mesh or the limit.
                for(uint32_t batch = 0; batch <= collider.Info.Elements / TriangleBatch + 1 && !wire.Full; batch++)
                {
                    const int32_t count = collider.Shape.Shape->GetTrianglesNext(context, static_cast<int32_t>(TriangleBatch), vertices);
                    if(count <= 0)
                    {
                        break;
                    }
                    for(int32_t triangle = 0; triangle < count; triangle++)
                    {
                        const JPH::Float3* corner = &vertices[3 * triangle];
                        wire.Line(point(corner[0]), point(corner[1]));
                        wire.Line(point(corner[1]), point(corner[2]));
                        wire.Line(point(corner[2]), point(corner[0]));
                    }
                }
                break;
            }
            }
        }
    }

    bool collectColliderLines(const PhysicsWorld& world, const DebugLineOptions& options, std::vector<DebugLine>& lines)
    {
        const PhysicsWorld::Impl& impl = world.GetImpl();
        const uint64_t limit = lines.size() + options.MaxLines;
        for(const BuiltCollider& collider : impl.Built.Colliders)
        {
            const uint64_t start = lines.size();
            Wireframe wire{collider.World, collider.Info.Entity, lines, limit};
            drawCollider(collider, options, wire);
            if(wire.Full)
            {
                lines.resize(start);
                return false;
            }
        }
        return true;
    }

    bool collectContactLines(const PhysicsWorld& world, const DebugLineOptions& options, std::vector<DebugLine>& lines)
    {
        const uint64_t limit = lines.size() + options.MaxLines;
        for(const Contact& contact : world.GetContacts())
        {
            const Uuid& entity = world.GetCollider(contact.ColliderA).Entity;
            for(uint32_t i = 0; i < contact.PointCount; i++)
            {
                if(lines.size() + 4 > limit)
                {
                    return false;
                }
                const ContactPoint& point = contact.Points[i];
                for(int32_t axis = 0; axis < 3; axis++)
                {
                    Vec3 offset(0.0);
                    offset[axis] = options.ContactMarkerHalfSize;
                    lines.push_back({point.Position - offset, point.Position + offset, entity, DebugLineKind::CONTACT_POINT});
                }
                lines.push_back({point.Position, point.Position + point.Normal * options.ContactNormalLength, entity, DebugLineKind::CONTACT_NORMAL});
            }
        }
        return true;
    }
}
