#include "mechanismshapes.h"

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <unordered_map>

#include "mse/render/mechanismoverlay.h"
#include "mse/scene/attachment.h"

namespace mse
{
    namespace
    {
        // Shorter vectors have no direction.
        constexpr double TinyLength = 1e-12;

        bool hasDirection(const Vec3& v)
        {
            const double length = glm::length(v);
            return length > TinyLength && std::isfinite(length);
        }

        Vec3 unitOr(const Vec3& v, const Vec3& fallback)
        {
            return hasDirection(v) ? v / glm::length(v) : fallback;
        }

        // The world matrix without scale: where an entity is and how it is turned (as the overlay draws a body).
        Mat4 rigidWorld(const Scene& scene, Entity entity)
        {
            Mat4 world = scene.GetWorldMatrix(entity);
            for(int32_t c = 0; c < 3; ++c)
            {
                Vec3 unit(0.0);
                unit[c] = 1.0;
                world[c] = glm::dvec4(unitOr(Vec3(world[c]), unit), 0.0);
            }
            return world;
        }

        // Two unit vectors that make (axis, p, q) a right-handed frame, q as near to `hint` as the axis allows (for a
        // planar model the hint is Z: p lies in the plane, q along Z).
        void perpendiculars(const Vec3& axis, const Vec3& hint, const Vec3& otherHint, Vec3& p, Vec3& q)
        {
            Vec3 h = hint - glm::dot(hint, axis) * axis;
            if(!(glm::length(h) > 1e-6))
            {
                h = otherHint - glm::dot(otherHint, axis) * axis;
            }
            if(!(glm::length(h) > 1e-6))
            {
                const Vec3 any = std::fabs(axis.x) < 0.9 ? Vec3(1.0, 0.0, 0.0) : Vec3(0.0, 1.0, 0.0);
                h = any - glm::dot(any, axis) * axis;
            }
            q = glm::normalize(h);
            p = glm::cross(q, axis);
        }

        Mat4 columns(const Vec3& x, const Vec3& y, const Vec3& z, const Vec3& origin)
        {
            Mat4 m(1.0);
            m[0] = glm::dvec4(x, 0.0);
            m[1] = glm::dvec4(y, 0.0);
            m[2] = glm::dvec4(z, 0.0);
            m[3] = glm::dvec4(origin, 1.0);
            return m;
        }

        Vec4 color(const double (&rgb)[3])
        {
            return Vec4(rgb[0], rgb[1], rgb[2], 1.0);
        }

        // Collects the draws of one frame.
        struct Emitter
        {
            const Scene& Shown;
            const MechanismShapeOptions& Options;
            std::vector<GeneratedDraw>& Draws;
            bool Planar = false;
            // The axes a perpendicular is chosen from: Z then Y of the world.
            Vec3 Hint = Vec3(0.0, 0.0, 1.0);
            Vec3 OtherHint = Vec3(0.0, 1.0, 0.0);
            // The Visual of the entity whose shapes are added (Begin): the colour that replaces the kind's, the
            // factor on the thickness, the entity's own opacity, and any MeshedElementOpacity multiplier.
            bool UseColor = false;
            Vec4 Color = Vec4(1.0);
            double Factor = 1.0;
            double Opacity = 1.0;
            double ElementOpacity = 1.0;

            double E() const
            {
                return Options.Extent;
            }

            // E times the entity's thickness factor: what the sizes across a shape are fractions of.
            double Thick() const
            {
                return Options.Extent * Factor;
            }

            // The entity's Visual for the shapes added next: false if it is hidden. `custom` is set to its Visual if it
            // asks for a shape of its own.
            bool Begin(Entity entity, const VisualComponent*& custom)
            {
                const VisualComponent* visual = Shown.TryGet<VisualComponent>(entity);
                custom = visual != nullptr && visual->Mode == VisualMode::CUSTOM ? visual : nullptr;
                UseColor = visual != nullptr && visual->UseColor;
                Color = visual != nullptr ? Vec4(Vec3(visual->Color), 1.0) : Vec4(1.0);
                Factor = visual != nullptr && visual->Mode == VisualMode::AUTO && visual->Thickness > 0.0 && std::isfinite(visual->Thickness) ? visual->Thickness : 1.0;
                Opacity = visual != nullptr && std::isfinite(visual->Opacity) ? std::clamp(visual->Opacity, 0.0, 1.0) : 1.0;
                ElementOpacity = 1.0;
                return visual == nullptr || visual->Mode != VisualMode::HIDDEN;
            }

            void Add(GeneratedShape shape, const Mat4& world, const Vec4& base, Entity owner)
            {
                const double alpha = std::clamp(Opacity * ElementOpacity, 0.0, 1.0);
                if(alpha <= 1e-4)
                {
                    return;
                }
                //the renderer draws in single precision: a matrix it cannot hold is no shape (its bounds would be
                //infinite), and the list is bounded
                for(int32_t c = 0; c < 4; ++c)
                {
                    for(int32_t r = 0; r < 4; ++r)
                    {
                        if(!(std::abs(world[c][r]) <= static_cast<double>(FLT_MAX)))
                        {
                            return;
                        }
                    }
                }
                if(Draws.size() >= MaxMechanismDraws)
                {
                    return;
                }
                const Vec4 rgb = UseColor ? Color : base;
                GeneratedDraw draw;
                draw.Shape = shape;
                draw.World = world;
                draw.BaseColor = Vec4(Vec3(rgb), alpha);
                draw.Metallic = 0.0;
                draw.Roughness = ShapeRoughness;
                draw.Owner = Options.Pickable ? owner : NullEntity;
                Draws.push_back(draw);
            }

            // A box from a to b, `width` x `depth` across (depth along the hint: Z in a planar model).
            void Bar(const Vec3& a, const Vec3& b, double width, double depth, const Vec3& hint, const Vec4& base, Entity owner)
            {
                const Vec3 along = b - a;
                if(!hasDirection(along))
                {
                    return;
                }
                const Vec3 axis = glm::normalize(along);
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(axis, hint, OtherHint, p, q);
                Add(GeneratedShape::BOX, columns(along, p * width, q * depth, 0.5 * (a + b)), base, owner);
            }

            // A box centred at `centre`, `length` along the unit axis and `width` x `depth` across.
            void BoxAlong(const Vec3& centre, const Vec3& axis, double length, double width, double depth, const Vec3& hint, const Vec4& base, Entity owner)
            {
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(axis, hint, OtherHint, p, q);
                Add(GeneratedShape::BOX, columns(axis * length, p * width, q * depth, centre), base, owner);
            }

            // A cylinder centred at `centre` along the unit axis.
            void Cylinder(const Vec3& centre, const Vec3& axis, double radius, double length, const Vec4& base, Entity owner)
            {
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(axis, Hint, OtherHint, p, q);
                Add(GeneratedShape::CYLINDER, columns(q * (2.0 * radius), axis * length, p * (2.0 * radius), centre), base, owner);
            }

            // A cylinder from a to b.
            void Rod(const Vec3& a, const Vec3& b, double radius, const Vec4& base, Entity owner)
            {
                if(hasDirection(b - a))
                {
                    Cylinder(0.5 * (a + b), glm::normalize(b - a), radius, glm::length(b - a), base, owner);
                }
            }

            void Ball(const Vec3& centre, double radius, const Vec4& base, Entity owner)
            {
                Add(GeneratedShape::SPHERE, columns(Vec3(2.0 * radius, 0.0, 0.0), Vec3(0.0, 2.0 * radius, 0.0), Vec3(0.0, 0.0, 2.0 * radius), centre), base, owner);
            }

            // A cube of edge `size` in the axes of `frame` (a rigid world matrix) at `centre`.
            void Cube(const Mat4& frame, const Vec3& centre, double size, const Vec4& base, Entity owner)
            {
                Add(GeneratedShape::BOX, columns(Vec3(frame[0]) * size, Vec3(frame[1]) * size, Vec3(frame[2]) * size, centre), base, owner);
            }

            // A Visual's own shape: centred at `place` + the offset in the axes of `frame` (a rigid world matrix), in
            // those axes; a cylinder and a capsule along Y. A capsule is a cylinder and two balls, so that its ends are
            // round in any proportion (a capsule shorter than its diameter is a ball).
            void Custom(const VisualComponent& visual, const Mat4& frame, const Vec3& place, const Vec4& base, Entity owner)
            {
                const Vec3 x(frame[0]);
                const Vec3 y(frame[1]);
                const Vec3 z(frame[2]);
                const Vec3 centre = place + x * visual.Offset.x + y * visual.Offset.y + z * visual.Offset.z;
                //a size of 0 is drawn very thin: a matrix of determinant 0 has no normals to shade with
                const Vec3 size = glm::max(visual.Size, Vec3(ShapeMinimumCustomSize * E()));
                switch(visual.Shape)
                {
                case VisualShape::BOX:
                    Add(GeneratedShape::BOX, columns(x * size.x, y * size.y, z * size.z, centre), base, owner);
                    break;
                case VisualShape::CYLINDER:
                    Add(GeneratedShape::CYLINDER, columns(x * size.x, y * size.y, z * size.x, centre), base, owner);
                    break;
                case VisualShape::SPHERE:
                    Add(GeneratedShape::SPHERE, columns(x * size.x, y * size.x, z * size.x, centre), base, owner);
                    break;
                case VisualShape::CAPSULE:
                {
                    const double straight = std::max(size.y - size.x, 0.0);
                    if(straight > 0.0)
                    {
                        Add(GeneratedShape::CYLINDER, columns(x * size.x, y * straight, z * size.x, centre), base, owner);
                    }
                    for(const double side : {-0.5, 0.5})
                    {
                        Add(GeneratedShape::SPHERE, columns(x * size.x, y * size.x, z * size.x, centre + y * (side * straight)), base, owner);
                    }
                    break;
                }
                }
            }
        };

        // Where a body's shape reaches: its origin and the points something attaches to, merged.
        struct BodyShapePoints
        {
            std::vector<Vec3> Points;
        };

        void addMerged(std::vector<Vec3>& points, const Vec3& point, double tolerance)
        {
            if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            {
                return;
            }
            for(const Vec3& existing : points)
            {
                if(glm::length(existing - point) <= tolerance)
                {
                    return;
                }
            }
            points.push_back(point);
        }

        // The convex hull of points in the XY plane (Andrew's monotone chain), counter-clockwise; collinear points
        // are left out.
        std::vector<Vec3> convexHullXY(std::vector<Vec3> points)
        {
            if(points.size() < 3)
            {
                return points;
            }
            std::sort(points.begin(), points.end(), [](const Vec3& a, const Vec3& b)
                      {
                          return a.x < b.x || (a.x == b.x && a.y < b.y);
                      });
            const auto turn = [](const Vec3& o, const Vec3& a, const Vec3& b)
            {
                return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
            };
            std::vector<Vec3> hull;
            for(uint32_t pass = 0; pass < 2; ++pass)
            {
                const uint64_t start = hull.size();
                for(uint64_t k = 0; k < points.size(); ++k)
                {
                    const Vec3& point = pass == 0 ? points[k] : points[points.size() - 1 - k];
                    while(hull.size() >= start + 2 && turn(hull[hull.size() - 2], hull[hull.size() - 1], point) <= 0.0)
                    {
                        hull.pop_back();
                    }
                    hull.push_back(point);
                }
                hull.pop_back();
            }
            return hull;
        }

        double hullArea(const std::vector<Vec3>& hull)
        {
            double area = 0.0;
            for(uint64_t i = 0; i < hull.size(); ++i)
            {
                const Vec3& a = hull[i];
                const Vec3& b = hull[(i + 1) % hull.size()];
                area += a.x * b.y - b.x * a.y;
            }
            return 0.5 * std::fabs(area);
        }

        // The resolved world position of an attachment point (where the simulation puts it), or its entity's world
        // position if it lies below no body.
        Vec3 attachmentPosition(const Scene& scene, Entity entity, Entity& body)
        {
            AttachedPoint point;
            if(resolveAttachmentPoint(scene, entity, point) == AttachmentStatus::RESOLVED)
            {
                body = point.Body;
                return getAttachmentWorldPosition(scene, point.Body, point.P);
            }
            body = NullEntity;
            return Vec3(scene.GetWorldMatrix(entity)[3]);
        }

        // The body entity a reference names, if it is a body.
        Entity bodyEntity(const Scene& scene, const Uuid& id)
        {
            const Entity entity = id.IsNil() ? NullEntity : scene.FindEntity(id);
            return entity != NullEntity && scene.TryGet<BodyComponent>(entity) != nullptr ? entity : NullEntity;
        }

        // The thickness factor of an entity's Visual (Emitter::Begin's rule): 1 without one.
        double thicknessFactor(const Scene& scene, Entity entity)
        {
            const VisualComponent* visual = entity != NullEntity ? scene.TryGet<VisualComponent>(entity) : nullptr;
            return visual != nullptr && visual->Mode == VisualMode::AUTO && visual->Thickness > 0.0 && std::isfinite(visual->Thickness) ? visual->Thickness : 1.0;
        }

        // The rigid world matrix of the body a reference names, or the identity.
        Mat4 bodyFrame(const Scene& scene, const Uuid& body)
        {
            const Entity entity = body.IsNil() ? NullEntity : scene.FindEntity(body);
            return entity != NullEntity ? rigidWorld(scene, entity) : Mat4(1.0);
        }

        // The body entity resolved from an element's body reference or its attachment point fallback.
        Entity resolvedElementBody(const Scene& scene, const Uuid& bodyId, const Uuid& pointId)
        {
            if(const Entity body = bodyEntity(scene, bodyId); body != NullEntity)
            {
                return body;
            }
            AttachedPoint point;
            if(!pointId.IsNil() && resolveAttachmentPoint(scene, pointId, point) == AttachmentStatus::RESOLVED)
            {
                return point.Body;
            }
            return NullEntity;
        }

        // Whether a joint should use MeshedElementOpacity in Meshes mode: every non-ground endpoint body present
        // has a visible mesh (or, when no non-ground endpoint exists, every present ground endpoint has one).
        bool jointUsesMeshedElementOpacity(const Scene& scene, const JointComponent& joint)
        {
            const Entity bodyI = resolvedElementBody(scene, joint.BodyI, joint.PointI);
            const Entity bodyJ = resolvedElementBody(scene, joint.BodyJ, joint.PointJ);
            bool hasMoving = false;
            bool allMovingMeshed = true;
            bool hasGround = false;
            bool allGroundMeshed = true;
            for(const Entity body : {bodyI, bodyJ})
            {
                if(body == NullEntity)
                {
                    continue;
                }
                const BodyComponent* component = scene.TryGet<BodyComponent>(body);
                if(component == nullptr)
                {
                    continue;
                }
                const bool meshed = bodyHasVisibleMesh(scene, body);
                if(component->Ground)
                {
                    hasGround = true;
                    allGroundMeshed = allGroundMeshed && meshed;
                }
                else
                {
                    hasMoving = true;
                    allMovingMeshed = allMovingMeshed && meshed;
                }
            }
            if(hasMoving)
            {
                return allMovingMeshed;
            }
            return hasGround && allGroundMeshed;
        }

        bool forceUsesMeshedElementOpacity(const Scene& scene, const ForceComponent& force)
        {
            const Entity bodyI = resolvedElementBody(scene, force.BodyI, force.PointI);
            const Entity bodyJ = resolvedElementBody(scene, force.BodyJ, force.PointJ);
            bool hasMoving = false;
            bool allMovingMeshed = true;
            bool hasGround = false;
            bool allGroundMeshed = true;
            for(const Entity body : {bodyI, bodyJ})
            {
                if(body == NullEntity)
                {
                    continue;
                }
                const BodyComponent* component = scene.TryGet<BodyComponent>(body);
                if(component == nullptr)
                {
                    continue;
                }
                const bool meshed = bodyHasVisibleMesh(scene, body);
                if(component->Ground)
                {
                    hasGround = true;
                    allGroundMeshed = allGroundMeshed && meshed;
                }
                else
                {
                    hasMoving = true;
                    allMovingMeshed = allMovingMeshed && meshed;
                }
            }
            if(hasMoving)
            {
                return allMovingMeshed;
            }
            return hasGround && allGroundMeshed;
        }

        void drawForceShape(Emitter& out, const Scene& shown, Entity entity, const ForceComponent& force)
        {
            if(!force.Enabled || force.Type == ForceType::GRAVITY || force.BodyI.IsNil())
            {
                return;
            }
            const double t = out.Thick();
            const Vec4 base = color(ShapeForceColor);
            const Mat4 frameI = bodyFrame(shown, force.BodyI);
            const Entity bodyI = bodyEntity(shown, force.BodyI);
            const Entity bodyJ = bodyEntity(shown, force.BodyJ);

            switch(force.Type)
            {
            case ForceType::APPLIED_FORCE:
            {
                const Vec3 pi = getBodyPoint(shown, force.BodyI, force.PointI, force.Pi);
                Vec3 fWorld = force.Frame == ForceFrame::LOCAL ? Vec3(frameI * glm::dvec4(force.Force, 0.0)) : force.Force;
                if(out.Planar)
                {
                    fWorld.z = 0.0;
                }
                const double shaftR = 0.009 * t;
                const double headR = 0.020 * t;
                const double len = 0.14 * t;
                if(hasDirection(fWorld))
                {
                    const Vec3 dir = glm::normalize(fWorld);
                    out.Rod(pi, pi + dir * len, shaftR, base, entity);
                    out.Ball(pi + dir * len, headR, base, entity);
                    if(bodyJ != NullEntity)
                    {
                        const Vec3 pj = getBodyPoint(shown, force.BodyJ, force.PointJ, force.Pj);
                        out.Rod(pj, pj - dir * len, shaftR, base, entity);
                        out.Ball(pj - dir * len, headR, base, entity);
                    }
                }
                else
                {
                    out.Ball(pi, headR, base, entity);
                }
                break;
            }
            case ForceType::APPLIED_TORQUE:
            {
                const Vec3 originI = getBodyPoint(shown, force.BodyI, Vec3(0.0));
                Vec3 tWorld = force.Frame == ForceFrame::LOCAL ? Vec3(frameI * glm::dvec4(force.Torque, 0.0)) : force.Torque;
                if(out.Planar)
                {
                    tWorld = Vec3(0.0, 0.0, force.Torque.z);
                }
                const Vec3 axis = unitOr(tWorld, Vec3(0.0, 0.0, 1.0));
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(axis, out.Hint, out.OtherHint, p, q);
                const double radius = 0.065 * t;
                const double tubeR = 0.009 * t;
                constexpr uint32_t Segments = 10;
                Vec3 prev = originI + p * radius;
                for(uint32_t i = 1; i <= Segments; ++i)
                {
                    const double angle = 1.5 * 3.141592653589793 * static_cast<double>(i) / static_cast<double>(Segments);
                    const Vec3 pt = originI + (p * std::cos(angle) + q * std::sin(angle)) * radius;
                    out.Rod(prev, pt, tubeR, base, entity);
                    prev = pt;
                }
                out.Ball(prev, 0.018 * t, base, entity);
                break;
            }
            case ForceType::TORSIONAL_SPRING_DAMPER:
            {
                const Vec3 originI = getBodyPoint(shown, force.BodyI, Vec3(0.0));
                const Vec3 originJ = bodyJ != NullEntity ? getBodyPoint(shown, force.BodyJ, Vec3(0.0)) : originI;
                const BodyComponent* compI = bodyI != NullEntity ? shown.TryGet<BodyComponent>(bodyI) : nullptr;
                const Vec3 center = (compI != nullptr && compI->Ground && bodyJ != NullEntity) ? originJ : 0.5 * (originI + originJ);
                const Vec3 axis = out.Planar ? Vec3(0.0, 0.0, 1.0) : unitOr(Vec3(frameI * glm::dvec4(force.AxisI, 0.0)), Vec3(0.0, 0.0, 1.0));
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(axis, out.Hint, out.OtherHint, p, q);
                const double r0 = 0.032 * t;
                const double r1 = 0.072 * t;
                const double tubeR = 0.008 * t;
                constexpr uint32_t Segments = 14;
                Vec3 prev = center + p * r0;
                for(uint32_t i = 1; i <= Segments; ++i)
                {
                    const double frac = static_cast<double>(i) / static_cast<double>(Segments);
                    const double angle = 3.0 * 3.141592653589793 * frac;
                    const double r = r0 + (r1 - r0) * frac;
                    const Vec3 pt = center + (p * std::cos(angle) + q * std::sin(angle)) * r;
                    out.Rod(prev, pt, tubeR, base, entity);
                    prev = pt;
                }
                break;
            }
            case ForceType::BUSHING:
            {
                const Vec3 pi = getBodyPoint(shown, force.BodyI, force.PointI, force.Pi);
                const Vec3 pj = bodyJ != NullEntity ? getBodyPoint(shown, force.BodyJ, force.PointJ, force.Pj) : pi;
                const Vec3 center = 0.5 * (pi + pj);
                const double arm = 0.055 * t;
                const double rodR = 0.009 * t;
                const int32_t axes = out.Planar ? 2 : 3;
                for(int32_t c = 0; c < axes; ++c)
                {
                    const Vec3 a = unitOr(Vec3(frameI[c]), Vec3(c == 0 ? 1.0 : 0.0, c == 1 ? 1.0 : 0.0, c == 2 ? 1.0 : 0.0));
                    out.Rod(center - a * arm, center + a * arm, rodR, base, entity);
                }
                if(hasDirection(pj - pi))
                {
                    out.Rod(pi, pj, 0.006 * t, base, entity);
                }
                break;
            }
            case ForceType::DRAG:
            {
                const Vec3 pi = getBodyPoint(shown, force.BodyI, force.PointI, force.Pi);
                Vec3 dir = force.FluidVelocity;
                if(out.Planar)
                {
                    dir.z = 0.0;
                }
                dir = unitOr(dir, Vec3(-1.0, 0.0, 0.0));
                Vec3 p(0.0);
                Vec3 q(0.0);
                perpendiculars(dir, out.Hint, out.OtherHint, p, q);
                const double halfLen = 0.06 * t;
                const double sep = 0.025 * t;
                const double rodR = 0.007 * t;
                out.Rod(pi - dir * halfLen, pi + dir * halfLen, rodR, base, entity);
                out.Rod(pi + p * sep - dir * halfLen, pi + p * sep + dir * halfLen, rodR, base, entity);
                out.Rod(pi - p * sep - dir * halfLen, pi - p * sep + dir * halfLen, rodR, base, entity);
                break;
            }
            case ForceType::FRICTION:
            {
                const Vec3 pi = getBodyPoint(shown, force.BodyI, Vec3(0.0));
                Vec3 axis = (out.Planar && force.Rotational) ? Vec3(0.0, 0.0, 1.0) : unitOr(Vec3(frameI * glm::dvec4(force.AxisI, 0.0)), Vec3(1.0, 0.0, 0.0));
                if(out.Planar && !force.Rotational)
                {
                    axis.z = 0.0;
                    axis = unitOr(axis, Vec3(1.0, 0.0, 0.0));
                }
                const double rodR = 0.009 * t;
                if(force.Rotational)
                {
                    out.Cylinder(pi, axis, 0.045 * t, 0.022 * t, base, entity);
                }
                else
                {
                    Vec3 p(0.0);
                    Vec3 q(0.0);
                    perpendiculars(axis, out.Hint, out.OtherHint, p, q);
                    const double halfLen = 0.06 * t;
                    const double sep = 0.02 * t;
                    out.Rod(pi + p * sep - axis * halfLen, pi + p * sep + axis * halfLen, rodR, base, entity);
                    out.Rod(pi - p * sep - axis * halfLen, pi - p * sep + axis * halfLen, rodR, base, entity);
                }
                break;
            }
            case ForceType::GRAVITY:
                break;
            }
        }

        // Frame for a custom Visual on a joint: aligns local Y with the physical pin/rail axis for axial joints
        // (revolute, prismatic, cylindrical), falling back to body i's frame otherwise or when the axis is zero.
        Mat4 jointCustomFrame(const Scene& scene, const Emitter& out, const JointComponent& joint)
        {
            if(joint.Type == JointType::REVOLUTE || joint.Type == JointType::PRISMATIC || joint.Type == JointType::CYLINDRICAL)
            {
                const Vec3 pi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi);
                const Vec3 qi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi, joint.Qi, true);
                const bool planarRevolute = out.Planar && joint.Type == JointType::REVOLUTE;
                const Vec3 axisVector = planarRevolute ? Vec3(0.0, 0.0, 1.0) : pi - qi;
                if(hasDirection(axisVector))
                {
                    const Vec3 axis = glm::normalize(axisVector);
                    Vec3 p(0.0);
                    Vec3 q(0.0);
                    perpendiculars(axis, out.Hint, out.OtherHint, p, q);
                    return columns(q, axis, p, Vec3(0.0));
                }
            }
            return bodyFrame(scene, joint.BodyI);
        }

        void drawJoint(Emitter& out, const Scene& scene, Entity entity, const JointComponent& joint)
        {
            const double e = out.Thick();
            const Vec4 base = color(ShapeJointColor);
            const Vec3 pi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi);
            const Vec3 pj = getBodyPoint(scene, joint.BodyJ, joint.PointJ, joint.Pj);
            const Vec3 qi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi, joint.Qi, true);
            const Vec3 qj = getBodyPoint(scene, joint.BodyJ, joint.PointJ, joint.Pj, joint.Qj, true);
            //body i's axis Ai (Pi - Qi); a planar revolute joint turns about Z
            const bool planarRevolute = out.Planar && joint.Type == JointType::REVOLUTE;
            const Vec3 axisVector = planarRevolute ? Vec3(0.0, 0.0, 1.0) : pi - qi;
            const bool axis = hasDirection(axisVector);
            const Vec3 a = unitOr(axisVector, Vec3(0.0, 0.0, 1.0));
            switch(joint.Type)
            {
            case JointType::REVOLUTE:
                if(!axis)
                {
                    out.Ball(pi, ShapeBallRadius * e, base, entity);
                    break;
                }
                out.Cylinder(pi, a, ShapeJointRadius * e, (out.Planar ? ShapePlanarJointLength : ShapeJointLength) * e, base, entity);
                break;
            case JointType::PRISMATIC:
            {
                if(!axis)
                {
                    out.Ball(pi, ShapeBallRadius * e, base, entity);
                    break;
                }
                //the rail lies on body i, in body i's colour; the block on body j is that body's (buildMechanismShapes).
                //It runs along the axis through Pi from Pi to the slider's point - Pj projected onto the axis line,
                //s = Pi + ((Pj - Pi) . a) a - and on by ShapeRailMargin E beyond both (D111); where the two coincide
                //it is 2 ShapeRailMargin E long, centred at Pi
                const Entity bodyI = bodyEntity(scene, joint.BodyI);
                const BodyComponent* body = bodyI != NullEntity ? scene.TryGet<BodyComponent>(bodyI) : nullptr;
                const Vec4 rail = color(body != nullptr && body->Ground ? ShapeGroundColor : ShapeBodyColor);
                const double travel = glm::dot(pj - pi, a);
                const double along = std::isfinite(travel) ? travel : 0.0;
                //the margin holds half the slider's block, which a thicker body j makes longer (its Visual thickness)
                const double sliderFactor = thicknessFactor(scene, bodyEntity(scene, joint.BodyJ));
                const double margin = sliderFactor > 1.0 ? (0.5 * ShapeSliderLength * sliderFactor + 0.04) * out.E() : ShapeRailMargin * out.E();
                const double low = std::min(along, 0.0) - margin;
                const double high = std::max(along, 0.0) + margin;
                out.BoxAlong(pi + a * (0.5 * (low + high)), a, high - low, ShapeBarWidth * e, ShapeBarWidth * e, out.Hint, rail, entity);
                break;
            }
            case JointType::FIXED:
            {
                const Entity bodyI = bodyEntity(scene, joint.BodyI);
                out.Cube(bodyI != NullEntity ? rigidWorld(scene, bodyI) : Mat4(1.0), pi, ShapeFixedSize * e, base, entity);
                break;
            }
            case JointType::SPHERICAL:
                out.Ball(pi, ShapeBallRadius * e, base, entity);
                break;
            case JointType::CYLINDRICAL:
                if(!axis)
                {
                    out.Ball(pi, ShapeBallRadius * e, base, entity);
                    break;
                }
                out.Cylinder(pi, a, ShapeJointRadius * e, ShapeJointLength * e, base, entity);
                out.Cylinder(pi, a, 0.5 * ShapeBarWidth * e, 2.0 * ShapeJointLength * e, base, entity);
                break;
            case JointType::DISTANCE:
                out.Rod(pi, pj, 0.25 * ShapeBarWidth * e, base, entity);
                out.Ball(pi, ShapeDistanceBallRadius * e, base, entity);
                if(glm::length(pj - pi) > ShapeMergeDistance * out.E())
                {
                    out.Ball(pj, ShapeDistanceBallRadius * e, base, entity);
                }
                break;
            case JointType::UNIVERSAL:
            {
                //a cross: the axes of body i and of body j
                const Vec3 axisJ = pj - qj;
                if(!axis && !hasDirection(axisJ))
                {
                    out.Ball(pi, ShapeBallRadius * e, base, entity);
                    break;
                }
                if(axis)
                {
                    out.Cylinder(pi, a, 0.5 * ShapeJointRadius * e, ShapeUniversalLength * e, base, entity);
                }
                if(hasDirection(axisJ))
                {
                    out.Cylinder(pi, glm::normalize(axisJ), 0.5 * ShapeJointRadius * e, ShapeUniversalLength * e, base, entity);
                }
                break;
            }
            }
        }

        void drawSpring(Emitter& out, const Scene& scene, Entity entity, const SpringDamperComponent& spring)
        {
            const double e = out.Thick();
            const Vec3 a = getBodyPoint(scene, spring.BodyI, spring.PointI, spring.Pi);
            const Vec3 b = getBodyPoint(scene, spring.BodyJ, spring.PointJ, spring.Pj);
            const double length = glm::length(b - a);
            if(!(length > ShapeMergeDistance * out.E()) || !std::isfinite(length))
            {
                return;
            }
            const Vec3 axis = (b - a) / length;
            Vec3 p(0.0);
            Vec3 q(0.0);
            perpendiculars(axis, out.Hint, out.OtherHint, p, q);
            const double radius = ShapeCoilRadius * e;
            //the coil's mesh is one turn from y = 0 to 1 at radius 1 (GeneratedShape::COIL): the turns end to end
            const double wanted = std::ceil(length / (ShapeCoilPitch * radius));
            //a coil too thin for the quotient (infinite) gets the most turns, as one only very thin does
            const uint32_t turns = std::isfinite(wanted) ? static_cast<uint32_t>(std::clamp(wanted, static_cast<double>(ShapeCoilMinTurns), static_cast<double>(ShapeCoilMaxTurns))) : (wanted > 0.0 ? ShapeCoilMaxTurns : ShapeCoilMinTurns);
            const double pitch = length / static_cast<double>(turns);
            for(uint32_t turn = 0; turn < turns; ++turn)
            {
                out.Add(GeneratedShape::COIL, columns(q * radius, axis * pitch, p * radius, a + axis * (pitch * static_cast<double>(turn))), color(ShapeSpringColor), entity);
            }
            if(spring.Damping > 0.0)
            {
                out.Cylinder(0.5 * (a + b), axis, ShapeDamperRadius * e, length / 3.0, color(ShapeDamperColor), entity);
            }
        }
    }

    double computeMechanismExtent(const Scene& opened)
    {
        Vec3 low(0.0);
        Vec3 high(0.0);
        bool any = false;
        const auto add = [&](const Vec3& point)
        {
            if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
            {
                return;
            }
            low = any ? glm::min(low, point) : point;
            high = any ? glm::max(high, point) : point;
            any = true;
        };
        for(const Entity entity : opened.GetEntitiesInOrder())
        {
            if(opened.TryGet<BodyComponent>(entity) != nullptr)
            {
                add(Vec3(opened.GetWorldMatrix(entity)[3]));
            }
            if(const JointComponent* joint = opened.TryGet<JointComponent>(entity))
            {
                add(getBodyPoint(opened, joint->BodyI, joint->PointI, joint->Pi));
                add(getBodyPoint(opened, joint->BodyJ, joint->PointJ, joint->Pj));
            }
            if(const SpringDamperComponent* spring = opened.TryGet<SpringDamperComponent>(entity))
            {
                add(getBodyPoint(opened, spring->BodyI, spring->PointI, spring->Pi));
                add(getBodyPoint(opened, spring->BodyJ, spring->PointJ, spring->Pj));
            }
            if(const PointOfInterestComponent* point = opened.TryGet<PointOfInterestComponent>(entity))
            {
                add(getBodyPoint(opened, point->Body, point->Point, point->Position));
            }
            if(opened.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                Entity body = NullEntity;
                add(attachmentPosition(opened, entity, body));
            }
        }
        const double extent = any ? glm::length(high - low) : 0.0;
        return extent > 0.0 && std::isfinite(extent) ? extent : 1.0;
    }

    void buildMechanismShapes(const Scene& shown, const MechanismShapeOptions& options, std::vector<GeneratedDraw>& draws)
    {
        draws.clear();
        if(!options.Bodies && !options.Elements)
        {
            return;
        }
        Emitter out{shown, options, draws};
        out.Planar = shown.GetSettings().Dimension == ModelDimension::PLANAR;
        const double e = options.Extent;
        const double merge = ShapeMergeDistance * e;
        const std::vector<Entity> entities = shown.GetEntitiesInOrder();

        //the points every body's shape reaches, and the blocks of the sliders (body j of a prismatic joint)
        std::unordered_map<Uuid, BodyShapePoints> points;
        struct Slider
        {
            Vec3 Centre;
            Vec3 Axis;
        };
        std::unordered_map<Uuid, std::vector<Slider>> sliders;
        if(options.Bodies)
        {
            for(const Entity entity : entities)
            {
                if(const JointComponent* joint = shown.TryGet<JointComponent>(entity))
                {
                    points[joint->BodyI].Points.push_back(getBodyPoint(shown, joint->BodyI, joint->PointI, joint->Pi));
                    points[joint->BodyJ].Points.push_back(getBodyPoint(shown, joint->BodyJ, joint->PointJ, joint->Pj));
                    if(joint->Type == JointType::PRISMATIC)
                    {
                        const Vec3 pi = getBodyPoint(shown, joint->BodyI, joint->PointI, joint->Pi);
                        const Vec3 qi = getBodyPoint(shown, joint->BodyI, joint->PointI, joint->Pi, joint->Qi, true);
                        if(hasDirection(pi - qi))
                        {
                            sliders[joint->BodyJ].push_back({getBodyPoint(shown, joint->BodyJ, joint->PointJ, joint->Pj), glm::normalize(pi - qi)});
                        }
                    }
                }
                if(const SpringDamperComponent* spring = shown.TryGet<SpringDamperComponent>(entity))
                {
                    points[spring->BodyI].Points.push_back(getBodyPoint(shown, spring->BodyI, spring->PointI, spring->Pi));
                    points[spring->BodyJ].Points.push_back(getBodyPoint(shown, spring->BodyJ, spring->PointJ, spring->Pj));
                }
                if(const PointOfInterestComponent* point = shown.TryGet<PointOfInterestComponent>(entity))
                {
                    points[point->Body].Points.push_back(getBodyPoint(shown, point->Body, point->Point, point->Position));
                }
                //an attachment point belongs to its body whether something uses it or not
                if(shown.TryGet<AttachmentPointComponent>(entity) != nullptr)
                {
                    Entity body = NullEntity;
                    const Vec3 position = attachmentPosition(shown, entity, body);
                    if(body != NullEntity)
                    {
                        points[shown.GetId(body)].Points.push_back(position);
                    }
                }
            }
        }

        const double meshedOpacity = std::isfinite(options.MeshedElementOpacity) ? std::clamp(options.MeshedElementOpacity, 0.0, 1.0) : 1.0;
        const bool applyMeshedOpacity = !options.IgnoreMeshes && meshedOpacity < 1.0 - 1e-4;

        for(const Entity entity : entities)
        {
            const VisualComponent* custom = nullptr;
            const bool drawn = out.Begin(entity, custom);
            const double t = out.Thick();
            const BodyComponent* body = options.Bodies ? shown.TryGet<BodyComponent>(entity) : nullptr;
            if(body != nullptr && (options.IgnoreMeshes || !bodyHasVisibleMesh(shown, entity)) && drawn)
            {
                const Mat4 world = rigidWorld(shown, entity);
                const Vec3 origin(world[3]);
                const auto found = points.find(shown.GetId(entity));
                if(custom != nullptr)
                {
                    out.Custom(*custom, world, origin, color(body->Ground ? ShapeGroundColor : ShapeBodyColor), entity);
                }
                else if(body->Ground)
                {
                    // Ground is the inertial reference frame rather than a rigid body: in automatic mode it emits no
                    // 3D solid shape (mechanismoverlay.cpp draws its 2D hatched ground symbols and coordinate frame).
                    // Users can still attach a custom Visual or visible Mesh to ground if they want physical geometry.
                }
                else
                {
                    //S: the origin and the points, merged
                    std::vector<Vec3> set;
                    addMerged(set, origin, merge);
                    if(found != points.end())
                    {
                        for(const Vec3& point : found->second.Points)
                        {
                            addMerged(set, point, merge);
                        }
                    }
                    const Vec4 base = color(ShapeBodyColor);
                    const Vec3 bodyZ(world[2]);
                    const Vec3 hint = out.Planar ? Vec3(0.0, 0.0, 1.0) : bodyZ;
                    const double w = ShapeBarWidth * t;
                    const auto slider = sliders.find(shown.GetId(entity));
                    if(set.empty())
                    {
                        //the body's origin is not finite (a run that diverged, positions that overflow): nothing to draw
                    }
                    else if(set.size() == 1)
                    {
                        //a slider's block is the shape of a body that has no other point (they would lie in each other)
                        if(slider == sliders.end())
                        {
                            out.Cube(world, origin, ShapeBlockSize * t, base, entity);
                        }
                    }
                    else if(set.size() == 2)
                    {
                        //one point besides the origin: the bar to it and a block at the origin, the body's mass (D111);
                        //a slider's block takes the block's place
                        out.Bar(set[0], set[1], w, w, hint, base, entity);
                        if(slider == sliders.end() && set[0] == origin)
                        {
                            out.Cube(world, origin, ShapeBlockSize * t, base, entity);
                        }
                    }
                    else if(out.Planar)
                    {
                        const std::vector<Vec3> hull = convexHullXY(set);
                        if(hull.size() < 3 || hullArea(hull) < ShapeMinimumPlateArea * e * e)
                        {
                            //collinear: a bar between the two farthest points
                            uint64_t first = 0;
                            uint64_t second = 1;
                            double farthest = -1.0;
                            for(uint64_t i = 0; i < set.size(); ++i)
                            {
                                for(uint64_t j = i + 1; j < set.size(); ++j)
                                {
                                    const double distance = glm::length(set[j] - set[i]);
                                    if(distance > farthest)
                                    {
                                        farthest = distance;
                                        first = i;
                                        second = j;
                                    }
                                }
                            }
                            out.Bar(set[first], set[second], w, w, hint, base, entity);
                        }
                        else
                        {
                            //the hull as a fan of wedges, extruded w along Z about the body's plane
                            const Vec3 corner(hull[0].x, hull[0].y, origin.z);
                            for(uint64_t i = 1; i + 1 < hull.size(); ++i)
                            {
                                const Vec3 u(hull[i].x - hull[0].x, hull[i].y - hull[0].y, 0.0);
                                const Vec3 v(hull[i + 1].x - hull[0].x, hull[i + 1].y - hull[0].y, 0.0);
                                out.Add(GeneratedShape::WEDGE, columns(u, v, Vec3(0.0, 0.0, w), corner), base, entity);
                            }
                        }
                    }
                    else
                    {
                        //spatial: bars from the origin (the hub) to each point
                        for(uint64_t i = 1; i < set.size(); ++i)
                        {
                            out.Bar(set[0], set[i], w, w, hint, base, entity);
                        }
                    }
                    //the block of a slider: centred at its point of the prismatic joint, long along the axis
                    if(slider != sliders.end())
                    {
                        for(const Slider& block : slider->second)
                        {
                            out.BoxAlong(block.Centre, block.Axis, ShapeSliderLength * t, ShapeSliderWidth * t, ShapeSliderWidth * t, out.Planar ? Vec3(0.0, 0.0, 1.0) : bodyZ, base, entity);
                        }
                    }
                }
            }
            if(!options.Elements || !drawn)
            {
                continue;
            }
            if(const JointComponent* joint = shown.TryGet<JointComponent>(entity))
            {
                out.ElementOpacity = applyMeshedOpacity && jointUsesMeshedElementOpacity(shown, *joint) ? meshedOpacity : 1.0;
                if(custom != nullptr)
                {
                    out.Custom(*custom, jointCustomFrame(shown, out, *joint), getBodyPoint(shown, joint->BodyI, joint->PointI, joint->Pi), color(ShapeJointColor), entity);
                }
                else
                {
                    drawJoint(out, shown, entity, *joint);
                }
            }
            if(const SpringDamperComponent* spring = shown.TryGet<SpringDamperComponent>(entity))
            {
                out.ElementOpacity = 1.0;
                if(custom != nullptr)
                {
                    out.Custom(*custom, bodyFrame(shown, spring->BodyI), getBodyPoint(shown, spring->BodyI, spring->PointI, spring->Pi), color(ShapeSpringColor), entity);
                }
                else
                {
                    drawSpring(out, shown, entity, *spring);
                }
            }
            if(const ForceComponent* force = shown.TryGet<ForceComponent>(entity))
            {
                out.ElementOpacity = applyMeshedOpacity && forceUsesMeshedElementOpacity(shown, *force) ? meshedOpacity : 1.0;
                drawForceShape(out, shown, entity, *force);
            }
            if(const PointOfInterestComponent* point = shown.TryGet<PointOfInterestComponent>(entity))
            {
                const Entity pointBody = resolvedElementBody(shown, point->Body, point->Point);
                out.ElementOpacity = applyMeshedOpacity && pointBody != NullEntity && bodyHasVisibleMesh(shown, pointBody) ? meshedOpacity : 1.0;
                const Vec3 position = getBodyPoint(shown, point->Body, point->Point, point->Position);
                if(custom != nullptr)
                {
                    out.Custom(*custom, bodyFrame(shown, point->Body), position, color(ShapePointColor), entity);
                }
                else
                {
                    out.Ball(position, ShapePointRadius * t, color(ShapePointColor), entity);
                }
            }
            if(shown.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                Entity pointBody = NullEntity;
                const Vec3 position = attachmentPosition(shown, entity, pointBody);
                out.ElementOpacity = applyMeshedOpacity && pointBody != NullEntity && bodyHasVisibleMesh(shown, pointBody) ? meshedOpacity : 1.0;
                if(custom != nullptr)
                {
                    out.Custom(*custom, pointBody != NullEntity ? rigidWorld(shown, pointBody) : rigidWorld(shown, entity), position, color(ShapeAttachmentColor), entity);
                }
                else
                {
                    out.Ball(position, ShapeAttachmentRadius * t, color(ShapeAttachmentColor), entity);
                }
            }
        }
    }
}
