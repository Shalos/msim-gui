#include "mechanismoverlay.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <vector>

#include "mse/scene/attachment.h"

namespace mse
{
    namespace
    {
        constexpr OverlayColor LinkColor = {208, 212, 222, 255};
        constexpr OverlayColor GroundColor = {150, 154, 164, 255};
        constexpr OverlayColor JointColor = {255, 204, 64, 255};
        constexpr OverlayColor DriverColor = {255, 136, 56, 255};
        constexpr OverlayColor SpringColor = {112, 220, 255, 255};
        constexpr OverlayColor ForceColor = {134, 192, 106, 255};
        constexpr OverlayColor PointColor = {255, 120, 220, 255};
        constexpr OverlayColor AttachmentColor = {150, 240, 140, 255};
        constexpr OverlayColor LightColor = {255, 240, 150, 255};
        constexpr OverlayColor CameraColor = {180, 184, 255, 255};
        constexpr OverlayColor ErrorColor = {255, 80, 80, 255};

        // Sizes in pixels.
        constexpr double AxisPixels = 34.0;
        constexpr double GlyphPixels = 7.0;
        constexpr double GroundSymbolPixels = 10.0;
        constexpr double LinkWidth = 3.0;
        // Ground attachment points closer than this (world units) share a single 2D ground symbol.
        constexpr double GroundMergeDistance = 1e-6;

        // Where the links of a body end, in the world.
        struct BodyPoints
        {
            std::vector<Vec3> Points;
        };

        Vec3 normalizedOr(const Vec3& v, const Vec3& fallback)
        {
            const double length = glm::length(v);
            return length > 1e-12 && std::isfinite(length) ? v / length : fallback;
        }

        // The world matrix without scale: where an entity is and how it is turned.
        Mat4 rigidWorld(const Scene& scene, Entity entity)
        {
            Mat4 world = scene.GetWorldMatrix(entity);
            for(int32_t c = 0; c < 3; ++c)
            {
                Vec3 unit(0.0);
                unit[c] = 1.0;
                world[c] = glm::dvec4(normalizedOr(Vec3(world[c]), unit), 0.0);
            }
            return world;
        }

        // The rule of the links: a body shows as lines unless a mesh shows it.
        bool hasVisibleMesh(const Scene& scene, Entity entity)
        {
            const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity);
            return mesh != nullptr && mesh->Visible && !mesh->Asset.empty();
        }

        void drawAxes(OverlayBuilder& builder, const Mat4& world, double pixels)
        {
            const Vec3 origin(world[3]);
            const double length = pixels * builder.GetPixelSize(origin);
            if(!(length > 0.0))
            {
                return;
            }
            builder.Arrow(origin, origin + Vec3(world[0]) * length, MechanismAxisX, 2.0, 7.0);
            builder.Arrow(origin, origin + Vec3(world[1]) * length, MechanismAxisY, 2.0, 7.0);
            builder.Arrow(origin, origin + Vec3(world[2]) * length, MechanismAxisZ, 2.0, 7.0);
        }

        // A joint pulled apart: a red line from `from` (where the joint leaves its point on body j: getPulledApartEnd)
        // to its point on body j where the two lie more than two pixels apart (in an assembled model they are on the
        // same spot). A distance joint's points are apart by its length: it has none.
        void drawPulledApart(OverlayBuilder& builder, const JointComponent& joint, const Vec3& from, const Vec3& pj, double pixel)
        {
            if(joint.Type != JointType::DISTANCE && glm::length(pj - from) > 2.0 * pixel)
            {
                builder.Line(from, pj, ErrorColor, 1.0);
            }
        }

        // Where the wires and the shapes leave a joint's point on body j to the red line: its point on body i, but for
        // a joint that slides along its axis (prismatic: the rail and the wires' axis line reach the slider's point;
        // cylindrical) the point on body j projected onto the axis line through the point on body i - its points apart
        // along the axis are the joint's travel, not a joint pulled apart (D112, in the wires since D113).
        Vec3 getPulledApartEnd(const Scene& scene, const JointComponent& joint, const Vec3& pi, const Vec3& pj)
        {
            if(joint.Type != JointType::PRISMATIC && joint.Type != JointType::CYLINDRICAL)
            {
                return pi;
            }
            const Vec3 qi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi, joint.Qi, true);
            const double length = glm::length(pi - qi);
            if(!(length > 1e-12) || !std::isfinite(length))
            {
                return pi;
            }
            const Vec3 axis = (pi - qi) / length;
            return pi + axis * glm::dot(pj - pi, axis);
        }

        void drawJoint(OverlayBuilder& builder, const Scene& scene, const JointComponent& joint, const OverlayColor& color)
        {
            const Vec3 pi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi);
            const Vec3 pj = getBodyPoint(scene, joint.BodyJ, joint.PointJ, joint.Pj);
            const double pixel = builder.GetPixelSize(pi);
            //the joint's axis on body i, where the type has one
            const Vec3 qi = getBodyPoint(scene, joint.BodyI, joint.PointI, joint.Pi, joint.Qi, true);
            const Vec3 axis = normalizedOr(qi - pi, Vec3(0.0, 0.0, 1.0));
            const bool planar = scene.GetSettings().Dimension == ModelDimension::PLANAR;
            switch(joint.Type)
            {
            case JointType::REVOLUTE:
                builder.Ring(pi, GlyphPixels, color, 2.0);
                builder.Disc(pi, 2.5, color);
                if(!planar)
                {
                    builder.Line(pi - axis * (3.0 * GlyphPixels * pixel), pi + axis * (3.0 * GlyphPixels * pixel), color, 1.5);
                }
                break;
            case JointType::PRISMATIC:
                builder.Square(pi, GlyphPixels, color);
                builder.Line(pi - axis * (5.0 * GlyphPixels * pixel), pi + axis * (5.0 * GlyphPixels * pixel), color, 2.0);
                break;
            case JointType::FIXED:
                builder.Square(pi, GlyphPixels, color);
                builder.Ring(pi, 1.6 * GlyphPixels, color, 1.5);
                break;
            case JointType::SPHERICAL:
                builder.Ring(pi, GlyphPixels, color, 2.0);
                builder.Ring(pi, 0.5 * GlyphPixels, color, 1.5);
                break;
            case JointType::CYLINDRICAL:
                builder.Ring(pi, GlyphPixels, color, 2.0);
                builder.Line(pi - axis * (5.0 * GlyphPixels * pixel), pi + axis * (5.0 * GlyphPixels * pixel), color, 2.0);
                break;
            case JointType::DISTANCE:
                builder.Line(pi, pj, color, 2.0);
                builder.Disc(pi, 0.6 * GlyphPixels, color);
                builder.Disc(pj, 0.6 * GlyphPixels, color);
                break;
            case JointType::UNIVERSAL:
                builder.Square(pi, GlyphPixels, color, true);
                builder.Ring(pi, 1.5 * GlyphPixels, color, 1.5);
                break;
            }
            if(joint.Type != JointType::DISTANCE)
            {
                //the point on body j: on the same spot in an assembled model; a line to it shows a joint pulled apart,
                //from the axis for a sliding joint; none for a fixed joint, which holds body i where it was defined
                //and reads neither point (msim-core's fixed joint): the rule of the shapes (D112, D113)
                builder.Disc(pj, 2.5, color);
                if(joint.Type != JointType::FIXED)
                {
                    drawPulledApart(builder, joint, getPulledApartEnd(scene, joint, pi, pj), pj, pixel);
                }
            }
        }

        // An attachment point (a wire marker until the mechanism's shapes draw it): a ring where it is, and a
        // short line along its axis A (from Q towards P) where it resolves onto a body.
        void drawAttachmentPoint(OverlayBuilder& builder, const Scene& scene, Entity entity, const OverlayColor& color)
        {
            const Vec3 position(scene.GetWorldMatrix(entity)[3]);
            builder.Ring(position, 0.9 * GlyphPixels, color, 1.5);
            builder.Disc(position, 2.0, color);
            AttachedPoint point;
            if(resolveAttachmentPoint(scene, entity, point) == AttachmentStatus::RESOLVED)
            {
                const Vec3 p = getAttachmentWorldPosition(scene, point.Body, point.P);
                const Vec3 q = getAttachmentWorldPosition(scene, point.Body, getAttachmentSecondPoint(point));
                const Vec3 axis = normalizedOr(p - q, Vec3(0.0));
                if(glm::length(axis) > 0.0)
                {
                    builder.Arrow(position, position + axis * (3.5 * GlyphPixels * builder.GetPixelSize(position)), color, 1.5, 6.0);
                }
            }
        }

        void drawDriver(OverlayBuilder& builder, const Scene& scene, const DriverComponent& driver, const OverlayColor& color)
        {
            const Entity body = driver.Body.IsNil() ? NullEntity : scene.FindEntity(driver.Body);
            const Mat4 world = body != NullEntity ? rigidWorld(scene, body) : Mat4(1.0);
            const Vec3 origin(world[3]);
            const double pixel = builder.GetPixelSize(origin);
            const double length = 6.0 * GlyphPixels * pixel;
            switch(driver.Coordinate)
            {
            case DriverCoordinate::X:
                builder.Arrow(origin - Vec3(length, 0.0, 0.0), origin + Vec3(length, 0.0, 0.0), color, 2.5, 10.0);
                break;
            case DriverCoordinate::Y:
                builder.Arrow(origin - Vec3(0.0, length, 0.0), origin + Vec3(0.0, length, 0.0), color, 2.5, 10.0);
                break;
            case DriverCoordinate::Z:
                builder.Arrow(origin - Vec3(0.0, 0.0, length), origin + Vec3(0.0, 0.0, length), color, 2.5, 10.0);
                break;
            case DriverCoordinate::PHI:
            {
                //a turning arrow about Z: three quarters of a circle with a head
                const double radius = 2.2 * GlyphPixels * pixel;
                Vec3 previous = origin + Vec3(radius, 0.0, 0.0);
                constexpr uint32_t Segments = 18;
                for(uint32_t i = 1; i <= Segments; ++i)
                {
                    const double angle = 1.5 * 3.141592653589793 * static_cast<double>(i) / Segments;
                    const Vec3 point = origin + Vec3(radius * std::cos(angle), radius * std::sin(angle), 0.0);
                    if(i == Segments)
                    {
                        builder.Arrow(previous, point, color, 2.5, 9.0);
                    }
                    else
                    {
                        builder.Line(previous, point, color, 2.5);
                    }
                    previous = point;
                }
                break;
            }
            default:
                //an Euler parameter has no direction to show
                builder.Square(origin, 1.4 * GlyphPixels, color, true);
                builder.Ring(origin, 2.2 * GlyphPixels, color, 2.0);
                break;
            }
        }

        void drawLight(OverlayBuilder& builder, const Mat4& world, const LightComponent& light, const OverlayColor& color)
        {
            const Vec3 origin(world[3]);
            const double pixel = builder.GetPixelSize(origin);
            const Vec3 forward = -Vec3(world[2]);
            builder.Disc(origin, 0.7 * GlyphPixels, color);
            builder.Ring(origin, 1.5 * GlyphPixels, color, 1.5);
            if(light.Type != LightType::POINT)
            {
                builder.Arrow(origin, origin + forward * (7.0 * GlyphPixels * pixel), color, 2.0, 8.0);
            }
        }

        void drawCamera(OverlayBuilder& builder, const Mat4& world, const OverlayColor& color)
        {
            const Vec3 origin(world[3]);
            const double size = 3.0 * GlyphPixels * builder.GetPixelSize(origin);
            const Vec3 right = Vec3(world[0]) * (0.7 * size);
            const Vec3 up = Vec3(world[1]) * (0.45 * size);
            const Vec3 center = origin - Vec3(world[2]) * size;
            const Vec3 corners[4] = {center - right - up, center + right - up, center + right + up, center - right + up};
            for(uint32_t i = 0; i < 4; ++i)
            {
                builder.Line(origin, corners[i], color, 1.5);
                builder.Line(corners[i], corners[(i + 1) % 4], color, 1.5);
            }
        }

        void orthoBasis(const Vec3& axis, Vec3& u, Vec3& v)
        {
            const Vec3 hint = std::fabs(axis.z) < 0.9 ? Vec3(0.0, 0.0, 1.0) : Vec3(1.0, 0.0, 0.0);
            u = normalizedOr(glm::cross(hint, axis), Vec3(1.0, 0.0, 0.0));
            v = normalizedOr(glm::cross(axis, u), Vec3(0.0, 1.0, 0.0));
        }

        void drawArcArrow(OverlayBuilder& builder, const Vec3& center, const Vec3& axis, double radius, double sweepRadians, const OverlayColor& color, double width)
        {
            Vec3 u(1.0, 0.0, 0.0);
            Vec3 v(0.0, 1.0, 0.0);
            orthoBasis(axis, u, v);
            constexpr uint32_t Segments = 18;
            Vec3 prev = center + u * radius;
            for(uint32_t i = 1; i <= Segments; ++i)
            {
                const double angle = sweepRadians * static_cast<double>(i) / static_cast<double>(Segments);
                const Vec3 pt = center + (u * std::cos(angle) + v * std::sin(angle)) * radius;
                if(i == Segments)
                {
                    builder.Arrow(prev, pt, color, width, 8.0);
                }
                else
                {
                    builder.Line(prev, pt, color, width);
                }
                prev = pt;
            }
        }

        void drawForce(OverlayBuilder& builder, const Scene& scene, const ForceComponent& force, const OverlayColor& color)
        {
            if(!force.Enabled || force.Type == ForceType::GRAVITY || force.BodyI.IsNil())
            {
                return;
            }
            const bool planar = scene.GetSettings().Dimension == ModelDimension::PLANAR;
            const Entity bodyI = scene.FindEntity(force.BodyI);
            const Entity bodyJ = !force.BodyJ.IsNil() ? scene.FindEntity(force.BodyJ) : NullEntity;
            const Mat4 worldI = bodyI != NullEntity ? rigidWorld(scene, bodyI) : Mat4(1.0);

            switch(force.Type)
            {
            case ForceType::APPLIED_FORCE:
            {
                const Vec3 pi = getBodyPoint(scene, force.BodyI, force.PointI, force.Pi);
                const double pixel = builder.GetPixelSize(pi);
                Vec3 fWorld = force.Frame == ForceFrame::LOCAL ? Vec3(worldI * glm::dvec4(force.Force, 0.0)) : force.Force;
                if(planar)
                {
                    fWorld.z = 0.0;
                }
                const double mag = glm::length(fWorld);
                builder.Disc(pi, 3.0, color);
                if(mag > 1e-12 && std::isfinite(mag))
                {
                    const Vec3 dir = fWorld / mag;
                    const double len = 6.5 * GlyphPixels * pixel;
                    builder.Arrow(pi, pi + dir * len, color, 2.5, 9.5);
                    if(bodyJ != NullEntity)
                    {
                        const Vec3 pj = getBodyPoint(scene, force.BodyJ, force.PointJ, force.Pj);
                        builder.Disc(pj, 2.5, color);
                        builder.Arrow(pj, pj - dir * (6.5 * GlyphPixels * builder.GetPixelSize(pj)), color, 2.0, 8.0);
                    }
                }
                else
                {
                    builder.Ring(pi, 1.3 * GlyphPixels, color, 1.5);
                }
                break;
            }
            case ForceType::APPLIED_TORQUE:
            {
                const Vec3 originI = getBodyPoint(scene, force.BodyI, Vec3(0.0));
                const double pixel = builder.GetPixelSize(originI);
                Vec3 tWorld = force.Frame == ForceFrame::LOCAL ? Vec3(worldI * glm::dvec4(force.Torque, 0.0)) : force.Torque;
                if(planar)
                {
                    tWorld = Vec3(0.0, 0.0, force.Torque.z);
                }
                const double mag = glm::length(tWorld);
                const Vec3 axis = mag > 1e-12 && std::isfinite(mag) ? (tWorld / mag) : Vec3(0.0, 0.0, 1.0);
                const double radius = 2.4 * GlyphPixels * pixel;
                drawArcArrow(builder, originI, axis, radius, 1.5 * 3.141592653589793, color, 2.2);
                if(bodyJ != NullEntity)
                {
                    const Vec3 originJ = getBodyPoint(scene, force.BodyJ, Vec3(0.0));
                    drawArcArrow(builder, originJ, -axis, 2.2 * GlyphPixels * builder.GetPixelSize(originJ), 1.5 * 3.141592653589793, color, 1.8);
                }
                break;
            }
            case ForceType::TORSIONAL_SPRING_DAMPER:
            {
                const Vec3 originI = getBodyPoint(scene, force.BodyI, Vec3(0.0));
                const Vec3 originJ = bodyJ != NullEntity ? getBodyPoint(scene, force.BodyJ, Vec3(0.0)) : originI;
                const BodyComponent* compI = bodyI != NullEntity ? scene.TryGet<BodyComponent>(bodyI) : nullptr;
                const Vec3 center = (compI != nullptr && compI->Ground && bodyJ != NullEntity) ? originJ : 0.5 * (originI + originJ);
                const double pixel = builder.GetPixelSize(center);
                const Vec3 axis = planar ? Vec3(0.0, 0.0, 1.0) : normalizedOr(Vec3(worldI * glm::dvec4(force.AxisI, 0.0)), Vec3(0.0, 0.0, 1.0));
                Vec3 u(1.0, 0.0, 0.0);
                Vec3 v(0.0, 1.0, 0.0);
                orthoBasis(axis, u, v);
                constexpr uint32_t Segments = 28;
                const double r0 = 1.1 * GlyphPixels * pixel;
                const double r1 = 2.7 * GlyphPixels * pixel;
                Vec3 prev = center + u * r0;
                for(uint32_t i = 1; i <= Segments; ++i)
                {
                    const double frac = static_cast<double>(i) / static_cast<double>(Segments);
                    const double angle = 3.5 * 3.141592653589793 * frac;
                    const double r = r0 + (r1 - r0) * frac;
                    const Vec3 pt = center + (u * std::cos(angle) + v * std::sin(angle)) * r;
                    builder.Line(prev, pt, color, 2.0);
                    prev = pt;
                }
                if(!planar)
                {
                    builder.Line(center - axis * (2.5 * GlyphPixels * pixel), center + axis * (2.5 * GlyphPixels * pixel), color, 1.5);
                }
                break;
            }
            case ForceType::BUSHING:
            {
                const Vec3 pi = getBodyPoint(scene, force.BodyI, force.PointI, force.Pi);
                const Vec3 pj = bodyJ != NullEntity ? getBodyPoint(scene, force.BodyJ, force.PointJ, force.Pj) : pi;
                const Vec3 center = 0.5 * (pi + pj);
                const double pixel = builder.GetPixelSize(center);
                const double len = 2.6 * GlyphPixels * pixel;
                const double tick = 0.7 * GlyphPixels * pixel;
                const int32_t axes = planar ? 2 : 3;
                for(int32_t c = 0; c < axes; ++c)
                {
                    const Vec3 a = normalizedOr(Vec3(worldI[c]), Vec3(c == 0 ? 1.0 : 0.0, c == 1 ? 1.0 : 0.0, c == 2 ? 1.0 : 0.0));
                    const Vec3 p = normalizedOr(Vec3(worldI[(c + 1) % 3]), Vec3(0.0, 1.0, 0.0));
                    builder.Line(center - a * len, center + a * len, color, 2.0);
                    builder.Line(center + a * len - p * tick, center + a * len + p * tick, color, 1.5);
                    builder.Line(center - a * len - p * tick, center - a * len + p * tick, color, 1.5);
                }
                if(glm::length(pj - pi) > 2.0 * pixel)
                {
                    builder.Line(pi, pj, color, 1.5);
                }
                builder.Disc(pi, 2.5, color);
                builder.Disc(pj, 2.5, color);
                break;
            }
            case ForceType::DRAG:
            {
                const Vec3 pi = getBodyPoint(scene, force.BodyI, force.PointI, force.Pi);
                const double pixel = builder.GetPixelSize(pi);
                Vec3 dir = force.FluidVelocity;
                if(planar)
                {
                    dir.z = 0.0;
                }
                dir = normalizedOr(dir, Vec3(-1.0, 0.0, 0.0));
                Vec3 u(0.0, 1.0, 0.0);
                Vec3 v(0.0, 0.0, 1.0);
                orthoBasis(dir, u, v);
                const Vec3 perp = planar ? Vec3(-dir.y, dir.x, 0.0) : u;
                const double halfLen = 2.6 * GlyphPixels * pixel;
                const double spread = 1.2 * GlyphPixels * pixel;
                for(const double offset : {-1.0, 0.0, 1.0})
                {
                    const Vec3 base = pi + perp * (offset * spread);
                    builder.Arrow(base - dir * halfLen, base + dir * halfLen, color, offset == 0.0 ? 2.2 : 1.6, 6.5);
                }
                builder.Disc(pi, 2.5, color);
                break;
            }
            case ForceType::FRICTION:
            {
                const Vec3 pi = getBodyPoint(scene, force.BodyI, Vec3(0.0));
                const double pixel = builder.GetPixelSize(pi);
                Vec3 axis = (planar && force.Rotational) ? Vec3(0.0, 0.0, 1.0) : normalizedOr(Vec3(worldI * glm::dvec4(force.AxisI, 0.0)), Vec3(1.0, 0.0, 0.0));
                if(planar && !force.Rotational)
                {
                    axis.z = 0.0;
                    axis = normalizedOr(axis, Vec3(1.0, 0.0, 0.0));
                }
                if(force.Rotational)
                {
                    const double radius = 2.2 * GlyphPixels * pixel;
                    drawArcArrow(builder, pi, axis, radius, 0.7 * 3.141592653589793, color, 2.0);
                    drawArcArrow(builder, pi, -axis, radius * 1.25, 0.7 * 3.141592653589793, color, 2.0);
                }
                else
                {
                    Vec3 u(0.0, 1.0, 0.0);
                    Vec3 v(0.0, 0.0, 1.0);
                    orthoBasis(axis, u, v);
                    const Vec3 perp = planar ? Vec3(-axis.y, axis.x, 0.0) : u;
                    const double halfLen = 2.8 * GlyphPixels * pixel;
                    const double sep = 0.9 * GlyphPixels * pixel;
                    builder.Arrow(pi + perp * sep - axis * halfLen, pi + perp * sep + axis * halfLen, color, 2.0, 7.0);
                    builder.Arrow(pi - perp * sep + axis * halfLen, pi - perp * sep - axis * halfLen, color, 2.0, 7.0);
                }
                break;
            }
            case ForceType::GRAVITY:
                break;
            }
        }
    }

    void buildMechanismOverlay(const Scene& scene, const MechanismOverlayOptions& options, const RenderView& view, uint32_t width, uint32_t height, std::span<const Entity> selected, OverlayBatch& batch)
    {
        if(!options.Axes && !options.Glyphs && !options.Links)
        {
            return;
        }
        OverlayBuilder builder(batch, view.Projection * view.View, width, height, options.PixelScale);
        const std::vector<Entity> entities = scene.GetEntitiesInOrder();
        const auto isSelected = [&selected](Entity entity)
        {
            return std::binary_search(selected.begin(), selected.end(), entity);
        };

        //the points on every body that something attaches to
        std::unordered_map<Uuid, BodyPoints> attached;
        const bool links = options.Links && options.Wires;
        if(options.Links)
        {
            for(Entity entity : entities)
            {
                if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
                {
                    attached[joint->BodyI].Points.push_back(getBodyPoint(scene, joint->BodyI, joint->PointI, joint->Pi));
                    attached[joint->BodyJ].Points.push_back(getBodyPoint(scene, joint->BodyJ, joint->PointJ, joint->Pj));
                }
                if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity))
                {
                    attached[spring->BodyI].Points.push_back(getBodyPoint(scene, spring->BodyI, spring->PointI, spring->Pi));
                    attached[spring->BodyJ].Points.push_back(getBodyPoint(scene, spring->BodyJ, spring->PointJ, spring->Pj));
                }
                if(const PointOfInterestComponent* point = scene.TryGet<PointOfInterestComponent>(entity))
                {
                    attached[point->Body].Points.push_back(getBodyPoint(scene, point->Body, point->Point, point->Position));
                }
                //an attachment point belongs to its body whether something uses it or not
                if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
                {
                    if(const Entity body = findAttachmentBody(scene, entity); body != NullEntity)
                    {
                        attached[scene.GetId(body)].Points.push_back(Vec3(scene.GetWorldMatrix(entity)[3]));
                    }
                }
            }
        }

        builder.SetOnTop(true);
        for(Entity entity : entities)
        {
            //a selected entity's shapes are drawn in the selection's color; the outline is for meshes (around thin
            //lines it would only make them fat)
            const bool highlighted = isSelected(entity);
            builder.SetEntity(options.Pickable ? entity : NullEntity, false);
            const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body != nullptr)
            {
                const Mat4 world = rigidWorld(scene, entity);
                const Vec3 origin(world[3]);
                if(body->Ground)
                {
                    // Ground is the inertial reference frame, not a rigid body: represent its attachment points
                    // (or its origin when unattached) with a crisp 2D mechanical ground symbol rather than a solid
                    // box or body links. Skip when a visible mesh, hidden Visual or custom 3D Visual replaces it.
                    const VisualComponent* visual = scene.TryGet<VisualComponent>(entity);
                    const double groundAlpha = visual != nullptr && std::isfinite(visual->Opacity) ? std::clamp(visual->Opacity, 0.0, 1.0) : 1.0;
                    const bool drawGround = options.Links && (options.IgnoreMeshes || !bodyHasVisibleMesh(scene, entity)) && (visual == nullptr || visual->Mode == VisualMode::AUTO) && groundAlpha > 1e-4;
                    if(drawGround)
                    {
                        OverlayColor color = highlighted ? MechanismSelectedColor : GroundColor;
                        if(!highlighted && visual != nullptr && visual->UseColor)
                        {
                            const auto channel = [](double value)
                            {
                                return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
                            };
                            color = {channel(visual->Color.x), channel(visual->Color.y), channel(visual->Color.z), 255};
                        }
                        color[3] = static_cast<uint8_t>(std::lround(groundAlpha * 255.0));
                        std::vector<Vec3> anchors;
                        const auto found = attached.find(scene.GetId(entity));
                        if(found != attached.end())
                        {
                            for(const Vec3& point : found->second.Points)
                            {
                                if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                                {
                                    continue;
                                }
                                const bool duplicate = std::any_of(anchors.begin(), anchors.end(), [&point](const Vec3& existing)
                                                                   {
                                                                       return glm::length(existing - point) <= GroundMergeDistance;
                                                                   });
                                if(!duplicate)
                                {
                                    anchors.push_back(point);
                                }
                            }
                        }
                        if(anchors.empty() && std::isfinite(origin.x) && std::isfinite(origin.y) && std::isfinite(origin.z))
                        {
                            anchors.push_back(origin);
                        }
                        for(const Vec3& anchor : anchors)
                        {
                            builder.GroundSymbol(anchor, GroundSymbolPixels, color, 1.5);
                        }
                    }
                }
                else if(links && (options.IgnoreMeshes || !bodyHasVisibleMesh(scene, entity)))
                {
                    //the body as its links: from the origin to every point something attaches to
                    const OverlayColor& color = highlighted ? MechanismSelectedColor : LinkColor;
                    const auto found = attached.find(scene.GetId(entity));
                    if(found != attached.end())
                    {
                        for(const Vec3& point : found->second.Points)
                        {
                            builder.Line(origin, point, color, LinkWidth);
                        }
                    }
                    builder.Disc(origin, 4.5, color);
                }
                if(options.Axes)
                {
                    drawAxes(builder, world, AxisPixels);
                }
            }
            if(!options.Glyphs)
            {
                continue;
            }
            //without the wires the shapes show joints, spring-dampers, points of interest and attachment points; the
            //drivers keep their glyph (they have no shape), and a joint pulled apart its red line (D111): the shapes
            //draw a joint at its point on body i (a sliding one along its axis) only. With the wires drawJoint draws
            //that line, so it is there once
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                if(options.Wires)
                {
                    drawJoint(builder, scene, *joint, highlighted ? MechanismSelectedColor : JointColor);
                }
                else if(joint->Type != JointType::FIXED)
                {
                    //a fixed joint holds body i where it was defined; its two points need not meet (msim-core's fixed
                    //joint reads neither), so the shapes show no line for it
                    const Vec3 pi = getBodyPoint(scene, joint->BodyI, joint->PointI, joint->Pi);
                    const Vec3 pj = getBodyPoint(scene, joint->BodyJ, joint->PointJ, joint->Pj);
                    drawPulledApart(builder, *joint, getPulledApartEnd(scene, *joint, pi, pj), pj, builder.GetPixelSize(pi));
                }
            }
            if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity))
            {
                drawDriver(builder, scene, *driver, highlighted ? MechanismSelectedColor : DriverColor);
            }
            if(const SpringDamperComponent* spring = options.Wires ? scene.TryGet<SpringDamperComponent>(entity) : nullptr)
            {
                const Vec3 a = getBodyPoint(scene, spring->BodyI, spring->PointI, spring->Pi);
                const Vec3 b = getBodyPoint(scene, spring->BodyJ, spring->PointJ, spring->Pj);
                const OverlayColor& color = highlighted ? MechanismSelectedColor : SpringColor;
                builder.Coil(a, b, GlyphPixels * builder.GetPixelSize(0.5 * (a + b)), 8, color, 2.0);
                builder.Disc(a, 3.0, color);
                builder.Disc(b, 3.0, color);
            }
            if(const ForceComponent* force = options.Wires ? scene.TryGet<ForceComponent>(entity) : nullptr)
            {
                drawForce(builder, scene, *force, highlighted ? MechanismSelectedColor : ForceColor);
            }
            if(const PointOfInterestComponent* point = options.Wires ? scene.TryGet<PointOfInterestComponent>(entity) : nullptr)
            {
                const Vec3 position = getBodyPoint(scene, point->Body, point->Point, point->Position);
                const OverlayColor& color = highlighted ? MechanismSelectedColor : PointColor;
                builder.Square(position, GlyphPixels, color, true);
                builder.Ring(position, 1.6 * GlyphPixels, color, 1.5);
            }
            if(options.Wires && scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                drawAttachmentPoint(builder, scene, entity, highlighted ? MechanismSelectedColor : AttachmentColor);
            }
            if(!options.SceneGlyphs)
            {
                continue;
            }
            if(const LightComponent* light = scene.TryGet<LightComponent>(entity))
            {
                drawLight(builder, rigidWorld(scene, entity), *light, highlighted ? MechanismSelectedColor : LightColor);
            }
            if(scene.TryGet<CameraComponent>(entity) != nullptr)
            {
                drawCamera(builder, rigidWorld(scene, entity), highlighted ? MechanismSelectedColor : CameraColor);
            }
        }
    }

    Vec3 getBodyPoint(const Scene& scene, const Uuid& body, const Vec3& point)
    {
        const Entity entity = body.IsNil() ? NullEntity : scene.FindEntity(body);
        if(entity == NullEntity)
        {
            return point;
        }
        return Vec3(scene.GetWorldMatrix(entity) * glm::dvec4(point, 1.0));
    }

    Vec3 getBodyPoint(const Scene& scene, const Uuid& body, const Uuid& point, const Vec3& typedPoint, const Vec3& typedSecond, bool second)
    {
        Vec3 p(0.0);
        Vec3 q(0.0);
        Entity pointBody = NullEntity;
        if(getElementPoint(scene, point, typedPoint, typedSecond, p, q, pointBody))
        {
            return getAttachmentWorldPosition(scene, pointBody, second ? q : p);
        }
        return getBodyPoint(scene, body, second ? typedSecond : typedPoint);
    }

    bool isPlanarMechanism(const Scene& scene)
    {
        return scene.GetSettings().Dimension == ModelDimension::PLANAR && !scene.GetRegistry().view<const BodyComponent>().empty();
    }

    bool isBodyMeshEntity(const Scene& scene, Entity entity)
    {
        Entity current = entity;
        for(uint32_t depth = 0; current != NullEntity && depth <= MaxHierarchyDepth; ++depth)
        {
            if(scene.TryGet<BodyComponent>(current) != nullptr)
            {
                return true;
            }
            current = scene.GetParent(current);
        }
        return false;
    }

    bool bodyHasVisibleMesh(const Scene& scene, Entity body)
    {
        if(body == NullEntity || !scene.IsValid(body))
        {
            return false;
        }
        if(hasVisibleMesh(scene, body))
        {
            return true;
        }
        // Iterative traversal over non-body descendants: stop whenever a child has its own BodyComponent
        // so a child body's mesh (e.g., frame -> bracket) does not mark the parent body as meshed.
        std::vector<Entity> stack = scene.GetChildren(body);
        while(!stack.empty())
        {
            const Entity child = stack.back();
            stack.pop_back();
            if(scene.TryGet<BodyComponent>(child) != nullptr)
            {
                continue;
            }
            if(hasVisibleMesh(scene, child))
            {
                return true;
            }
            const std::vector<Entity> grandChildren = scene.GetChildren(child);
            stack.insert(stack.end(), grandChildren.begin(), grandChildren.end());
        }
        return false;
    }

    bool hasBodyWithoutMesh(const Scene& scene)
    {
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body != nullptr && !body->Ground && !bodyHasVisibleMesh(scene, entity))
            {
                return true;
            }
        }
        return false;
    }

    std::string_view getMechanismModeName(MechanismMode mode)
    {
        switch(mode)
        {
        case MechanismMode::AUTO:
            return "auto";
        case MechanismMode::OFF:
            return "off";
        case MechanismMode::MESHES:
            return "meshes";
        case MechanismMode::SHAPES:
            return "shapes";
        case MechanismMode::WIRES:
            return "wires";
        case MechanismMode::BOTH:
            return "both";
        }
        return "auto";
    }

    bool parseMechanismMode(std::string_view name, MechanismMode& mode)
    {
        for(const MechanismMode candidate : {MechanismMode::AUTO, MechanismMode::OFF, MechanismMode::MESHES, MechanismMode::SHAPES, MechanismMode::WIRES, MechanismMode::BOTH})
        {
            if(name == getMechanismModeName(candidate))
            {
                mode = candidate;
                return true;
            }
        }
        if(name == "on")
        {
            mode = MechanismMode::WIRES;
            return true;
        }
        return false;
    }

    MechanismMode resolveMechanismMode(MechanismMode mode, const Scene& scene)
    {
        if(mode == MechanismMode::AUTO)
        {
            return hasBodyWithoutMesh(scene) ? MechanismMode::MESHES : MechanismMode::OFF;
        }
        return mode;
    }

    bool isMechanismDrawn(MechanismMode mode, const Scene& scene)
    {
        return resolveMechanismMode(mode, scene) != MechanismMode::OFF;
    }

    bool drawsMechanismShapes(MechanismMode mode)
    {
        return mode == MechanismMode::MESHES || mode == MechanismMode::SHAPES || mode == MechanismMode::BOTH;
    }

    bool drawsMechanismWires(MechanismMode mode)
    {
        return mode == MechanismMode::WIRES || mode == MechanismMode::BOTH;
    }

    bool suppressesBodyMeshes(MechanismMode mode)
    {
        return mode == MechanismMode::SHAPES || mode == MechanismMode::WIRES || mode == MechanismMode::BOTH;
    }

    MechanismMode getNextMechanismMode(MechanismMode mode)
    {
        switch(mode)
        {
        case MechanismMode::MESHES:
            return MechanismMode::SHAPES;
        case MechanismMode::SHAPES:
            return MechanismMode::WIRES;
        case MechanismMode::WIRES:
            return MechanismMode::BOTH;
        case MechanismMode::BOTH:
            return MechanismMode::OFF;
        case MechanismMode::AUTO:
        case MechanismMode::OFF:
            return MechanismMode::MESHES;
        }
        return MechanismMode::MESHES;
    }
}
