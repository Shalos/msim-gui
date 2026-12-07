#pragma once

#include <cstdint>
#include <vector>

#include "mse/scene/scene.h"
#include "mse/sim/recording.h"

// Private to the sim module: the order in which a scene becomes a model, shared by the check (modelcheck.cpp) and
// the build (modelbuild.cpp) so that the two cannot disagree.
namespace mse
{
    // An element's point on one of its bodies, as the model uses it: the attachment point of its point field
    // (mse/scene/attachment.h) when that is set, else the typed vectors. P is the point in body coordinates, Q the
    // second point (P - A for an attachment point; a spring-damper and a point of interest use P only).
    struct ResolvedPoint
    {
        // True if an attachment point gave P and Q.
        bool Set = false;
        // Index into ModelPlan::Bodies.
        uint32_t Body = 0;
        Vec3 P = Vec3(0.0);
        Vec3 Q = Vec3(0.0);
    };

    struct PlannedConstraint
    {
        Entity Source = NullEntity;
        SimConstraintKind Kind = SimConstraintKind::JOINT;
        // Indices into ModelPlan::Bodies. A driver and the ground's joint have BodyJ = BodyI.
        uint32_t BodyI = 0;
        uint32_t BodyJ = 0;
        uint32_t Rows = 0;
        // A joint's points on body i and body j.
        ResolvedPoint PointI;
        ResolvedPoint PointJ;
    };

    struct PlannedSpringDamper
    {
        Entity Source = NullEntity;
        uint32_t BodyI = 0;
        uint32_t BodyJ = 0;
        ResolvedPoint PointI;
        ResolvedPoint PointJ;
    };

    struct PlannedPoint
    {
        Entity Source = NullEntity;
        uint32_t Body = 0;
        ResolvedPoint Point;
    };

    // The model order (decision D28: model order is scene order):
    //   bodies        the ground first (msim-core's body 0 must be the fixed ground), then every other body in the
    //                 order of Scene::GetEntitiesInOrder;
    //   constraints   the ground's fixed joint, then one walk over the entities in that order: an entity's Joint,
    //                 then its Driver;
    //   spring-dampers and points of interest in the same order; disabled spring-dampers are left out.
    // An element whose body reference does not resolve to a body is left out (validateScene reports it), and so is
    // one with a point field that is set but does not resolve onto the body its body field names.
    struct ModelPlan
    {
        // False if the scene has not exactly one ground body: Bodies then holds the bodies in scene order and
        // nothing else is planned.
        bool HasGround = false;
        uint32_t GroundCount = 0;
        std::vector<Entity> Bodies;
        std::vector<PlannedConstraint> Constraints;
        std::vector<PlannedSpringDamper> SpringDampers;
        std::vector<PlannedPoint> Points;
    };

    ModelPlan planModel(const Scene& scene);

    // The pose a body starts at, from the entity's world transform.
    //   position   world position. A root entity's is its Transform position, bit for bit.
    //   rotation   world rotation as a unit quaternion (the Euler parameters e0, e1, e2, e3 = w, x, y, z). A root
    //              entity's is its Transform rotation, taken bit for bit if its length is within UnitTolerance of 1
    //              and normalized otherwise; a child's comes from the world matrix without its scale.
    //   angle      planar models: the angle about Z. Body.angle if Body.use_angle is set, else the transform's.
    //   transformAngle   the angle about Z that the world rotation shows: atan2 of its first column, -pi ... pi.
    //   tilt       how far the body's Z axis is from the world's (the length of its XY part): 0 in a planar model.
    struct BodyPose
    {
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        double Angle = 0.0;
        double TransformAngle = 0.0;
        double Tilt = 0.0;
    };

    BodyPose getBodyPose(const Scene& scene, Entity entity);
}
