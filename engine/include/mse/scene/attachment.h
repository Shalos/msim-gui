#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "mse/core/uuid.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scene.h"

// Attachment points: the entities with an AttachmentPoint component that the point fields of joints,
// spring-dampers and points of interest name (Joint.point_i, ..., FieldInfo::BodyField). A point lies below its
// body's entity - a child, or a descendant of one - and gives the element its point and axis in body coordinates:
//
//   P = s (.) v      v the point's position relative to the body: its Transform.position for a child of the body;
//                    for a deeper point the local transforms of the entities in between applied to it, from the
//                    point up (position + rotation * (scale (.) v)); s the body's scale - its Transform.scale for a
//                    root, the lengths of its world matrix's columns otherwise (as the body's pose leaves the scale
//                    out). For a child of a body with scale 1, P is the point's position bit for bit.
//   A = R axis       axis the AttachmentPoint's field, R the rotation of the point relative to the body (the
//                    product of the rotations from the point up to the body's child, normalized). When every one
//                    of those rotations is the identity quaternion (1, 0, 0, 0) - by its bits, -0.0 counted as 0 -,
//                    A is the axis bit for bit (R is not applied); another quaternion that turns nothing ((-1, 0, 0,
//                    0), or one not normalized) is applied, which can turn a -0.0 of the axis into +0.0.
//   Q = P - A        the element's second point (msim-core's axis is P - Q): one subtraction per component.
//
// A model whose points give the typed vectors' doubles is the typed model bit for bit (docs/architecture.md,
// "Attachment points: the rule"). The simulation's model plan, the validation, the mechanism overlay and the start
// camera all resolve points here, so what is drawn is where the simulation puts it.
namespace mse
{
    struct AttachedPoint
    {
        Entity Point = NullEntity;
        // The nearest ancestor of the point that has a Body (the point itself not counted).
        Entity Body = NullEntity;
        // In the body's coordinates.
        Vec3 P = Vec3(0.0);
        Vec3 A = Vec3(0.0);
    };

    enum class AttachmentStatus : uint8_t
    {
        RESOLVED,
        // the reference is nil
        UNSET,
        // no entity has the identifier
        MISSING,
        // the entity has no AttachmentPoint component
        NOT_A_POINT,
        // no ancestor of the point has a Body
        NO_BODY
    };

    // Resolves a point by the rule above. Body, P and A are set only for RESOLVED; Point is set for every status
    // but UNSET and MISSING.
    AttachmentStatus resolveAttachmentPoint(const Scene& scene, const Uuid& point, AttachedPoint& resolved);
    AttachmentStatus resolveAttachmentPoint(const Scene& scene, Entity point, AttachedPoint& resolved);

    // Q = P - A.
    Vec3 getAttachmentSecondPoint(const AttachedPoint& point);

    // The nearest ancestor of `entity` (not the entity itself) that has a Body; NullEntity if there is none.
    Entity findAttachmentBody(const Scene& scene, Entity entity);

    // The scale s of the rule above.
    Vec3 getAttachmentBodyScale(const Scene& scene, Entity body);

    // The point field of a component that fixes the body field `bodyField` (Joint, "body_i" -> point_i); nullptr if
    // the component has none.
    const FieldInfo* findPointField(const ComponentInfo& component, std::string_view bodyField);

    // The point and second point an element uses, in body coordinates: the attachment point's P and Q if `point`
    // is set and resolves, else the typed vectors `typedP` and `typedQ`. Returns true if the attachment point was
    // used (its body is then in `body`; the caller checks it against the element's body field where that matters).
    bool getElementPoint(const Scene& scene, const Uuid& point, const Vec3& typedP, const Vec3& typedQ, Vec3& p, Vec3& q, Entity& body);

    // The world position of a point given in a body's coordinates, at the body's pose: the body entity's world
    // matrix without its scale applied to it (the frame the simulation uses). `point` itself if the body does not
    // exist.
    Vec3 getAttachmentWorldPosition(const Scene& scene, Entity body, const Vec3& point);

    // What is wrong with the point of an element's point field, in words (validateScene's message): that it is not
    // below a body, or that its body is not `elementBody`, the entity the body field `bodyFieldName` names. Empty if
    // the point resolves onto that body, and for a nil, missing or wrong-kind reference (the reference check of
    // validateScene reports those).
    std::string checkAttachmentPoint(const Scene& scene, const Uuid& point, const Uuid& elementBody, std::string_view bodyFieldName);
}
