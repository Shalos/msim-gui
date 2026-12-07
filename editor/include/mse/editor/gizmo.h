#pragma once

#include <cstdint>

#include "mse/core/uuid.h"
#include "mse/editor/uistate.h"
#include "mse/scene/components.h"

// The mathematics of the viewport's gizmo, without any user interface: what a drag of a handle means in the
// world. A drag is described by two rays through the pointer - where the handle was grabbed and where the pointer
// is now - and gives a distance along an axis, an angle about it or a factor along it. Everything is double
// precision, and a snapped result is an exact multiple of the step.
namespace mse::editor
{
    struct Ray
    {
        Vec3 Origin = Vec3(0.0);
        // Unit length.
        Vec3 Direction = Vec3(0.0, 0.0, -1.0);
    };

    enum class GizmoHandle : uint8_t
    {
        NONE,
        X,
        Y,
        Z,
        // scale: all three axes at once
        UNIFORM
    };

    // The parameter s of the point `origin + s * axis` (axis of unit length) that is nearest to the ray's line.
    // Returns false if the ray runs along the axis (every point is as near).
    bool closestOnAxis(const Vec3& origin, const Vec3& axis, const Ray& ray, double& s);
    // Where the ray's line meets the plane through `point` with the unit `normal`. Returns false if the ray runs
    // (nearly) inside the plane: |direction . normal| < 0.05.
    bool intersectPlane(const Vec3& point, const Vec3& normal, const Ray& ray, Vec3& hit);
    // The multiple of `step` nearest to the value if `snap` is set and the step is above 0; else the value.
    double snapValue(double value, double step, bool snap);

    // The distance along the axis from where the grab ray meets it to where the current ray does.
    bool gizmoTranslation(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, bool snap, double step, double& distance);
    // The angle about the axis (right-handed, radians) from the grab ray's point in the plane through the origin
    // to the current ray's. Where the view looks along that plane, the pointer's travel across the axis counts
    // instead, as an arc on a circle of `radius`.
    bool gizmoRotation(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, double radius, bool snap, double step, double& angle);
    // The factor by which the grabbed point's distance from the origin along the axis changed. Returns false if
    // the handle was grabbed at the origin. A snapped factor is a multiple of the step, at least one step.
    bool gizmoScale(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, bool snap, double step, double& factor);

    // A drag of the gizmo in progress: what was grabbed, and the entity's transform when it was.
    struct GizmoDrag
    {
        bool Active = false;
        GizmoHandle Handle = GizmoHandle::NONE;
        GizmoOperation Operation = GizmoOperation::NONE;
        Uuid Entity;
        Ray Grab;
        // The entity's origin in the world and the world axis of the handle (unit).
        Vec3 Origin = Vec3(0.0);
        Vec3 Axis = Vec3(1.0, 0.0, 0.0);
        // Index of the handle's axis in the entity's own axes (for scale).
        uint32_t AxisIndex = 0;
        // World length of the handle (the radius of a rotation ring).
        double Length = 1.0;
        // The parent's world matrix and the entity's local transform at the start.
        Mat4 ParentWorld = Mat4(1.0);
        Vec3 StartPosition = Vec3(0.0);
        Quat StartRotation = Quat(1.0, 0.0, 0.0, 0.0);
        Vec3 StartScale = Vec3(1.0);
        // A planar body turned about Z: its angle at the start (Body.angle, or the angle of the rotation), which
        // the drag adds to, so that whole turns are kept.
        bool PlanarAngle = false;
        double StartAngle = 0.0;
        // Where the pointer was at the start, in pixels of the frame (for the uniform scale).
        double StartX = 0.0;
        double StartY = 0.0;
    };
}
