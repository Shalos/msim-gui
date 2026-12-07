#include "gizmo.h"

#include <algorithm>
#include <cmath>

namespace mse::editor
{
    namespace
    {
        // Below this the sine squared of the angle between axis and ray counts as "parallel".
        constexpr double ParallelLimit = 1e-12;
        // |direction . normal| below which a ray counts as running inside a plane (3 degrees).
        constexpr double GrazingLimit = 0.05;
    }

    bool closestOnAxis(const Vec3& origin, const Vec3& axis, const Ray& ray, double& s)
    {
        //minimize |origin + s * axis - (ray.Origin + t * ray.Direction)|, both directions of unit length
        const Vec3 w = origin - ray.Origin;
        const double b = glm::dot(axis, ray.Direction);
        const double denominator = 1.0 - b * b;
        if(!(denominator > ParallelLimit))
        {
            return false;
        }
        const double d = glm::dot(axis, w);
        const double e = glm::dot(ray.Direction, w);
        s = (b * e - d) / denominator;
        return std::isfinite(s);
    }

    bool intersectPlane(const Vec3& point, const Vec3& normal, const Ray& ray, Vec3& hit)
    {
        const double along = glm::dot(ray.Direction, normal);
        if(std::fabs(along) < GrazingLimit)
        {
            return false;
        }
        const double t = glm::dot(point - ray.Origin, normal) / along;
        hit = ray.Origin + t * ray.Direction;
        return std::isfinite(t);
    }

    double snapValue(double value, double step, bool snap)
    {
        if(!snap || !(step > 0.0))
        {
            return value;
        }
        return std::round(value / step) * step;
    }

    bool gizmoTranslation(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, bool snap, double step, double& distance)
    {
        double s0 = 0.0;
        double s1 = 0.0;
        if(!closestOnAxis(origin, axis, grab, s0) || !closestOnAxis(origin, axis, current, s1))
        {
            return false;
        }
        distance = snapValue(s1 - s0, step, snap);
        return true;
    }

    bool gizmoRotation(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, double radius, bool snap, double step, double& angle)
    {
        Vec3 p0;
        Vec3 p1;
        if(intersectPlane(origin, axis, grab, p0) && intersectPlane(origin, axis, current, p1))
        {
            const Vec3 v0 = p0 - origin;
            const Vec3 v1 = p1 - origin;
            if(!(glm::dot(v0, v0) > 0.0) || !(glm::dot(v1, v1) > 0.0))
            {
                return false;
            }
            angle = snapValue(std::atan2(glm::dot(axis, glm::cross(v0, v1)), glm::dot(v0, v1)), step, snap);
            return true;
        }
        //The view looks along the plane of rotation: the ring shows as a line. The pointer's travel along that
        //line is taken as an arc of the ring's front.
        const Vec3 across = glm::cross(axis, -grab.Direction);
        const double length = glm::length(across);
        if(!(length > 1e-9) || !(radius > 0.0))
        {
            return false;
        }
        double s0 = 0.0;
        double s1 = 0.0;
        if(!closestOnAxis(origin, across / length, grab, s0) || !closestOnAxis(origin, across / length, current, s1))
        {
            return false;
        }
        angle = snapValue((s1 - s0) / radius, step, snap);
        return true;
    }

    bool gizmoScale(const Vec3& origin, const Vec3& axis, const Ray& grab, const Ray& current, bool snap, double step, double& factor)
    {
        double s0 = 0.0;
        double s1 = 0.0;
        if(!closestOnAxis(origin, axis, grab, s0) || !closestOnAxis(origin, axis, current, s1) || !(std::fabs(s0) > 1e-12))
        {
            return false;
        }
        factor = s1 / s0;
        if(snap && step > 0.0)
        {
            factor = std::max(snapValue(factor, step, true), step);
        }
        return std::isfinite(factor);
    }
}
