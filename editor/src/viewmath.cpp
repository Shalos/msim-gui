#include "viewmath.h"

#include <algorithm>
#include <cmath>

namespace mse::editor
{
    ViewportTransform makeViewportTransform(const RenderView& view, double width, double height)
    {
        ViewportTransform transform;
        transform.ViewProjection = view.Projection * view.View;
        transform.InverseViewProjection = glm::inverse(transform.ViewProjection);
        transform.Width = std::max(width, 1.0);
        transform.Height = std::max(height, 1.0);
        return transform;
    }

    bool projectToViewport(const ViewportTransform& transform, const Vec3& world, double& x, double& y, double& depth)
    {
        const glm::dvec4 clip = transform.ViewProjection * glm::dvec4(world, 1.0);
        if(!(clip.w > 1e-12))
        {
            return false;
        }
        //clip space has y up; the picture's rows grow downwards
        x = (clip.x / clip.w * 0.5 + 0.5) * transform.Width;
        y = (0.5 - clip.y / clip.w * 0.5) * transform.Height;
        depth = clip.z / clip.w;
        return true;
    }

    void unprojectFromViewport(const ViewportTransform& transform, double x, double y, Vec3& origin, Vec3& direction)
    {
        const double clipX = x / transform.Width * 2.0 - 1.0;
        const double clipY = 1.0 - y / transform.Height * 2.0;
        const glm::dvec4 nearPoint = transform.InverseViewProjection * glm::dvec4(clipX, clipY, 0.0, 1.0);
        const glm::dvec4 farPoint = transform.InverseViewProjection * glm::dvec4(clipX, clipY, 1.0, 1.0);
        origin = Vec3(nearPoint) / nearPoint.w;
        const Vec3 end = Vec3(farPoint) / farPoint.w;
        const Vec3 along = end - origin;
        const double length = glm::length(along);
        direction = length > 0.0 ? along / length : Vec3(0.0, 0.0, -1.0);
    }

    double getWorldPerPixel(const ViewportTransform& transform, const Vec3& world)
    {
        const glm::dvec4 clip = transform.ViewProjection * glm::dvec4(world, 1.0);
        if(!(clip.w > 1e-12))
        {
            return 0.0;
        }
        //the point one pixel to the right at the same depth, back in the world
        const glm::dvec4 beside = transform.InverseViewProjection * glm::dvec4(clip.x + 2.0 / transform.Width * clip.w, clip.y, clip.z, clip.w);
        const double size = glm::length(Vec3(beside) / beside.w - world);
        return std::isfinite(size) ? size : 0.0;
    }

    FramingNeed getFramingNeed(const EditorCamera& camera, const FocusSphere& sphere, double width, double height)
    {
        if(!sphere.Valid || !(width >= 1.0) || !(height >= 1.0))
        {
            return FramingNeed::FINE;
        }
        const ViewportTransform transform = makeViewportTransform(makeEditorView(camera, width / height), width, height);
        double x = 0.0;
        double y = 0.0;
        double depth = 0.0;
        if(!projectToViewport(transform, sphere.Center, x, y, depth) || x < 0.0 || x > width || y < 0.0 || y > height || depth < 0.0 || depth > 1.0)
        {
            return FramingNeed::OUT_OF_VIEW;
        }
        const double worldPerPixel = getWorldPerPixel(transform, sphere.Center);
        if(!(worldPerPixel > 0.0))
        {
            return FramingNeed::OUT_OF_VIEW;
        }
        return 2.0 * sphere.Radius / worldPerPixel < FramingMinFraction * std::min(width, height) ? FramingNeed::SMALL : FramingNeed::FINE;
    }
}
