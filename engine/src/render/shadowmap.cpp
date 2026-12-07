#include "shadowmap.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

namespace mse
{
    namespace
    {
        // Widest field of view of a spot light's map: the projection needs less than a half turn.
        constexpr double MaxSpotFieldOfView = 2.9;
        // What the map's field of view adds to the cone on each side, so that the filter finds texels at the
        // cone's edge.
        constexpr double SpotMargin = 0.03;
        // The near plane of a spot light's map as a part of its far plane.
        constexpr double SpotNearFraction = 0.005;

        // The light's own axes: z against the light's direction, x and y across it. They depend on the direction
        // only, so the maps do not turn when anything else changes.
        void lightAxes(const glm::dvec3& direction, glm::dvec3& x, glm::dvec3& y, glm::dvec3& z)
        {
            z = -glm::normalize(direction);
            const glm::dvec3 up = std::fabs(z.y) > 0.99 ? glm::dvec3(1.0, 0.0, 0.0) : glm::dvec3(0.0, 1.0, 0.0);
            x = glm::normalize(glm::cross(up, z));
            y = glm::cross(z, x);
        }

        // The next power of sqrt(2) at or above (up) or at or below (down) a positive value.
        double roundToHalfPower(double value, bool up)
        {
            const double exponent = std::log2(value) * 2.0;
            return std::exp2((up ? std::ceil(exponent - 1e-9) : std::floor(exponent + 1e-9)) * 0.5);
        }

        glm::dvec3 boundsCorner(const Bounds& bounds, uint32_t corner)
        {
            return glm::dvec3((corner & 1) != 0 ? bounds.Max.x : bounds.Min.x, (corner & 2) != 0 ? bounds.Max.y : bounds.Min.y, (corner & 4) != 0 ? bounds.Max.z : bounds.Min.z);
        }
    }

    CascadeSet computeCascades(const glm::dmat4& view, const glm::dmat4& projection, const glm::dvec3& lightDirection, const Bounds& casters, const ShadowSettings& settings)
    {
        CascadeSet set;
        const double directionLength = glm::length(lightDirection);
        if(!casters.Valid || !(directionLength > 0.0) || !std::isfinite(directionLength))
        {
            return set;
        }
        // The view's corners on the near and the far plane, in world coordinates.
        const glm::dmat4 clipToWorld = glm::inverse(projection * view);
        glm::dvec3 nearCorners[4];
        glm::dvec3 farCorners[4];
        for(uint32_t i = 0; i < 4; ++i)
        {
            const double x = (i & 1) != 0 ? 1.0 : -1.0;
            const double y = (i & 2) != 0 ? 1.0 : -1.0;
            const glm::dvec4 nearPoint = clipToWorld * glm::dvec4(x, y, 0.0, 1.0);
            const glm::dvec4 farPoint = clipToWorld * glm::dvec4(x, y, 1.0, 1.0);
            nearCorners[i] = glm::dvec3(nearPoint) / nearPoint.w;
            farCorners[i] = glm::dvec3(farPoint) / farPoint.w;
        }
        // Distances along the view direction.
        const double nearDepth = -(view * glm::dvec4(nearCorners[0], 1.0)).z;
        const double farDepth = -(view * glm::dvec4(farCorners[0], 1.0)).z;
        if(!(farDepth > nearDepth) || !std::isfinite(nearDepth) || !std::isfinite(farDepth))
        {
            return set;
        }
        const bool orthographic = projection[3][3] != 0.0;

        // The range of distances that gets shadows.
        double start = nearDepth;
        double end = farDepth;
        if(settings.Distance > 0.0)
        {
            end = std::min(farDepth, nearDepth + settings.Distance);
        }
        else
        {
            const glm::dvec3 center(casters.GetCenter());
            const double radius = std::max(static_cast<double>(casters.GetRadius()), 1e-6);
            const double centerDepth = -(view * glm::dvec4(center, 1.0)).z;
            if(centerDepth - radius > nearDepth && centerDepth - radius > 0.0)
            {
                start = std::max(nearDepth, roundToHalfPower(centerDepth - radius, false));
            }
            if(centerDepth + radius > 0.0)
            {
                end = std::min(farDepth, roundToHalfPower(centerDepth + radius, true));
            }
        }
        if(!(end > start))
        {
            return set;
        }

        glm::dvec3 axisX(0.0);
        glm::dvec3 axisY(0.0);
        glm::dvec3 axisZ(0.0);
        lightAxes(lightDirection, axisX, axisY, axisZ);
        set.AxisX = axisX;
        set.AxisY = axisY;
        // The casters along the light: the maps' depth starts above the highest of them.
        double top = -1e300;
        double bottom = 1e300;
        for(uint32_t corner = 0; corner < 8; ++corner)
        {
            const double height = glm::dot(boundsCorner(casters, corner), axisZ);
            top = std::max(top, height);
            bottom = std::min(bottom, height);
        }

        const uint32_t count = std::clamp<uint32_t>(settings.Cascades, 1, MaxCascades);
        const uint32_t mapSize = std::clamp<uint32_t>(settings.MapSize, 16, 8192);
        const double lambda = orthographic || !(start > 0.0) ? 0.0 : std::clamp(settings.SplitLambda, 0.0, 1.0);
        const double blend = std::clamp(settings.BlendFraction, 0.0, 0.5);
        double splits[MaxCascades + 1];
        splits[0] = start;
        for(uint32_t i = 1; i <= count; ++i)
        {
            const double part = static_cast<double>(i) / count;
            const double even = start + (end - start) * part;
            const double ratio = lambda > 0.0 ? start * std::pow(end / start, part) : even;
            splits[i] = lambda * ratio + (1.0 - lambda) * even;
        }
        for(uint32_t i = 0; i < count; ++i)
        {
            // The slice, starting where the cascade before begins to blend into this one.
            const double sliceStart = i == 0 ? splits[0] : splits[i] - blend * (splits[i] - splits[i - 1]);
            const double sliceEnd = splits[i + 1];
            glm::dvec3 corners[8];
            glm::dvec3 center(0.0);
            for(uint32_t c = 0; c < 4; ++c)
            {
                const glm::dvec3 ray = (farCorners[c] - nearCorners[c]) / (farDepth - nearDepth);
                corners[c] = nearCorners[c] + ray * (sliceStart - nearDepth);
                corners[c + 4] = nearCorners[c] + ray * (sliceEnd - nearDepth);
                center += corners[c] + corners[c + 4];
            }
            center /= 8.0;
            double radius = 0.0;
            for(const glm::dvec3& corner : corners)
            {
                radius = std::max(radius, glm::length(corner - center));
            }
            if(!(radius > 0.0) || !std::isfinite(radius))
            {
                return CascadeSet();
            }
            // The center on the light's texel grid: the map moves by whole texels only.
            const double width = 2.0 * radius;
            const double texel = width / mapSize;
            const double centerX = std::floor(glm::dot(center, axisX) / texel + 0.5) * texel;
            const double centerY = std::floor(glm::dot(center, axisY) / texel + 0.5) * texel;
            // Depth: from above the highest caster down to the lowest, or to the slice's lowest point if that is
            // lower (a receiver below every caster).
            const double centerZ = glm::dot(center, axisZ);
            const double low = std::min(bottom, centerZ - radius);
            const double margin = 0.01 * (top - low) + 1e-6;
            const double range = top - low + 2.0 * margin;
            const double origin = top + margin;

            ShadowCascade& cascade = set.Cascades[i];
            cascade.SplitDepth = sliceEnd;
            cascade.Width = width;
            cascade.DepthRange = range;
            //rows: u = 0.5 + (p.x' - centerX) / width, v = 0.5 - (p.y' - centerY) / width, depth = (origin - p.z') / range
            glm::dmat4 matrix(1.0);
            for(int32_t c = 0; c < 3; ++c)
            {
                matrix[c][0] = axisX[c] / width;
                matrix[c][1] = -axisY[c] / width;
                matrix[c][2] = -axisZ[c] / range;
            }
            matrix[3][0] = 0.5 - centerX / width;
            matrix[3][1] = 0.5 + centerY / width;
            matrix[3][2] = origin / range;
            cascade.WorldToShadow = matrix;
        }
        set.Count = count;
        return set;
    }

    SpotShadow computeSpotShadow(const ShadingLight& light, const Bounds& casters)
    {
        SpotShadow shadow;
        glm::dvec3 axisX(0.0);
        glm::dvec3 axisY(0.0);
        glm::dvec3 axisZ(0.0);
        lightAxes(light.Direction, axisX, axisY, axisZ);
        shadow.AxisX = axisX;
        shadow.AxisY = axisY;
        double reach = light.Range;
        if(!(reach > 0.0))
        {
            reach = 0.0;
            if(casters.Valid)
            {
                for(uint32_t corner = 0; corner < 8; ++corner)
                {
                    reach = std::max(reach, glm::length(boundsCorner(casters, corner) - light.Position));
                }
            }
        }
        shadow.Far = reach > 0.0 && std::isfinite(reach) ? reach * 1.01 : 1.0;
        shadow.Near = shadow.Far * SpotNearFraction;
        const double fieldOfView = std::clamp(2.0 * (light.OuterConeAngle + SpotMargin), 0.05, MaxSpotFieldOfView);
        shadow.WidthAtUnitDistance = 2.0 * std::tan(0.5 * fieldOfView);
        //the view: rows are the light's axes
        glm::dmat4 view(1.0);
        for(int32_t c = 0; c < 3; ++c)
        {
            view[c][0] = axisX[c];
            view[c][1] = axisY[c];
            view[c][2] = axisZ[c];
        }
        view[3][0] = -glm::dot(axisX, light.Position);
        view[3][1] = -glm::dot(axisY, light.Position);
        view[3][2] = -glm::dot(axisZ, light.Position);
        shadow.WorldToClip = glm::perspectiveRH_ZO(fieldOfView, 1.0, shadow.Near, shadow.Far) * view;
        return shadow;
    }
}
