#pragma once

#include <array>
#include <cstdint>

#include <glm/glm.hpp>

#include "mse/asset/meshdata.h"
#include "mse/render/shadingmath.h"

// Shadow maps: which part of the scene every map covers. This is geometry on the CPU, without a device; the shadow
// pass (renderpasses.h) draws the maps and the forward pass looks them up (engine/shaders/lighting.glsl).
//
// A directional light gets cascades: the part of the view up to the shadow distance is cut into slices along the
// view direction, and every slice gets a map of the same size, so that what is near is resolved finely. A slice
// is covered by the square around its bounding sphere, seen along the light: the sphere does not change when the
// camera turns, and its center is moved to a whole number of texels, so the map's texels stay where they are in
// the world while the camera moves and shadow edges do not crawl. A spot light gets one map with a perspective
// projection around its cone.
//
// Which lights get maps: the first directional light in scene order that casts shadows gets the cascades; the
// first MaxSpotShadows spot lights that cast shadows get a map each. Other lights shine unshadowed, and point
// lights cast no shadows.
namespace mse
{
    inline constexpr uint32_t MaxCascades = 4;
    inline constexpr uint32_t MaxSpotShadows = 4;
    // Layers of the shadow map array: the cascades first, then the spot lights.
    inline constexpr uint32_t ShadowLayerCount = MaxCascades + MaxSpotShadows;

    struct ShadowSettings
    {
        bool Enabled = true;
        // Width and height of every map in texels, between 16 and 8192.
        uint32_t MapSize = 1024;
        // Number of cascades of the directional light, 1 to MaxCascades.
        uint32_t Cascades = 3;
        // How far from the eye, along the view direction, the directional light's shadows reach, counted from the
        // near plane. 0: from the nearest to the farthest point of the sphere around everything that casts
        // shadows, each rounded outwards to a power of the square root of two, so that the cascades keep their
        // size while the camera moves a little.
        double Distance = 0.0;
        // Where the slices end: 0 cuts the distance evenly, 1 by equal ratios (each slice that much longer than
        // the one before, which suits a perspective view); in between, the mix. Orthographic views are cut evenly.
        double SplitLambda = 0.75;
        // The part of a cascade, at its far end, over which it blends into the next one.
        double BlendFraction = 0.1;
        // Bias against a surface shadowing itself, in texels of the map: the receiver is moved along its normal
        // by NormalOffset texels, and its depth is taken nearer to the light by DepthBias texels' width. Every tap
        // of the filter is compared with the receiver's own plane at the tap (lighting.glsl), so the bias does
        // not have to grow with the filter.
        double DepthBias = 1.0;
        double NormalOffset = 1.0;
        // Radius of the filter disc in texels: at least this (a sharp shadow still has an antialiased edge), and
        // at most that (which also is how far around the receiver blockers are looked for).
        double MinFilterRadius = 1.0;
        double MaxFilterRadius = 24.0;
        // Taps of the blocker search and of the filter, at most 32 each.
        uint32_t BlockerTaps = 12;
        uint32_t FilterTaps = 16;
    };

    struct ShadowCascade
    {
        // World position to (u, v, depth), each in [0, 1] inside the map: u to the right, v downwards, depth
        // along the light.
        glm::dmat4 WorldToShadow = glm::dmat4(1.0);
        // Distance from the eye along the view direction at which the cascade ends.
        double SplitDepth = 0.0;
        // World width (and height) of the map, and the world length of its depth range.
        double Width = 1.0;
        double DepthRange = 1.0;
    };

    struct CascadeSet
    {
        // 0: no cascades (nothing casts shadows).
        uint32_t Count = 0;
        std::array<ShadowCascade, MaxCascades> Cascades;
        // World directions of +u and of -v of every cascade (the light's own right and up).
        glm::dvec3 AxisX = glm::dvec3(1.0, 0.0, 0.0);
        glm::dvec3 AxisY = glm::dvec3(0.0, 1.0, 0.0);
    };

    // The cascades of a directional light shining along `lightDirection` (unit) for a view. `casters` is the box
    // around everything that casts shadows: the maps' depth ranges are made to hold it.
    CascadeSet computeCascades(const glm::dmat4& view, const glm::dmat4& projection, const glm::dvec3& lightDirection, const Bounds& casters, const ShadowSettings& settings);

    struct SpotShadow
    {
        // World position to the clip space of the light: x, y in [-w, w] inside the map, z / w the stored depth,
        // w the distance along the light's axis.
        glm::dmat4 WorldToClip = glm::dmat4(1.0);
        double Near = 0.1;
        double Far = 1.0;
        // World width of the map at distance 1 along the axis: 2 tan(half the field of view).
        double WidthAtUnitDistance = 1.0;
        // World directions of +u and of -v of the map.
        glm::dvec3 AxisX = glm::dvec3(1.0, 0.0, 0.0);
        glm::dvec3 AxisY = glm::dvec3(0.0, 1.0, 0.0);
    };

    // The map of a spot light: a perspective view from the light along its direction that holds the outer cone.
    // It reaches to the light's range, or without a range to the farthest corner of `casters`.
    SpotShadow computeSpotShadow(const ShadingLight& light, const Bounds& casters);

    // The shadow maps of one frame.
    struct ShadowFrame
    {
        CascadeSet Cascades;
        uint32_t SpotCount = 0;
        std::array<SpotShadow, MaxSpotShadows> Spots;
        // Per light of the frame (in the order of the renderer's lights): 0 no shadow, 1 the cascades, 1 + index
        // of its spot map.
        std::array<uint32_t, MaxLights> LightSlots = {};
        uint32_t MapSize = 0;
    };
}
