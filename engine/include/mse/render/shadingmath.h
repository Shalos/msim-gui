#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include <glm/glm.hpp>

#include "mse/scene/components.h"

// The shading of the forward pass and the tonemapping pass, in C++ and double precision: the CPU reference of
// engine/shaders/shading.glsl and tonemap.frag. The shaders compute the same formulas, term by term, in float; the
// render tests compare pixels with these functions, so a picture is checked against numbers and not only against
// a stored image. Whoever changes a formula changes it in both places.
//
// Model: the glTF 2.0 metallic-roughness material with a Cook-Torrance specular term,
//     f = (1 - F) * diffuse / pi + F * D * V
// with D the GGX (Trowbridge-Reitz) distribution, V the height-correlated Smith visibility for GGX, and F
// Schlick's Fresnel approximation; diffuse = baseColor * (1 - metallic), F0 = mix(0.04, baseColor, metallic),
// alpha = roughness^2 with the roughness clamped to at least MinRoughness.
// Properties (tests/unit/shadingmath_test.cpp): f is reciprocal. The specular term reflects at most the light it
// receives (directional albedo <= 1 with F = 1). The sum with the diffuse term in glTF's (1 - F) form does not
// have that property at grazing view angles: a white dielectric of roughness 0.2 returns 1.43 at NoV = 0.1 and
// 1.07 at NoV = 0.4 (at most 1.001 from NoV = 0.7 on), because the light reflected at the surface is not all taken
// from the diffuse term. That is the model glTF specifies, kept as specified for the light sum. The ambient term
// (image-based lighting, below) couples the two with the integrated specular albedo and stays at or below 1.
// Vectors: N the surface normal, V from the surface to the eye, L from the surface to the light, all of unit length.
namespace mse
{
    // Smallest roughness that is shaded: below it the highlight of a point light is smaller than a pixel and D
    // overflows half floats (the value Filament uses for the same reason).
    inline constexpr double MinRoughness = 0.045;
    // Reflectance at normal incidence of a dielectric (index of refraction 1.5), as in glTF.
    inline constexpr double DielectricF0 = 0.04;
    // Most lights that shade a frame; the scene renderer takes the first ones in scene order.
    inline constexpr uint32_t MaxLights = 16;

    struct SurfaceMaterial
    {
        glm::dvec3 BaseColor = glm::dvec3(1.0);
        double Metallic = 0.0;
        double Roughness = 0.5;
        // Emitted radiance (color times strength).
        glm::dvec3 Emissive = glm::dvec3(0.0);
        // 1: unoccluded. Scales the ambient term only.
        double Occlusion = 1.0;
    };

    struct ShadingLight
    {
        LightType Type = LightType::DIRECTIONAL;
        // Linear color times intensity: irradiance on a surface facing a directional light; radiant intensity of a
        // point or spot light (irradiance times squared distance).
        glm::dvec3 Radiance = glm::dvec3(1.0);
        glm::dvec3 Position = glm::dvec3(0.0);
        // The direction in which the light shines (directional and spot), unit length.
        glm::dvec3 Direction = glm::dvec3(0.0, 0.0, -1.0);
        // 0: no limit.
        double Range = 0.0;
        // Half angles of a spot light's cone in radians.
        double InnerConeAngle = 0.0;
        double OuterConeAngle = 0.7853981633974483;
        // What the scene renderer needs for the light's shadow; the shading functions below do not read them.
        bool CastShadows = false;
        // Directional: half angle under which the source is seen, in radians. Spot: radius of the source.
        double SourceSize = 0.0;
    };

    // D: GGX normal distribution for alpha = roughness^2. D(1, alpha) = 1 / (pi alpha^2).
    double distributionGgx(double noH, double alpha);
    // V = G / (4 NoL NoV): height-correlated Smith visibility for GGX. V = 1 / (2 (NoL + NoV)) at alpha = 1.
    double visibilitySmithGgx(double noV, double noL, double alpha);
    // F: Schlick. F0 at VoH = 1, 1 at VoH = 0.
    glm::dvec3 fresnelSchlick(const glm::dvec3& f0, double voH);
    // The BRDF f(L, V) for a material, without the cosine factor. Zero if L or V is below the surface.
    glm::dvec3 evaluateBrdf(const SurfaceMaterial& material, const glm::dvec3& n, const glm::dvec3& v, const glm::dvec3& l);

    // Falloff of a point or spot light with a range: clamp(1 - (d / range)^4, 0, 1), 1 without a range
    // (KHR_lights_punctual). The inverse square is applied separately.
    double rangeAttenuation(double distance, double range);
    // Falloff of a spot light across its cone for the cosine of the angle between its direction and the ray to the
    // surface: 1 inside the inner cone, 0 outside the outer one, a squared linear ramp of the cosine between
    // (KHR_lights_punctual).
    double spotAttenuation(double cosAngle, double innerConeAngle, double outerConeAngle);
    // What a light sends to the point p: the direction to the light and the irradiance on a surface facing it.
    // Returns false if nothing arrives (out of range, outside the cone, at the light's own position).
    bool evaluateLight(const ShadingLight& light, const glm::dvec3& p, glm::dvec3& l, glm::dvec3& irradiance);

    // Image-based lighting: the light of an environment (a panorama of radiance around the scene) in the split-sum
    // form. Three precomputed things stand for the integral of BRDF times environment over the hemisphere:
    //   - the irradiance of the environment around the normal, divided by pi (so a uniform environment of radiance
    //     L gives L), for the diffuse term;
    //   - the environment prefiltered with the GGX lobe of the surface's roughness around the reflection
    //     direction, for the specular term;
    //   - the environment BRDF (scale, bias): the directional albedo of the specular term F * D * V under uniform
    //     light is E = F0 * scale + bias, a function of NoV and roughness only, kept as a table.
    // The ambient term is
    //     occlusion * (diffuse * irradiance * (1 - E) + prefiltered * E).
    // The factor (1 - E) gives the diffuse term what the specular term does not reflect, so a white dielectric in
    // a uniform environment returns exactly the environment (the white furnace) and no material returns more.
    // That is the ambient counterpart of the (1 - F) of the light sum, taken over the hemisphere instead of per
    // light direction; it does not have the excess the per-direction form has at grazing angles.
    struct AmbientLight
    {
        glm::dvec3 Irradiance = glm::dvec3(0.0);
        glm::dvec3 Prefiltered = glm::dvec3(0.0);
        // (scale, bias) of the environment BRDF at the surface's NoV and roughness.
        glm::dvec2 EnvironmentBrdf = glm::dvec2(0.0);
    };

    // Equirectangular panoramas: u runs to the right over the full turn around +Y, v from straight up (0) to
    // straight down (1). The center of the picture (u = 0.5) is the direction +X, and u grows towards +Z: seen
    // from inside with +Y up the picture reads left to right as the eye turns to the right (the convention of
    // three.js and of the glTF sample viewer).
    //     direction = (sin(pi v) cos(2 pi (u - 0.5)), cos(pi v), sin(pi v) sin(2 pi (u - 0.5)))
    glm::dvec3 environmentDirection(double u, double v);
    // The inverse: (u, v) in [0, 1] for a direction of any length that is not zero. Straight up and down: u = 0.5.
    glm::dvec2 environmentUv(const glm::dvec3& direction);
    // The direction in the environment's own frame for a world direction when the environment is turned by
    // `rotation` radians about +Y, counter-clockwise seen from above (the right-hand rule): what stood at +X is
    // seen towards -Z after a quarter turn.
    glm::dvec3 rotateEnvironment(const glm::dvec3& direction, double rotation);

    // Point i of the n-point Hammersley set in the unit square: (i / n, the bits of i mirrored at the binary
    // point). The sample pattern of every integral of the precomputation, on the CPU and in the shaders.
    glm::dvec2 hammersley(uint32_t i, uint32_t n);
    // A half vector around +Z distributed like D(h) (n.h) for GGX with alpha = roughness^2.
    glm::dvec3 importanceSampleGgx(const glm::dvec2& xi, double alpha);
    // The environment BRDF (scale, bias) at NoV and roughness by importance sampling of the GGX lobe with
    // `samples` Hammersley points: the albedo of F * D * V with Schlick's F is F0 * scale + bias. The roughness is
    // clamped to MinRoughness as in the BRDF.
    glm::dvec2 integrateEnvironmentBrdf(double noV, double roughness, uint32_t samples);

    // The environment BRDF as the table the renderer keeps in a texture: texel (x, y) holds the value at
    // NoV = (x + 0.5) / size and roughness = (y + 0.5) / size, and Lookup interpolates between texel centers and
    // clamps at the edges, as the sampler does. Render tests build it with the renderer's size and sample count
    // and get the renderer's values.
    class EnvironmentBrdfTable
    {
        public:
        EnvironmentBrdfTable(uint32_t size, uint32_t samples);

        uint32_t GetSize() const;
        glm::dvec2 GetTexel(uint32_t x, uint32_t y) const;
        glm::dvec2 Lookup(double noV, double roughness) const;

        private:
        uint32_t mSize;
        std::vector<glm::dvec2> mTexels;
    };

    // The ambient term as described above. `occlusion` of the material scales it.
    glm::dvec3 shadeAmbient(const SurfaceMaterial& material, const AmbientLight& ambient);
    // The radiance a surface point sends to the eye: emissive + ambient + the sum over the lights of
    // f * irradiance * NoL. Shadows are not part of the reference: tests measure them as the ratio of a frame
    // with shadows to one without.
    glm::dvec3 shadeSurface(const SurfaceMaterial& material, const glm::dvec3& p, const glm::dvec3& n, const glm::dvec3& v, std::span<const ShadingLight> lights, const AmbientLight& ambient);

    // Soft shadows. A light source of a size casts a penumbra whose width grows with the distance between the
    // blocker and the receiver. The shadow lookup searches the shadow map around the receiver for blockers,
    // estimates the penumbra from their mean depth, and filters the depth comparison over a disc of that radius.
    // Radius of the filter disc (half the width of the penumbra), measured across the light's direction:
    //   - directional light whose source is seen under the half angle a: (receiver - blocker) * tan(a), depths
    //     along the light's direction;
    double penumbraRadiusDirectional(double receiverDepth, double blockerDepth, double tanSourceAngle);
    //   - spot light with a source of a radius: radius * (receiver - blocker) / blocker (similar triangles),
    //     depths from the light along its axis. 0 if the blocker is not in front of the receiver.
    double penumbraRadiusSpot(double receiverDepth, double blockerDepth, double sourceRadius);
    // What the filter gives across a straight shadow edge: the part of a disc of radius 1 that lies on the lit
    // side of a line at the signed distance t from its center (t = -1: all in shadow, 0; t = 1: all lit, 1):
    //     1/2 + (t sqrt(1 - t^2) + asin(t)) / pi.
    double discCoverage(double t);

    // Ambient occlusion by horizons (Jimenez et al., "Practical Real-Time Strategies for Accurate Indirect
    // Occlusion", 2016). The cosine-weighted visible part of the hemisphere is the mean over slices (planes
    // through the view vector) of
    //     length(projected normal) * occlusionSliceIntegral(h1, h2, gamma),
    // with gamma the angle of the normal's projection into the slice from the view vector and h1 <= 0 <= h2 the
    // horizon angles on the two sides, limited to [gamma - pi/2, gamma + pi/2]:
    //     integral from h1 to h2 of cos(theta - gamma) |sin(theta)| d theta
    //   = 1/4 (-cos(2 h1 - gamma) + cos(gamma) + 2 h1 sin(gamma)) + 1/4 (-cos(2 h2 - gamma) + cos(gamma) + 2 h2 sin(gamma)).
    // An unoccluded slice gives cos(gamma) + gamma sin(gamma).
    double occlusionSliceIntegral(double h1, double h2, double gamma);

    // Tonemapping curves: scene-referred linear radiance to display-referred linear values in [0, 1].
    // ACES: Stephen Hill's fit of the ACES reference rendering and output transforms (sRGB in, sRGB out).
    glm::dvec3 tonemapAces(const glm::dvec3& color);
    // AgX (Troy Sobotka) in Benjamin Wrensch's minimal form: the AgX inset matrix, log2 encoding over
    // [-12.47393, 4.026069] stops, the default contrast curve as a 6th-order polynomial, the outset matrix, and
    // the curve's 2.2 display encoding undone.
    glm::dvec3 tonemapAgx(const glm::dvec3& color);
    // The whole tonemapping pass for one pixel: exposure in stops (color * 2^exposure), the curve, and the sRGB
    // encoding. The result is what the pass writes: encoded values in [0, 1], to be multiplied by 255.
    glm::dvec3 tonemapToDisplay(const glm::dvec3& color, double exposure, Tonemapper tonemapper);
}
