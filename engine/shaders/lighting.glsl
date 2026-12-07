// What the forward pass needs beyond the surface's own formulas (shading.glsl): the textures of image-based
// lighting and the shadow maps (set 0, next to the frame constants of scene.glsl), and the shadow lookup.
// The formulas have their CPU reference in engine/src/render/shadingmath.cpp (rotateEnvironment,
// penumbraRadiusDirectional, penumbraRadiusSpot, discCoverage): change both or neither.

layout(set = 0, binding = 2) uniform texture2D brdfLut;
layout(set = 0, binding = 3) uniform textureCube irradianceMap;
layout(set = 0, binding = 4) uniform textureCube prefilteredMap;
layout(set = 0, binding = 5) uniform texture2DArray shadowMaps;
layout(set = 0, binding = 6) uniform sampler linearClampSampler;
layout(set = 0, binding = 7) uniform samplerShadow shadowCompareSampler;
layout(set = 0, binding = 8) uniform sampler pointClampSampler;

// Most taps of the blocker search and of the filter, whatever the settings say.
#define MAX_SHADOW_TAPS 32u

// A world direction in the environment's own frame (the environment is turned about +Y).
vec3 rotateEnvironment(vec3 d)
{
    float c = frame.EnvironmentRotation.x;
    float s = frame.EnvironmentRotation.y;
    return vec3(c * d.x - s * d.z, d.y, s * d.x + c * d.z);
}

// Interleaved gradient noise (Jimenez, "Next Generation Post Processing in Call of Duty: Advanced Warfare"): one
// value in [0, 1) per pixel, used to turn the tap pattern so that neighbouring pixels do not share it.
float interleavedGradientNoise(vec2 pixel)
{
    return fract(52.9829189 * fract(dot(pixel, vec2(0.06711056, 0.00583715))));
}

// Tap i of n on the unit disc: Vogel's spiral (equal areas per tap), turned by `turn` radians.
vec2 vogelDisc(uint i, uint n, float turn)
{
    float r = sqrt((float(i) + 0.5) / float(n));
    float a = float(i) * 2.39996323 + turn;
    return r * vec2(cos(a), sin(a));
}

// A shadow map stores depth along the light's direction: for a cascade (projection.x = 0) linearly over the
// range projection.y; for a spot light (projection.x = 1) as the perspective depth between the near plane
// projection.y and the far plane projection.z.
float linearShadowDepth(float stored, vec3 projection)
{
    if(projection.x < 0.5)
    {
        return stored * projection.y;
    }
    return projection.y * projection.z / (projection.z - stored * (projection.z - projection.y));
}

float storedShadowDepth(float linear, vec3 projection)
{
    if(projection.x < 0.5)
    {
        return linear / projection.y;
    }
    return projection.z / (projection.z - projection.y) * (1.0 - projection.y / max(linear, projection.y));
}

// The lit part of a receiver at (uv, depth) of a shadow map layer, between 0 and 1.
//   slope        change of the receiver's depth per unit of u and of v (the receiver is a plane: every tap is
//                compared with the plane's depth at the tap, not with the depth at the center);
//   bias         depth subtracted from the receiver, in the units of depth;
//   sourceScale  the penumbra's radius in uv per unit of (receiver - blocker) for a cascade, and per unit of
//                (receiver - blocker) / (blocker * receiver) for a spot light;
//   search       radius in uv in which blockers are looked for, and the largest filter radius.
float filterShadow(float layer, vec2 uv, float depth, vec2 slope, float bias, vec3 projection, float sourceScale, float search, float turn)
{
    uint blockerTaps = clamp(uint(frame.ShadowSampling.x), 1u, MAX_SHADOW_TAPS);
    uint filterTaps = clamp(uint(frame.ShadowSampling.y), 1u, MAX_SHADOW_TAPS);
    float blockerSum = 0.0;
    float blockers = 0.0;
    for(uint i = 0u; i < blockerTaps; ++i)
    {
        vec2 offset = vogelDisc(i, blockerTaps, turn) * search;
        float stored = textureLod(sampler2DArray(shadowMaps, pointClampSampler), vec3(uv + offset, layer), 0.0).r;
        float blocker = linearShadowDepth(stored, projection);
        if(blocker < depth + dot(slope, offset) - bias)
        {
            blockerSum += blocker;
            blockers += 1.0;
        }
    }
    if(blockers < 0.5)
    {
        return 1.0;
    }
    float blocker = blockerSum / blockers;
    // penumbraRadiusDirectional and penumbraRadiusSpot of the CPU reference, in uv
    float radius = projection.x < 0.5 ? max(depth - blocker, 0.0) * sourceScale : sourceScale * max(depth - blocker, 0.0) / (blocker * depth);
    radius = clamp(radius, frame.ShadowSettings.w * frame.ShadowSettings.x, search);
    float lit = 0.0;
    for(uint i = 0u; i < filterTaps; ++i)
    {
        vec2 offset = vogelDisc(i, filterTaps, turn) * radius;
        float reference = storedShadowDepth(depth + dot(slope, offset) - bias, projection);
        lit += texture(sampler2DArrayShadow(shadowMaps, shadowCompareSampler), vec4(uv + offset, layer, reference));
    }
    return lit / float(filterTaps);
}

// The change of a plane's depth along the light per unit of the map's two axes: the plane with normal n, the
// light shining along `direction`, the axes x and y across it. Limited where the light grazes the plane (below
// about one degree), where the slope has no bound.
vec2 receiverSlope(vec3 n, vec3 direction, vec3 x, vec3 y)
{
    float facing = min(dot(n, direction), -0.02);
    return vec2(-dot(n, x) / facing, -dot(n, y) / facing);
}

float cascadeShadow(uint cascade, vec3 position, vec3 n, vec3 direction, float tanSource, float turn)
{
    float width = frame.CascadeParams[cascade].x;
    float range = frame.CascadeParams[cascade].y;
    float texel = frame.ShadowSettings.x;
    float texelWorld = width * texel;
    vec3 uvz = (frame.CascadeMatrices[cascade] * vec4(position + n * (frame.ShadowSettings.z * texelWorld), 1.0)).xyz;
    float depth = uvz.z * range;
    // per unit of u (width along the axis x) and of v (width against the axis y)
    vec2 slope = receiverSlope(n, direction, frame.LightAxisX.xyz, frame.LightAxisY.xyz) * vec2(width, -width);
    // a blocker can be anywhere between the receiver and the start of the depth range
    float search = clamp(tanSource * depth / width, frame.ShadowSettings.w * texel, frame.ShadowSampling.w * texel);
    return filterShadow(float(cascade), uvz.xy, depth, slope, frame.ShadowSettings.y * texelWorld, vec3(0.0, range, 0.0), tanSource / width, search, turn);
}

// The lit part of a surface point under the directional light with cascades.
float directionalShadow(vec3 position, vec3 n, vec3 direction, float tanSource)
{
    uint count = min(frame.Counts.y, uint(MAX_CASCADES));
    float viewDepth = dot(position - frame.CameraPosition.xyz, frame.ViewDirection.xyz);
    uint cascade = count;
    float start = 0.0;
    for(uint i = 0u; i < count; ++i)
    {
        if(viewDepth < frame.CascadeSplits[i])
        {
            cascade = i;
            break;
        }
        start = frame.CascadeSplits[i];
    }
    if(cascade == count)
    {
        return 1.0;
    }
    float turn = 6.28318530718 * interleavedGradientNoise(gl_FragCoord.xy);
    float lit = cascadeShadow(cascade, position, n, direction, tanSource, turn);
    // Towards its end a cascade blends into the next one (the last one into no shadow), so that the change of
    // resolution is not a line.
    float end = frame.CascadeSplits[cascade];
    float band = (end - start) * frame.ShadowSampling.z;
    float blend = band > 0.0 ? (viewDepth - (end - band)) / band : 0.0;
    if(blend > 0.0)
    {
        float next = cascade + 1u < count ? cascadeShadow(cascade + 1u, position, n, direction, tanSource, turn) : 1.0;
        lit = mix(lit, next, clamp(blend, 0.0, 1.0));
    }
    return lit;
}

// The lit part of a surface point under spot light `index` of the spot shadow maps.
float spotShadow(uint index, vec3 position, vec3 n, vec3 direction, float sourceRadius)
{
    vec4 params = frame.SpotParams[index];
    float texel = frame.ShadowSettings.x;
    float distance = max((frame.SpotMatrices[index] * vec4(position, 1.0)).w, params.x);
    float texelWorld = params.z * distance * texel;
    vec4 clip = frame.SpotMatrices[index] * vec4(position + n * (frame.ShadowSettings.z * texelWorld), 1.0);
    if(clip.w <= params.x)
    {
        return 1.0;
    }
    vec2 uv = clip.xy / clip.w * vec2(0.5, -0.5) + 0.5;
    float depth = clip.w;
    float width = params.z * depth;
    vec2 slope = receiverSlope(n, direction, frame.SpotAxisX[index].xyz, frame.SpotAxisY[index].xyz) * vec2(width, -width);
    float sourceScale = sourceRadius / params.z;
    // the widest penumbra comes from a blocker at the near plane
    float search = clamp(sourceScale * (depth - params.x) / (params.x * depth), frame.ShadowSettings.w * texel, frame.ShadowSampling.w * texel);
    float turn = 6.28318530718 * interleavedGradientNoise(gl_FragCoord.xy);
    return filterShadow(float(uint(MAX_CASCADES) + index), uv, depth, slope, frame.ShadowSettings.y * texelWorld, vec3(1.0, params.x, params.y), sourceScale, search, turn);
}
