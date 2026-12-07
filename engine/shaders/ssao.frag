#version 450
#extension GL_EXT_samplerless_texture_functions : require

// Ambient occlusion from the depth and normal targets of the pre-pass, by horizons (ground-truth ambient
// occlusion: Jimenez et al., "Practical Real-Time Strategies for Accurate Indirect Occlusion", 2016). For a
// number of slices - planes through the view vector, turned from pixel to pixel in a 4x4 pattern - the highest
// horizon on each side is searched along the slice within the radius, and the cosine-weighted visible part of the
// slice is integrated in closed form (occlusionSliceIntegral of the CPU reference in
// engine/src/render/shadingmath.cpp: change both or neither). The result is the sum of the slices' visible parts
// over the sum of what the same slices give without any occluder: a surface with nothing within the radius gets
// exactly 1, whatever the slices are.
// The target has a part of the frame's resolution (Counts.z pixels of the frame per pixel of the target in each
// direction): the occlusion is computed for the first pixel of every such block, and ssaoblur.frag brings it back
// to every pixel.
// Output: r: the visible part (1: open), g: the pixel's distance along the view direction, for the blur.
layout(set = 0, binding = 0) uniform texture2D depthTarget;
layout(set = 0, binding = 1) uniform texture2D normalTarget;

layout(push_constant) uniform Constants
{
    mat4 ClipToView;  // inverse of the projection
    vec4 Settings;    // x: radius (world units); y: pixels per world unit at distance 1 (perspective) or anywhere
                      // (orthographic); z: 1 for an orthographic view; w: part of the radius over which a sample's
                      // weight falls to 0
    uvec4 Counts;     // x: slices; y: steps per side; z: pixels of the frame per pixel of this target
    vec4 Depth;       // x, y: projection[2][2] and projection[3][2] (depth to distance); z: the steepest surface
                      // (distance per pixel width) that a sample between pixels is read from
} constants;

layout(location = 0) out vec4 outOcclusion;

const float PI = 3.14159265358979323846;
const float HALF_PI = 1.57079632679489661923;
// Most slices and steps, whatever the settings say; and the longest search in pixels.
#define MAX_SLICES 8u
#define MAX_STEPS 16u
const float MAX_PIXEL_RADIUS = 256.0;

// Distance along the view direction (positive) for a value of the depth target.
float viewDistance(float depth)
{
    return constants.Settings.z > 0.5 ? (constants.Depth.y - depth) / constants.Depth.x : constants.Depth.y / (depth + constants.Depth.x);
}

// The depth at a place of the picture (in pixels; a pixel's center is at .5), between the four pixels around it.
// Computed here and not by a sampler: a sampler's weights have 8 bits, which on a surface seen at a grazing angle
// moves the sample by more than its distance from the surface's own horizon.
// Returns 1 (no surface) where the four pixels do not show one surface: beside a pixel where nothing is drawn, and
// where their distances differ by more than a surface could between neighbouring pixels - the outline of something
// before something else. Mixing those would put a wall between the two that is not there.
float depthAt(vec2 place, ivec2 last)
{
    vec2 position = place - 0.5;
    ivec2 corner = ivec2(floor(position));
    vec2 weight = position - vec2(corner);
    ivec2 low = clamp(corner, ivec2(0), last);
    ivec2 high = clamp(corner + 1, ivec2(0), last);
    float d00 = texelFetch(depthTarget, low, 0).r;
    float d10 = texelFetch(depthTarget, ivec2(high.x, low.y), 0).r;
    float d01 = texelFetch(depthTarget, ivec2(low.x, high.y), 0).r;
    float d11 = texelFetch(depthTarget, high, 0).r;
    float farthest = max(max(d00, d10), max(d01, d11));
    if(farthest >= 1.0)
    {
        return 1.0;
    }
    float nearDistance = viewDistance(min(min(d00, d10), min(d01, d11)));
    float farDistance = viewDistance(farthest);
    // the width of a pixel at that distance
    float pixelWidth = (constants.Settings.z > 0.5 ? 1.0 : nearDistance) / constants.Settings.y;
    if(farDistance - nearDistance > constants.Depth.z * pixelWidth)
    {
        return 1.0;
    }
    return mix(mix(d00, d10, weight.x), mix(d01, d11, weight.x), weight.y);
}

// The view-space position of the surface at a place of the picture (in pixels; a pixel's center is at .5) with
// the depth found there.
vec3 viewPosition(vec2 place, float depth, vec2 size)
{
    vec2 ndc = vec2(place.x / size.x * 2.0 - 1.0, 1.0 - place.y / size.y * 2.0);
    vec4 view = constants.ClipToView * vec4(ndc, depth, 1.0);
    return view.xyz / view.w;
}

float sliceIntegral(float h, float gamma, float cosGamma, float sinGamma)
{
    return 0.25 * (-cos(2.0 * h - gamma) + cosGamma + 2.0 * h * sinGamma);
}

void main()
{
    ivec2 own = ivec2(gl_FragCoord.xy);
    ivec2 size = textureSize(depthTarget, 0);
    // the pixel of the frame this pixel of the target stands for
    ivec2 pixel = min(own * int(max(constants.Counts.z, 1u)), size - 1);
    vec2 sizeF = vec2(size);
    float depth = texelFetch(depthTarget, pixel, 0).r;
    if(depth >= 1.0)
    {
        // nothing drawn here
        outOcclusion = vec4(1.0, 1e30, 0.0, 1.0);
        return;
    }
    vec2 center = vec2(pixel) + 0.5;
    vec3 position = viewPosition(center, depth, sizeF);
    vec3 normal = normalize(texelFetch(normalTarget, pixel, 0).xyz);
    bool orthographic = constants.Settings.z > 0.5;
    // to the eye
    vec3 view = orthographic ? vec3(0.0, 0.0, 1.0) : normalize(-position);
    float radius = constants.Settings.x;
    float pixelRadius = min(radius * constants.Settings.y / (orthographic ? 1.0 : max(-position.z, 1e-6)), MAX_PIXEL_RADIUS);
    float distanceAlongView = -position.z;
    if(pixelRadius < 1.5)
    {
        // the radius is smaller than the pixel grid can show
        outOcclusion = vec4(1.0, distanceAlongView, 0.0, 1.0);
        return;
    }

    uint slices = clamp(constants.Counts.x, 1u, MAX_SLICES);
    uint steps = clamp(constants.Counts.y, 1u, MAX_STEPS);
    // 4x4 pattern: 16 turns of the slices, and a shift of the steps along them
    uint cell = uint(own.x & 3) + uint(own.y & 3) * 4u;
    float turn = float((cell * 7u + 3u) & 15u) / 16.0;
    float shift = float((cell * 11u + 5u) & 15u) / 16.0;
    float falloffStart = radius * (1.0 - constants.Settings.w);
    float falloffScale = 1.0 / max(radius * constants.Settings.w, 1e-6);

    float visible = 0.0;
    float open = 0.0;
    for(uint s = 0u; s < slices; ++s)
    {
        float phi = (float(s) + turn) * PI / float(slices);
        // the slice's direction on the screen (x right, y up) and in view space
        vec2 screen = vec2(cos(phi), sin(phi));
        vec3 direction = vec3(screen, 0.0);
        vec3 across = direction - view * dot(direction, view);
        vec3 axis = normalize(cross(across, view));
        vec3 projected = normal - axis * dot(normal, axis);
        float projectedLength = length(projected);
        if(projectedLength < 1e-4)
        {
            continue;
        }
        float cosGamma = clamp(dot(projected, view) / projectedLength, 0.0, 1.0);
        float gamma = (dot(across, projected) >= 0.0 ? 1.0 : -1.0) * acos(cosGamma);
        float sinGamma = sin(gamma);
        // the horizons of the open slice: the surface's own tangent
        float lowPlus = -sinGamma;
        float lowMinus = sinGamma;
        float horizonPlus = lowPlus;
        float horizonMinus = lowMinus;
        for(uint j = 0u; j < steps; ++j)
        {
            // steps close to the pixel are denser; at least one pixel away
            float t = (float(j) + shift) / float(steps);
            float reach = max(t * t * pixelRadius, 1.0);
            // screen y points up, pixel rows count downwards
            vec2 offset = vec2(screen.x, -screen.y) * reach;
            for(int side = 0; side < 2; ++side)
            {
                // The sample lies exactly on the slice's line. Its depth is read between the pixels around it:
                // the depth of a flat surface is linear across the picture, so the sample then lies on the
                // surface, and a flat surface finds its own horizon and nothing above it.
                vec2 place = center + (side == 0 ? offset : -offset);
                if(any(lessThan(place, vec2(0.5))) || any(greaterThan(place, sizeF - 0.5)))
                {
                    continue;
                }
                float sampleDepth = depthAt(place, size - 1);
                if(sampleDepth >= 1.0)
                {
                    continue;
                }
                vec3 delta = viewPosition(place, sampleDepth, sizeF) - position;
                float distance = length(delta);
                if(distance < 1e-6)
                {
                    continue;
                }
                float weight = clamp((radius - distance) * falloffScale, 0.0, 1.0);
                weight = distance <= falloffStart ? 1.0 : weight;
                float cosHorizon = dot(delta / distance, view);
                if(side == 0)
                {
                    horizonPlus = max(horizonPlus, mix(lowPlus, cosHorizon, weight));
                }
                else
                {
                    horizonMinus = max(horizonMinus, mix(lowMinus, cosHorizon, weight));
                }
            }
        }
        float h2 = gamma + min(acos(clamp(horizonPlus, -1.0, 1.0)) - gamma, HALF_PI);
        float h1 = gamma + max(-acos(clamp(horizonMinus, -1.0, 1.0)) - gamma, -HALF_PI);
        visible += projectedLength * (sliceIntegral(h1, gamma, cosGamma, sinGamma) + sliceIntegral(h2, gamma, cosGamma, sinGamma));
        open += projectedLength * (cosGamma + gamma * sinGamma);
    }
    float occlusion = open > 1e-5 ? clamp(visible / open, 0.0, 1.0) : 1.0;
    outOcclusion = vec4(occlusion, distanceAlongView, 0.0, 1.0);
}
