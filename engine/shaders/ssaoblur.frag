#version 450
#extension GL_EXT_samplerless_texture_functions : require

// Second step of the ambient occlusion: from the raw occlusion (computed for one pixel of every Divisor x Divisor)
// to every pixel of the frame. A pixel gets the mean of the 4x4 raw samples around it - the size of the pattern
// the slices are turned in, so the pattern cancels - where each sample counts by how close its distance from the
// eye is to the pixel's own (a sample on another surface does not count). Then the strength:
// visible^Intensity. Output: the visible part in r, g and b.
layout(set = 0, binding = 0) uniform texture2D rawOcclusion;  // r: visible part; g: distance along the view
layout(set = 0, binding = 1) uniform texture2D depthTarget;

layout(push_constant) uniform Constants
{
    float Intensity;
    float DepthScale;   // 1 / the difference of distance at which a sample's weight reaches 0
    float DepthA;       // projection[2][2] and projection[3][2]: depth to distance, as in ssao.frag
    float DepthB;
    uint Orthographic;
    uint Divisor;       // pixels of the frame per raw sample in each direction
} constants;

layout(location = 0) out vec4 outOcclusion;

void main()
{
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(depthTarget, pixel, 0).r;
    if(depth >= 1.0)
    {
        // nothing drawn here
        outOcclusion = vec4(1.0);
        return;
    }
    float distance = constants.Orthographic != 0u ? (constants.DepthB - depth) / constants.DepthA : constants.DepthB / (depth + constants.DepthA);
    ivec2 last = textureSize(rawOcclusion, 0) - 1;
    ivec2 base = pixel / int(max(constants.Divisor, 1u));
    float sum = 0.0;
    float weights = 0.0;
    for(int y = -2; y < 2; ++y)
    {
        for(int x = -2; x < 2; ++x)
        {
            vec2 value = texelFetch(rawOcclusion, clamp(base + ivec2(x, y), ivec2(0), last), 0).rg;
            float weight = max(1.0 - abs(value.g - distance) * constants.DepthScale, 0.0);
            sum += value.r * weight;
            weights += weight;
        }
    }
    // no sample on the pixel's own surface (something thinner than the samples' spacing): the nearest one
    float visible = weights > 1e-4 ? sum / weights : texelFetch(rawOcclusion, min(base, last), 0).r;
    visible = pow(clamp(visible, 0.0, 1.0), constants.Intensity);
    outOcclusion = vec4(vec3(visible), 1.0);
}
