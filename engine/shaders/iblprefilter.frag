#version 450
#extension GL_GOOGLE_include_directive : require

// Image-based lighting, step 3: the environment filtered with the GGX lobe of a roughness around each direction
// (the split-sum approximation with n = v = r, Karis 2013), weighted by n.l. One mip level per roughness.
#include "ibl.glsl"

layout(set = 0, binding = 0) uniform textureCube environment;
layout(set = 0, binding = 1) uniform sampler environmentSampler;

layout(push_constant) uniform Constants
{
    uint Face;
    float Size;             // width of the face being drawn
    uint Samples;
    float EnvironmentSize;  // width of the environment's faces at level 0
    float Roughness;
} constants;

layout(location = 0) out vec4 outColor;

void main()
{
    vec3 n = cubeDirection(constants.Face, gl_FragCoord.xy, constants.Size);
    if(constants.Roughness <= 0.0)
    {
        // a mirror: the environment itself
        outColor = vec4(textureLod(samplerCube(environment, environmentSampler), n, 0.0).rgb, 1.0);
        return;
    }
    vec3 t;
    vec3 b;
    tangentFrame(n, t, b);
    float alpha = constants.Roughness * constants.Roughness;
    float a2 = alpha * alpha;
    uint count = clamp(constants.Samples, 1u, MAX_IBL_SAMPLES);
    vec3 sum = vec3(0.0);
    float weight = 0.0;
    for(uint i = 0u; i < count; ++i)
    {
        vec3 h = importanceSampleGgx(hammersley(i, count), alpha);
        // with v = n: l = 2 (n.h) h - n, in the frame of n
        float noH = h.z;
        vec3 l = 2.0 * noH * h - vec3(0.0, 0.0, 1.0);
        float noL = l.z;
        if(noL > 0.0)
        {
            // density of l: D (n.h) / (4 (v.h)) = D / 4
            float d = noH * noH * (a2 - 1.0) + 1.0;
            float pdf = a2 / (PI * d * d) * 0.25;
            float level = sampleLevel(pdf, count, constants.EnvironmentSize);
            vec3 direction = t * l.x + b * l.y + n * l.z;
            sum += textureLod(samplerCube(environment, environmentSampler), direction, level).rgb * noL;
            weight += noL;
        }
    }
    outColor = vec4(weight > 0.0 ? sum / weight : vec3(0.0), 1.0);
}
