#version 450
#extension GL_GOOGLE_include_directive : require

// Image-based lighting, step 4: the environment BRDF table. Texel (x, y) holds (scale, bias) of the integrated
// specular albedo F0 * scale + bias at NoV = (x + 0.5) / size and roughness = (y + 0.5) / size
// (integrateEnvironmentBrdf of the CPU reference, with the visibility term and the roughness clamp of the BRDF).
#include "ibl.glsl"

layout(push_constant) uniform Constants
{
    float Size;
    uint Samples;
} constants;

layout(location = 0) out vec4 outColor;

const float MIN_ROUGHNESS = 0.045;
const float MIN_NOV = 1e-4;

float visibilitySmithGgx(float noV, float noL, float alpha)
{
    float a2 = alpha * alpha;
    float lambdaV = noL * sqrt(noV * noV * (1.0 - a2) + a2);
    float lambdaL = noV * sqrt(noL * noL * (1.0 - a2) + a2);
    return 0.5 / (lambdaV + lambdaL);
}

void main()
{
    float noV = clamp(gl_FragCoord.x / constants.Size, MIN_NOV, 1.0);
    float roughness = clamp(gl_FragCoord.y / constants.Size, MIN_ROUGHNESS, 1.0);
    float alpha = roughness * roughness;
    vec3 v = vec3(sqrt(1.0 - noV * noV), 0.0, noV);
    uint count = clamp(constants.Samples, 1u, MAX_IBL_SAMPLES);
    float scale = 0.0;
    float bias = 0.0;
    for(uint i = 0u; i < count; ++i)
    {
        vec3 h = importanceSampleGgx(hammersley(i, count), alpha);
        float voH = dot(v, h);
        vec3 l = 2.0 * voH * h - v;
        if(l.z > 0.0 && voH > 0.0)
        {
            float weight = visibilitySmithGgx(noV, l.z, alpha) * 4.0 * voH * l.z / h.z;
            float fresnel = pow(1.0 - voH, 5.0);
            scale += (1.0 - fresnel) * weight;
            bias += fresnel * weight;
        }
    }
    outColor = vec4(scale / float(count), bias / float(count), 0.0, 1.0);
}
