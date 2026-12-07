#version 450
#extension GL_GOOGLE_include_directive : require

// Image-based lighting, step 2: the irradiance of the environment around each direction, divided by pi (a uniform
// environment of radiance L gives L). Cosine-distributed samples, each read from the mip level of the environment
// that matches the solid angle it stands for.
#include "ibl.glsl"

layout(set = 0, binding = 0) uniform textureCube environment;
layout(set = 0, binding = 1) uniform sampler environmentSampler;

layout(push_constant) uniform Constants
{
    uint Face;
    float Size;             // width of the face being drawn
    uint Samples;
    float EnvironmentSize;  // width of the environment's faces at level 0
} constants;

layout(location = 0) out vec4 outColor;

void main()
{
    vec3 n = cubeDirection(constants.Face, gl_FragCoord.xy, constants.Size);
    vec3 t;
    vec3 b;
    tangentFrame(n, t, b);
    uint count = clamp(constants.Samples, 1u, MAX_IBL_SAMPLES);
    vec3 sum = vec3(0.0);
    for(uint i = 0u; i < count; ++i)
    {
        vec2 xi = hammersley(i, count);
        // cosine-distributed: density cos(theta) / pi
        float cosTheta = sqrt(1.0 - xi.y);
        float sinTheta = sqrt(xi.y);
        float phi = 2.0 * PI * xi.x;
        vec3 l = t * (sinTheta * cos(phi)) + b * (sinTheta * sin(phi)) + n * cosTheta;
        float level = sampleLevel(cosTheta / PI, count, constants.EnvironmentSize);
        sum += textureLod(samplerCube(environment, environmentSampler), l, level).rgb;
    }
    outColor = vec4(sum / float(count), 1.0);
}
