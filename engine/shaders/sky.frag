#version 450
#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_samplerless_texture_functions : require

// Sky pass: the environment as the background, where the pre-pass left the depth at its far value. Linear
// radiance into the HDR target, with the environment's factor and rotation as the lighting uses them.
#define SKY_SAMPLER_BINDING 1
#define SKY_ENVIRONMENT_BINDING 2
#include "sky.glsl"

layout(set = 0, binding = 0) uniform texture2D depthTarget;

layout(location = 0) out vec4 outColor;

void main()
{
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    if(texelFetch(depthTarget, pixel, 0).r < 1.0)
    {
        discard;
    }
    outColor = skyColor(gl_FragCoord.xy, vec2(textureSize(depthTarget, 0)));
}
