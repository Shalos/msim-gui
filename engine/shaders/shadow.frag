#version 450
#extension GL_GOOGLE_include_directive : require

// Fragment shader of the shadow pass: depth only. Masked materials are cut as in the other passes.
#include "scene.glsl"

layout(location = 0) in vec2 inUv;
layout(location = 1) in float inAlpha;
layout(location = 2) flat in uint inDraw;

layout(set = 1, binding = 0) uniform texture2D baseColorTexture;
layout(set = 1, binding = 5) uniform sampler baseColorSampler;

void main()
{
    DrawData draw = draws[inDraw];
    if((draw.Flags.x & DRAW_ALPHA_MASK) != 0u)
    {
        float alpha = draw.BaseColor.a * inAlpha * texture(sampler2D(baseColorTexture, baseColorSampler), inUv).a;
        if(alpha < draw.Parameters.w)
        {
            discard;
        }
    }
}
