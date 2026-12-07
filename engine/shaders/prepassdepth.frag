#version 450
#extension GL_GOOGLE_include_directive : require

// Depth-only pre-pass of a multisampled frame: writes the depth of the nearest opaque surface into the
// multisampled depth target (through the depth attachment, every covered sample). Masked materials are cut as in
// prepass.frag; no colour is written.
#include "scene.glsl"

layout(location = 3) in vec2 inUv;
layout(location = 4) in vec4 inColor;
layout(location = 5) flat in uint inDraw;

layout(set = 1, binding = 0) uniform texture2D baseColorTexture;
layout(set = 1, binding = 5) uniform sampler baseColorSampler;

void main()
{
    DrawData draw = draws[inDraw];
    if((draw.Flags.x & DRAW_ALPHA_MASK) != 0u)
    {
        float alpha = draw.BaseColor.a * inColor.a * texture(sampler2D(baseColorTexture, baseColorSampler), inUv).a;
        if(alpha < draw.Parameters.w)
        {
            discard;
        }
    }
}
