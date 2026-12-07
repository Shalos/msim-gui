#version 450
#extension GL_GOOGLE_include_directive : require

// Vertex shader of the shadow pass: scene geometry as a shadow-casting light sees it. The layer of the shadow map
// array that is drawn into arrives in the upper bits of the instance index (the pass has no other per-draw
// channel): layers below MAX_CASCADES are the cascades of the directional light, the others spot lights.
#include "scene.glsl"

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUv;
layout(location = 4) in vec4 inColor;

layout(location = 0) out vec2 outUv;
layout(location = 1) out float outAlpha;
layout(location = 2) flat out uint outDraw;

void main()
{
    uint index = uint(gl_InstanceIndex);
    uint layer = index >> SHADOW_LAYER_SHIFT;
    DrawData draw = draws[index & DRAW_INDEX_MASK];
    vec4 world = draw.Model * vec4(inPosition, 1.0);
    if(layer < uint(MAX_CASCADES))
    {
        // The cascade's matrix gives (u, v, depth); clip space is x right, y up.
        vec3 uvz = (frame.CascadeMatrices[layer] * world).xyz;
        gl_Position = vec4(uvz.x * 2.0 - 1.0, 1.0 - uvz.y * 2.0, uvz.z, 1.0);
    }
    else
    {
        gl_Position = frame.SpotMatrices[layer - uint(MAX_CASCADES)] * world;
    }
    outUv = inUv;
    outAlpha = inColor.a;
    outDraw = index & DRAW_INDEX_MASK;
}
