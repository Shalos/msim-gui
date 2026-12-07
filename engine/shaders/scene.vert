#version 450
#extension GL_GOOGLE_include_directive : require

// Vertex shader of the depth pre-pass and of the forward pass: the same module in both, so that both give every
// vertex the same depth (gl_Position is invariant) and the forward pass can test against the pre-pass.
#include "scene.glsl"

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUv;
layout(location = 4) in vec4 inColor;

layout(location = 0) out vec3 outWorldPosition;
layout(location = 1) out vec3 outNormal;
layout(location = 2) out vec4 outTangent;
layout(location = 3) out vec2 outUv;
layout(location = 4) out vec4 outColor;
layout(location = 5) flat out uint outDraw;

invariant gl_Position;

void main()
{
    // The draw's index arrives as the first instance of the draw call.
    DrawData draw = draws[uint(gl_InstanceIndex) & DRAW_INDEX_MASK];
    vec4 world = draw.Model * vec4(inPosition, 1.0);
    gl_Position = frame.ViewProjection * world;
    outWorldPosition = world.xyz;
    outNormal = mat3(draw.NormalMatrix) * inNormal;
    outTangent = vec4(mat3(draw.Model) * inTangent.xyz, inTangent.w);
    outUv = inUv;
    outColor = inColor;
    outDraw = uint(gl_InstanceIndex) & DRAW_INDEX_MASK;
}
