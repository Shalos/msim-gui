#version 450

// Dear ImGui vertex shader. Scale and Translate map ImGui's pixel coordinates (origin top left, y down) to clip space
// (y up, the convention nvrhi gives every back end).
layout(location = 0) in vec2 inPosition;
layout(location = 1) in vec2 inUv;
layout(location = 2) in vec4 inColor;

layout(push_constant) uniform Constants
{
    vec2 Scale;
    vec2 Translate;
} constants;

layout(location = 0) out vec2 outUv;
layout(location = 1) out vec4 outColor;

void main()
{
    outUv = inUv;
    outColor = inColor;
    gl_Position = vec4(inPosition * constants.Scale + constants.Translate, 0.0, 1.0);
}
