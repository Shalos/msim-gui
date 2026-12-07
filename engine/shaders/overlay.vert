#version 450

// The overlay of an editor (grid, axes, glyphs): triangles that arrive in clip space, with a color and with what a
// pick finds at them.
layout(location = 0) in vec4 inPosition;
layout(location = 1) in vec4 inColor;
layout(location = 2) in uvec2 inPick;

layout(location = 0) out vec4 outColor;
layout(location = 1) flat out uvec2 outPick;

void main()
{
    gl_Position = inPosition;
    outColor = inColor;
    outPick = inPick;
}
