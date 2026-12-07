#version 450

// Overlay color: as given (sRGB-encoded, like the output it is blended into).
layout(location = 0) in vec4 inColor;
layout(location = 1) flat in uvec2 inPick;

layout(location = 0) out vec4 outColor;

void main()
{
    outColor = inColor;
}
