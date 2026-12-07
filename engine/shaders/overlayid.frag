#version 450

// The overlay into the picking buffer: the triangles that belong to an entity (x: entity + 1; y: highlight bit).
layout(location = 0) in vec4 inColor;
layout(location = 1) flat in uvec2 inPick;

layout(location = 0) out uvec2 outId;

void main()
{
    if(inPick.x == 0u)
    {
        discard;
    }
    outId = inPick;
}
