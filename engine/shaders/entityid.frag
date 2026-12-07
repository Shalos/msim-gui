#version 450
#extension GL_GOOGLE_include_directive : require

// The picking buffer of an editor: which entity shows at a pixel. x: the entity + 1 (0 is "nothing", the target's
// clear value); y: the draw's highlight bit, for the outline of a selection.
#include "scene.glsl"

layout(location = 5) flat in uint inDraw;

layout(location = 0) out uvec2 outId;

void main()
{
    DrawData draw = draws[inDraw];
    outId = uvec2(draw.Flags.y + 1u, draw.Flags.z);
}
