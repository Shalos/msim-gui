#version 450
#extension GL_EXT_samplerless_texture_functions : require

// The outline of a selection: the pixels within Radius of the border between highlighted and other pixels of the
// picking buffer get the outline's color; all others keep the picture.
layout(set = 0, binding = 0) uniform utexture2D entityIds;  // x: entity + 1; y: bit 0 highlighted

layout(push_constant) uniform OutlineConstants
{
    vec4 Color;
    int Radius;
} constants;

layout(location = 0) out vec4 outColor;

void main()
{
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    ivec2 last = textureSize(entityIds, 0) - ivec2(1);
    bool own = (texelFetch(entityIds, pixel, 0).y & 1u) != 0u;
    bool edge = false;
    for(int y = -constants.Radius; y <= constants.Radius && !edge; ++y)
    {
        for(int x = -constants.Radius; x <= constants.Radius; ++x)
        {
            bool other = (texelFetch(entityIds, clamp(pixel + ivec2(x, y), ivec2(0), last), 0).y & 1u) != 0u;
            if(other != own)
            {
                edge = true;
                break;
            }
        }
    }
    if(!edge)
    {
        discard;
    }
    outColor = constants.Color;
}
