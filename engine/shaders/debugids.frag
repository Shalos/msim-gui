#version 450
#extension GL_EXT_samplerless_texture_functions : require

// Debug view of the picking buffer: a color per entity, black where nothing is; highlighted entities brighter.
layout(set = 0, binding = 0) uniform utexture2D entityIds;

layout(location = 0) out vec4 outColor;

void main()
{
    uvec2 id = texelFetch(entityIds, ivec2(gl_FragCoord.xy), 0).xy;
    if(id.x == 0u)
    {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    // a hash of the entity spreads neighbouring numbers over the colors
    uint h = id.x * 2654435761u;
    vec3 color = vec3(float((h >> 8) & 255u), float((h >> 16) & 255u), float((h >> 24) & 255u)) / 255.0;
    color = 0.25 + 0.6 * color;
    if((id.y & 1u) != 0u)
    {
        color = min(color + 0.15, vec3(1.0));
    }
    outColor = vec4(color, 1.0);
}
