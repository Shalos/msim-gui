#version 450
#extension GL_EXT_samplerless_texture_functions : require

// Debug views of an intermediate result of the frame, in place of the picture.
//   mode 0: the pre-pass normal (view space) as a color, n * 0.5 + 0.5; black where nothing is drawn
//   mode 1: the ambient occlusion (red channel) as grey
//   mode 2: the depth target: the shadow cascade a pixel's distance along the view falls into, as a color
//           (red, green, blue, yellow from the nearest), grey beyond the last cascade or without cascades, black
//           where nothing is drawn
layout(set = 0, binding = 0) uniform texture2D inputTexture;

layout(push_constant) uniform DebugViewConstants
{
    vec4 Splits;        // distance along the view direction at which each cascade ends
    float DepthA;       // projection[2][2] and projection[3][2]: depth to distance, as in ssao.frag
    float DepthB;
    uint Orthographic;
    uint Mode;
    uint CascadeCount;
} constants;

layout(location = 0) out vec4 outColor;

void main()
{
    vec4 value = texelFetch(inputTexture, ivec2(gl_FragCoord.xy), 0);
    if(constants.Mode == 0u)
    {
        outColor = value.a > 0.0 ? vec4(value.xyz * 0.5 + 0.5, 1.0) : vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    if(constants.Mode == 1u)
    {
        outColor = vec4(vec3(value.r), 1.0);
        return;
    }
    float depth = value.r;
    if(depth >= 1.0)
    {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }
    float distance = constants.Orthographic != 0u ? (constants.DepthB - depth) / constants.DepthA : constants.DepthB / (depth + constants.DepthA);
    const vec3 colors[4] = vec3[4](vec3(0.85, 0.25, 0.2), vec3(0.25, 0.75, 0.3), vec3(0.25, 0.4, 0.9), vec3(0.9, 0.8, 0.2));
    vec3 color = vec3(0.4);
    for(uint i = 0u; i < constants.CascadeCount && i < 4u; ++i)
    {
        if(distance <= constants.Splits[i])
        {
            color = colors[i];
            break;
        }
    }
    outColor = vec4(color, 1.0);
}
