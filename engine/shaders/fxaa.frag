#version 450
#extension GL_EXT_samplerless_texture_functions : require

// Anti-aliasing pass: FXAA (fast approximate anti-aliasing, T. Lottes, NVIDIA 2009) in its compact form, on the
// tonemapped, sRGB-encoded image. It finds the direction of the local luminance edge from the four diagonal
// neighbours and blends along it; where the neighbourhood has one color the pixel is returned unchanged.
layout(set = 0, binding = 0) uniform texture2D colorTexture;
layout(set = 0, binding = 1) uniform sampler colorSampler;  // bilinear, clamped

layout(push_constant) uniform FxaaConstants
{
    vec2 TexelSize;  // 1 / width, 1 / height
    uint Smooth;     // 0: copy the image as it is (anti-aliasing switched off)
} constants;

layout(location = 0) out vec4 outColor;

const float REDUCE_MIN = 1.0 / 128.0;
const float REDUCE_MUL = 1.0 / 8.0;
const float SPAN_MAX = 8.0;

vec3 fetch(vec2 uv)
{
    return textureLod(sampler2D(colorTexture, colorSampler), uv, 0.0).rgb;
}

void main()
{
    vec2 uv = gl_FragCoord.xy * constants.TexelSize;
    vec3 center = texelFetch(colorTexture, ivec2(gl_FragCoord.xy), 0).rgb;
    if(constants.Smooth == 0u)
    {
        outColor = vec4(center, 1.0);
        return;
    }
    const vec3 lumaWeights = vec3(0.299, 0.587, 0.114);
    float lumaNW = dot(fetch(uv + vec2(-1.0, -1.0) * constants.TexelSize), lumaWeights);
    float lumaNE = dot(fetch(uv + vec2(1.0, -1.0) * constants.TexelSize), lumaWeights);
    float lumaSW = dot(fetch(uv + vec2(-1.0, 1.0) * constants.TexelSize), lumaWeights);
    float lumaSE = dot(fetch(uv + vec2(1.0, 1.0) * constants.TexelSize), lumaWeights);
    float lumaM = dot(center, lumaWeights);
    float lumaMin = min(lumaM, min(min(lumaNW, lumaNE), min(lumaSW, lumaSE)));
    float lumaMax = max(lumaM, max(max(lumaNW, lumaNE), max(lumaSW, lumaSE)));
    if(lumaMax - lumaMin == 0.0)
    {
        // No contrast: nothing to smooth, and the pixel keeps its exact value.
        outColor = vec4(center, 1.0);
        return;
    }

    vec2 direction = vec2(-((lumaNW + lumaNE) - (lumaSW + lumaSE)), (lumaNW + lumaSW) - (lumaNE + lumaSE));
    float reduce = max((lumaNW + lumaNE + lumaSW + lumaSE) * (0.25 * REDUCE_MUL), REDUCE_MIN);
    float scale = 1.0 / (min(abs(direction.x), abs(direction.y)) + reduce);
    direction = clamp(direction * scale, vec2(-SPAN_MAX), vec2(SPAN_MAX)) * constants.TexelSize;

    vec3 narrow = 0.5 * (fetch(uv + direction * (1.0 / 3.0 - 0.5)) + fetch(uv + direction * (2.0 / 3.0 - 0.5)));
    vec3 wide = narrow * 0.5 + 0.25 * (fetch(uv + direction * -0.5) + fetch(uv + direction * 0.5));
    float lumaWide = dot(wide, lumaWeights);
    outColor = vec4((lumaWide < lumaMin || lumaWide > lumaMax) ? narrow : wide, 1.0);
}
