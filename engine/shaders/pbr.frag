#version 450
#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_samplerless_texture_functions : require

// Forward pass: physically based shading of one surface point into the HDR target (linear radiance).
#include "scene.glsl"
#include "shading.glsl"
#include "lighting.glsl"

layout(location = 0) in vec3 inWorldPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUv;
layout(location = 4) in vec4 inColor;
layout(location = 5) flat in uint inDraw;

// The material's textures. Color textures (base color, emissive) have sRGB formats: sampling returns linear values.
layout(set = 1, binding = 0) uniform texture2D baseColorTexture;
layout(set = 1, binding = 1) uniform texture2D metallicRoughnessTexture;
layout(set = 1, binding = 2) uniform texture2D normalTexture;
layout(set = 1, binding = 3) uniform texture2D occlusionTexture;
layout(set = 1, binding = 4) uniform texture2D emissiveTexture;
layout(set = 1, binding = 5) uniform sampler baseColorSampler;
layout(set = 1, binding = 6) uniform sampler metallicRoughnessSampler;
layout(set = 1, binding = 7) uniform sampler normalSampler;
layout(set = 1, binding = 8) uniform sampler occlusionSampler;
layout(set = 1, binding = 9) uniform sampler emissiveSampler;

// Ambient occlusion of the frame (red channel; the pixel is the fragment's), read only when
// FRAME_AMBIENT_OCCLUSION is set.
layout(set = 2, binding = 0) uniform texture2D occlusionTarget;

layout(location = 0) out vec4 outColor;

void main()
{
    DrawData draw = draws[inDraw];
    uint flags = draw.Flags.x;

    vec4 base = draw.BaseColor * inColor * texture(sampler2D(baseColorTexture, baseColorSampler), inUv);
    float alpha = 1.0;
    if((flags & DRAW_ALPHA_MASK) != 0u)
    {
        if(base.a < draw.Parameters.w)
        {
            discard;
        }
    }
    else if((flags & DRAW_ALPHA_BLEND) != 0u)
    {
        alpha = base.a;
    }

    vec3 n = normalize(inNormal);
    // A back face (only drawn for double-sided materials) is shaded with the frame turned over, as glTF asks.
    float facing = gl_FrontFacing ? 1.0 : -1.0;
    n *= facing;
    // The normal of the triangle itself, on the side of the interpolated one: shadows are looked up with it. The
    // interpolated normal of a coarse curved mesh says "lit" on triangles that face away from the light, along
    // the terminator; they are shaded with it and take no shadow (the triangle would shadow itself).
    vec3 geometryNormal = cross(dFdx(inWorldPosition), dFdy(inWorldPosition));
    float geometryLength = length(geometryNormal);
    geometryNormal = geometryLength > 0.0 ? geometryNormal / geometryLength : n;
    if(dot(geometryNormal, n) < 0.0)
    {
        geometryNormal = -geometryNormal;
    }
    if((flags & DRAW_NORMAL_MAP) != 0u)
    {
        vec3 t = inTangent.xyz * facing;
        t = normalize(t - n * dot(n, t));
        vec3 b = cross(n, t) * inTangent.w;
        vec3 mapped = texture(sampler2D(normalTexture, normalSampler), inUv).xyz * 2.0 - 1.0;
        mapped.xy *= draw.Parameters.y;
        n = normalize(t * mapped.x + b * mapped.y + n * mapped.z);
    }

    vec4 metallicRoughness = texture(sampler2D(metallicRoughnessTexture, metallicRoughnessSampler), inUv);
    float metallic = draw.Parameters.x * metallicRoughness.b;
    float roughness = draw.EmissiveRoughness.a * metallicRoughness.g;
    float occlusion = 1.0 + draw.Parameters.z * (texture(sampler2D(occlusionTexture, occlusionSampler), inUv).r - 1.0);
    vec3 emissive = draw.EmissiveRoughness.rgb * texture(sampler2D(emissiveTexture, emissiveSampler), inUv).rgb;

    vec3 v = frame.CameraPosition.w > 0.5 ? normalize(frame.CameraPosition.xyz - inWorldPosition) : -frame.ViewDirection.xyz;

    // Image-based lighting: the environment's irradiance around the normal, the environment filtered for the
    // roughness around the reflection direction, and the integrated specular albedo from the table. Ambient
    // occlusion (the material's and the frame's) darkens this term only; a blended surface takes none from the
    // frame, whose occlusion belongs to the solid surface behind it.
    float ambientNoV = clamp(dot(n, v), MIN_NOV, 1.0);
    float ambientRoughness = clamp(roughness, 0.0, 1.0);
    vec2 environmentBrdf = textureLod(sampler2D(brdfLut, linearClampSampler), vec2(ambientNoV, ambientRoughness), 0.0).rg;
    vec3 irradiance = frame.Environment.rgb * textureLod(samplerCube(irradianceMap, linearClampSampler), rotateEnvironment(n), 0.0).rgb;
    vec3 prefiltered = frame.Environment.rgb * textureLod(samplerCube(prefilteredMap, linearClampSampler), rotateEnvironment(reflect(-v, n)), ambientRoughness * frame.Environment.w).rgb;
    if((frame.Counts.w & FRAME_AMBIENT_OCCLUSION) != 0u && (flags & DRAW_ALPHA_BLEND) == 0u)
    {
        occlusion *= texelFetch(occlusionTarget, ivec2(gl_FragCoord.xy), 0).r;
    }
    vec3 color = emissive + shadeAmbient(base.rgb, metallic, occlusion, irradiance, prefiltered, environmentBrdf);
    if(dot(n, v) > 0.0)
    {
        for(uint i = 0u; i < frame.Counts.x; ++i)
        {
            LightData light = frame.Lights[i];
            uint type = uint(light.PositionType.w);
            vec3 l;
            float attenuation = 1.0;
            if(type == LIGHT_DIRECTIONAL)
            {
                l = -light.DirectionRange.xyz;
            }
            else
            {
                vec3 toLight = light.PositionType.xyz - inWorldPosition;
                float distance2 = dot(toLight, toLight);
                if(distance2 <= 0.0)
                {
                    continue;
                }
                float distance = sqrt(distance2);
                l = toLight / distance;
                attenuation = rangeAttenuation(distance, light.DirectionRange.w) / max(distance2, 1e-8);
                if(type == LIGHT_SPOT)
                {
                    attenuation *= spotAttenuation(dot(light.DirectionRange.xyz, -l), light.Spot.x, light.Spot.y);
                }
            }
            float noL = dot(n, l);
            if(noL > 0.0 && attenuation > 0.0)
            {
                uint shadow = uint(light.Spot.z);
                if(shadow != 0u && dot(geometryNormal, l) > 0.0)
                {
                    attenuation *= type == LIGHT_DIRECTIONAL ? directionalShadow(inWorldPosition, geometryNormal, light.DirectionRange.xyz, light.Spot.w) : spotShadow(shadow - 1u, inWorldPosition, geometryNormal, light.DirectionRange.xyz, light.Spot.w);
                }
                color += evaluateBrdf(base.rgb, metallic, roughness, n, v, l) * light.Radiance.rgb * (attenuation * noL);
            }
        }
    }
    outColor = vec4(color, alpha);
}
