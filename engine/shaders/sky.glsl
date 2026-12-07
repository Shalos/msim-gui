// The sky's radiance at a pixel, shared by the sky pass (sky.frag) and its multisampled variant (skyms.frag). The
// including shader defines SKY_SAMPLER_BINDING and SKY_ENVIRONMENT_BINDING (its other bindings come first).
#include "ibl.glsl"

layout(set = 0, binding = SKY_SAMPLER_BINDING) uniform sampler environmentSampler;
layout(set = 0, binding = SKY_ENVIRONMENT_BINDING) uniform textureCube environment;

layout(push_constant) uniform Constants
{
    mat4 ClipToDirection;  // inverse of projection * (view without its translation)
    vec4 Factor;           // rgb: factor on the environment's radiance
    vec4 Rotation;         // x, y: cosine and sine of the environment's rotation; z: 1 for an orthographic view
    vec4 ViewDirection;    // xyz: what an orthographic view looks along
    vec4 Target;           // xy: width and height of the target in pixels
} constants;

// The environment in the direction of the pixel at `fragCoord` of a target of `size` pixels.
vec4 skyColor(vec2 fragCoord, vec2 size)
{
    vec3 direction = constants.ViewDirection.xyz;
    if(constants.Rotation.z < 0.5)
    {
        vec2 ndc = vec2(fragCoord.x / size.x * 2.0 - 1.0, 1.0 - fragCoord.y / size.y * 2.0);
        vec4 far = constants.ClipToDirection * vec4(ndc, 1.0, 1.0);
        direction = normalize(far.xyz / far.w);
    }
    float c = constants.Rotation.x;
    float s = constants.Rotation.y;
    vec3 turned = vec3(c * direction.x - s * direction.z, direction.y, s * direction.x + c * direction.z);
    return vec4(constants.Factor.rgb * textureLod(samplerCube(environment, environmentSampler), turned, 0.0).rgb, 1.0);
}
