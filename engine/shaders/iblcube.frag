#version 450
#extension GL_GOOGLE_include_directive : require

// Image-based lighting, step 1: one face of one mip level of the environment cube map from the equirectangular
// panorama. The panorama has its own mip chain; level `Level` of it is read so that a texel of the face averages
// the area it covers.
#include "ibl.glsl"

layout(set = 0, binding = 0) uniform texture2D panorama;
layout(set = 0, binding = 1) uniform sampler panoramaSampler;

layout(push_constant) uniform Constants
{
    uint Face;
    float Size;   // width of the face being drawn
    float Level;  // mip level of the panorama to read
} constants;

layout(location = 0) out vec4 outColor;

void main()
{
    vec3 direction = cubeDirection(constants.Face, gl_FragCoord.xy, constants.Size);
    outColor = vec4(textureLod(sampler2D(panorama, panoramaSampler), environmentUv(direction), constants.Level).rgb, 1.0);
}
