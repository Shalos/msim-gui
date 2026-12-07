#version 450
#extension GL_GOOGLE_include_directive : require

// Sky pass of a multisampled frame: the environment as the background into the multisampled HDR target. Drawn at
// the far plane (fullscreenfar.vert) and tested against the multisampled depth, so that the samples of a pixel
// that geometry covers keep it: the edge of the geometry against the sky is resolved like any other edge. Shaded
// once per pixel, at its centre, as sky.frag.
#define SKY_SAMPLER_BINDING 0
#define SKY_ENVIRONMENT_BINDING 1
#include "sky.glsl"

layout(location = 0) out vec4 outColor;

void main()
{
    outColor = skyColor(gl_FragCoord.xy, constants.Target.xy);
}
