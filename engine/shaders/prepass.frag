#version 450
#extension GL_GOOGLE_include_directive : require

// Depth and normal pre-pass: writes depth (through the depth attachment) and the view-space normal of the nearest
// opaque surface. Masked materials are cut here as in the forward pass.
// The normal is that of the triangle, not the interpolated vertex normal: what reads it (ambient occlusion) relates
// it to positions rebuilt from the depth target, which lie on the triangles; an interpolated normal would see the
// triangle's own surface above its horizon on every coarse curved mesh.
#include "scene.glsl"

layout(location = 0) in vec3 inWorldPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUv;
layout(location = 4) in vec4 inColor;
layout(location = 5) flat in uint inDraw;

layout(set = 1, binding = 0) uniform texture2D baseColorTexture;
layout(set = 1, binding = 5) uniform sampler baseColorSampler;

layout(location = 0) out vec4 outNormal;

void main()
{
    DrawData draw = draws[inDraw];
    if((draw.Flags.x & DRAW_ALPHA_MASK) != 0u)
    {
        float alpha = draw.BaseColor.a * inColor.a * texture(sampler2D(baseColorTexture, baseColorSampler), inUv).a;
        if(alpha < draw.Parameters.w)
        {
            discard;
        }
    }
    vec3 n = normalize(inNormal);
    if(!gl_FrontFacing)
    {
        n = -n;
    }
    vec3 face = cross(dFdx(inWorldPosition), dFdy(inWorldPosition));
    float faceLength = length(face);
    if(faceLength > 0.0)
    {
        // on the side of the interpolated normal
        n = dot(face, n) < 0.0 ? -face / faceLength : face / faceLength;
    }
    outNormal = vec4(normalize(mat3(frame.View) * n), 1.0);
}
