#version 450

// Dear ImGui fragment shader: vertex color times texture.
layout(location = 0) in vec2 inUv;
layout(location = 1) in vec4 inColor;

layout(set = 0, binding = 0) uniform texture2D imageTexture;
layout(set = 0, binding = 1) uniform sampler imageSampler;

layout(location = 0) out vec4 outColor;

void main()
{
    outColor = inColor * texture(sampler2D(imageTexture, imageSampler), inUv);
}
