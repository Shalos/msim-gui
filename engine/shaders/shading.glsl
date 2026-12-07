// The shading formulas of the forward pass. The same formulas in C++ and double precision are the CPU reference
// (engine/src/render/shadingmath.cpp), which the render tests compare pixels with: change both or neither.
// Model: glTF 2.0 metallic-roughness, f = (1 - F) * diffuse / pi + F * D * V with GGX D, height-correlated Smith V
// and Schlick F. N: surface normal, V: to the eye, L: to the light, all unit vectors.

const float PI = 3.14159265358979323846;
const float MIN_ROUGHNESS = 0.045;
const float MIN_NOV = 1e-4;
const float DIELECTRIC_F0 = 0.04;

float distributionGgx(float noH, float alpha)
{
    float a2 = alpha * alpha;
    float d = noH * noH * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}

float visibilitySmithGgx(float noV, float noL, float alpha)
{
    float a2 = alpha * alpha;
    float lambdaV = noL * sqrt(noV * noV * (1.0 - a2) + a2);
    float lambdaL = noV * sqrt(noL * noL * (1.0 - a2) + a2);
    return 0.5 / (lambdaV + lambdaL);
}

vec3 fresnelSchlick(vec3 f0, float voH)
{
    float f = pow(1.0 - clamp(voH, 0.0, 1.0), 5.0);
    return f0 + (vec3(1.0) - f0) * f;
}

// The BRDF without the cosine factor, for noL > 0 and dot(n, v) > 0.
vec3 evaluateBrdf(vec3 baseColor, float metallic, float roughness, vec3 n, vec3 v, vec3 l)
{
    float noL = dot(n, l);
    float noV = max(dot(n, v), MIN_NOV);
    vec3 h = normalize(v + l);
    float noH = clamp(dot(n, h), 0.0, 1.0);
    float voH = clamp(dot(v, h), 0.0, 1.0);
    float clamped = clamp(roughness, MIN_ROUGHNESS, 1.0);
    float alpha = clamped * clamped;
    vec3 f0 = mix(vec3(DIELECTRIC_F0), baseColor, metallic);
    vec3 diffuse = baseColor * (1.0 - metallic);
    vec3 f = fresnelSchlick(f0, voH);
    return (vec3(1.0) - f) * diffuse / PI + f * (distributionGgx(noH, alpha) * visibilitySmithGgx(noV, noL, alpha));
}

float rangeAttenuation(float distance, float range)
{
    if(range <= 0.0)
    {
        return 1.0;
    }
    float ratio = distance / range;
    float ratio2 = ratio * ratio;
    return clamp(1.0 - ratio2 * ratio2, 0.0, 1.0);
}

// scale = 1 / max(0.001, cos(inner) - cos(outer)), offset = -cos(outer) * scale, computed on the CPU per light.
float spotAttenuation(float cosAngle, float scale, float offset)
{
    float attenuation = clamp(cosAngle * scale + offset, 0.0, 1.0);
    return attenuation * attenuation;
}

// The ambient term of image-based lighting (shadeAmbient of the CPU reference): `irradiance` is the environment's
// irradiance around the normal divided by pi, `prefiltered` the environment filtered with the surface's GGX lobe
// around the reflection direction, `environmentBrdf` the (scale, bias) of the integrated specular albedo.
vec3 shadeAmbient(vec3 baseColor, float metallic, float occlusion, vec3 irradiance, vec3 prefiltered, vec2 environmentBrdf)
{
    vec3 f0 = mix(vec3(DIELECTRIC_F0), baseColor, metallic);
    vec3 diffuse = baseColor * (1.0 - metallic);
    vec3 e = f0 * environmentBrdf.x + vec3(environmentBrdf.y);
    return occlusion * (diffuse * irradiance * (vec3(1.0) - e) + prefiltered * e);
}
