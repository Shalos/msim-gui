// Shared by the shaders that precompute image-based lighting (iblcube.frag, iblirradiance.frag,
// iblprefilter.frag, iblbrdf.frag) and by sky.frag. The CPU reference of these formulas is
// engine/src/render/shadingmath.cpp (environmentUv, hammersley, importanceSampleGgx, integrateEnvironmentBrdf):
// change both or neither.

const float PI = 3.14159265358979323846;
// Most samples of one texel's integral, whatever the settings say.
#define MAX_IBL_SAMPLES 4096u

// The direction of a texel of a cube map face: `position` is the pixel coordinate (gl_FragCoord.xy), `size` the
// face's width. Faces in the order +X, -X, +Y, -Y, +Z, -Z, with the cube map convention of Vulkan.
vec3 cubeDirection(uint face, vec2 position, float size)
{
    vec2 st = position / size * 2.0 - 1.0;
    switch(face)
    {
    case 0u:
        return normalize(vec3(1.0, -st.y, -st.x));
    case 1u:
        return normalize(vec3(-1.0, -st.y, st.x));
    case 2u:
        return normalize(vec3(st.x, 1.0, st.y));
    case 3u:
        return normalize(vec3(st.x, -1.0, -st.y));
    case 4u:
        return normalize(vec3(st.x, -st.y, 1.0));
    default:
        return normalize(vec3(-st.x, -st.y, -1.0));
    }
}

// Where a direction lies in an equirectangular panorama: u over the turn about +Y from the picture's center at
// +X towards +Z, v from straight up (0) to straight down (1).
vec2 environmentUv(vec3 direction)
{
    return vec2(atan(direction.z, direction.x) / (2.0 * PI) + 0.5, acos(clamp(direction.y, -1.0, 1.0)) / PI);
}

// Point i of the n-point Hammersley set.
vec2 hammersley(uint i, uint n)
{
    uint bits = i;
    bits = (bits << 16u) | (bits >> 16u);
    bits = ((bits & 0x55555555u) << 1u) | ((bits & 0xaaaaaaaau) >> 1u);
    bits = ((bits & 0x33333333u) << 2u) | ((bits & 0xccccccccu) >> 2u);
    bits = ((bits & 0x0f0f0f0fu) << 4u) | ((bits & 0xf0f0f0f0u) >> 4u);
    bits = ((bits & 0x00ff00ffu) << 8u) | ((bits & 0xff00ff00u) >> 8u);
    return vec2(float(i) / float(n), float(bits) * 2.3283064365386963e-10);
}

// A half vector around +Z distributed like D(h) (n.h) for GGX.
vec3 importanceSampleGgx(vec2 xi, float alpha)
{
    float phi = 2.0 * PI * xi.x;
    float cosTheta = sqrt((1.0 - xi.y) / (1.0 + (alpha * alpha - 1.0) * xi.y));
    float sinTheta = sqrt(max(0.0, 1.0 - cosTheta * cosTheta));
    return vec3(sinTheta * cos(phi), sinTheta * sin(phi), cosTheta);
}

// Two unit vectors that make a right-handed frame with the unit vector n.
void tangentFrame(vec3 n, out vec3 t, out vec3 b)
{
    vec3 up = abs(n.y) < 0.999 ? vec3(0.0, 1.0, 0.0) : vec3(1.0, 0.0, 0.0);
    t = normalize(cross(up, n));
    b = cross(n, t);
}

// The mip level of a cube map of `size` texels per face edge whose texels cover the solid angle one of `count`
// samples of density `pdf` stands for (filtered importance sampling, GPU Gems 3, chapter 20): few samples then
// read the whole environment without noise, at the price of a blur of about one sample's own width.
float sampleLevel(float pdf, uint count, float size)
{
    float sampleAngle = 1.0 / (float(count) * max(pdf, 1e-6));
    float texelAngle = 4.0 * PI / (6.0 * size * size);
    return max(0.5 * log2(sampleAngle / texelAngle), 0.0);
}
