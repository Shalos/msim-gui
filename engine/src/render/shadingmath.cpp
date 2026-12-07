#include "shadingmath.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "mse/asset/imagedata.h"

namespace mse
{
    namespace
    {
        constexpr double Pi = std::numbers::pi;
        // Smallest NoV that is shaded: keeps the visibility term finite at grazing view angles.
        constexpr double MinNoV = 1e-4;

        double roughnessToAlpha(double roughness)
        {
            const double clamped = std::clamp(roughness, MinRoughness, 1.0);
            return clamped * clamped;
        }
    }

    double distributionGgx(double noH, double alpha)
    {
        const double a2 = alpha * alpha;
        const double d = noH * noH * (a2 - 1.0) + 1.0;
        return a2 / (Pi * d * d);
    }

    double visibilitySmithGgx(double noV, double noL, double alpha)
    {
        const double a2 = alpha * alpha;
        const double lambdaV = noL * std::sqrt(noV * noV * (1.0 - a2) + a2);
        const double lambdaL = noV * std::sqrt(noL * noL * (1.0 - a2) + a2);
        return 0.5 / (lambdaV + lambdaL);
    }

    glm::dvec3 fresnelSchlick(const glm::dvec3& f0, double voH)
    {
        const double f = std::pow(1.0 - std::clamp(voH, 0.0, 1.0), 5.0);
        return f0 + (glm::dvec3(1.0) - f0) * f;
    }

    glm::dvec3 evaluateBrdf(const SurfaceMaterial& material, const glm::dvec3& n, const glm::dvec3& v, const glm::dvec3& l)
    {
        const double noL = glm::dot(n, l);
        if(noL <= 0.0 || glm::dot(n, v) <= 0.0)
        {
            return glm::dvec3(0.0);
        }
        const double noV = std::max(glm::dot(n, v), MinNoV);
        const glm::dvec3 h = glm::normalize(v + l);
        const double noH = std::clamp(glm::dot(n, h), 0.0, 1.0);
        const double voH = std::clamp(glm::dot(v, h), 0.0, 1.0);
        const double alpha = roughnessToAlpha(material.Roughness);
        const glm::dvec3 f0 = glm::mix(glm::dvec3(DielectricF0), material.BaseColor, material.Metallic);
        const glm::dvec3 diffuse = material.BaseColor * (1.0 - material.Metallic);
        const glm::dvec3 f = fresnelSchlick(f0, voH);
        return (glm::dvec3(1.0) - f) * diffuse / Pi + f * (distributionGgx(noH, alpha) * visibilitySmithGgx(noV, noL, alpha));
    }

    double rangeAttenuation(double distance, double range)
    {
        if(range <= 0.0)
        {
            return 1.0;
        }
        const double ratio = distance / range;
        const double ratio2 = ratio * ratio;
        return std::clamp(1.0 - ratio2 * ratio2, 0.0, 1.0);
    }

    double spotAttenuation(double cosAngle, double innerConeAngle, double outerConeAngle)
    {
        const double cosOuter = std::cos(outerConeAngle);
        const double scale = 1.0 / std::max(0.001, std::cos(innerConeAngle) - cosOuter);
        const double offset = -cosOuter * scale;
        const double attenuation = std::clamp(cosAngle * scale + offset, 0.0, 1.0);
        return attenuation * attenuation;
    }

    bool evaluateLight(const ShadingLight& light, const glm::dvec3& p, glm::dvec3& l, glm::dvec3& irradiance)
    {
        if(light.Type == LightType::DIRECTIONAL)
        {
            l = -light.Direction;
            irradiance = light.Radiance;
            return true;
        }
        const glm::dvec3 toLight = light.Position - p;
        const double distance2 = glm::dot(toLight, toLight);
        if(distance2 <= 0.0)
        {
            return false;
        }
        const double distance = std::sqrt(distance2);
        l = toLight / distance;
        double attenuation = rangeAttenuation(distance, light.Range) / std::max(distance2, 1e-8);
        if(light.Type == LightType::SPOT)
        {
            attenuation *= spotAttenuation(glm::dot(light.Direction, -l), light.InnerConeAngle, light.OuterConeAngle);
        }
        irradiance = light.Radiance * attenuation;
        return attenuation > 0.0;
    }

    glm::dvec3 environmentDirection(double u, double v)
    {
        const double phi = 2.0 * Pi * (u - 0.5);
        const double theta = Pi * v;
        const double sinTheta = std::sin(theta);
        return glm::dvec3(sinTheta * std::cos(phi), std::cos(theta), sinTheta * std::sin(phi));
    }

    glm::dvec2 environmentUv(const glm::dvec3& direction)
    {
        const glm::dvec3 d = glm::normalize(direction);
        return glm::dvec2(std::atan2(d.z, d.x) / (2.0 * Pi) + 0.5, std::acos(std::clamp(d.y, -1.0, 1.0)) / Pi);
    }

    glm::dvec3 rotateEnvironment(const glm::dvec3& direction, double rotation)
    {
        //the inverse of the environment's turn: by -rotation about +Y
        const double c = std::cos(rotation);
        const double s = std::sin(rotation);
        return glm::dvec3(c * direction.x - s * direction.z, direction.y, s * direction.x + c * direction.z);
    }

    glm::dvec2 hammersley(uint32_t i, uint32_t n)
    {
        uint32_t bits = i;
        bits = (bits << 16) | (bits >> 16);
        bits = ((bits & 0x55555555u) << 1) | ((bits & 0xaaaaaaaau) >> 1);
        bits = ((bits & 0x33333333u) << 2) | ((bits & 0xccccccccu) >> 2);
        bits = ((bits & 0x0f0f0f0fu) << 4) | ((bits & 0xf0f0f0f0u) >> 4);
        bits = ((bits & 0x00ff00ffu) << 8) | ((bits & 0xff00ff00u) >> 8);
        //2^-32
        return glm::dvec2(static_cast<double>(i) / static_cast<double>(n), static_cast<double>(bits) * 2.3283064365386963e-10);
    }

    glm::dvec3 importanceSampleGgx(const glm::dvec2& xi, double alpha)
    {
        const double phi = 2.0 * Pi * xi.x;
        const double cosTheta = std::sqrt((1.0 - xi.y) / (1.0 + (alpha * alpha - 1.0) * xi.y));
        const double sinTheta = std::sqrt(std::max(0.0, 1.0 - cosTheta * cosTheta));
        return glm::dvec3(sinTheta * std::cos(phi), sinTheta * std::sin(phi), cosTheta);
    }

    glm::dvec2 integrateEnvironmentBrdf(double noV, double roughness, uint32_t samples)
    {
        const double alpha = roughnessToAlpha(roughness);
        const double clampedNoV = std::clamp(noV, MinNoV, 1.0);
        const glm::dvec3 v(std::sqrt(1.0 - clampedNoV * clampedNoV), 0.0, clampedNoV);
        double scale = 0.0;
        double bias = 0.0;
        for(uint32_t i = 0; i < samples; ++i)
        {
            const glm::dvec3 h = importanceSampleGgx(hammersley(i, samples), alpha);
            const double voH = glm::dot(v, h);
            const glm::dvec3 l = 2.0 * voH * h - v;
            if(l.z <= 0.0 || voH <= 0.0)
            {
                continue;
            }
            //f cos / pdf with pdf = D NoH / (4 VoH): F V 4 VoH NoL / NoH; the two parts of Schlick's F apart
            const double weight = visibilitySmithGgx(clampedNoV, l.z, alpha) * 4.0 * voH * l.z / h.z;
            const double fresnel = std::pow(1.0 - voH, 5.0);
            scale += (1.0 - fresnel) * weight;
            bias += fresnel * weight;
        }
        return samples != 0 ? glm::dvec2(scale, bias) / static_cast<double>(samples) : glm::dvec2(0.0);
    }

    EnvironmentBrdfTable::EnvironmentBrdfTable(uint32_t size, uint32_t samples)
        : mSize(std::max<uint32_t>(size, 1)), mTexels(static_cast<uint64_t>(mSize) * mSize)
    {
        for(uint32_t y = 0; y < mSize; ++y)
        {
            for(uint32_t x = 0; x < mSize; ++x)
            {
                mTexels[static_cast<uint64_t>(y) * mSize + x] = integrateEnvironmentBrdf((x + 0.5) / mSize, (y + 0.5) / mSize, samples);
            }
        }
    }

    uint32_t EnvironmentBrdfTable::GetSize() const
    {
        return mSize;
    }

    glm::dvec2 EnvironmentBrdfTable::GetTexel(uint32_t x, uint32_t y) const
    {
        return mTexels[static_cast<uint64_t>(std::min(y, mSize - 1)) * mSize + std::min(x, mSize - 1)];
    }

    glm::dvec2 EnvironmentBrdfTable::Lookup(double noV, double roughness) const
    {
        //bilinear between texel centers, clamped at the edges
        const double x = std::clamp(noV * mSize - 0.5, 0.0, static_cast<double>(mSize - 1));
        const double y = std::clamp(roughness * mSize - 0.5, 0.0, static_cast<double>(mSize - 1));
        const uint32_t x0 = static_cast<uint32_t>(x);
        const uint32_t y0 = static_cast<uint32_t>(y);
        const double fx = x - x0;
        const double fy = y - y0;
        const glm::dvec2 top = glm::mix(GetTexel(x0, y0), GetTexel(x0 + 1, y0), fx);
        const glm::dvec2 bottom = glm::mix(GetTexel(x0, y0 + 1), GetTexel(x0 + 1, y0 + 1), fx);
        return glm::mix(top, bottom, fy);
    }

    glm::dvec3 shadeAmbient(const SurfaceMaterial& material, const AmbientLight& ambient)
    {
        const glm::dvec3 f0 = glm::mix(glm::dvec3(DielectricF0), material.BaseColor, material.Metallic);
        const glm::dvec3 diffuse = material.BaseColor * (1.0 - material.Metallic);
        const glm::dvec3 e = f0 * ambient.EnvironmentBrdf.x + glm::dvec3(ambient.EnvironmentBrdf.y);
        return material.Occlusion * (diffuse * ambient.Irradiance * (glm::dvec3(1.0) - e) + ambient.Prefiltered * e);
    }

    double penumbraRadiusDirectional(double receiverDepth, double blockerDepth, double tanSourceAngle)
    {
        return std::max(0.0, receiverDepth - blockerDepth) * tanSourceAngle;
    }

    double penumbraRadiusSpot(double receiverDepth, double blockerDepth, double sourceRadius)
    {
        if(blockerDepth <= 0.0 || receiverDepth <= blockerDepth)
        {
            return 0.0;
        }
        return sourceRadius * (receiverDepth - blockerDepth) / blockerDepth;
    }

    double discCoverage(double t)
    {
        const double clamped = std::clamp(t, -1.0, 1.0);
        return 0.5 + (clamped * std::sqrt(1.0 - clamped * clamped) + std::asin(clamped)) / Pi;
    }

    double occlusionSliceIntegral(double h1, double h2, double gamma)
    {
        const double cosGamma = std::cos(gamma);
        const double sinGamma = std::sin(gamma);
        return 0.25 * (-std::cos(2.0 * h1 - gamma) + cosGamma + 2.0 * h1 * sinGamma) + 0.25 * (-std::cos(2.0 * h2 - gamma) + cosGamma + 2.0 * h2 * sinGamma);
    }

    glm::dvec3 shadeSurface(const SurfaceMaterial& material, const glm::dvec3& p, const glm::dvec3& n, const glm::dvec3& v, std::span<const ShadingLight> lights, const AmbientLight& ambient)
    {
        glm::dvec3 color = material.Emissive + shadeAmbient(material, ambient);
        for(const ShadingLight& light : lights)
        {
            glm::dvec3 l(0.0);
            glm::dvec3 irradiance(0.0);
            if(!evaluateLight(light, p, l, irradiance))
            {
                continue;
            }
            const double noL = glm::dot(n, l);
            if(noL > 0.0)
            {
                color += evaluateBrdf(material, n, v, l) * irradiance * noL;
            }
        }
        return color;
    }

    glm::dvec3 tonemapAces(const glm::dvec3& color)
    {
        //sRGB -> ACES AP1 with the RRT saturation (rows of Hill's ACESInputMat)
        const glm::dvec3 in(
            0.59719 * color.r + 0.35458 * color.g + 0.04823 * color.b,
            0.07600 * color.r + 0.90834 * color.g + 0.01566 * color.b,
            0.02840 * color.r + 0.13383 * color.g + 0.83777 * color.b);
        //RRT and ODT fit
        const glm::dvec3 a = in * (in + 0.0245786) - 0.000090537;
        const glm::dvec3 b = in * (0.983729 * in + 0.4329510) + 0.238081;
        const glm::dvec3 fit = a / b;
        //back to sRGB (rows of ACESOutputMat)
        const glm::dvec3 out(
            1.60475 * fit.r - 0.53108 * fit.g - 0.07367 * fit.b,
            -0.10208 * fit.r + 1.10813 * fit.g - 0.00605 * fit.b,
            -0.00327 * fit.r - 0.07276 * fit.g + 1.07602 * fit.b);
        return glm::clamp(out, 0.0, 1.0);
    }

    glm::dvec3 tonemapAgx(const glm::dvec3& color)
    {
        const double minEv = -12.47393;
        const double maxEv = 4.026069;
        //the AgX inset matrix (rows)
        glm::dvec3 value(
            0.842479062253094 * color.r + 0.0784335999999992 * color.g + 0.0792237451477643 * color.b,
            0.0423282422610123 * color.r + 0.878468636469772 * color.g + 0.0791661274605434 * color.b,
            0.0423756549057051 * color.r + 0.0784336 * color.g + 0.879142973793104 * color.b);
        for(int32_t c = 0; c < 3; ++c)
        {
            //log2 encoding
            const double encoded = (std::clamp(std::log2(std::max(value[c], 1e-10)), minEv, maxEv) - minEv) / (maxEv - minEv);
            //the default contrast curve, 6th-order polynomial approximation
            const double x2 = encoded * encoded;
            const double x4 = x2 * x2;
            value[c] = 15.5 * x4 * x2 - 40.14 * x4 * encoded + 31.96 * x4 - 6.868 * x2 * encoded + 0.4298 * x2 + 0.1191 * encoded - 0.00232;
        }
        //the outset matrix (rows)
        const glm::dvec3 out(
            1.19687900512017 * value.r - 0.0980208811401368 * value.g - 0.0990297440797205 * value.b,
            -0.0528968517574562 * value.r + 1.15190312990417 * value.g - 0.0989611768448433 * value.b,
            -0.0529716355144438 * value.r - 0.0980434501171241 * value.g + 1.15107367264116 * value.b);
        //the curve's output is encoded for a 2.2 display; undo that, the pass encodes for sRGB afterwards
        return glm::pow(glm::clamp(out, 0.0, 1.0), glm::dvec3(2.2));
    }

    glm::dvec3 tonemapToDisplay(const glm::dvec3& color, double exposure, Tonemapper tonemapper)
    {
        const glm::dvec3 exposed = glm::max(color, glm::dvec3(0.0)) * std::exp2(exposure);
        const glm::dvec3 mapped = tonemapper == Tonemapper::AGX ? tonemapAgx(exposed) : tonemapAces(exposed);
        return glm::dvec3(linearToSrgb(mapped.r), linearToSrgb(mapped.g), linearToSrgb(mapped.b));
    }
}
