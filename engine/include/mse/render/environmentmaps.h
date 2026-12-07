#pragma once

#include <cstdint>
#include <memory>

#include <nvrhi/nvrhi.h>

#include "mse/asset/hdrimage.h"
#include "mse/render/shaderlibrary.h"

// Image-based lighting: what the forward pass and the sky pass need of an environment, computed on the device
// from an equirectangular panorama and kept while the environment is in use.
//
//   panorama (RGBA16_FLOAT, mip chain built on the CPU)
//     -> environment cube map with mips                         (iblcube.frag; the sky pass shows level 0)
//     -> irradiance cube map: cosine convolution, divided by pi (iblirradiance.frag)
//     -> prefiltered cube map: one mip level per roughness      (iblprefilter.frag, GGX importance sampling)
//   environment BRDF table (scale, bias over NoV and roughness) (iblbrdf.frag), independent of the environment
//
// The formulas are those of mse/render/shadingmath.h ("Image-based lighting"). The rotation and the intensity of
// an environment are applied where the maps are read, so changing them computes nothing.
namespace mse
{
    // Resolutions and sample counts of the precomputation. The defaults suit a 1k to 4k panorama on any device;
    // tests use small values.
    struct IblSettings
    {
        // Width of a face of the environment cube map; 0: a quarter of the panorama's width (the panorama's own
        // resolution around the horizon), as a power of two between 16 and MaxCubeSize.
        uint32_t CubeSize = 0;
        uint32_t IrradianceSize = 32;
        uint32_t IrradianceSamples = 512;
        uint32_t PrefilterSize = 128;
        uint32_t PrefilterSamples = 96;
        uint32_t BrdfSize = 64;
        // 2048 Hammersley points leave an error of at most 0.006 in the table (4096: 0.0044, 256: 0.016).
        uint32_t BrdfSamples = 2048;

        bool operator==(const IblSettings&) const = default;
    };

    // The maps of one environment. The structure a cache returns is valid until its next GetEnvironment or
    // BeginFrame; the textures live as long as something holds their handles.
    struct EnvironmentMaps
    {
        // The environment itself with a full mip chain; nullptr for the uniform environment (it has no sky).
        nvrhi::TextureHandle Cube;
        nvrhi::TextureHandle Irradiance;
        nvrhi::TextureHandle Prefiltered;
        // Mip levels of Prefiltered: level m holds roughness m / (levels - 1).
        uint32_t PrefilterLevels = 1;
    };

    class EnvironmentCache
    {
        public:
        // Most environments kept at a time (the least recently used goes first), and the frames after which an
        // unused one is released: an editor shows one environment, and switches between a few.
        static constexpr uint32_t MaxEnvironments = 4;
        static constexpr uint64_t MaxIdleFrames = 300;
        static constexpr uint32_t MaxCubeSize = 1024;
        // Largest value of a panorama that is kept: what a half float holds. Brighter texels (the sun of some
        // panoramas) are limited to it.
        static constexpr float MaxRadiance = 65504.0f;

        // Returns nullptr (and logs the reason) if the shaders or the device objects cannot be created.
        static std::unique_ptr<EnvironmentCache> Create(nvrhi::IDevice* device, ShaderLibrary& shaders);
        ~EnvironmentCache();
        EnvironmentCache(const EnvironmentCache&) = delete;
        EnvironmentCache& operator=(const EnvironmentCache&) = delete;

        // Starts a frame: counts it, and releases the environments that have not been asked for in MaxIdleFrames
        // frames.
        void BeginFrame();

        // The maps of a panorama, computed through the command list when the cache does not hold them for these
        // settings (then the list must not be inside a render pass of the caller's: it draws). The cache keeps the
        // image alive while it holds its maps. Returns nullptr (and logs) for an invalid image or if a device
        // object cannot be created.
        const EnvironmentMaps* GetEnvironment(nvrhi::ICommandList* commandList, const std::shared_ptr<const HdrImageData>& image, const IblSettings& settings);
        // The maps of a uniform environment of radiance 1 (one texel per face): what lights a scene without a
        // panorama, scaled by a color where it is read.
        const EnvironmentMaps* GetUniformEnvironment(nvrhi::ICommandList* commandList);
        // The environment BRDF table (RGBA16_FLOAT; red: scale, green: bias), computed when the size or the
        // sample count changed. Returns nullptr on failure.
        nvrhi::ITexture* GetBrdfTable(nvrhi::ICommandList* commandList, const IblSettings& settings);
        // Trilinear, clamped: the sampler for all of the above.
        nvrhi::ISampler* GetSampler() const;

        uint32_t GetEnvironmentCount() const;
        // Number of environments and tables computed since creation, for tests.
        uint64_t GetComputeCount() const;

        private:
        struct Impl;

        EnvironmentCache();

        std::unique_ptr<Impl> mImpl;
    };
}
