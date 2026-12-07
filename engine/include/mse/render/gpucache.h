#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include <nvrhi/nvrhi.h>

#include "mse/asset/modelasset.h"

// Device resources made from assets: vertex and index buffers of a model, textures with their mip chains,
// samplers, and the binding sets that hand a material's textures to the shaders. Everything is made on first use
// and dropped when it has not been used for MaxIdleFrames frames, so what a scene no longer shows does not stay
// on the device.
namespace mse
{
    struct GpuMesh
    {
        nvrhi::BufferHandle VertexBuffer;
        nvrhi::BufferHandle IndexBuffer;
    };

    // The five textures of a material in the order of the shader's bindings, each with its sampler.
    inline constexpr uint32_t MaterialTextureCount = 5;
    enum class MaterialTexture : uint8_t
    {
        BASE_COLOR,
        METALLIC_ROUGHNESS,
        NORMAL,
        OCCLUSION,
        EMISSIVE
    };

    struct MaterialTextures
    {
        std::array<nvrhi::ITexture*, MaterialTextureCount> Textures = {};
        std::array<nvrhi::ISampler*, MaterialTextureCount> Samplers = {};
    };

    class GpuCache
    {
        public:
        // Frames after which an unused mesh, texture or binding set is released: five seconds at 60 frames per
        // second, long enough that switching something off and on again does not upload it again.
        static constexpr uint64_t MaxIdleFrames = 300;

        explicit GpuCache(nvrhi::IDevice* device);
        ~GpuCache();
        GpuCache(const GpuCache&) = delete;
        GpuCache& operator=(const GpuCache&) = delete;

        // Starts a frame: counts it, and releases what has not been used for MaxIdleFrames frames.
        void BeginFrame();

        // The buffers of a model's geometry, uploaded through the command list on first use. The cache keeps the
        // model alive while it holds its buffers. Returns nullptr (and logs) if the buffers cannot be created or
        // the model has no geometry.
        const GpuMesh* GetMesh(nvrhi::ICommandList* commandList, const std::shared_ptr<const ModelAsset>& model);
        // The texture of an image with its full mip chain, uploaded on first use. `srgb`: color data (base
        // color, emissive), stored in an sRGB format so that sampling returns linear values and mips are averaged
        // in linear light; otherwise the values are used as stored. Returns nullptr on failure.
        nvrhi::ITexture* GetTexture(nvrhi::ICommandList* commandList, const std::shared_ptr<const ImageData>& image, bool srgb);
        nvrhi::ISampler* GetSampler(const SamplerState& state);
        // 1x1 textures for a material without a texture: white, which leaves every factor as it is.
        nvrhi::ITexture* GetWhiteTexture(nvrhi::ICommandList* commandList);

        // The binding layout of a material's textures (bindings 0 to 4) and samplers (5 to 9), and the binding
        // set of one combination of them.
        nvrhi::IBindingLayout* GetMaterialLayout();
        nvrhi::IBindingSet* GetMaterialBindings(const MaterialTextures& textures);

        uint32_t GetMeshCount() const;
        uint32_t GetTextureCount() const;
        uint32_t GetBindingSetCount() const;
        // Bytes of vertex, index and texel data on the device (mips included).
        uint64_t GetByteSize() const;
        // Number of meshes and textures uploaded since creation, for tests.
        uint64_t GetUploadCount() const;

        private:
        struct Impl;

        std::unique_ptr<Impl> mImpl;
    };
}
