#include "gpucache.h"

#include <map>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        nvrhi::SamplerAddressMode toAddressMode(TextureWrap wrap)
        {
            switch(wrap)
            {
            case TextureWrap::CLAMP:
                return nvrhi::SamplerAddressMode::Clamp;
            case TextureWrap::MIRROR:
                return nvrhi::SamplerAddressMode::Mirror;
            default:
                return nvrhi::SamplerAddressMode::Wrap;
            }
        }

        // The sampler states there are: 2 * 2 * 2 * 2 * 3 * 3 = 144 at most.
        uint32_t samplerKey(const SamplerState& state)
        {
            return static_cast<uint32_t>(state.Mag) | (static_cast<uint32_t>(state.Min) << 1) | (static_cast<uint32_t>(state.Mipmaps) << 2) | (static_cast<uint32_t>(state.Mip) << 3) | (static_cast<uint32_t>(state.WrapU) << 4)
                   | (static_cast<uint32_t>(state.WrapV) << 6);
        }
    }

    struct GpuCache::Impl
    {
        struct MeshEntry
        {
            // Keeps the model, and with it the address that is the key, alive.
            std::shared_ptr<const ModelAsset> Model;
            GpuMesh Mesh;
            uint64_t Bytes = 0;
            uint64_t LastUse = 0;
        };

        struct TextureEntry
        {
            std::shared_ptr<const ImageData> Image;
            nvrhi::TextureHandle Texture;
            uint64_t Bytes = 0;
            uint64_t LastUse = 0;
        };

        struct BindingEntry
        {
            nvrhi::BindingSetHandle Set;
            uint64_t LastUse = 0;
        };

        using BindingKey = std::tuple<std::array<nvrhi::ITexture*, MaterialTextureCount>, std::array<nvrhi::ISampler*, MaterialTextureCount>>;

        nvrhi::IDevice* Device = nullptr;
        uint64_t Frame = 0;
        uint64_t Uploads = 0;
        std::unordered_map<const ModelAsset*, MeshEntry> Meshes;
        // Key: the image and whether it is color data.
        std::map<std::pair<const ImageData*, bool>, TextureEntry> Textures;
        std::unordered_map<uint32_t, nvrhi::SamplerHandle> Samplers;
        std::map<BindingKey, BindingEntry> Bindings;
        nvrhi::TextureHandle White;
        nvrhi::BindingLayoutHandle MaterialLayout;
    };

    GpuCache::GpuCache(nvrhi::IDevice* device)
        : mImpl(std::make_unique<Impl>())
    {
        mImpl->Device = device;
    }

    GpuCache::~GpuCache() = default;

    void GpuCache::BeginFrame()
    {
        ++mImpl->Frame;
        const uint64_t frame = mImpl->Frame;
        // Binding sets first: they hold the textures.
        std::erase_if(mImpl->Bindings, [frame](const auto& item)
                      {
                          return frame - item.second.LastUse > MaxIdleFrames;
                      });
        std::erase_if(mImpl->Textures, [frame](const auto& item)
                      {
                          return frame - item.second.LastUse > MaxIdleFrames;
                      });
        std::erase_if(mImpl->Meshes, [frame](const auto& item)
                      {
                          return frame - item.second.LastUse > MaxIdleFrames;
                      });
    }

    const GpuMesh* GpuCache::GetMesh(nvrhi::ICommandList* commandList, const std::shared_ptr<const ModelAsset>& model)
    {
        if(model == nullptr || commandList == nullptr)
        {
            return nullptr;
        }
        const auto found = mImpl->Meshes.find(model.get());
        if(found != mImpl->Meshes.end())
        {
            found->second.LastUse = mImpl->Frame;
            return &found->second.Mesh;
        }
        const MeshData& geometry = model->Geometry;
        if(geometry.Vertices.empty() || geometry.Indices.empty())
        {
            return nullptr;
        }
        const uint64_t vertexBytes = geometry.Vertices.size() * sizeof(Vertex);
        const uint64_t indexBytes = geometry.Indices.size() * sizeof(uint32_t);

        nvrhi::BufferDesc vertexDesc;
        vertexDesc.byteSize = vertexBytes;
        vertexDesc.isVertexBuffer = true;
        vertexDesc.debugName = "vertices of " + model->Source;
        vertexDesc.initialState = nvrhi::ResourceStates::VertexBuffer;
        vertexDesc.keepInitialState = true;
        nvrhi::BufferDesc indexDesc;
        indexDesc.byteSize = indexBytes;
        indexDesc.isIndexBuffer = true;
        indexDesc.debugName = "indices of " + model->Source;
        indexDesc.initialState = nvrhi::ResourceStates::IndexBuffer;
        indexDesc.keepInitialState = true;

        Impl::MeshEntry entry;
        entry.Mesh.VertexBuffer = mImpl->Device->createBuffer(vertexDesc);
        entry.Mesh.IndexBuffer = mImpl->Device->createBuffer(indexDesc);
        if(entry.Mesh.VertexBuffer == nullptr || entry.Mesh.IndexBuffer == nullptr)
        {
            logError("render", "cannot create the buffers of {} ({} vertices, {} indices)", model->Source, geometry.Vertices.size(), geometry.Indices.size());
            return nullptr;
        }
        commandList->writeBuffer(entry.Mesh.VertexBuffer, geometry.Vertices.data(), vertexBytes);
        commandList->writeBuffer(entry.Mesh.IndexBuffer, geometry.Indices.data(), indexBytes);
        entry.Model = model;
        entry.Bytes = vertexBytes + indexBytes;
        entry.LastUse = mImpl->Frame;
        ++mImpl->Uploads;
        return &mImpl->Meshes.emplace(model.get(), std::move(entry)).first->second.Mesh;
    }

    nvrhi::ITexture* GpuCache::GetTexture(nvrhi::ICommandList* commandList, const std::shared_ptr<const ImageData>& image, bool srgb)
    {
        if(image == nullptr || commandList == nullptr)
        {
            return nullptr;
        }
        const std::pair<const ImageData*, bool> key(image.get(), srgb);
        const auto found = mImpl->Textures.find(key);
        if(found != mImpl->Textures.end())
        {
            found->second.LastUse = mImpl->Frame;
            return found->second.Texture;
        }
        const std::vector<ImageData> mips = buildMipChain(*image, srgb);
        if(mips.empty())
        {
            logError("render", "a texture image of {}x{} cannot be used", image->Width, image->Height);
            return nullptr;
        }
        nvrhi::TextureDesc desc;
        desc.width = image->Width;
        desc.height = image->Height;
        desc.mipLevels = static_cast<uint32_t>(mips.size());
        desc.format = srgb ? nvrhi::Format::SRGBA8_UNORM : nvrhi::Format::RGBA8_UNORM;
        desc.debugName = srgb ? "color texture" : "data texture";
        desc.isShaderResource = true;
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        Impl::TextureEntry entry;
        entry.Texture = mImpl->Device->createTexture(desc);
        if(entry.Texture == nullptr)
        {
            logError("render", "cannot create a {}x{} texture", image->Width, image->Height);
            return nullptr;
        }
        for(uint32_t level = 0; level < mips.size(); ++level)
        {
            commandList->writeTexture(entry.Texture, 0, level, mips[level].Pixels.data(), static_cast<uint64_t>(mips[level].Width) * 4);
            entry.Bytes += mips[level].GetByteSize();
        }
        entry.Image = image;
        entry.LastUse = mImpl->Frame;
        ++mImpl->Uploads;
        return mImpl->Textures.emplace(key, std::move(entry)).first->second.Texture;
    }

    nvrhi::ISampler* GpuCache::GetSampler(const SamplerState& state)
    {
        const uint32_t key = samplerKey(state);
        const auto found = mImpl->Samplers.find(key);
        if(found != mImpl->Samplers.end())
        {
            return found->second;
        }
        nvrhi::SamplerDesc desc;
        desc.magFilter = state.Mag == TextureFilter::LINEAR;
        desc.minFilter = state.Min == TextureFilter::LINEAR;
        desc.mipFilter = state.Mipmaps && state.Mip == TextureFilter::LINEAR;
        desc.addressU = toAddressMode(state.WrapU);
        desc.addressV = toAddressMode(state.WrapV);
        desc.addressW = nvrhi::SamplerAddressMode::Clamp;
        if(!state.Mipmaps)
        {
            // Without mips only level 0 is sampled: a large negative bias pins the level there.
            desc.mipBias = -16.0f;
        }
        nvrhi::SamplerHandle sampler = mImpl->Device->createSampler(desc);
        if(sampler == nullptr)
        {
            logError("render", "cannot create a sampler");
            return nullptr;
        }
        return mImpl->Samplers.emplace(key, std::move(sampler)).first->second;
    }

    nvrhi::ITexture* GpuCache::GetWhiteTexture(nvrhi::ICommandList* commandList)
    {
        if(mImpl->White == nullptr && commandList != nullptr)
        {
            nvrhi::TextureDesc desc;
            desc.width = 1;
            desc.height = 1;
            desc.format = nvrhi::Format::RGBA8_UNORM;
            desc.debugName = "white texture";
            desc.isShaderResource = true;
            desc.initialState = nvrhi::ResourceStates::ShaderResource;
            desc.keepInitialState = true;
            mImpl->White = mImpl->Device->createTexture(desc);
            if(mImpl->White != nullptr)
            {
                const uint8_t white[4] = {255, 255, 255, 255};
                commandList->writeTexture(mImpl->White, 0, 0, white, 4);
            }
        }
        return mImpl->White;
    }

    nvrhi::IBindingLayout* GpuCache::GetMaterialLayout()
    {
        if(mImpl->MaterialLayout == nullptr)
        {
            nvrhi::BindingLayoutDesc desc;
            desc.visibility = nvrhi::ShaderType::Pixel;
            // Descriptor set 1 of the scene shaders (set 0 is the frame's).
            desc.setRegisterSpaceAndDescriptorSet(1);
            desc.bindingOffsets.shaderResource = 0;
            desc.bindingOffsets.sampler = 0;
            desc.bindingOffsets.constantBuffer = 0;
            desc.bindingOffsets.unorderedAccess = 0;
            for(uint32_t i = 0; i < MaterialTextureCount; ++i)
            {
                desc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(i));
            }
            for(uint32_t i = 0; i < MaterialTextureCount; ++i)
            {
                desc.addItem(nvrhi::BindingLayoutItem::Sampler(MaterialTextureCount + i));
            }
            mImpl->MaterialLayout = mImpl->Device->createBindingLayout(desc);
        }
        return mImpl->MaterialLayout;
    }

    nvrhi::IBindingSet* GpuCache::GetMaterialBindings(const MaterialTextures& textures)
    {
        const Impl::BindingKey key(textures.Textures, textures.Samplers);
        const auto found = mImpl->Bindings.find(key);
        if(found != mImpl->Bindings.end())
        {
            found->second.LastUse = mImpl->Frame;
            return found->second.Set;
        }
        nvrhi::IBindingLayout* layout = GetMaterialLayout();
        nvrhi::BindingSetDesc desc;
        for(uint32_t i = 0; i < MaterialTextureCount; ++i)
        {
            if(textures.Textures[i] == nullptr || textures.Samplers[i] == nullptr)
            {
                return nullptr;
            }
            desc.addItem(nvrhi::BindingSetItem::Texture_SRV(i, textures.Textures[i]));
        }
        for(uint32_t i = 0; i < MaterialTextureCount; ++i)
        {
            desc.addItem(nvrhi::BindingSetItem::Sampler(MaterialTextureCount + i, textures.Samplers[i]));
        }
        Impl::BindingEntry entry;
        entry.Set = layout != nullptr ? mImpl->Device->createBindingSet(desc, layout) : nullptr;
        if(entry.Set == nullptr)
        {
            logError("render", "cannot create the binding set of a material");
            return nullptr;
        }
        entry.LastUse = mImpl->Frame;
        return mImpl->Bindings.emplace(key, std::move(entry)).first->second.Set;
    }

    uint32_t GpuCache::GetMeshCount() const
    {
        return static_cast<uint32_t>(mImpl->Meshes.size());
    }

    uint32_t GpuCache::GetTextureCount() const
    {
        return static_cast<uint32_t>(mImpl->Textures.size());
    }

    uint32_t GpuCache::GetBindingSetCount() const
    {
        return static_cast<uint32_t>(mImpl->Bindings.size());
    }

    uint64_t GpuCache::GetByteSize() const
    {
        uint64_t bytes = 0;
        for(const auto& [key, entry] : mImpl->Meshes)
        {
            bytes += entry.Bytes;
        }
        for(const auto& [key, entry] : mImpl->Textures)
        {
            bytes += entry.Bytes;
        }
        return bytes;
    }

    uint64_t GpuCache::GetUploadCount() const
    {
        return mImpl->Uploads;
    }
}
