#include "environmentmaps.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/packing.hpp>

#include "mse/core/log.h"
#include "mse/render/renderpasses.h"

namespace mse
{
    namespace
    {
        // Smallest face of the prefiltered map's last level, and the most levels: roughness in steps of a quarter.
        constexpr uint32_t SmallestPrefilterFace = 8;
        constexpr uint32_t MaxPrefilterLevels = 5;

        struct CubeConstants
        {
            uint32_t Face;
            float Size;
            float Level;
        };

        struct IrradianceConstants
        {
            uint32_t Face;
            float Size;
            uint32_t Samples;
            float EnvironmentSize;
        };

        struct PrefilterConstants
        {
            uint32_t Face;
            float Size;
            uint32_t Samples;
            float EnvironmentSize;
            float Roughness;
        };

        struct BrdfConstants
        {
            float Size;
            uint32_t Samples;
        };

        uint32_t floorLog2(uint32_t value)
        {
            uint32_t result = 0;
            while(value > 1)  //ends: value halves
            {
                value >>= 1;
                ++result;
            }
            return result;
        }

        uint32_t clampPowerOfTwo(uint32_t value, uint32_t smallest, uint32_t largest)
        {
            return std::clamp<uint32_t>(1u << floorLog2(std::max<uint32_t>(value, 1)), smallest, largest);
        }

        // RGBA16_FLOAT texels of one mip level of a panorama.
        struct HalfLevel
        {
            uint32_t Width = 0;
            uint32_t Height = 0;
            std::vector<uint16_t> Texels;
        };

        // The mip chain of a panorama as half floats: level 0 with values limited to [0, MaxRadiance] (what is not
        // finite becomes 0), every further level the mean of 2x2 texels (the last column or row of an odd size
        // is used twice).
        std::vector<HalfLevel> buildPanoramaLevels(const HdrImageData& image)
        {
            std::vector<HalfLevel> levels;
            uint32_t width = image.Width;
            uint32_t height = image.Height;
            std::vector<float> current(static_cast<uint64_t>(width) * height * 3);
            for(uint64_t i = 0; i < current.size(); ++i)
            {
                const float value = image.Pixels[i];
                current[i] = std::isfinite(value) ? std::clamp(value, 0.0f, EnvironmentCache::MaxRadiance) : 0.0f;
            }
            while(true)  //ends: the size halves until 1x1
            {
                HalfLevel level;
                level.Width = width;
                level.Height = height;
                level.Texels.resize(static_cast<uint64_t>(width) * height * 4);
                for(uint64_t i = 0; i < static_cast<uint64_t>(width) * height; ++i)
                {
                    level.Texels[i * 4] = glm::packHalf1x16(current[i * 3]);
                    level.Texels[i * 4 + 1] = glm::packHalf1x16(current[i * 3 + 1]);
                    level.Texels[i * 4 + 2] = glm::packHalf1x16(current[i * 3 + 2]);
                    level.Texels[i * 4 + 3] = glm::packHalf1x16(1.0f);
                }
                levels.push_back(std::move(level));
                if(width == 1 && height == 1)
                {
                    break;
                }
                const uint32_t nextWidth = std::max<uint32_t>(width / 2, 1);
                const uint32_t nextHeight = std::max<uint32_t>(height / 2, 1);
                std::vector<float> next(static_cast<uint64_t>(nextWidth) * nextHeight * 3);
                for(uint32_t y = 0; y < nextHeight; ++y)
                {
                    const uint32_t y0 = std::min(y * 2, height - 1);
                    const uint32_t y1 = std::min(y * 2 + 1, height - 1);
                    for(uint32_t x = 0; x < nextWidth; ++x)
                    {
                        const uint32_t x0 = std::min(x * 2, width - 1);
                        const uint32_t x1 = std::min(x * 2 + 1, width - 1);
                        for(uint32_t c = 0; c < 3; ++c)
                        {
                            next[(static_cast<uint64_t>(y) * nextWidth + x) * 3 + c] = 0.25f * (current[(static_cast<uint64_t>(y0) * width + x0) * 3 + c] + current[(static_cast<uint64_t>(y0) * width + x1) * 3 + c] + current[(static_cast<uint64_t>(y1) * width + x0) * 3 + c] + current[(static_cast<uint64_t>(y1) * width + x1) * 3 + c]);
                        }
                    }
                }
                current = std::move(next);
                width = nextWidth;
                height = nextHeight;
            }
            return levels;
        }

        // One fragment shader over a whole target, with its binding layout and its pipeline (every target of the
        // precomputation is RGBA16_FLOAT, so there is one).
        struct Program
        {
            nvrhi::ShaderHandle Fragment;
            nvrhi::BindingLayoutHandle Layout;
            nvrhi::GraphicsPipelineHandle Pipeline;
            uint32_t ConstantBytes = 0;
        };
    }

    struct EnvironmentCache::Impl
    {
        struct Entry
        {
            std::shared_ptr<const HdrImageData> Image;
            IblSettings Settings;
            EnvironmentMaps Maps;
            uint64_t LastUse = 0;
        };

        bool CreateProgram(Program& program, ShaderLibrary& shaders, const char* fragment, uint32_t constantBytes);
        nvrhi::TextureHandle CreateCube(uint32_t size, uint32_t levels, const char* name, bool renderTarget);
        bool Draw(nvrhi::ICommandList* commandList, Program& program, nvrhi::ITexture* target, uint32_t face, uint32_t level, nvrhi::IBindingSet* bindings, const void* constants);
        bool Compute(nvrhi::ICommandList* commandList, Entry& entry);

        nvrhi::IDevice* Device = nullptr;
        nvrhi::ShaderHandle Vertex;
        Program CubeProgram;
        Program IrradianceProgram;
        Program PrefilterProgram;
        Program BrdfProgram;
        nvrhi::SamplerHandle Sampler;
        nvrhi::SamplerHandle PanoramaSampler;
        // At most MaxEnvironments entries.
        std::vector<Entry> Entries;
        EnvironmentMaps Uniform;
        nvrhi::TextureHandle BrdfTable;
        uint32_t BrdfSize = 0;
        uint32_t BrdfSamples = 0;
        uint64_t FrameNumber = 0;
        uint64_t ComputeCount = 0;
    };

    bool EnvironmentCache::Impl::CreateProgram(Program& program, ShaderLibrary& shaders, const char* fragment, uint32_t constantBytes)
    {
        program.Fragment = shaders.GetShader(fragment, nvrhi::ShaderType::Pixel);
        nvrhi::BindingLayoutDesc desc;
        desc.visibility = nvrhi::ShaderType::Pixel;
        desc.bindingOffsets.shaderResource = 0;
        desc.bindingOffsets.sampler = 0;
        desc.bindingOffsets.constantBuffer = 0;
        desc.bindingOffsets.unorderedAccess = 0;
        // Every program has a texture at binding 0 and a sampler at binding 1; the table's shader reads neither
        // (a layout of push constants alone is avoided: it would need a descriptor set without descriptors).
        desc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(0));
        desc.addItem(nvrhi::BindingLayoutItem::Sampler(1));
        desc.addItem(nvrhi::BindingLayoutItem::PushConstants(0, constantBytes));
        program.Layout = Device->createBindingLayout(desc);
        program.ConstantBytes = constantBytes;
        return program.Fragment != nullptr && program.Layout != nullptr;
    }

    nvrhi::TextureHandle EnvironmentCache::Impl::CreateCube(uint32_t size, uint32_t levels, const char* name, bool renderTarget)
    {
        nvrhi::TextureDesc desc;
        desc.dimension = nvrhi::TextureDimension::TextureCube;
        desc.width = size;
        desc.height = size;
        desc.arraySize = 6;
        desc.mipLevels = levels;
        desc.format = nvrhi::Format::RGBA16_FLOAT;
        desc.debugName = name;
        desc.isRenderTarget = renderTarget;
        desc.isShaderResource = true;
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        return Device->createTexture(desc);
    }

    bool EnvironmentCache::Impl::Draw(nvrhi::ICommandList* commandList, Program& program, nvrhi::ITexture* target, uint32_t face, uint32_t level, nvrhi::IBindingSet* bindings, const void* constants)
    {
        nvrhi::FramebufferAttachment attachment;
        attachment.setTexture(target).setArraySlice(face).setMipLevel(level);
        nvrhi::FramebufferHandle framebuffer = Device->createFramebuffer(nvrhi::FramebufferDesc().addColorAttachment(attachment));
        if(framebuffer == nullptr)
        {
            return false;
        }
        if(program.Pipeline == nullptr)
        {
            nvrhi::GraphicsPipelineDesc desc;
            desc.primType = nvrhi::PrimitiveType::TriangleList;
            desc.VS = Vertex;
            desc.PS = program.Fragment;
            desc.bindingLayouts.push_back(program.Layout);
            desc.renderState.rasterState.cullMode = nvrhi::RasterCullMode::None;
            desc.renderState.depthStencilState.depthTestEnable = false;
            desc.renderState.depthStencilState.depthWriteEnable = false;
            desc.renderState.depthStencilState.stencilEnable = false;
            program.Pipeline = Device->createGraphicsPipeline(desc, framebuffer->getFramebufferInfo());
            if(program.Pipeline == nullptr)
            {
                return false;
            }
        }
        const uint32_t size = std::max<uint32_t>(target->getDesc().width >> level, 1);
        nvrhi::GraphicsState state;
        state.pipeline = program.Pipeline;
        state.framebuffer = framebuffer;
        state.viewport.addViewportAndScissorRect(nvrhi::Viewport(static_cast<float>(size), static_cast<float>(size)));
        state.bindings.push_back(bindings);
        commandList->setGraphicsState(state);
        commandList->setPushConstants(constants, program.ConstantBytes);
        commandList->draw(nvrhi::DrawArguments().setVertexCount(3));
        return true;
    }

    bool EnvironmentCache::Impl::Compute(nvrhi::ICommandList* commandList, Entry& entry)
    {
        const HdrImageData& image = *entry.Image;
        const IblSettings& settings = entry.Settings;
        const uint32_t cubeSize = settings.CubeSize != 0 ? clampPowerOfTwo(settings.CubeSize, 1, MaxCubeSize) : clampPowerOfTwo(image.Width / 4, 16, MaxCubeSize);
        const uint32_t cubeLevels = floorLog2(cubeSize) + 1;
        const uint32_t irradianceSize = clampPowerOfTwo(settings.IrradianceSize, 1, MaxCubeSize);
        const uint32_t prefilterSize = clampPowerOfTwo(settings.PrefilterSize, 1, MaxCubeSize);
        const uint32_t prefilterLevels = prefilterSize >= SmallestPrefilterFace * 2 ? std::min(floorLog2(prefilterSize / SmallestPrefilterFace) + 1, MaxPrefilterLevels) : 1;

        // The panorama with its mip chain.
        const std::vector<HalfLevel> levels = buildPanoramaLevels(image);
        nvrhi::TextureDesc panoramaDesc;
        panoramaDesc.width = image.Width;
        panoramaDesc.height = image.Height;
        panoramaDesc.mipLevels = static_cast<uint32_t>(levels.size());
        panoramaDesc.format = nvrhi::Format::RGBA16_FLOAT;
        panoramaDesc.debugName = "environment panorama";
        panoramaDesc.isShaderResource = true;
        panoramaDesc.initialState = nvrhi::ResourceStates::ShaderResource;
        panoramaDesc.keepInitialState = true;
        nvrhi::TextureHandle panorama = Device->createTexture(panoramaDesc);
        EnvironmentMaps maps;
        maps.Cube = CreateCube(cubeSize, cubeLevels, "environment cube", true);
        maps.Irradiance = CreateCube(irradianceSize, 1, "environment irradiance", true);
        maps.Prefiltered = CreateCube(prefilterSize, prefilterLevels, "environment prefiltered", true);
        maps.PrefilterLevels = prefilterLevels;
        if(panorama == nullptr || maps.Cube == nullptr || maps.Irradiance == nullptr || maps.Prefiltered == nullptr)
        {
            return false;
        }
        for(uint32_t level = 0; level < levels.size(); ++level)
        {
            commandList->writeTexture(panorama, 0, level, levels[level].Texels.data(), static_cast<uint64_t>(levels[level].Width) * 8);
        }

        nvrhi::BindingSetDesc panoramaSetDesc;
        panoramaSetDesc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, panorama));
        panoramaSetDesc.addItem(nvrhi::BindingSetItem::Sampler(1, PanoramaSampler));
        panoramaSetDesc.addItem(nvrhi::BindingSetItem::PushConstants(0, CubeProgram.ConstantBytes));
        nvrhi::BindingSetHandle panoramaSet = Device->createBindingSet(panoramaSetDesc, CubeProgram.Layout);
        nvrhi::BindingSetDesc irradianceSetDesc;
        irradianceSetDesc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, maps.Cube));
        irradianceSetDesc.addItem(nvrhi::BindingSetItem::Sampler(1, Sampler));
        irradianceSetDesc.addItem(nvrhi::BindingSetItem::PushConstants(0, IrradianceProgram.ConstantBytes));
        nvrhi::BindingSetHandle irradianceSet = Device->createBindingSet(irradianceSetDesc, IrradianceProgram.Layout);
        nvrhi::BindingSetDesc prefilterSetDesc;
        prefilterSetDesc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, maps.Cube));
        prefilterSetDesc.addItem(nvrhi::BindingSetItem::Sampler(1, Sampler));
        prefilterSetDesc.addItem(nvrhi::BindingSetItem::PushConstants(0, PrefilterProgram.ConstantBytes));
        nvrhi::BindingSetHandle prefilterSet = Device->createBindingSet(prefilterSetDesc, PrefilterProgram.Layout);
        if(panoramaSet == nullptr || irradianceSet == nullptr || prefilterSet == nullptr)
        {
            return false;
        }

        // 1: the cube map, every level from the panorama's level of the same resolution. A face texel of level 0
        // spans a quarter turn / cubeSize; a panorama texel a full turn / width.
        const float firstLevel = std::max(0.0f, std::log2(static_cast<float>(image.Width) / (4.0f * static_cast<float>(cubeSize))));
        for(uint32_t level = 0; level < cubeLevels; ++level)
        {
            for(uint32_t face = 0; face < 6; ++face)
            {
                CubeConstants constants{};
                constants.Face = face;
                constants.Size = static_cast<float>(std::max<uint32_t>(cubeSize >> level, 1));
                constants.Level = firstLevel + static_cast<float>(level);
                if(!Draw(commandList, CubeProgram, maps.Cube, face, level, panoramaSet, &constants))
                {
                    return false;
                }
            }
        }
        // 2: irradiance.
        for(uint32_t face = 0; face < 6; ++face)
        {
            IrradianceConstants constants{};
            constants.Face = face;
            constants.Size = static_cast<float>(irradianceSize);
            constants.Samples = settings.IrradianceSamples;
            constants.EnvironmentSize = static_cast<float>(cubeSize);
            if(!Draw(commandList, IrradianceProgram, maps.Irradiance, face, 0, irradianceSet, &constants))
            {
                return false;
            }
        }
        // 3: the prefiltered levels.
        for(uint32_t level = 0; level < prefilterLevels; ++level)
        {
            for(uint32_t face = 0; face < 6; ++face)
            {
                PrefilterConstants constants{};
                constants.Face = face;
                constants.Size = static_cast<float>(std::max<uint32_t>(prefilterSize >> level, 1));
                constants.Samples = settings.PrefilterSamples;
                constants.EnvironmentSize = static_cast<float>(cubeSize);
                constants.Roughness = prefilterLevels > 1 ? static_cast<float>(level) / static_cast<float>(prefilterLevels - 1) : 0.0f;
                if(!Draw(commandList, PrefilterProgram, maps.Prefiltered, face, level, prefilterSet, &constants))
                {
                    return false;
                }
            }
        }
        entry.Maps = std::move(maps);
        ++ComputeCount;
        return true;
    }

    EnvironmentCache::EnvironmentCache()
        : mImpl(std::make_unique<Impl>())
    {
    }

    EnvironmentCache::~EnvironmentCache() = default;

    std::unique_ptr<EnvironmentCache> EnvironmentCache::Create(nvrhi::IDevice* device, ShaderLibrary& shaders)
    {
        if(device == nullptr)
        {
            logError("render", "the environment cache needs a device");
            return nullptr;
        }
        std::unique_ptr<EnvironmentCache> cache(new EnvironmentCache());
        Impl& impl = *cache->mImpl;
        impl.Device = device;
        addEngineShaders(shaders);
        impl.Vertex = shaders.GetShader("fullscreen.vert", nvrhi::ShaderType::Vertex);
        bool ok = impl.Vertex != nullptr;
        ok = ok && impl.CreateProgram(impl.CubeProgram, shaders, "iblcube.frag", sizeof(CubeConstants));
        ok = ok && impl.CreateProgram(impl.IrradianceProgram, shaders, "iblirradiance.frag", sizeof(IrradianceConstants));
        ok = ok && impl.CreateProgram(impl.PrefilterProgram, shaders, "iblprefilter.frag", sizeof(PrefilterConstants));
        ok = ok && impl.CreateProgram(impl.BrdfProgram, shaders, "iblbrdf.frag", sizeof(BrdfConstants));

        nvrhi::SamplerDesc samplerDesc;
        samplerDesc.setAllFilters(true);
        samplerDesc.setAllAddressModes(nvrhi::SamplerAddressMode::Clamp);
        impl.Sampler = device->createSampler(samplerDesc);
        // The panorama closes around the up axis and ends at the poles.
        samplerDesc.addressU = nvrhi::SamplerAddressMode::Wrap;
        impl.PanoramaSampler = device->createSampler(samplerDesc);
        if(!ok || impl.Sampler == nullptr || impl.PanoramaSampler == nullptr)
        {
            logError("render", "cannot create the shaders and samplers of image-based lighting");
            return nullptr;
        }
        return cache;
    }

    void EnvironmentCache::BeginFrame()
    {
        Impl& impl = *mImpl;
        ++impl.FrameNumber;
        std::erase_if(impl.Entries, [&impl](const Impl::Entry& entry)
                      {
                          return impl.FrameNumber - entry.LastUse > MaxIdleFrames;
                      });
    }

    const EnvironmentMaps* EnvironmentCache::GetEnvironment(nvrhi::ICommandList* commandList, const std::shared_ptr<const HdrImageData>& image, const IblSettings& settings)
    {
        Impl& impl = *mImpl;
        if(commandList == nullptr || image == nullptr || !image->IsValid())
        {
            logError("render", "an environment needs a command list and a valid image");
            return nullptr;
        }
        for(Impl::Entry& entry : impl.Entries)
        {
            if(entry.Image == image && entry.Settings == settings)
            {
                entry.LastUse = impl.FrameNumber;
                return &entry.Maps;
            }
        }
        Impl::Entry entry;
        entry.Image = image;
        entry.Settings = settings;
        entry.LastUse = impl.FrameNumber;
        if(!impl.Compute(commandList, entry))
        {
            logError("render", "cannot create the maps of a {}x{} environment", image->Width, image->Height);
            return nullptr;
        }
        if(impl.Entries.size() >= MaxEnvironments)
        {
            // The command lists that still draw with the oldest one's textures keep them alive.
            const auto oldest = std::min_element(impl.Entries.begin(), impl.Entries.end(), [](const Impl::Entry& a, const Impl::Entry& b)
                                                 {
                                                     return a.LastUse < b.LastUse;
                                                 });
            impl.Entries.erase(oldest);
        }
        impl.Entries.push_back(std::move(entry));
        return &impl.Entries.back().Maps;
    }

    const EnvironmentMaps* EnvironmentCache::GetUniformEnvironment(nvrhi::ICommandList* commandList)
    {
        Impl& impl = *mImpl;
        if(impl.Uniform.Irradiance == nullptr)
        {
            if(commandList == nullptr)
            {
                return nullptr;
            }
            EnvironmentMaps maps;
            maps.Irradiance = impl.CreateCube(1, 1, "uniform irradiance", false);
            maps.Prefiltered = impl.CreateCube(1, 1, "uniform prefiltered", false);
            if(maps.Irradiance == nullptr || maps.Prefiltered == nullptr)
            {
                logError("render", "cannot create the maps of the uniform environment");
                return nullptr;
            }
            const uint16_t one = glm::packHalf1x16(1.0f);
            const uint16_t white[4] = {one, one, one, one};
            for(uint32_t face = 0; face < 6; ++face)
            {
                commandList->writeTexture(maps.Irradiance, face, 0, white, sizeof(white));
                commandList->writeTexture(maps.Prefiltered, face, 0, white, sizeof(white));
            }
            impl.Uniform = std::move(maps);
        }
        return &impl.Uniform;
    }

    nvrhi::ITexture* EnvironmentCache::GetBrdfTable(nvrhi::ICommandList* commandList, const IblSettings& settings)
    {
        Impl& impl = *mImpl;
        const uint32_t size = std::clamp<uint32_t>(settings.BrdfSize, 2, 1024);
        if(impl.BrdfTable != nullptr && impl.BrdfSize == size && impl.BrdfSamples == settings.BrdfSamples)
        {
            return impl.BrdfTable;
        }
        const EnvironmentMaps* uniform = GetUniformEnvironment(commandList);
        if(commandList == nullptr || uniform == nullptr)
        {
            return nullptr;
        }
        nvrhi::TextureDesc desc;
        desc.width = size;
        desc.height = size;
        desc.format = nvrhi::Format::RGBA16_FLOAT;
        desc.debugName = "environment BRDF table";
        desc.isRenderTarget = true;
        desc.isShaderResource = true;
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        nvrhi::TextureHandle table = impl.Device->createTexture(desc);
        // The shader reads no texture; the layout's texture binding gets one that exists.
        nvrhi::BindingSetDesc setDesc;
        setDesc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, uniform->Irradiance));
        setDesc.addItem(nvrhi::BindingSetItem::Sampler(1, impl.Sampler));
        setDesc.addItem(nvrhi::BindingSetItem::PushConstants(0, impl.BrdfProgram.ConstantBytes));
        nvrhi::BindingSetHandle set = table != nullptr ? impl.Device->createBindingSet(setDesc, impl.BrdfProgram.Layout) : nullptr;
        BrdfConstants constants{};
        constants.Size = static_cast<float>(size);
        constants.Samples = settings.BrdfSamples;
        if(set == nullptr || !impl.Draw(commandList, impl.BrdfProgram, table, 0, 0, set, &constants))
        {
            logError("render", "cannot create the environment BRDF table");
            return nullptr;
        }
        impl.BrdfTable = table;
        impl.BrdfSize = size;
        impl.BrdfSamples = settings.BrdfSamples;
        ++impl.ComputeCount;
        return impl.BrdfTable;
    }

    nvrhi::ISampler* EnvironmentCache::GetSampler() const
    {
        return mImpl->Sampler;
    }

    uint32_t EnvironmentCache::GetEnvironmentCount() const
    {
        return static_cast<uint32_t>(mImpl->Entries.size());
    }

    uint64_t EnvironmentCache::GetComputeCount() const
    {
        return mImpl->ComputeCount;
    }
}
