#include "renderpasses.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstring>

#include "engineshaders.h"
#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        bool sameOptions(bool depthWriteA, nvrhi::ComparisonFunc funcA, bool blendA, bool depthWriteB, nvrhi::ComparisonFunc funcB, bool blendB)
        {
            return depthWriteA == depthWriteB && funcA == funcB && blendA == blendB;
        }

        nvrhi::Viewport fullViewport(const FrameGraph& graph)
        {
            return nvrhi::Viewport(static_cast<float>(graph.GetWidth()), static_cast<float>(graph.GetHeight()));
        }

        // The vertex format of scene geometry (mse::Vertex) for a vertex shader with the inputs of scene.vert.
        nvrhi::InputLayoutHandle createSceneInputLayout(nvrhi::IDevice* device, nvrhi::IShader* vertexShader)
        {
            nvrhi::VertexAttributeDesc attributes[5];
            attributes[0].name = "POSITION";
            attributes[0].format = nvrhi::Format::RGB32_FLOAT;
            attributes[0].offset = offsetof(Vertex, Position);
            attributes[1].name = "NORMAL";
            attributes[1].format = nvrhi::Format::RGB32_FLOAT;
            attributes[1].offset = offsetof(Vertex, Normal);
            attributes[2].name = "TANGENT";
            attributes[2].format = nvrhi::Format::RGBA32_FLOAT;
            attributes[2].offset = offsetof(Vertex, Tangent);
            attributes[3].name = "TEXCOORD";
            attributes[3].format = nvrhi::Format::RG32_FLOAT;
            attributes[3].offset = offsetof(Vertex, Uv);
            attributes[4].name = "COLOR";
            attributes[4].format = nvrhi::Format::RGBA32_FLOAT;
            attributes[4].offset = offsetof(Vertex, Color);
            for(nvrhi::VertexAttributeDesc& attribute : attributes)
            {
                attribute.bufferIndex = 0;
                attribute.elementStride = sizeof(Vertex);
            }
            return vertexShader != nullptr ? device->createInputLayout(attributes, 5, vertexShader) : nullptr;
        }

        // The box in a shadow map's space after `matrix` (world to u, v, depth): true if it lies wholly beside
        // the map, so that nothing of it can be drawn into it.
        bool isOutsideMap(const Bounds& bounds, const glm::dmat4& matrix)
        {
            if(!bounds.Valid)
            {
                return false;
            }
            bool left = true;
            bool right = true;
            bool above = true;
            bool below = true;
            for(uint32_t corner = 0; corner < 8; ++corner)
            {
                const glm::dvec4 point((corner & 1) != 0 ? bounds.Max.x : bounds.Min.x, (corner & 2) != 0 ? bounds.Max.y : bounds.Min.y, (corner & 4) != 0 ? bounds.Max.z : bounds.Min.z, 1.0);
                const glm::dvec4 mapped = matrix * point;
                left = left && mapped.x < 0.0;
                right = right && mapped.x > 1.0;
                above = above && mapped.y < 0.0;
                below = below && mapped.y > 1.0;
            }
            return left || right || above || below;
        }

        // The layer of the shadow map array in the instance index (SHADOW_LAYER_SHIFT of scene.glsl).
        constexpr uint32_t ShadowLayerShift = 24;
        static_assert(SceneFrameMaxDraws <= (1u << ShadowLayerShift), "a draw index must fit below the shadow layer bits");
    }

    void addEngineShaders(ShaderLibrary& shaders)
    {
        if(!shaders.Contains("scene.vert"))
        {
            shaders.AddEmbedded(embedded::engineshaders());
        }
    }

    GeometryPass::GeometryPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view fragmentShader, const SceneFrame* frame)
        : RenderPass(std::move(name)), mDevice(device), mFrame(frame)
    {
        addEngineShaders(shaders);
        mVertexShader = shaders.GetShader("scene.vert", nvrhi::ShaderType::Vertex);
        mFragmentShader = shaders.GetShader(fragmentShader, nvrhi::ShaderType::Pixel);

        mInputLayout = createSceneInputLayout(device, mVertexShader);
    }

    const SceneFrame& GeometryPass::GetFrame() const
    {
        return *mFrame;
    }

    void GeometryPass::SetExtraLayout(nvrhi::BindingLayoutHandle layout)
    {
        mExtraLayout = std::move(layout);
    }

    nvrhi::IDevice* GeometryPass::GetDevice() const
    {
        return mDevice;
    }

    nvrhi::IGraphicsPipeline* GeometryPass::GetPipeline(nvrhi::IFramebuffer* framebuffer, const PipelineOptions& options, bool doubleSided, bool mirrored)
    {
        const nvrhi::FramebufferInfo& info = framebuffer->getFramebufferInfo();
        for(const Pipeline& pipeline : mPipelines)
        {
            if(pipeline.Info == info && pipeline.DoubleSided == doubleSided && pipeline.Mirrored == mirrored && sameOptions(pipeline.Options.DepthWrite, pipeline.Options.DepthFunc, pipeline.Options.Blend, options.DepthWrite, options.DepthFunc, options.Blend))
            {
                return pipeline.Handle;
            }
        }
        if(mVertexShader == nullptr || mFragmentShader == nullptr || mInputLayout == nullptr || mFrame->FrameLayout == nullptr || mFrame->MaterialLayout == nullptr)
        {
            logError("render", "pass '{}' has no shaders or binding layouts", GetName());
            return nullptr;
        }
        nvrhi::GraphicsPipelineDesc desc;
        desc.primType = nvrhi::PrimitiveType::TriangleList;
        desc.inputLayout = mInputLayout;
        desc.VS = mVertexShader;
        desc.PS = mFragmentShader;
        desc.bindingLayouts.push_back(mFrame->FrameLayout);
        desc.bindingLayouts.push_back(mFrame->MaterialLayout);
        if(mExtraLayout != nullptr)
        {
            desc.bindingLayouts.push_back(mExtraLayout);
        }
        desc.renderState.rasterState.cullMode = doubleSided ? nvrhi::RasterCullMode::None : nvrhi::RasterCullMode::Back;
        // Meshes have counter-clockwise front faces; a mirroring transform turns them over.
        desc.renderState.rasterState.frontCounterClockwise = !mirrored;
        // Clip at the near and far planes (no depth clamping).
        desc.renderState.rasterState.depthClipEnable = true;
        desc.renderState.depthStencilState.depthTestEnable = true;
        desc.renderState.depthStencilState.depthWriteEnable = options.DepthWrite;
        desc.renderState.depthStencilState.depthFunc = options.DepthFunc;
        desc.renderState.depthStencilState.stencilEnable = false;
        if(options.Blend)
        {
            nvrhi::BlendState::RenderTarget blend;
            blend.blendEnable = true;
            blend.srcBlend = nvrhi::BlendFactor::SrcAlpha;
            blend.destBlend = nvrhi::BlendFactor::InvSrcAlpha;
            blend.srcBlendAlpha = nvrhi::BlendFactor::One;
            blend.destBlendAlpha = nvrhi::BlendFactor::InvSrcAlpha;
            desc.renderState.blendState.targets[0] = blend;
        }
        Pipeline pipeline;
        pipeline.Info = info;
        pipeline.Options = options;
        pipeline.DoubleSided = doubleSided;
        pipeline.Mirrored = mirrored;
        pipeline.Handle = mDevice->createGraphicsPipeline(desc, info);
        if(pipeline.Handle == nullptr)
        {
            logError("render", "cannot create a pipeline of pass '{}'", GetName());
            return nullptr;
        }
        mPipelines.push_back(pipeline);
        return mPipelines.back().Handle;
    }

    bool GeometryPass::Draw(FrameGraph& graph, nvrhi::ICommandList* commandList, const std::vector<DrawItem>& items, const PipelineOptions& options, nvrhi::IBindingSet* extra)
    {
        if((mExtraLayout != nullptr) != (extra != nullptr))
        {
            logError("render", "pass '{}' has a third binding layout without bindings, or bindings without the layout", GetName());
            return false;
        }
        nvrhi::IFramebuffer* framebuffer = graph.GetFramebuffer(*this);
        if(framebuffer == nullptr || mFrame->FrameBindings == nullptr)
        {
            logError("render", "pass '{}' has no framebuffer or frame bindings", GetName());
            return false;
        }
        nvrhi::GraphicsState state;
        state.framebuffer = framebuffer;
        state.viewport.addViewportAndScissorRect(fullViewport(graph));
        state.bindings.resize(extra != nullptr ? 3 : 2);
        state.bindings[0] = mFrame->FrameBindings;
        if(extra != nullptr)
        {
            state.bindings[2] = extra;
        }
        state.vertexBuffers.resize(1);
        for(const DrawItem& item : items)
        {
            nvrhi::IGraphicsPipeline* pipeline = GetPipeline(framebuffer, options, item.DoubleSided, item.Mirrored);
            if(pipeline == nullptr)
            {
                return false;
            }
            state.pipeline = pipeline;
            state.bindings[1] = item.Material;
            state.vertexBuffers[0] = nvrhi::VertexBufferBinding().setBuffer(item.VertexBuffer).setSlot(0).setOffset(0);
            state.indexBuffer = nvrhi::IndexBufferBinding().setBuffer(item.IndexBuffer).setFormat(nvrhi::Format::R32_UINT).setOffset(0);
            commandList->setGraphicsState(state);
            nvrhi::DrawArguments arguments;
            arguments.vertexCount = item.IndexCount;
            arguments.startIndexLocation = item.FirstIndex;
            arguments.startVertexLocation = item.FirstVertex;
            // The shader finds the draw's data by its instance index.
            arguments.startInstanceLocation = item.DrawIndex;
            commandList->drawIndexed(arguments);
        }
        return true;
    }

    DepthPrePass::DepthPrePass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, bool multisampled)
        : GeometryPass(std::string(multisampled ? PrePassMsName : PrePassName), device, shaders, multisampled ? "prepassdepth.frag" : "prepass.frag", frame)
    {
        if(multisampled)
        {
            UseDepth(DepthMsTargetName);
            return;
        }
        Write(NormalTargetName);
        UseDepth(DepthTargetName);
    }

    bool DepthPrePass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        PipelineOptions options;
        options.DepthWrite = true;
        options.DepthFunc = nvrhi::ComparisonFunc::Less;
        return Draw(graph, commandList, GetFrame().Opaque, options);
    }

    ShadowPass::ShadowPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, const ShadowFrame* shadows)
        : RenderPass(std::string(ShadowPassName)), mDevice(device), mFrame(frame), mShadows(shadows)
    {
        addEngineShaders(shaders);
        mVertexShader = shaders.GetShader("shadow.vert", nvrhi::ShaderType::Vertex);
        mFragmentShader = shaders.GetShader("shadow.frag", nvrhi::ShaderType::Pixel);
        mInputLayout = createSceneInputLayout(device, mVertexShader);
    }

    nvrhi::ITexture* ShadowPass::GetShadowMaps(uint32_t mapSize)
    {
        const uint32_t size = std::clamp<uint32_t>(mapSize, 16, 8192);
        if(mMaps != nullptr && mMapSize == size)
        {
            return mMaps;
        }
        if(mMaps != nullptr)
        {
            // A frame on the device may have cleared a layer without drawing into it, and a command list does
            // not keep alive what it only clears: the device finishes before the old array goes. This happens
            // when the setting changes, not per frame.
            mDevice->waitForIdle();
        }
        nvrhi::TextureDesc desc;
        desc.dimension = nvrhi::TextureDimension::Texture2DArray;
        desc.width = size;
        desc.height = size;
        desc.arraySize = ShadowLayerCount;
        desc.format = nvrhi::Format::D32;
        desc.debugName = "shadow maps";
        desc.isRenderTarget = true;
        desc.isShaderResource = true;
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        desc.clearValue = nvrhi::Color(1.0f, 0.0f, 0.0f, 0.0f);
        desc.useClearValue = true;
        nvrhi::TextureHandle maps = mDevice->createTexture(desc);
        if(maps == nullptr)
        {
            logError("render", "cannot create the shadow maps ({} layers of {}x{})", ShadowLayerCount, size, size);
            return nullptr;
        }
        for(uint32_t layer = 0; layer < ShadowLayerCount; ++layer)
        {
            nvrhi::FramebufferAttachment attachment;
            attachment.setTexture(maps).setArraySlice(layer);
            mFramebuffers[layer] = mDevice->createFramebuffer(nvrhi::FramebufferDesc().setDepthAttachment(attachment));
            if(mFramebuffers[layer] == nullptr)
            {
                logError("render", "cannot create the framebuffer of shadow map layer {}", layer);
                return nullptr;
            }
        }
        mMaps = maps;
        mMapSize = size;
        mPipeline = nullptr;
        return mMaps;
    }

    uint32_t ShadowPass::GetDrawnLayers() const
    {
        return mDrawnLayers;
    }

    uint32_t ShadowPass::GetDrawCalls() const
    {
        return mDrawCalls;
    }

    bool ShadowPass::DrawLayer(nvrhi::ICommandList* commandList, uint32_t layer, const glm::dmat4* cullMatrix)
    {
        nvrhi::IFramebuffer* framebuffer = mFramebuffers[layer];
        if(mPipeline == nullptr)
        {
            if(mVertexShader == nullptr || mFragmentShader == nullptr || mInputLayout == nullptr || mFrame->FrameLayout == nullptr || mFrame->MaterialLayout == nullptr)
            {
                logError("render", "pass '{}' has no shaders or binding layouts", GetName());
                return false;
            }
            nvrhi::GraphicsPipelineDesc desc;
            desc.primType = nvrhi::PrimitiveType::TriangleList;
            desc.inputLayout = mInputLayout;
            desc.VS = mVertexShader;
            desc.PS = mFragmentShader;
            desc.bindingLayouts.push_back(mFrame->FrameLayout);
            desc.bindingLayouts.push_back(mFrame->MaterialLayout);
            // Both sides of every triangle cast: a single-sided plane shadows what is behind it, and a closed
            // body's far side closes gaps of its near side.
            desc.renderState.rasterState.cullMode = nvrhi::RasterCullMode::None;
            desc.renderState.rasterState.depthClipEnable = true;
            desc.renderState.depthStencilState.depthTestEnable = true;
            desc.renderState.depthStencilState.depthWriteEnable = true;
            desc.renderState.depthStencilState.depthFunc = nvrhi::ComparisonFunc::Less;
            desc.renderState.depthStencilState.stencilEnable = false;
            mPipeline = mDevice->createGraphicsPipeline(desc, framebuffer->getFramebufferInfo());
            if(mPipeline == nullptr)
            {
                logError("render", "cannot create the pipeline of pass '{}'", GetName());
                return false;
            }
        }
        commandList->clearDepthStencilTexture(mMaps, nvrhi::TextureSubresourceSet(0, 1, layer, 1), true, 1.0f, false, 0);
        nvrhi::GraphicsState state;
        state.pipeline = mPipeline;
        state.framebuffer = framebuffer;
        state.viewport.addViewportAndScissorRect(nvrhi::Viewport(static_cast<float>(mMapSize), static_cast<float>(mMapSize)));
        state.bindings.resize(2);
        state.bindings[0] = mFrame->FrameBindings;
        state.vertexBuffers.resize(1);
        for(const DrawItem& item : mFrame->Opaque)
        {
            if(cullMatrix != nullptr && isOutsideMap(item.WorldBounds, *cullMatrix))
            {
                continue;
            }
            state.bindings[1] = item.Material;
            state.vertexBuffers[0] = nvrhi::VertexBufferBinding().setBuffer(item.VertexBuffer).setSlot(0).setOffset(0);
            state.indexBuffer = nvrhi::IndexBufferBinding().setBuffer(item.IndexBuffer).setFormat(nvrhi::Format::R32_UINT).setOffset(0);
            commandList->setGraphicsState(state);
            nvrhi::DrawArguments arguments;
            arguments.vertexCount = item.IndexCount;
            arguments.startIndexLocation = item.FirstIndex;
            arguments.startVertexLocation = item.FirstVertex;
            // The shader takes the draw's data and the layer from the instance index.
            arguments.startInstanceLocation = item.DrawIndex | (layer << ShadowLayerShift);
            commandList->drawIndexed(arguments);
            ++mDrawCalls;
        }
        ++mDrawnLayers;
        return true;
    }

    bool ShadowPass::Execute(FrameGraph&, nvrhi::ICommandList* commandList)
    {
        mDrawnLayers = 0;
        mDrawCalls = 0;
        const uint32_t cascades = std::min<uint32_t>(mShadows->Cascades.Count, MaxCascades);
        const uint32_t spots = std::min<uint32_t>(mShadows->SpotCount, MaxSpotShadows);
        if(cascades + spots == 0)
        {
            return true;
        }
        if(mMaps == nullptr || mMapSize != mShadows->MapSize || mFrame->FrameBindings == nullptr)
        {
            logError("render", "pass '{}' has no shadow maps of the frame's size or no frame bindings", GetName());
            return false;
        }
        for(uint32_t i = 0; i < cascades; ++i)
        {
            if(!DrawLayer(commandList, i, &mShadows->Cascades.Cascades[i].WorldToShadow))
            {
                return false;
            }
        }
        for(uint32_t i = 0; i < spots; ++i)
        {
            if(!DrawLayer(commandList, MaxCascades + i, nullptr))
            {
                return false;
            }
        }
        return true;
    }

    ForwardPass::ForwardPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, bool multisampled)
        : GeometryPass(std::string(multisampled ? ForwardMsPassName : ForwardPassName), device, shaders, "pbr.frag", frame)
    {
        Write(multisampled ? HdrMsTargetName : HdrTargetName);
        UseDepth(multisampled ? DepthMsTargetName : DepthTargetName, true);
        ReadOptional(AoTargetName);

        // Descriptor set 2: the frame's ambient occlusion.
        nvrhi::BindingLayoutDesc layoutDesc;
        layoutDesc.visibility = nvrhi::ShaderType::Pixel;
        layoutDesc.setRegisterSpaceAndDescriptorSet(2);
        layoutDesc.bindingOffsets.shaderResource = 0;
        layoutDesc.bindingOffsets.sampler = 0;
        layoutDesc.bindingOffsets.constantBuffer = 0;
        layoutDesc.bindingOffsets.unorderedAccess = 0;
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(0));
        mOcclusionLayout = device->createBindingLayout(layoutDesc);
        SetExtraLayout(mOcclusionLayout);

        nvrhi::TextureDesc desc;
        desc.width = 1;
        desc.height = 1;
        desc.format = nvrhi::Format::RGBA8_UNORM;
        desc.debugName = "no ambient occlusion";
        desc.isShaderResource = true;
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        mNoOcclusion = device->createTexture(desc);
    }

    bool ForwardPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        if(mOcclusionLayout == nullptr || mNoOcclusion == nullptr)
        {
            logError("render", "pass '{}' has no binding layout or texture for the ambient occlusion", GetName());
            return false;
        }
        if(!mNoOcclusionWritten)
        {
            const uint8_t white[4] = {255, 255, 255, 255};
            commandList->writeTexture(mNoOcclusion, 0, 0, white, 4);
            mNoOcclusionWritten = true;
        }
        nvrhi::ITexture* occlusion = graph.WasWritten(AoTargetName) ? graph.GetTexture(AoTargetName) : mNoOcclusion.Get();
        if(mOcclusionBindings == nullptr || occlusion != mBoundOcclusion)
        {
            nvrhi::BindingSetDesc desc;
            desc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, occlusion));
            mOcclusionBindings = GetDevice()->createBindingSet(desc, mOcclusionLayout);
            mBoundOcclusion = occlusion;
            if(mOcclusionBindings == nullptr)
            {
                logError("render", "cannot create the binding set of the ambient occlusion");
                return false;
            }
        }
        // Solid and masked surfaces: the pre-pass has written their depth with the same vertex shader, so only the
        // nearest surface of every pixel passes "less or equal" and is shaded.
        PipelineOptions solid;
        solid.DepthWrite = false;
        solid.DepthFunc = nvrhi::ComparisonFunc::LessOrEqual;
        if(!Draw(graph, commandList, GetFrame().Opaque, solid, mOcclusionBindings))
        {
            return false;
        }
        // Blended surfaces over them, farthest first, tested against the solid depth but not written to it.
        PipelineOptions blended = solid;
        blended.Blend = true;
        return Draw(graph, commandList, GetFrame().Blended, blended, mOcclusionBindings);
    }

    FullscreenPass::FullscreenPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view fragmentShader, const std::vector<std::string>& inputs, std::string_view output, uint32_t pushConstantBytes, bool withSampler, uint32_t externalTextures)
        : RenderPass(std::move(name)), mDevice(device), mPushConstantBytes(pushConstantBytes), mExternalTextures(externalTextures)
    {
        addEngineShaders(shaders);
        mVertexShader = shaders.GetShader("fullscreen.vert", nvrhi::ShaderType::Vertex);
        mFragmentShader = shaders.GetShader(fragmentShader, nvrhi::ShaderType::Pixel);

        nvrhi::BindingLayoutDesc layoutDesc;
        layoutDesc.visibility = nvrhi::ShaderType::Pixel;
        layoutDesc.bindingOffsets.shaderResource = 0;
        layoutDesc.bindingOffsets.sampler = 0;
        layoutDesc.bindingOffsets.constantBuffer = 0;
        layoutDesc.bindingOffsets.unorderedAccess = 0;
        uint32_t slot = 0;
        for(const std::string& input : inputs)
        {
            Read(input);
            layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(slot++));
        }
        if(withSampler)
        {
            layoutDesc.addItem(nvrhi::BindingLayoutItem::Sampler(slot));
            nvrhi::SamplerDesc samplerDesc;
            samplerDesc.setAllFilters(true);
            samplerDesc.mipFilter = false;
            samplerDesc.setAllAddressModes(nvrhi::SamplerAddressMode::Clamp);
            mSampler = device->createSampler(samplerDesc);
            ++slot;
        }
        for(uint32_t i = 0; i < externalTextures; ++i)
        {
            layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(slot++));
        }
        if(pushConstantBytes != 0)
        {
            layoutDesc.addItem(nvrhi::BindingLayoutItem::PushConstants(0, pushConstantBytes));
        }
        mLayout = device->createBindingLayout(layoutDesc);
        Write(output);
    }

    void FullscreenPass::UseFarDepthTest(ShaderLibrary& shaders, std::string_view depth)
    {
        mVertexShader = shaders.GetShader("fullscreenfar.vert", nvrhi::ShaderType::Vertex);
        UseDepth(depth, true);
        mDepthTest = true;
        mPipeline = nullptr;
    }

    void FullscreenPass::SetExternalTexture(uint32_t index, nvrhi::ITexture* texture)
    {
        if(index < mExternalTextures.size())
        {
            mExternalTextures[index] = texture;
        }
    }

    bool FullscreenPass::Draw(FrameGraph& graph, nvrhi::ICommandList* commandList, const void* constants)
    {
        nvrhi::IFramebuffer* framebuffer = graph.GetFramebuffer(*this);
        if(framebuffer == nullptr || mVertexShader == nullptr || mFragmentShader == nullptr || mLayout == nullptr)
        {
            logError("render", "pass '{}' has no framebuffer, shaders or binding layout", GetName());
            return false;
        }
        const nvrhi::FramebufferInfo& info = framebuffer->getFramebufferInfo();
        if(mPipeline == nullptr || !(mPipelineInfo == info))
        {
            nvrhi::GraphicsPipelineDesc desc;
            desc.primType = nvrhi::PrimitiveType::TriangleList;
            desc.VS = mVertexShader;
            desc.PS = mFragmentShader;
            desc.bindingLayouts.push_back(mLayout);
            desc.renderState.rasterState.cullMode = nvrhi::RasterCullMode::None;
            desc.renderState.depthStencilState.depthTestEnable = mDepthTest;
            desc.renderState.depthStencilState.depthFunc = nvrhi::ComparisonFunc::LessOrEqual;
            desc.renderState.depthStencilState.depthWriteEnable = false;
            desc.renderState.depthStencilState.stencilEnable = false;
            mPipeline = mDevice->createGraphicsPipeline(desc, info);
            mPipelineInfo = info;
            if(mPipeline == nullptr)
            {
                logError("render", "cannot create the pipeline of pass '{}'", GetName());
                return false;
            }
        }
        // The inputs' textures change only when the frame's size does.
        std::vector<nvrhi::ITexture*> textures;
        for(const std::string& input : GetInputs())
        {
            textures.push_back(graph.GetTexture(input));
        }
        for(const nvrhi::TextureHandle& texture : mExternalTextures)
        {
            textures.push_back(texture);
        }
        if(mBindings == nullptr || textures != mBoundTextures)
        {
            nvrhi::BindingSetDesc desc;
            uint32_t slot = 0;
            const uint64_t inputCount = GetInputs().size();
            for(uint64_t i = 0; i < textures.size(); ++i)
            {
                if(textures[i] == nullptr)
                {
                    logError("render", "pass '{}' has an input without a texture", GetName());
                    return false;
                }
                if(i == inputCount && mSampler != nullptr)
                {
                    desc.addItem(nvrhi::BindingSetItem::Sampler(slot++, mSampler));
                }
                desc.addItem(nvrhi::BindingSetItem::Texture_SRV(slot++, textures[i]));
            }
            if(textures.size() == inputCount && mSampler != nullptr)
            {
                desc.addItem(nvrhi::BindingSetItem::Sampler(slot, mSampler));
            }
            if(mPushConstantBytes != 0)
            {
                desc.addItem(nvrhi::BindingSetItem::PushConstants(0, mPushConstantBytes));
            }
            mBindings = mDevice->createBindingSet(desc, mLayout);
            mBoundTextures = textures;
            if(mBindings == nullptr)
            {
                logError("render", "cannot create the binding set of pass '{}'", GetName());
                return false;
            }
        }
        nvrhi::GraphicsState state;
        state.pipeline = mPipeline;
        state.framebuffer = framebuffer;
        // The target's own size: it may be a part of the frame's.
        const nvrhi::FramebufferInfoEx& size = framebuffer->getFramebufferInfo();
        state.viewport.addViewportAndScissorRect(nvrhi::Viewport(static_cast<float>(size.width), static_cast<float>(size.height)));
        state.bindings.push_back(mBindings);
        commandList->setGraphicsState(state);
        if(mPushConstantBytes != 0)
        {
            commandList->setPushConstants(constants, mPushConstantBytes);
        }
        commandList->draw(nvrhi::DrawArguments().setVertexCount(3));
        return true;
    }

    namespace
    {
        struct TonemapConstants
        {
            float ExposureScale;
            uint32_t Tonemapper;
        };

        struct FxaaConstants
        {
            float TexelSize[2];
            uint32_t Smooth;
        };

        struct SsaoConstants
        {
            float ClipToView[16];
            float Settings[4];
            uint32_t Counts[4];
            float Depth[4];
        };

        struct SsaoBlurConstants
        {
            float Intensity;
            float DepthScale;
            float DepthA;
            float DepthB;
            uint32_t Orthographic;
            uint32_t Divisor;
        };

        struct SkyConstants
        {
            float ClipToDirection[16];
            float Factor[4];
            float Rotation[4];
            float ViewDirection[4];
            float Target[4];
        };
        static_assert(sizeof(SkyConstants) <= 128, "push constants beyond the 128 bytes every device offers");
    }

    SsaoPass::SsaoPass(nvrhi::IDevice* device, ShaderLibrary& shaders)
        : FullscreenPass(std::string(SsaoPassName), device, shaders, "ssao.frag", {std::string(DepthTargetName), std::string(NormalTargetName)}, AoRawTargetName, sizeof(SsaoConstants), false)
    {
    }

    bool SsaoPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        SsaoConstants constants{};
        const glm::mat4 clipToView = glm::inverse(Projection);
        std::memcpy(constants.ClipToView, &clipToView[0][0], sizeof(constants.ClipToView));
        const bool orthographic = Projection[3][3] != 0.0f;
        constants.Settings[0] = Radius;
        // A world length l at the distance d covers l * projection[1][1] / d * height / 2 pixels (no division
        // for an orthographic view).
        constants.Settings[1] = Projection[1][1] * 0.5f * static_cast<float>(graph.GetHeight());
        constants.Settings[2] = orthographic ? 1.0f : 0.0f;
        constants.Settings[3] = std::clamp(Falloff, 0.01f, 1.0f);
        constants.Counts[0] = Slices;
        constants.Counts[1] = Steps;
        constants.Counts[2] = SsaoDivisor;
        constants.Counts[3] = 0;
        // Depth to distance along the view: depth = -(A z + B) / z for a perspective and A z + B for an
        // orthographic projection, with A = projection[2][2], B = projection[3][2] and z negative before the eye.
        constants.Depth[0] = Projection[2][2];
        constants.Depth[1] = Projection[3][2];
        constants.Depth[2] = SteepestSurface;
        constants.Depth[3] = 0.0f;
        return Draw(graph, commandList, &constants);
    }

    SsaoBlurPass::SsaoBlurPass(nvrhi::IDevice* device, ShaderLibrary& shaders)
        : FullscreenPass(std::string(SsaoBlurPassName), device, shaders, "ssaoblur.frag", {std::string(AoRawTargetName), std::string(DepthTargetName)}, AoTargetName, sizeof(SsaoBlurConstants), false)
    {
    }

    bool SsaoBlurPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        SsaoBlurConstants constants{};
        constants.Intensity = std::max(Intensity, 0.0f);
        constants.DepthScale = 1.0f / std::max(DepthFraction * Radius, 1e-12f);
        //as SsaoPass: depth to distance along the view
        constants.DepthA = Projection[2][2];
        constants.DepthB = Projection[3][2];
        constants.Orthographic = Projection[3][3] != 0.0f ? 1u : 0u;
        constants.Divisor = SsaoDivisor;
        return Draw(graph, commandList, &constants);
    }

    SkyPass::SkyPass(nvrhi::IDevice* device, ShaderLibrary& shaders, bool multisampled)
        : FullscreenPass(std::string(multisampled ? SkyMsPassName : SkyPassName), device, shaders, multisampled ? "skyms.frag" : "sky.frag", multisampled ? std::vector<std::string>() : std::vector<std::string>{std::string(DepthTargetName)}, multisampled ? HdrMsTargetName : HdrTargetName,
                         sizeof(SkyConstants), true, 1)
    {
        if(multisampled)
        {
            UseFarDepthTest(shaders, DepthMsTargetName);
        }
    }

    bool SkyPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        if(Environment == nullptr)
        {
            logError("render", "pass '{}' is enabled without an environment", GetName());
            return false;
        }
        SetExternalTexture(0, Environment);
        SkyConstants constants{};
        // The view without its translation: clip space to directions from the eye.
        glm::mat4 rotation = View;
        rotation[3] = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
        const glm::mat4 clipToDirection = glm::inverse(Projection * rotation);
        std::memcpy(constants.ClipToDirection, &clipToDirection[0][0], sizeof(constants.ClipToDirection));
        constants.Factor[0] = Factor.r;
        constants.Factor[1] = Factor.g;
        constants.Factor[2] = Factor.b;
        constants.Factor[3] = 0.0f;
        constants.Rotation[0] = std::cos(Rotation);
        constants.Rotation[1] = std::sin(Rotation);
        constants.Rotation[2] = Orthographic ? 1.0f : 0.0f;
        constants.Rotation[3] = 0.0f;
        constants.ViewDirection[0] = ViewDirection.x;
        constants.ViewDirection[1] = ViewDirection.y;
        constants.ViewDirection[2] = ViewDirection.z;
        constants.ViewDirection[3] = 0.0f;
        constants.Target[0] = static_cast<float>(graph.GetWidth());
        constants.Target[1] = static_cast<float>(graph.GetHeight());
        return Draw(graph, commandList, &constants);
    }

    ResolvePass::ResolvePass()
        : RenderPass(std::string(ResolvePassName))
    {
        Read(HdrMsTargetName);
        WriteByCopy(HdrTargetName);
    }

    bool ResolvePass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        nvrhi::ITexture* source = graph.GetTexture(HdrMsTargetName);
        nvrhi::ITexture* target = graph.GetTexture(HdrTargetName);
        if(source == nullptr || target == nullptr)
        {
            logError("render", "pass '{}' has no targets to resolve", GetName());
            return false;
        }
        commandList->resolveTexture(target, nvrhi::AllSubresources, source, nvrhi::AllSubresources);
        return true;
    }

    TonemapPass::TonemapPass(nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, std::string_view output)
        : FullscreenPass(std::string(TonemapPassName), device, shaders, "tonemap.frag", {std::string(input)}, output, sizeof(TonemapConstants), false)
    {
    }

    bool TonemapPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        TonemapConstants constants{};
        constants.ExposureScale = std::exp2(Settings.Exposure);
        constants.Tonemapper = Settings.Curve == Tonemapper::AGX ? 1u : 0u;
        return Draw(graph, commandList, &constants);
    }

    FxaaPass::FxaaPass(nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, std::string_view output)
        : FullscreenPass(std::string(FxaaPassName), device, shaders, "fxaa.frag", {std::string(input)}, output, sizeof(FxaaConstants), true)
    {
    }

    bool FxaaPass::Execute(FrameGraph& graph, nvrhi::ICommandList* commandList)
    {
        FxaaConstants constants{};
        constants.TexelSize[0] = 1.0f / static_cast<float>(graph.GetWidth());
        constants.TexelSize[1] = 1.0f / static_cast<float>(graph.GetHeight());
        constants.Smooth = Smooth ? 1u : 0u;
        return Draw(graph, commandList, &constants);
    }
}
