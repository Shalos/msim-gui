#include "imguirenderer.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include <imgui.h>

#include "engineshaders.h"
#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        // Scale and Translate of shaders/imgui.vert.
        struct PushConstants
        {
            float Scale[2];
            float Translate[2];
        };

        // ImGui's standard callback "reset the render state": nothing to do, the full state is set for every command.
        void resetRenderState(const ImDrawList*, const ImDrawCmd*)
        {
        }

        nvrhi::ITexture* toTexture(ImTextureID id)
        {
            return reinterpret_cast<nvrhi::ITexture*>(static_cast<uintptr_t>(id));  // NOLINT(performance-no-int-to-ptr): Dear ImGui's texture identifier is the pointer
        }
    }

    struct ImGuiRenderer::Impl
    {
        // A texture that was drawn with: the texture is held alive by the handle until the entry is removed.
        struct Binding
        {
            nvrhi::TextureHandle Texture;
            nvrhi::BindingSetHandle Set;
            // Created for ImGui (font atlas): lives until ImGui asks to destroy it.
            bool OwnedByImGui = false;
            bool UsedThisFrame = false;
        };

        // The pipeline depends on the formats of the framebuffer it draws into.
        struct Pipeline
        {
            nvrhi::FramebufferInfo Info;
            nvrhi::GraphicsPipelineHandle Handle;
        };

        Binding* FindBinding(nvrhi::ITexture* texture);
        Binding* GetBinding(nvrhi::ITexture* texture);
        bool UpdateTexture(ImTextureData* texture, nvrhi::ICommandList* commandList);
        void ReleaseTexture(ImTextureData* texture);
        nvrhi::IGraphicsPipeline* GetPipeline(nvrhi::IFramebuffer* framebuffer);
        bool ReserveBuffers(uint32_t vertexCount, uint32_t indexCount);
        void ReleaseUnusedBindings();

        nvrhi::IDevice* Device = nullptr;
        nvrhi::ShaderHandle VertexShader;
        nvrhi::ShaderHandle FragmentShader;
        nvrhi::InputLayoutHandle InputLayout;
        nvrhi::BindingLayoutHandle BindingLayout;
        nvrhi::SamplerHandle Sampler;
        nvrhi::BufferHandle VertexBuffer;
        nvrhi::BufferHandle IndexBuffer;
        // Sizes of the buffers in vertices and indices.
        uint32_t VertexCapacity = 0;
        uint32_t IndexCapacity = 0;
        // All draw lists of a frame, copied together before the upload.
        std::vector<ImDrawVert> Vertices;
        std::vector<ImDrawIdx> Indices;
        std::vector<Binding> Bindings;
        std::vector<Pipeline> Pipelines;
    };

    ImGuiRenderer::Impl::Binding* ImGuiRenderer::Impl::FindBinding(nvrhi::ITexture* texture)
    {
        for(Binding& binding : Bindings)
        {
            if(binding.Texture.Get() == texture)
            {
                return &binding;
            }
        }
        return nullptr;
    }

    ImGuiRenderer::Impl::Binding* ImGuiRenderer::Impl::GetBinding(nvrhi::ITexture* texture)
    {
        if(texture == nullptr)
        {
            return nullptr;
        }
        Binding* existing = FindBinding(texture);
        if(existing != nullptr)
        {
            return existing;
        }
        nvrhi::BindingSetDesc desc;
        desc.addItem(nvrhi::BindingSetItem::Texture_SRV(0, texture));
        desc.addItem(nvrhi::BindingSetItem::Sampler(1, Sampler));
        desc.addItem(nvrhi::BindingSetItem::PushConstants(0, sizeof(PushConstants)));
        Binding binding;
        binding.Texture = texture;
        binding.Set = Device->createBindingSet(desc, BindingLayout);
        if(binding.Set == nullptr)
        {
            return nullptr;
        }
        Bindings.push_back(binding);
        return &Bindings.back();
    }

    bool ImGuiRenderer::Impl::UpdateTexture(ImTextureData* texture, nvrhi::ICommandList* commandList)
    {
        if(texture->Status == ImTextureStatus_WantCreate)
        {
            if(texture->Format != ImTextureFormat_RGBA32 || texture->Width <= 0 || texture->Height <= 0)
            {
                logError("imgui", "unsupported ImGui texture ({}x{}, format {})", texture->Width, texture->Height, static_cast<int32_t>(texture->Format));
                return false;
            }
            nvrhi::TextureDesc desc;
            desc.width = static_cast<uint32_t>(texture->Width);
            desc.height = static_cast<uint32_t>(texture->Height);
            desc.format = nvrhi::Format::RGBA8_UNORM;
            desc.debugName = "imgui texture";
            desc.initialState = nvrhi::ResourceStates::ShaderResource;
            desc.keepInitialState = true;
            nvrhi::TextureHandle handle = Device->createTexture(desc);
            if(handle == nullptr)
            {
                logError("imgui", "cannot create a {}x{} texture for ImGui", texture->Width, texture->Height);
                return false;
            }
            commandList->writeTexture(handle, 0, 0, texture->GetPixels(), static_cast<uint32_t>(texture->GetPitch()));
            Binding* binding = GetBinding(handle);
            if(binding == nullptr)
            {
                logError("imgui", "cannot create the binding set of an ImGui texture");
                return false;
            }
            binding->OwnedByImGui = true;
            texture->SetTexID(ToTextureId(handle));
            texture->SetStatus(ImTextureStatus_OK);
        }
        else if(texture->Status == ImTextureStatus_WantUpdates)
        {
            // The whole texture is written again: nvrhi uploads complete mip levels, and the atlas is small.
            nvrhi::ITexture* handle = toTexture(texture->GetTexID());
            if(handle != nullptr)
            {
                commandList->writeTexture(handle, 0, 0, texture->GetPixels(), static_cast<uint32_t>(texture->GetPitch()));
            }
            texture->SetStatus(ImTextureStatus_OK);
        }
        else if(texture->Status == ImTextureStatus_WantDestroy && texture->UnusedFrames > 0)
        {
            ReleaseTexture(texture);
        }
        return true;
    }

    void ImGuiRenderer::Impl::ReleaseTexture(ImTextureData* texture)
    {
        nvrhi::ITexture* handle = toTexture(texture->GetTexID());
        if(handle != nullptr)
        {
            std::erase_if(Bindings, [handle](const Binding& binding)
                          {
                              return binding.Texture.Get() == handle;
                          });
        }
        texture->SetTexID(ImTextureID_Invalid);
        texture->SetStatus(ImTextureStatus_Destroyed);
    }

    nvrhi::IGraphicsPipeline* ImGuiRenderer::Impl::GetPipeline(nvrhi::IFramebuffer* framebuffer)
    {
        const nvrhi::FramebufferInfo& info = framebuffer->getFramebufferInfo();
        for(const Pipeline& pipeline : Pipelines)
        {
            if(pipeline.Info == info)
            {
                return pipeline.Handle;
            }
        }

        nvrhi::BlendState::RenderTarget blend;
        blend.blendEnable = true;
        blend.srcBlend = nvrhi::BlendFactor::SrcAlpha;
        blend.destBlend = nvrhi::BlendFactor::InvSrcAlpha;
        blend.srcBlendAlpha = nvrhi::BlendFactor::One;
        blend.destBlendAlpha = nvrhi::BlendFactor::InvSrcAlpha;

        nvrhi::GraphicsPipelineDesc desc;
        desc.primType = nvrhi::PrimitiveType::TriangleList;
        desc.inputLayout = InputLayout;
        desc.VS = VertexShader;
        desc.PS = FragmentShader;
        desc.bindingLayouts.push_back(BindingLayout);
        desc.renderState.blendState.targets[0] = blend;
        desc.renderState.rasterState.cullMode = nvrhi::RasterCullMode::None;
        desc.renderState.rasterState.scissorEnable = true;
        desc.renderState.depthStencilState.depthTestEnable = false;
        desc.renderState.depthStencilState.depthWriteEnable = false;
        desc.renderState.depthStencilState.stencilEnable = false;

        Pipeline pipeline;
        pipeline.Info = info;
        pipeline.Handle = Device->createGraphicsPipeline(desc, info);
        if(pipeline.Handle == nullptr)
        {
            return nullptr;
        }
        Pipelines.push_back(pipeline);
        return Pipelines.back().Handle;
    }

    bool ImGuiRenderer::Impl::ReserveBuffers(uint32_t vertexCount, uint32_t indexCount)
    {
        // Grown with room to spare, so a slowly growing user interface does not reallocate every frame.
        if(VertexBuffer == nullptr || VertexCapacity < vertexCount)
        {
            VertexCapacity = std::max<uint32_t>(vertexCount + vertexCount / 2, 4096);
            nvrhi::BufferDesc desc;
            desc.byteSize = static_cast<uint64_t>(VertexCapacity) * sizeof(ImDrawVert);
            desc.isVertexBuffer = true;
            desc.debugName = "imgui vertices";
            desc.initialState = nvrhi::ResourceStates::VertexBuffer;
            desc.keepInitialState = true;
            VertexBuffer = Device->createBuffer(desc);
        }
        if(IndexBuffer == nullptr || IndexCapacity < indexCount)
        {
            IndexCapacity = std::max<uint32_t>(indexCount + indexCount / 2, 8192);
            nvrhi::BufferDesc desc;
            desc.byteSize = static_cast<uint64_t>(IndexCapacity) * sizeof(ImDrawIdx);
            desc.isIndexBuffer = true;
            desc.debugName = "imgui indices";
            desc.initialState = nvrhi::ResourceStates::IndexBuffer;
            desc.keepInitialState = true;
            IndexBuffer = Device->createBuffer(desc);
        }
        return VertexBuffer != nullptr && IndexBuffer != nullptr;
    }

    void ImGuiRenderer::Impl::ReleaseUnusedBindings()
    {
        // Textures of the program that were not drawn this frame are let go, so the renderer does not keep them alive
        // and the list holds no more entries than a frame uses.
        std::erase_if(Bindings, [](const Binding& binding)
                      {
                          return !binding.OwnedByImGui && !binding.UsedThisFrame;
                      });
    }

    ImGuiRenderer::ImGuiRenderer()
        : mImpl(std::make_unique<Impl>())
    {
    }

    std::unique_ptr<ImGuiRenderer> ImGuiRenderer::Create(nvrhi::IDevice* device, ShaderLibrary& shaders)
    {
        if(device == nullptr || ImGui::GetCurrentContext() == nullptr)
        {
            logError("imgui", "the ImGui renderer needs a device and a current ImGui context");
            return nullptr;
        }
        std::unique_ptr<ImGuiRenderer> renderer(new ImGuiRenderer());
        Impl& impl = *renderer->mImpl;
        impl.Device = device;

        if(!shaders.Contains("imgui.vert"))
        {
            shaders.AddEmbedded(embedded::engineshaders());
        }
        impl.VertexShader = shaders.GetShader("imgui.vert", nvrhi::ShaderType::Vertex);
        impl.FragmentShader = shaders.GetShader("imgui.frag", nvrhi::ShaderType::Pixel);
        if(impl.VertexShader == nullptr || impl.FragmentShader == nullptr)
        {
            return nullptr;
        }

        // The attributes in the order of the shader's input locations.
        nvrhi::VertexAttributeDesc attributes[3];
        attributes[0].name = "POSITION";
        attributes[0].format = nvrhi::Format::RG32_FLOAT;
        attributes[0].offset = offsetof(ImDrawVert, pos);
        attributes[1].name = "TEXCOORD";
        attributes[1].format = nvrhi::Format::RG32_FLOAT;
        attributes[1].offset = offsetof(ImDrawVert, uv);
        attributes[2].name = "COLOR";
        attributes[2].format = nvrhi::Format::RGBA8_UNORM;
        attributes[2].offset = offsetof(ImDrawVert, col);
        for(nvrhi::VertexAttributeDesc& attribute : attributes)
        {
            attribute.bufferIndex = 0;
            attribute.elementStride = sizeof(ImDrawVert);
        }
        impl.InputLayout = device->createInputLayout(attributes, 3, impl.VertexShader);

        // The binding numbers of shaders/imgui.frag are used as they are: no per-type offsets.
        nvrhi::BindingLayoutDesc layoutDesc;
        layoutDesc.visibility = nvrhi::ShaderType::All;
        layoutDesc.bindingOffsets.shaderResource = 0;
        layoutDesc.bindingOffsets.sampler = 0;
        layoutDesc.bindingOffsets.constantBuffer = 0;
        layoutDesc.bindingOffsets.unorderedAccess = 0;
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(0));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Sampler(1));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::PushConstants(0, sizeof(PushConstants)));
        impl.BindingLayout = device->createBindingLayout(layoutDesc);

        nvrhi::SamplerDesc samplerDesc;
        samplerDesc.setAllFilters(true);
        samplerDesc.setAllAddressModes(nvrhi::SamplerAddressMode::Clamp);
        impl.Sampler = device->createSampler(samplerDesc);

        if(impl.InputLayout == nullptr || impl.BindingLayout == nullptr || impl.Sampler == nullptr)
        {
            logError("imgui", "cannot create the device objects of the ImGui renderer");
            return nullptr;
        }

        ImGuiIO& io = ImGui::GetIO();
        io.BackendRendererName = "mse nvrhi";
        io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasVtxOffset;
        ImGui::GetPlatformIO().DrawCallback_ResetRenderState = &resetRenderState;
        return renderer;
    }

    ImGuiRenderer::~ImGuiRenderer()
    {
        if(ImGui::GetCurrentContext() == nullptr)
        {
            return;
        }
        for(ImTextureData* texture : ImGui::GetPlatformIO().Textures)
        {
            if(texture->RefCount == 1)
            {
                mImpl->ReleaseTexture(texture);
            }
        }
        ImGuiIO& io = ImGui::GetIO();
        io.BackendRendererName = nullptr;
        io.BackendFlags &= ~(ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasVtxOffset);
        ImGui::GetPlatformIO().DrawCallback_ResetRenderState = nullptr;
    }

    uint64_t ImGuiRenderer::ToTextureId(nvrhi::ITexture* texture)
    {
        return static_cast<uint64_t>(reinterpret_cast<uintptr_t>(texture));  // Dear ImGui's texture identifier is the pointer
    }

    bool ImGuiRenderer::Render(ImDrawData* drawData, nvrhi::ICommandList* commandList, nvrhi::IFramebuffer* framebuffer)
    {
        if(drawData == nullptr || commandList == nullptr || framebuffer == nullptr)
        {
            return false;
        }
        Impl& impl = *mImpl;
        for(Impl::Binding& binding : impl.Bindings)
        {
            binding.UsedThisFrame = false;
        }

        // Texture requests come first: they are also made in frames that draw nothing.
        if(drawData->Textures != nullptr)
        {
            for(ImTextureData* texture : *drawData->Textures)
            {
                if(texture->Status != ImTextureStatus_OK && !impl.UpdateTexture(texture, commandList))
                {
                    return false;
                }
            }
        }

        const nvrhi::FramebufferInfoEx& framebufferInfo = framebuffer->getFramebufferInfo();
        const float framebufferWidth = static_cast<float>(framebufferInfo.width);
        const float framebufferHeight = static_cast<float>(framebufferInfo.height);
        if(drawData->TotalVtxCount <= 0 || drawData->TotalIdxCount <= 0 || drawData->DisplaySize.x <= 0.0f || drawData->DisplaySize.y <= 0.0f)
        {
            impl.ReleaseUnusedBindings();
            return true;
        }

        impl.Vertices.clear();
        impl.Indices.clear();
        for(const ImDrawList* drawList : drawData->CmdLists)
        {
            impl.Vertices.insert(impl.Vertices.end(), drawList->VtxBuffer.Data, drawList->VtxBuffer.Data + drawList->VtxBuffer.Size);
            impl.Indices.insert(impl.Indices.end(), drawList->IdxBuffer.Data, drawList->IdxBuffer.Data + drawList->IdxBuffer.Size);
        }
        const uint32_t vertexCount = static_cast<uint32_t>(impl.Vertices.size());
        const uint32_t indexCount = static_cast<uint32_t>(impl.Indices.size());
        // NVRHI writes a small buffer with vkCmdUpdateBuffer, whose size must be a multiple of 4, and rounds the
        // size up itself - reading up to 3 bytes past the data it was given (found by AddressSanitizer in
        // imgui_test). 16-bit indices are padded to an even count; the padding is uploaded, never drawn.
        static_assert(sizeof(ImDrawVert) % 4 == 0, "vertices are uploaded whole");
        while(impl.Indices.size() * sizeof(ImDrawIdx) % 4 != 0)
        {
            impl.Indices.push_back(0);
        }
        const uint32_t uploadedIndices = static_cast<uint32_t>(impl.Indices.size());
        nvrhi::IGraphicsPipeline* pipeline = impl.GetPipeline(framebuffer);
        if(pipeline == nullptr || !impl.ReserveBuffers(vertexCount, uploadedIndices))
        {
            logError("imgui", "cannot create the pipeline or the buffers for {} vertices and {} indices", vertexCount, indexCount);
            return false;
        }
        commandList->writeBuffer(impl.VertexBuffer, impl.Vertices.data(), static_cast<uint64_t>(vertexCount) * sizeof(ImDrawVert));
        commandList->writeBuffer(impl.IndexBuffer, impl.Indices.data(), static_cast<uint64_t>(uploadedIndices) * sizeof(ImDrawIdx));

        // Pixel (x, y) of the ImGui display goes to clip space (-1..1, y up): the top left corner to (-1, 1).
        PushConstants constants{};
        constants.Scale[0] = 2.0f / drawData->DisplaySize.x;
        constants.Scale[1] = -2.0f / drawData->DisplaySize.y;
        constants.Translate[0] = -1.0f - drawData->DisplayPos.x * constants.Scale[0];
        constants.Translate[1] = 1.0f - drawData->DisplayPos.y * constants.Scale[1];

        nvrhi::GraphicsState state;
        state.pipeline = pipeline;
        state.framebuffer = framebuffer;
        state.viewport.addViewport(nvrhi::Viewport(framebufferWidth, framebufferHeight));
        state.viewport.addScissorRect(nvrhi::Rect(static_cast<int32_t>(framebufferInfo.width), static_cast<int32_t>(framebufferInfo.height)));
        state.addVertexBuffer(nvrhi::VertexBufferBinding().setBuffer(impl.VertexBuffer).setSlot(0).setOffset(0));
        state.setIndexBuffer(nvrhi::IndexBufferBinding().setBuffer(impl.IndexBuffer).setFormat(sizeof(ImDrawIdx) == 2 ? nvrhi::Format::R16_UINT : nvrhi::Format::R32_UINT).setOffset(0));
        state.bindings.resize(1);

        uint32_t vertexOffset = 0;
        uint32_t indexOffset = 0;
        for(const ImDrawList* drawList : drawData->CmdLists)
        {
            for(const ImDrawCmd& command : drawList->CmdBuffer)
            {
                if(command.UserCallback != nullptr)
                {
                    command.UserCallback(drawList, &command);
                    continue;
                }
                // The clip rectangle in framebuffer pixels, cut to the framebuffer.
                const float clipMinX = std::max((command.ClipRect.x - drawData->DisplayPos.x) * drawData->FramebufferScale.x, 0.0f);
                const float clipMinY = std::max((command.ClipRect.y - drawData->DisplayPos.y) * drawData->FramebufferScale.y, 0.0f);
                const float clipMaxX = std::min((command.ClipRect.z - drawData->DisplayPos.x) * drawData->FramebufferScale.x, framebufferWidth);
                const float clipMaxY = std::min((command.ClipRect.w - drawData->DisplayPos.y) * drawData->FramebufferScale.y, framebufferHeight);
                if(clipMaxX <= clipMinX || clipMaxY <= clipMinY || command.ElemCount == 0)
                {
                    continue;
                }
                Impl::Binding* binding = impl.GetBinding(toTexture(command.GetTexID()));
                if(binding == nullptr)
                {
                    logError("imgui", "a draw command has no usable texture");
                    return false;
                }
                binding->UsedThisFrame = true;

                state.bindings[0] = binding->Set;
                state.viewport.scissorRects[0] = nvrhi::Rect(static_cast<int32_t>(clipMinX), static_cast<int32_t>(clipMaxX), static_cast<int32_t>(clipMinY), static_cast<int32_t>(clipMaxY));
                commandList->setGraphicsState(state);
                commandList->setPushConstants(&constants, sizeof(constants));

                nvrhi::DrawArguments arguments;
                arguments.vertexCount = command.ElemCount;
                arguments.startIndexLocation = indexOffset + command.IdxOffset;
                arguments.startVertexLocation = vertexOffset + command.VtxOffset;
                commandList->drawIndexed(arguments);
            }
            vertexOffset += static_cast<uint32_t>(drawList->VtxBuffer.Size);
            indexOffset += static_cast<uint32_t>(drawList->IdxBuffer.Size);
        }

        impl.ReleaseUnusedBindings();
        return true;
    }
}
