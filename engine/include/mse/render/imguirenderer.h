#pragma once

#include <cstdint>
#include <memory>

#include <nvrhi/nvrhi.h>

#include "mse/render/shaderlibrary.h"

struct ImDrawData;
struct ImTextureData;

namespace mse
{
    // Dear ImGui renderer back end on nvrhi. It implements ImGui's texture protocol (ImGuiBackendFlags_RendererHasTextures:
    // the font atlas is created and updated on request) and large meshes (ImGuiBackendFlags_RendererHasVtxOffset).
    // A texture of the program is shown by passing its nvrhi::ITexture* as the ImTextureID (ImGuiRenderer::ToTextureId);
    // the texture must stay alive until the frame has been rendered and rest in the ShaderResource state.
    // Colors are written as ImGui gives them (sRGB values into a UNORM target).
    class ImGuiRenderer
    {
        public:
        // Needs a current ImGui context; sets the back end flags and name. Registers its shaders ("imgui.vert",
        // "imgui.frag") in the library if they are not there yet. Returns nullptr (and logs an error) on failure.
        static std::unique_ptr<ImGuiRenderer> Create(nvrhi::IDevice* device, ShaderLibrary& shaders);
        // Releases the textures of the ImGui context (it must still be current).
        ~ImGuiRenderer();
        ImGuiRenderer(const ImGuiRenderer&) = delete;
        ImGuiRenderer& operator=(const ImGuiRenderer&) = delete;

        // Draws the result of ImGui::Render into the framebuffer. The command list must be open; the graphics state is
        // left changed. Returns false (and logs an error) if a resource could not be created.
        bool Render(ImDrawData* drawData, nvrhi::ICommandList* commandList, nvrhi::IFramebuffer* framebuffer);

        static uint64_t ToTextureId(nvrhi::ITexture* texture);

        private:
        struct Impl;

        ImGuiRenderer();

        std::unique_ptr<Impl> mImpl;
    };
}
