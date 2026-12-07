#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <nvrhi/nvrhi.h>

namespace mse
{
    struct RenderTargetDesc
    {
        uint32_t Width = 1;
        uint32_t Height = 1;
        nvrhi::Format ColorFormat = nvrhi::Format::RGBA8_UNORM;
        // Adds a 32-bit float depth attachment.
        bool WithDepth = false;
        std::string DebugName = "render target";
    };

    // An offscreen color (and optionally depth) target with its framebuffer. The textures rest in the ShaderResource
    // state between command lists (the depth texture in DepthWrite), so the color texture can be sampled or read back
    // without explicit transitions.
    class RenderTarget
    {
        public:
        // Returns nullptr (and logs an error) if the size is zero or the device cannot create the textures.
        static std::unique_ptr<RenderTarget> Create(nvrhi::IDevice* device, const RenderTargetDesc& desc);

        // Replaces the textures and the framebuffer by new ones of the given size; the contents are lost and handles
        // taken before are no longer the target's. Returns false (the target keeps its old size) on failure.
        bool Resize(uint32_t width, uint32_t height);

        uint32_t GetWidth() const;
        uint32_t GetHeight() const;
        nvrhi::ITexture* GetColorTexture() const;
        // nullptr without depth.
        nvrhi::ITexture* GetDepthTexture() const;
        nvrhi::IFramebuffer* GetFramebuffer() const;

        private:
        RenderTarget() = default;
        bool CreateResources(uint32_t width, uint32_t height);

        nvrhi::IDevice* mDevice = nullptr;
        RenderTargetDesc mDesc;
        nvrhi::TextureHandle mColor;
        nvrhi::TextureHandle mDepth;
        nvrhi::FramebufferHandle mFramebuffer;
    };
}
