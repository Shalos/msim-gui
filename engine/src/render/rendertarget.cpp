#include "rendertarget.h"

#include "mse/core/log.h"

namespace mse
{
    std::unique_ptr<RenderTarget> RenderTarget::Create(nvrhi::IDevice* device, const RenderTargetDesc& desc)
    {
        std::unique_ptr<RenderTarget> target(new RenderTarget());
        target->mDevice = device;
        target->mDesc = desc;
        if(device == nullptr || !target->CreateResources(desc.Width, desc.Height))
        {
            return nullptr;
        }
        return target;
    }

    bool RenderTarget::Resize(uint32_t width, uint32_t height)
    {
        if(width == mDesc.Width && height == mDesc.Height)
        {
            return true;
        }
        return CreateResources(width, height);
    }

    uint32_t RenderTarget::GetWidth() const
    {
        return mDesc.Width;
    }

    uint32_t RenderTarget::GetHeight() const
    {
        return mDesc.Height;
    }

    nvrhi::ITexture* RenderTarget::GetColorTexture() const
    {
        return mColor;
    }

    nvrhi::ITexture* RenderTarget::GetDepthTexture() const
    {
        return mDepth;
    }

    nvrhi::IFramebuffer* RenderTarget::GetFramebuffer() const
    {
        return mFramebuffer;
    }

    bool RenderTarget::CreateResources(uint32_t width, uint32_t height)
    {
        if(width == 0 || height == 0)
        {
            logError("render", "a render target cannot have the size {}x{}", width, height);
            return false;
        }

        nvrhi::TextureDesc colorDesc;
        colorDesc.width = width;
        colorDesc.height = height;
        colorDesc.format = mDesc.ColorFormat;
        colorDesc.debugName = mDesc.DebugName + " color";
        colorDesc.isRenderTarget = true;
        colorDesc.isShaderResource = true;
        colorDesc.initialState = nvrhi::ResourceStates::ShaderResource;
        colorDesc.keepInitialState = true;
        nvrhi::TextureHandle color = mDevice->createTexture(colorDesc);

        nvrhi::TextureHandle depth;
        if(mDesc.WithDepth)
        {
            nvrhi::TextureDesc depthDesc;
            depthDesc.width = width;
            depthDesc.height = height;
            depthDesc.format = nvrhi::Format::D32;
            depthDesc.debugName = mDesc.DebugName + " depth";
            depthDesc.isRenderTarget = true;
            depthDesc.isShaderResource = true;
            depthDesc.initialState = nvrhi::ResourceStates::DepthWrite;
            depthDesc.keepInitialState = true;
            depth = mDevice->createTexture(depthDesc);
        }
        if(color == nullptr || (mDesc.WithDepth && depth == nullptr))
        {
            logError("render", "cannot create the textures of a {}x{} render target", width, height);
            return false;
        }

        nvrhi::FramebufferDesc framebufferDesc;
        framebufferDesc.addColorAttachment(color);
        if(depth != nullptr)
        {
            framebufferDesc.setDepthAttachment(depth);
        }
        nvrhi::FramebufferHandle framebuffer = mDevice->createFramebuffer(framebufferDesc);
        if(framebuffer == nullptr)
        {
            logError("render", "cannot create the framebuffer of a {}x{} render target", width, height);
            return false;
        }

        mColor = color;
        mDepth = depth;
        mFramebuffer = framebuffer;
        mDesc.Width = width;
        mDesc.Height = height;
        return true;
    }
}
