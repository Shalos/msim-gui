#include "readback.h"

#include <algorithm>
#include <cstring>

#include <glm/gtc/packing.hpp>

#include "mse/core/log.h"

namespace mse
{
    std::optional<Image> readTexture(nvrhi::IDevice* device, nvrhi::ITexture* texture)
    {
        if(device == nullptr || texture == nullptr)
        {
            logError("render", "readTexture needs a device and a texture");
            return std::nullopt;
        }
        const nvrhi::TextureDesc& source = texture->getDesc();
        bool swapRedBlue = false;
        switch(source.format)
        {
        case nvrhi::Format::RGBA8_UNORM:
        case nvrhi::Format::SRGBA8_UNORM:
            break;
        case nvrhi::Format::BGRA8_UNORM:
        case nvrhi::Format::SBGRA8_UNORM:
            swapRedBlue = true;
            break;
        default:
            logError("render", "readTexture does not support the format of texture {}", source.debugName);
            return std::nullopt;
        }
        if(source.dimension != nvrhi::TextureDimension::Texture2D || source.sampleCount != 1)
        {
            logError("render", "readTexture needs a 2-D texture with one sample per pixel ({})", source.debugName);
            return std::nullopt;
        }

        nvrhi::TextureDesc stagingDesc;
        stagingDesc.width = source.width;
        stagingDesc.height = source.height;
        stagingDesc.format = source.format;
        stagingDesc.debugName = "readback";
        stagingDesc.initialState = nvrhi::ResourceStates::CopyDest;
        nvrhi::StagingTextureHandle staging = device->createStagingTexture(stagingDesc, nvrhi::CpuAccessMode::Read);
        nvrhi::CommandListHandle commandList = device->createCommandList();
        if(staging == nullptr || commandList == nullptr)
        {
            logError("render", "cannot create the staging texture for a {}x{} readback", source.width, source.height);
            return std::nullopt;
        }

        const nvrhi::TextureSlice slice;
        commandList->open();
        commandList->copyTexture(staging, slice, texture, slice);
        commandList->close();
        device->executeCommandList(commandList);
        device->waitForIdle();

        size_t rowPitch = 0;
        const uint8_t* mapped = static_cast<const uint8_t*>(device->mapStagingTexture(staging, slice, nvrhi::CpuAccessMode::Read, &rowPitch));
        if(mapped == nullptr || rowPitch < static_cast<uint64_t>(source.width) * 4)
        {
            logError("render", "cannot map the staging texture of a {}x{} readback", source.width, source.height);
            return std::nullopt;
        }
        Image image(source.width, source.height);
        for(uint32_t y = 0; y < source.height; ++y)
        {
            uint8_t* row = image.GetPixel(0, y);
            std::memcpy(row, mapped + static_cast<uint64_t>(y) * rowPitch, static_cast<uint64_t>(source.width) * 4);
            if(swapRedBlue)
            {
                for(uint32_t x = 0; x < source.width; ++x)
                {
                    const uint8_t blue = row[x * 4];
                    row[x * 4] = row[x * 4 + 2];
                    row[x * 4 + 2] = blue;
                }
            }
        }
        device->unmapStagingTexture(staging);
        return image;
    }

    std::optional<std::array<uint32_t, 2>> readTexturePixelUint(nvrhi::IDevice* device, nvrhi::ITexture* texture, uint32_t x, uint32_t y)
    {
        if(device == nullptr || texture == nullptr)
        {
            logError("render", "readTexturePixelUint needs a device and a texture");
            return std::nullopt;
        }
        const nvrhi::TextureDesc& source = texture->getDesc();
        if(source.format != nvrhi::Format::RG32_UINT || source.dimension != nvrhi::TextureDimension::Texture2D || source.sampleCount != 1 || x >= source.width || y >= source.height)
        {
            logError("render", "readTexturePixelUint needs an RG32_UINT 2-D texture and a pixel inside it ({}, pixel {}, {})", source.debugName, x, y);
            return std::nullopt;
        }
        nvrhi::TextureDesc stagingDesc;
        stagingDesc.width = 1;
        stagingDesc.height = 1;
        stagingDesc.format = source.format;
        stagingDesc.debugName = "pixel readback";
        stagingDesc.initialState = nvrhi::ResourceStates::CopyDest;
        nvrhi::StagingTextureHandle staging = device->createStagingTexture(stagingDesc, nvrhi::CpuAccessMode::Read);
        nvrhi::CommandListHandle commandList = device->createCommandList();
        if(staging == nullptr || commandList == nullptr)
        {
            logError("render", "cannot create the staging texture for a pixel readback");
            return std::nullopt;
        }
        nvrhi::TextureSlice sourceSlice;
        sourceSlice.x = x;
        sourceSlice.y = y;
        sourceSlice.width = 1;
        sourceSlice.height = 1;
        const nvrhi::TextureSlice targetSlice;
        commandList->open();
        commandList->copyTexture(staging, targetSlice, texture, sourceSlice);
        commandList->close();
        device->executeCommandList(commandList);
        device->waitForIdle();

        size_t rowPitch = 0;
        const void* mapped = device->mapStagingTexture(staging, targetSlice, nvrhi::CpuAccessMode::Read, &rowPitch);
        if(mapped == nullptr || rowPitch < 2 * sizeof(uint32_t))
        {
            logError("render", "cannot map the staging texture of a pixel readback");
            return std::nullopt;
        }
        std::array<uint32_t, 2> values = {};
        std::memcpy(values.data(), mapped, sizeof(values));
        device->unmapStagingTexture(staging);
        return values;
    }

    const float* FloatImage::GetPixel(uint32_t x, uint32_t y) const
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 4;
    }

    std::optional<FloatImage> readTextureFloat(nvrhi::IDevice* device, nvrhi::ITexture* texture, uint32_t mipLevel, uint32_t arraySlice)
    {
        if(device == nullptr || texture == nullptr)
        {
            logError("render", "readTextureFloat needs a device and a texture");
            return std::nullopt;
        }
        const nvrhi::TextureDesc& source = texture->getDesc();
        const bool half = source.format == nvrhi::Format::RGBA16_FLOAT;
        const bool flat = source.dimension == nvrhi::TextureDimension::Texture2D || source.dimension == nvrhi::TextureDimension::Texture2DArray || source.dimension == nvrhi::TextureDimension::TextureCube;
        if((!half && source.format != nvrhi::Format::RGBA32_FLOAT) || !flat || source.sampleCount != 1 || mipLevel >= source.mipLevels || arraySlice >= source.arraySize)
        {
            logError("render", "readTextureFloat needs an RGBA16_FLOAT or RGBA32_FLOAT texture with one sample per pixel and an image that exists ({}, level {}, slice {})", source.debugName, mipLevel, arraySlice);
            return std::nullopt;
        }
        const uint32_t width = std::max<uint32_t>(source.width >> mipLevel, 1);
        const uint32_t height = std::max<uint32_t>(source.height >> mipLevel, 1);

        nvrhi::TextureDesc stagingDesc;
        stagingDesc.width = width;
        stagingDesc.height = height;
        stagingDesc.format = source.format;
        stagingDesc.debugName = "readback";
        stagingDesc.initialState = nvrhi::ResourceStates::CopyDest;
        nvrhi::StagingTextureHandle staging = device->createStagingTexture(stagingDesc, nvrhi::CpuAccessMode::Read);
        nvrhi::CommandListHandle commandList = device->createCommandList();
        if(staging == nullptr || commandList == nullptr)
        {
            logError("render", "cannot create the staging texture for a {}x{} readback", width, height);
            return std::nullopt;
        }

        const nvrhi::TextureSlice slice;
        nvrhi::TextureSlice sourceSlice;
        sourceSlice.mipLevel = mipLevel;
        sourceSlice.arraySlice = arraySlice;
        commandList->open();
        commandList->copyTexture(staging, slice, texture, sourceSlice);
        commandList->close();
        device->executeCommandList(commandList);
        device->waitForIdle();

        const uint64_t pixelBytes = half ? 8 : 16;
        size_t rowPitch = 0;
        const uint8_t* mapped = static_cast<const uint8_t*>(device->mapStagingTexture(staging, slice, nvrhi::CpuAccessMode::Read, &rowPitch));
        if(mapped == nullptr || rowPitch < static_cast<uint64_t>(width) * pixelBytes)
        {
            logError("render", "cannot map the staging texture of a {}x{} readback", width, height);
            return std::nullopt;
        }
        FloatImage image;
        image.Width = width;
        image.Height = height;
        image.Pixels.resize(static_cast<uint64_t>(width) * height * 4);
        for(uint32_t y = 0; y < height; ++y)
        {
            const uint8_t* row = mapped + static_cast<uint64_t>(y) * rowPitch;
            float* target = image.Pixels.data() + static_cast<uint64_t>(y) * width * 4;
            if(half)
            {
                for(uint64_t i = 0; i < static_cast<uint64_t>(width) * 4; ++i)
                {
                    uint16_t bits = 0;
                    std::memcpy(&bits, row + i * 2, sizeof(bits));
                    target[i] = glm::unpackHalf1x16(bits);
                }
            }
            else
            {
                std::memcpy(target, row, static_cast<uint64_t>(width) * 16);
            }
        }
        device->unmapStagingTexture(staging);
        return image;
    }
}
