#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include <nvrhi/nvrhi.h>

#include "mse/render/image.h"

namespace mse
{
    // Copies mip 0 of a 2-D texture to the CPU as an RGBA image. Supported formats: RGBA8_UNORM, SRGBA8_UNORM,
    // BGRA8_UNORM and SBGRA8_UNORM (the bytes are returned as stored, reordered to RGBA). The call submits a command
    // list and waits for the device, so it is for screenshots and tests, not for every frame. The texture must rest in
    // a known state (keepInitialState). Returns nothing (and logs an error) on failure.
    std::optional<Image> readTexture(nvrhi::IDevice* device, nvrhi::ITexture* texture);

    // One pixel (mip 0) of an RG32_UINT texture, as the picking buffer is: its two values. The call submits a
    // command list that copies that one pixel and waits for the device: the answer is there when the call returns,
    // at the cost of one wait. Returns nothing (and logs an error) for another format, a pixel outside the texture
    // or a failed copy.
    std::optional<std::array<uint32_t, 2>> readTexturePixelUint(nvrhi::IDevice* device, nvrhi::ITexture* texture, uint32_t x, uint32_t y);

    // A floating-point RGBA image in memory: 4 floats per pixel, rows from the top. What an HDR target holds.
    struct FloatImage
    {
        uint32_t Width = 0;
        uint32_t Height = 0;
        std::vector<float> Pixels;

        // The 4 values of the pixel in column x, row y. x < Width and y < Height.
        const float* GetPixel(uint32_t x, uint32_t y) const;
    };

    // The same for floating-point textures (RGBA16_FLOAT, RGBA32_FLOAT), without any conversion of the values:
    // tests compare an HDR target with numbers through it. `mipLevel` and `arraySlice` choose the image of a
    // texture with mips, of a texture array or of a cube map (slices 0 to 5: +X, -X, +Y, -Y, +Z, -Z).
    std::optional<FloatImage> readTextureFloat(nvrhi::IDevice* device, nvrhi::ITexture* texture, uint32_t mipLevel = 0, uint32_t arraySlice = 0);
}
