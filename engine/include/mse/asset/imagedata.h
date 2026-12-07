#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mse
{
    // Largest width or height of an image the engine decodes or builds mips for. 8192 is what every Vulkan 1.3 device
    // must support for 2-D textures (maxImageDimension2D >= 8192 in the 1.3 roadmap profile; 4096 in the base limits,
    // which the texture upload checks against the device).
    inline constexpr uint32_t MaxImageDimension = 8192;

    // An 8-bit RGBA image as texture data: 4 bytes per pixel (red, green, blue, alpha), rows from the top (the first
    // row is v = 0 of a glTF texture coordinate), no padding.
    struct ImageData
    {
        uint32_t Width = 0;
        uint32_t Height = 0;
        std::vector<uint8_t> Pixels;

        ImageData() = default;
        // An image of the given size with every byte 0.
        ImageData(uint32_t width, uint32_t height);

        // True if the size is not zero and Pixels holds exactly Width * Height * 4 bytes.
        bool IsValid() const;
        // The 4 bytes of the pixel in column x, row y. x < Width and y < Height.
        uint8_t* GetPixel(uint32_t x, uint32_t y);
        const uint8_t* GetPixel(uint32_t x, uint32_t y) const;
        uint64_t GetByteSize() const;
    };

    // The sRGB transfer functions of IEC 61966-2-1 on values in [0, 1] (clamped to it): the piecewise curve with the
    // linear segment below 0.04045 (encoded) / 0.0031308 (linear), which is what an sRGB texture format and an sRGB
    // display apply.
    double srgbToLinear(double encoded);
    double linearToSrgb(double linear);

    // Decodes a PNG or JPEG file image (the two formats of glTF 2.0) to RGBA. Returns nothing and sets `error` if
    // the data is not such an image, is damaged, or is larger than MaxImageDimension in a direction.
    std::optional<ImageData> decodeImage(std::span<const uint8_t> data, std::string& error);
    // The size a PNG or JPEG file's header states, without decoding it. False if it is no such image.
    bool readImageSize(std::span<const uint8_t> data, uint32_t& width, uint32_t& height);

    // Number of mip levels of a full chain: 1 + floor(log2(max(width, height))). 0 for an empty size.
    uint32_t getMipCount(uint32_t width, uint32_t height);

    // The mip chain of an image: level 0 is the image itself, every further level has half the size (rounded down,
    // at least 1) until 1x1. A texel of a level is the mean of the source area it covers in the level before (a box
    // filter with exact area weights, so odd sizes lose nothing). With `srgb` the three color channels are averaged
    // in linear light (decoded, averaged, encoded again) and alpha as it is; without, all four as they are.
    // Returns an empty list for an invalid image or one larger than MaxImageDimension.
    std::vector<ImageData> buildMipChain(const ImageData& image, bool srgb);
}
