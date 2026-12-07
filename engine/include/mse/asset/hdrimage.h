#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace mse
{
    // Largest size of a high dynamic range image the engine decodes: an "8k" environment map. The decoded image holds
    // 12 bytes per pixel, so the limit bounds it at 384 MiB.
    inline constexpr uint32_t MaxHdrWidth = 8192;
    inline constexpr uint32_t MaxHdrHeight = 4096;

    // A high dynamic range image: linear radiance, 3 floats per pixel (red, green, blue), rows from the top, no
    // padding. As an environment it is an equirectangular (latitude-longitude) panorama: the top row is straight up
    // (+Y), the bottom row straight down, the column is the direction around the up axis (environmentDirection in
    // mse/render/shadingmath.h is the mapping).
    struct HdrImageData
    {
        uint32_t Width = 0;
        uint32_t Height = 0;
        std::vector<float> Pixels;

        HdrImageData() = default;
        // An image of the given size with every value 0.
        HdrImageData(uint32_t width, uint32_t height);

        // True if the size is not zero and Pixels holds exactly Width * Height * 3 values.
        bool IsValid() const;
        // The 3 values of the pixel in column x, row y. x < Width and y < Height.
        float* GetPixel(uint32_t x, uint32_t y);
        const float* GetPixel(uint32_t x, uint32_t y) const;
        uint64_t GetByteSize() const;
    };

    // Decodes a Radiance picture (.hdr; RGBE pixels, flat or with the run-length encoding of scanlines that every
    // current writer uses; "-Y height +X width" orientation, which is the only one in use). Returns nothing and sets
    // `error` if the data is not such a file, is cut short or damaged, or is larger than MaxHdrWidth x MaxHdrHeight.
    // Nothing is allocated before the header's size has been checked against the limits and against the bytes that
    // follow it. The header's EXPOSURE and the color primaries are not applied: values are returned as stored.
    std::optional<HdrImageData> decodeHdr(std::span<const uint8_t> data, std::string& error);

    // Encodes an image as a Radiance picture with flat (not run-length encoded) RGBE pixels: what decodeHdr reads
    // back, with each value rounded to the 8-bit mantissa it shares an exponent with (a relative error of at most
    // 1/256 of the pixel's largest channel). Negative and non-finite values are written as 0. Returns an empty list
    // for an invalid image.
    std::vector<uint8_t> encodeHdr(const HdrImageData& image);
}
