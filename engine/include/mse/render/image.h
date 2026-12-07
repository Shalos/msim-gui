#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <vector>

namespace mse
{
    // An 8-bit RGBA image in memory: 4 bytes per pixel (red, green, blue, alpha), rows from the top, no padding.
    // Screenshots, texture readbacks and the golden images of the render tests use it.
    struct Image
    {
        uint32_t Width = 0;
        uint32_t Height = 0;
        std::vector<uint8_t> Pixels;

        Image() = default;
        // An image of the given size with every byte 0.
        Image(uint32_t width, uint32_t height);

        // True if the size is not zero and Pixels holds exactly Width * Height * 4 bytes.
        bool IsValid() const;
        // The 4 bytes of the pixel in column x, row y. x < Width and y < Height.
        uint8_t* GetPixel(uint32_t x, uint32_t y);
        const uint8_t* GetPixel(uint32_t x, uint32_t y) const;
        // The pixel as 0xRRGGBBAA.
        uint32_t GetRgba(uint32_t x, uint32_t y) const;
        void SetRgba(uint32_t x, uint32_t y, uint32_t rgba);
    };

    // How far two images are apart, over all four channels of all pixels.
    struct ImageDifference
    {
        // False if the sizes differ or an image is not valid; the other fields are then 0.
        bool Comparable = false;
        // Largest absolute difference of a channel value (0 to 255).
        uint32_t MaxAbsolute = 0;
        // Mean absolute difference of the channel values.
        double MeanAbsolute = 0.0;
        // Number of pixels in which at least one channel differs by more than the threshold passed to compareImages.
        uint32_t PixelsAboveThreshold = 0;
    };

    ImageDifference compareImages(const Image& a, const Image& b, uint32_t threshold = 0);

    // PNG, 8-bit RGBA. Decoding accepts any PNG and converts it to RGBA. The functions return nothing or false (and
    // log an error) on failure.
    std::optional<std::vector<uint8_t>> encodePng(const Image& image);
    std::optional<Image> decodePng(std::span<const uint8_t> data);
    bool writePng(const std::filesystem::path& path, const Image& image);
    std::optional<Image> readPng(const std::filesystem::path& path);
}
