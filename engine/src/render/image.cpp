#include "image.h"

#include <cstdlib>
#include <cstring>

#include <stb_image.h>
#include <stb_image_write.h>

#include "mse/core/fileio.h"
#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        // Largest image side accepted from a PNG file; keeps Width * Height * 4 inside 32 bits.
        constexpr uint32_t MaxImageSide = 16384;

        void appendToVector(void* context, void* data, int size)
        {
            std::vector<uint8_t>* output = static_cast<std::vector<uint8_t>*>(context);
            const uint8_t* bytes = static_cast<const uint8_t*>(data);
            if(size > 0)
            {
                output->insert(output->end(), bytes, bytes + size);
            }
        }
    }

    Image::Image(uint32_t width, uint32_t height)
        : Width(width), Height(height), Pixels(static_cast<uint64_t>(width) * height * 4, 0)
    {
    }

    bool Image::IsValid() const
    {
        return Width != 0 && Height != 0 && Pixels.size() == static_cast<uint64_t>(Width) * Height * 4;
    }

    uint8_t* Image::GetPixel(uint32_t x, uint32_t y)
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 4;
    }

    const uint8_t* Image::GetPixel(uint32_t x, uint32_t y) const
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 4;
    }

    uint32_t Image::GetRgba(uint32_t x, uint32_t y) const
    {
        const uint8_t* pixel = GetPixel(x, y);
        return (static_cast<uint32_t>(pixel[0]) << 24) | (static_cast<uint32_t>(pixel[1]) << 16) | (static_cast<uint32_t>(pixel[2]) << 8) | static_cast<uint32_t>(pixel[3]);
    }

    void Image::SetRgba(uint32_t x, uint32_t y, uint32_t rgba)
    {
        uint8_t* pixel = GetPixel(x, y);
        pixel[0] = static_cast<uint8_t>(rgba >> 24);
        pixel[1] = static_cast<uint8_t>((rgba >> 16) & 0xff);
        pixel[2] = static_cast<uint8_t>((rgba >> 8) & 0xff);
        pixel[3] = static_cast<uint8_t>(rgba & 0xff);
    }

    ImageDifference compareImages(const Image& a, const Image& b, uint32_t threshold)
    {
        ImageDifference difference;
        if(!a.IsValid() || !b.IsValid() || a.Width != b.Width || a.Height != b.Height)
        {
            return difference;
        }
        difference.Comparable = true;

        uint64_t sum = 0;
        const uint64_t pixelCount = static_cast<uint64_t>(a.Width) * a.Height;
        for(uint64_t i = 0; i < pixelCount; ++i)
        {
            uint32_t pixelMax = 0;
            for(uint32_t c = 0; c < 4; ++c)
            {
                const int32_t delta = static_cast<int32_t>(a.Pixels[i * 4 + c]) - static_cast<int32_t>(b.Pixels[i * 4 + c]);
                const uint32_t absolute = static_cast<uint32_t>(delta < 0 ? -delta : delta);
                sum += absolute;
                if(absolute > pixelMax)
                {
                    pixelMax = absolute;
                }
            }
            if(pixelMax > difference.MaxAbsolute)
            {
                difference.MaxAbsolute = pixelMax;
            }
            if(pixelMax > threshold)
            {
                ++difference.PixelsAboveThreshold;
            }
        }
        difference.MeanAbsolute = static_cast<double>(sum) / static_cast<double>(pixelCount * 4);
        return difference;
    }

    std::optional<std::vector<uint8_t>> encodePng(const Image& image)
    {
        if(!image.IsValid() || image.Width > MaxImageSide || image.Height > MaxImageSide)
        {
            logError("image", "cannot encode a {}x{} image with {} bytes as PNG", image.Width, image.Height, image.Pixels.size());
            return std::nullopt;
        }
        std::vector<uint8_t> output;
        const int result = stbi_write_png_to_func(&appendToVector, &output, static_cast<int>(image.Width), static_cast<int>(image.Height), 4, image.Pixels.data(), static_cast<int>(image.Width * 4));
        if(result == 0 || output.empty())
        {
            logError("image", "PNG encoding of a {}x{} image failed", image.Width, image.Height);
            return std::nullopt;
        }
        return output;
    }

    std::optional<Image> decodePng(std::span<const uint8_t> data)
    {
        if(data.empty() || data.size() > 0x7fffffffull)
        {
            logError("image", "cannot decode {} bytes as PNG", data.size());
            return std::nullopt;
        }
        int width = 0;
        int height = 0;
        int channels = 0;
        stbi_uc* decoded = stbi_load_from_memory(data.data(), static_cast<int>(data.size()), &width, &height, &channels, 4);
        if(decoded == nullptr)
        {
            const char* reason = stbi_failure_reason();
            logError("image", "PNG decoding failed: {}", reason != nullptr ? reason : "unknown reason");
            return std::nullopt;
        }
        std::optional<Image> image;
        if(width > 0 && height > 0 && static_cast<uint32_t>(width) <= MaxImageSide && static_cast<uint32_t>(height) <= MaxImageSide)
        {
            image.emplace(static_cast<uint32_t>(width), static_cast<uint32_t>(height));
            std::memcpy(image->Pixels.data(), decoded, image->Pixels.size());
        }
        else
        {
            logError("image", "PNG of {}x{} pixels is outside the supported size", width, height);
        }
        stbi_image_free(decoded);
        return image;
    }

    bool writePng(const std::filesystem::path& path, const Image& image)
    {
        const std::optional<std::vector<uint8_t>> encoded = encodePng(image);
        if(!encoded)
        {
            return false;
        }
        return writeBinaryFile(path, *encoded);
    }

    std::optional<Image> readPng(const std::filesystem::path& path)
    {
        const std::optional<std::vector<uint8_t>> data = readBinaryFile(path);
        if(!data)
        {
            return std::nullopt;
        }
        std::optional<Image> image = decodePng(*data);
        if(!image)
        {
            logError("image", "{} is not a readable PNG file", path.string());
        }
        return image;
    }
}
