#include "imagedata.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <stb_image.h>

namespace mse
{
    namespace
    {
        // The weights with which the source texels of one axis go into the destination texels: destination i covers
        // the source interval [i * s / d, (i + 1) * s / d).
        struct AxisWeights
        {
            std::vector<uint32_t> First;  // per destination texel: its first source texel
            std::vector<uint32_t> Count;  // per destination texel: number of source texels
            std::vector<float> Weights;  // per destination texel MaxTaps weights, summing to 1
            uint32_t MaxTaps = 0;
        };

        AxisWeights makeAxisWeights(uint32_t source, uint32_t destination)
        {
            AxisWeights axis;
            const double scale = static_cast<double>(source) / static_cast<double>(destination);
            // d = max(1, s / 2), so s / d is 2 for an even s, between 2 and 3 for an odd one, and s itself only
            // when the other direction is still shrinking (d = s = 1). ceil(s / d) + 1 source texels can overlap.
            axis.MaxTaps = static_cast<uint32_t>(std::ceil(scale)) + 1;
            axis.First.resize(destination);
            axis.Count.resize(destination);
            axis.Weights.assign(static_cast<uint64_t>(destination) * axis.MaxTaps, 0.0f);
            for(uint32_t i = 0; i < destination; ++i)
            {
                const double start = i * scale;
                const double end = (i + 1) * scale;
                const uint32_t first = static_cast<uint32_t>(std::floor(start));
                const uint32_t last = std::min(source - 1, static_cast<uint32_t>(std::ceil(end)) - 1);
                axis.First[i] = first;
                axis.Count[i] = last - first + 1;
                for(uint32_t k = first; k <= last; ++k)
                {
                    const double overlap = std::min(end, static_cast<double>(k) + 1.0) - std::max(start, static_cast<double>(k));
                    axis.Weights[static_cast<uint64_t>(i) * axis.MaxTaps + (k - first)] = static_cast<float>(std::max(0.0, overlap) / scale);
                }
            }
            return axis;
        }

        uint8_t toByte(double value)
        {
            return static_cast<uint8_t>(std::lround(std::clamp(value, 0.0, 1.0) * 255.0));
        }
    }

    ImageData::ImageData(uint32_t width, uint32_t height)
        : Width(width), Height(height), Pixels(static_cast<uint64_t>(width) * height * 4, 0)
    {
    }

    bool ImageData::IsValid() const
    {
        return Width != 0 && Height != 0 && Pixels.size() == static_cast<uint64_t>(Width) * Height * 4;
    }

    uint8_t* ImageData::GetPixel(uint32_t x, uint32_t y)
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 4;
    }

    const uint8_t* ImageData::GetPixel(uint32_t x, uint32_t y) const
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 4;
    }

    uint64_t ImageData::GetByteSize() const
    {
        return Pixels.size();
    }

    double srgbToLinear(double encoded)
    {
        const double c = std::clamp(encoded, 0.0, 1.0);
        return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
    }

    double linearToSrgb(double linear)
    {
        const double c = std::clamp(linear, 0.0, 1.0);
        return c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
    }

    bool readImageSize(std::span<const uint8_t> data, uint32_t& width, uint32_t& height)
    {
        width = 0;
        height = 0;
        if(data.empty() || data.size() > 0x7fffffffu)
        {
            return false;
        }
        int32_t w = 0;
        int32_t h = 0;
        int32_t channels = 0;
        if(stbi_info_from_memory(data.data(), static_cast<int32_t>(data.size()), &w, &h, &channels) == 0 || w <= 0 || h <= 0)
        {
            return false;
        }
        width = static_cast<uint32_t>(w);
        height = static_cast<uint32_t>(h);
        return true;
    }

    std::optional<ImageData> decodeImage(std::span<const uint8_t> data, std::string& error)
    {
        error.clear();
        // stb_image takes the length as a signed 32-bit number.
        if(data.empty() || data.size() > 0x7fffffffu)
        {
            error = "the image data is empty or larger than 2 GiB";
            return std::nullopt;
        }
        const int32_t length = static_cast<int32_t>(data.size());
        int32_t width = 0;
        int32_t height = 0;
        int32_t channels = 0;
        // The size is read first, so that an image made to be huge is refused before anything is allocated for it.
        if(stbi_info_from_memory(data.data(), length, &width, &height, &channels) == 0)
        {
            error = "not a PNG or JPEG image";
            return std::nullopt;
        }
        if(width <= 0 || height <= 0 || static_cast<uint32_t>(width) > MaxImageDimension || static_cast<uint32_t>(height) > MaxImageDimension)
        {
            error = "the image is " + std::to_string(width) + "x" + std::to_string(height) + "; the largest supported size is " + std::to_string(MaxImageDimension) + " in each direction";
            return std::nullopt;
        }
        stbi_uc* pixels = stbi_load_from_memory(data.data(), length, &width, &height, &channels, 4);
        if(pixels == nullptr)
        {
            const char* reason = stbi_failure_reason();
            error = std::string("the image cannot be decoded: ") + (reason != nullptr ? reason : "unknown reason");
            return std::nullopt;
        }
        ImageData image;
        image.Width = static_cast<uint32_t>(width);
        image.Height = static_cast<uint32_t>(height);
        image.Pixels.assign(pixels, pixels + static_cast<uint64_t>(image.Width) * image.Height * 4);
        stbi_image_free(pixels);
        return image;
    }

    uint32_t getMipCount(uint32_t width, uint32_t height)
    {
        uint32_t size = std::max(width, height);
        uint32_t count = 0;
        while(size != 0)
        {
            ++count;
            size >>= 1;
        }
        return count;
    }

    std::vector<ImageData> buildMipChain(const ImageData& image, bool srgb)
    {
        std::vector<ImageData> chain;
        if(!image.IsValid() || image.Width > MaxImageDimension || image.Height > MaxImageDimension)
        {
            return chain;
        }
        std::array<float, 256> decode{};
        for(uint32_t i = 0; i < 256; ++i)
        {
            decode[i] = static_cast<float>(srgb ? srgbToLinear(i / 255.0) : i / 255.0);
        }

        const uint32_t count = getMipCount(image.Width, image.Height);
        chain.reserve(count);
        chain.push_back(image);
        // The level before, as floats (color channels in linear light with `srgb`): every level is filtered from
        // unrounded values, so rounding errors do not add up down the chain.
        std::vector<float> previous(image.Pixels.size());
        for(uint64_t i = 0; i < image.Pixels.size(); ++i)
        {
            previous[i] = (i % 4 == 3) ? static_cast<float>(image.Pixels[i]) / 255.0f : decode[image.Pixels[i]];
        }
        uint32_t width = image.Width;
        uint32_t height = image.Height;
        for(uint32_t level = 1; level < count; ++level)  //bounded by getMipCount: at most 14 levels
        {
            const uint32_t nextWidth = std::max(1u, width / 2);
            const uint32_t nextHeight = std::max(1u, height / 2);
            const AxisWeights columns = makeAxisWeights(width, nextWidth);
            const AxisWeights rows = makeAxisWeights(height, nextHeight);
            // horizontal pass: width x height -> nextWidth x height
            std::vector<float> narrowed(static_cast<uint64_t>(nextWidth) * height * 4);
            for(uint32_t y = 0; y < height; ++y)
            {
                for(uint32_t x = 0; x < nextWidth; ++x)
                {
                    float sum[4] = {};
                    for(uint32_t k = 0; k < columns.Count[x]; ++k)
                    {
                        const float weight = columns.Weights[static_cast<uint64_t>(x) * columns.MaxTaps + k];
                        const float* source = previous.data() + (static_cast<uint64_t>(y) * width + columns.First[x] + k) * 4;
                        for(uint32_t c = 0; c < 4; ++c)
                        {
                            sum[c] += weight * source[c];
                        }
                    }
                    float* target = narrowed.data() + (static_cast<uint64_t>(y) * nextWidth + x) * 4;
                    for(uint32_t c = 0; c < 4; ++c)
                    {
                        target[c] = sum[c];
                    }
                }
            }
            // vertical pass: nextWidth x height -> nextWidth x nextHeight
            std::vector<float> next(static_cast<uint64_t>(nextWidth) * nextHeight * 4);
            for(uint32_t y = 0; y < nextHeight; ++y)
            {
                for(uint32_t x = 0; x < nextWidth; ++x)
                {
                    float sum[4] = {};
                    for(uint32_t k = 0; k < rows.Count[y]; ++k)
                    {
                        const float weight = rows.Weights[static_cast<uint64_t>(y) * rows.MaxTaps + k];
                        const float* source = narrowed.data() + (static_cast<uint64_t>(rows.First[y] + k) * nextWidth + x) * 4;
                        for(uint32_t c = 0; c < 4; ++c)
                        {
                            sum[c] += weight * source[c];
                        }
                    }
                    float* target = next.data() + (static_cast<uint64_t>(y) * nextWidth + x) * 4;
                    for(uint32_t c = 0; c < 4; ++c)
                    {
                        target[c] = sum[c];
                    }
                }
            }

            ImageData mip(nextWidth, nextHeight);
            for(uint64_t i = 0; i < next.size(); ++i)
            {
                const double value = static_cast<double>(next[i]);
                mip.Pixels[i] = toByte((srgb && i % 4 != 3) ? linearToSrgb(value) : value);
            }
            chain.push_back(std::move(mip));
            previous = std::move(next);
            width = nextWidth;
            height = nextHeight;
        }
        return chain;
    }
}
