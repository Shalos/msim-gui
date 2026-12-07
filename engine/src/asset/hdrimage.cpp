#include "hdrimage.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <string_view>

namespace mse
{
    namespace
    {
        // Longest header that is read: the text before the pixels of real files is some hundred bytes.
        constexpr uint64_t MaxHeaderBytes = 65536;
        // Longest run or literal count of the scanline encoding (a count byte above 128 is a run of count - 128).
        constexpr uint32_t MaxRunLength = 127;
        // Scanline widths that the run-length encoding is defined for.
        constexpr uint32_t MinRleWidth = 8;
        constexpr uint32_t MaxRleWidth = 32767;

        // The next line of the header (without its line end), or nothing at the end of the data or beyond the
        // header limit.
        bool readLine(std::span<const uint8_t> data, uint64_t& position, std::string_view& line)
        {
            const uint64_t limit = std::min<uint64_t>(data.size(), MaxHeaderBytes);
            if(position >= limit)
            {
                return false;
            }
            uint64_t end = position;
            while(end < limit && data[end] != '\n')
            {
                ++end;
            }
            if(end >= limit)
            {
                return false;
            }
            line = std::string_view(reinterpret_cast<const char*>(data.data()) + position, end - position);  // bytes as characters
            if(!line.empty() && line.back() == '\r')
            {
                line.remove_suffix(1);
            }
            position = end + 1;
            return true;
        }

        bool parseNumber(std::string_view text, uint32_t& value)
        {
            const std::from_chars_result parsed = std::from_chars(text.data(), text.data() + text.size(), value);
            return !text.empty() && parsed.ec == std::errc() && parsed.ptr == text.data() + text.size();
        }

        // "-Y <height> +X <width>"
        bool parseResolution(std::string_view line, uint32_t& width, uint32_t& height)
        {
            if(line.substr(0, 3) != "-Y ")
            {
                return false;
            }
            line.remove_prefix(3);
            const uint64_t separator = line.find(" +X ");
            if(separator == std::string_view::npos)
            {
                return false;
            }
            return parseNumber(line.substr(0, separator), height) && parseNumber(line.substr(separator + 4), width);
        }

        // Red, green, blue of an RGBE pixel: mantissa * 2^(exponent - 128 - 8); exponent 0 is black.
        void rgbeToFloat(const uint8_t* rgbe, float* rgb)
        {
            if(rgbe[3] == 0)
            {
                rgb[0] = 0.0f;
                rgb[1] = 0.0f;
                rgb[2] = 0.0f;
                return;
            }
            const float scale = std::ldexp(1.0f, static_cast<int32_t>(rgbe[3]) - 136);
            rgb[0] = static_cast<float>(rgbe[0]) * scale;
            rgb[1] = static_cast<float>(rgbe[1]) * scale;
            rgb[2] = static_cast<float>(rgbe[2]) * scale;
        }
    }

    HdrImageData::HdrImageData(uint32_t width, uint32_t height)
        : Width(width), Height(height), Pixels(static_cast<uint64_t>(width) * height * 3, 0.0f)
    {
    }

    bool HdrImageData::IsValid() const
    {
        return Width != 0 && Height != 0 && Pixels.size() == static_cast<uint64_t>(Width) * Height * 3;
    }

    float* HdrImageData::GetPixel(uint32_t x, uint32_t y)
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 3;
    }

    const float* HdrImageData::GetPixel(uint32_t x, uint32_t y) const
    {
        return Pixels.data() + (static_cast<uint64_t>(y) * Width + x) * 3;
    }

    uint64_t HdrImageData::GetByteSize() const
    {
        return Pixels.size() * sizeof(float);
    }

    std::optional<HdrImageData> decodeHdr(std::span<const uint8_t> data, std::string& error)
    {
        error.clear();
        uint64_t position = 0;
        std::string_view line;
        if(!readLine(data, position, line) || (line != "#?RADIANCE" && line != "#?RGBE"))
        {
            error = "not a Radiance picture (.hdr): the file does not start with #?RADIANCE";
            return std::nullopt;
        }
        // The header's variables up to the empty line. The format must be RGBE (XYZE files hold another color space).
        bool format = false;
        while(true)  //ends: every round consumes a line, and readLine fails at the header limit
        {
            if(!readLine(data, position, line))
            {
                error = "the header of the Radiance picture does not end";
                return std::nullopt;
            }
            if(line.empty())
            {
                break;
            }
            if(line.substr(0, 7) == "FORMAT=")
            {
                if(line != "FORMAT=32-bit_rle_rgbe")
                {
                    error = "the Radiance picture is not in the format 32-bit_rle_rgbe";
                    return std::nullopt;
                }
                format = true;
            }
        }
        if(!format)
        {
            error = "the header of the Radiance picture names no format";
            return std::nullopt;
        }
        uint32_t width = 0;
        uint32_t height = 0;
        if(!readLine(data, position, line) || !parseResolution(line, width, height))
        {
            error = "the Radiance picture has no resolution line of the form '-Y <height> +X <width>'";
            return std::nullopt;
        }
        if(width == 0 || height == 0 || width > MaxHdrWidth || height > MaxHdrHeight)
        {
            error = "the Radiance picture is empty or larger than " + std::to_string(MaxHdrWidth) + "x" + std::to_string(MaxHdrHeight) + " (" + std::to_string(width) + "x" + std::to_string(height) + ")";
            return std::nullopt;
        }
        // Before anything is allocated: the bytes that are left must be able to hold the picture. A run-length
        // encoded scanline takes at least its 4 marker bytes and 2 bytes for every 127 values of its 4 components;
        // a flat one 4 bytes per pixel, which is more.
        const uint64_t remaining = data.size() - position;
        const bool rleWidth = width >= MinRleWidth && width <= MaxRleWidth;
        const uint64_t smallestScanline = rleWidth ? 4 + 4 * 2 * static_cast<uint64_t>((width + MaxRunLength - 1) / MaxRunLength) : static_cast<uint64_t>(width) * 4;
        if(remaining / height < smallestScanline)
        {
            error = "the Radiance picture is cut short: " + std::to_string(remaining) + " bytes cannot hold " + std::to_string(width) + "x" + std::to_string(height) + " pixels";
            return std::nullopt;
        }

        HdrImageData image(width, height);
        std::vector<uint8_t> scanline(static_cast<uint64_t>(width) * 4);
        for(uint32_t y = 0; y < height; ++y)
        {
            if(data.size() - position < 4)
            {
                error = "the Radiance picture is cut short in scanline " + std::to_string(y);
                return std::nullopt;
            }
            const uint8_t* start = data.data() + position;
            const bool encoded = rleWidth && start[0] == 2 && start[1] == 2 && (start[2] & 0x80) == 0;
            if(encoded)
            {
                if((static_cast<uint32_t>(start[2]) << 8 | start[3]) != width)
                {
                    error = "scanline " + std::to_string(y) + " of the Radiance picture states another width";
                    return std::nullopt;
                }
                position += 4;
                // The four components one after the other, each as runs and literals.
                for(uint32_t component = 0; component < 4; ++component)
                {
                    uint32_t x = 0;
                    while(x < width)  //ends: every round advances x by at least 1 or returns
                    {
                        if(data.size() - position < 2)
                        {
                            error = "the Radiance picture is cut short in scanline " + std::to_string(y);
                            return std::nullopt;
                        }
                        uint32_t count = data[position++];
                        const bool run = count > 128;
                        count = run ? count - 128 : count;
                        if(count == 0 || count > width - x)
                        {
                            error = "scanline " + std::to_string(y) + " of the Radiance picture has a run beyond its width";
                            return std::nullopt;
                        }
                        if(run)
                        {
                            const uint8_t value = data[position++];
                            for(uint32_t i = 0; i < count; ++i)
                            {
                                scanline[static_cast<uint64_t>(x + i) * 4 + component] = value;
                            }
                        }
                        else
                        {
                            if(data.size() - position < count)
                            {
                                error = "the Radiance picture is cut short in scanline " + std::to_string(y);
                                return std::nullopt;
                            }
                            for(uint32_t i = 0; i < count; ++i)
                            {
                                scanline[static_cast<uint64_t>(x + i) * 4 + component] = data[position + i];
                            }
                            position += count;
                        }
                        x += count;
                    }
                }
            }
            else
            {
                // A flat scanline. The old run-length encoding (a pixel of mantissas 1, 1, 1 repeats the one
                // before) has not been written by any tool for decades and is not read: such a pixel is taken
                // as it stands.
                const uint64_t bytes = static_cast<uint64_t>(width) * 4;
                if(data.size() - position < bytes)
                {
                    error = "the Radiance picture is cut short in scanline " + std::to_string(y);
                    return std::nullopt;
                }
                std::copy(start, start + bytes, scanline.begin());
                position += bytes;
            }
            float* row = image.GetPixel(0, y);
            for(uint32_t x = 0; x < width; ++x)
            {
                rgbeToFloat(scanline.data() + static_cast<uint64_t>(x) * 4, row + static_cast<uint64_t>(x) * 3);
            }
        }
        return image;
    }

    std::vector<uint8_t> encodeHdr(const HdrImageData& image)
    {
        std::vector<uint8_t> data;
        if(!image.IsValid())
        {
            return data;
        }
        const std::string header = "#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y " + std::to_string(image.Height) + " +X " + std::to_string(image.Width) + "\n";
        data.reserve(header.size() + static_cast<uint64_t>(image.Width) * image.Height * 4);
        data.insert(data.end(), header.begin(), header.end());
        for(uint64_t i = 0; i + 2 < image.Pixels.size(); i += 3)
        {
            float rgb[3];
            for(uint32_t c = 0; c < 3; ++c)
            {
                const float value = image.Pixels[i + c];
                rgb[c] = std::isfinite(value) && value > 0.0f ? value : 0.0f;
            }
            const float largest = std::max(rgb[0], std::max(rgb[1], rgb[2]));
            uint8_t rgbe[4] = {0, 0, 0, 0};
            //below 2^-128 a value has no RGBE form: black
            if(largest > 1e-38f)
            {
                int32_t exponent = 0;
                //largest = fraction * 2^exponent with fraction in [0.5, 1)
                const float fraction = std::frexp(largest, &exponent);
                int32_t shared = exponent;
                //the mantissa of the largest channel may round up to 256: one exponent more
                if(std::lround(fraction * 256.0f) >= 256)
                {
                    ++shared;
                }
                if(shared + 128 >= 1 && shared + 128 <= 255)
                {
                    const float scale = std::ldexp(1.0f, 8 - shared);
                    for(uint32_t c = 0; c < 3; ++c)
                    {
                        rgbe[c] = static_cast<uint8_t>(std::clamp<int64_t>(std::lround(rgb[c] * scale), 0, 255));
                    }
                    rgbe[3] = static_cast<uint8_t>(shared + 128);
                }
            }
            //a flat pixel that starts with 2, 2 and a small third byte would read as the marker of an encoded
            //scanline at the start of a row; one step of red avoids it (an error of 1/256 of the pixel)
            if(i % (static_cast<uint64_t>(image.Width) * 3) == 0 && rgbe[0] == 2 && rgbe[1] == 2 && (rgbe[2] & 0x80) == 0)
            {
                rgbe[0] = 3;
            }
            data.insert(data.end(), rgbe, rgbe + 4);
        }
        return data;
    }
}
