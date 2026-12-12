#include "outputformat.h"

#include <bit>
#include <charconv>
#include <cmath>
#include <unordered_set>

namespace mse
{
    namespace
    {
        std::string_view trimAscii(std::string_view text)
        {
            while(!text.empty() && (text.front() == ' ' || text.front() == '\t' || text.front() == '\r' || text.front() == '\n'))
            {
                text.remove_prefix(1);
            }
            while(!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r' || text.back() == '\n'))
            {
                text.remove_suffix(1);
            }
            return text;
        }

        void appendUint64(std::string& out, uint64_t value)
        {
            char buffer[32];
            const std::to_chars_result res = std::to_chars(buffer, buffer + sizeof(buffer), value);
            if(res.ec == std::errc())
            {
                out.append(buffer, res.ptr);
            }
        }

        void appendDouble(std::string& out, double value, bool jsonMode)
        {
            if(!std::isfinite(value))
            {
                if(jsonMode)
                {
                    out.append("null");
                }
                else if(std::isnan(value))
                {
                    out.append("nan");
                }
                else
                {
                    out.append(value < 0.0 ? "-inf" : "inf");
                }
                return;
            }
            if(value == 0.0)
            {
                value = 0.0;
            }
            char buffer[48];
            const std::to_chars_result res = std::to_chars(buffer, buffer + sizeof(buffer), value);
            if(res.ec == std::errc())
            {
                out.append(buffer, res.ptr);
            }
            else
            {
                out.append(jsonMode ? "null" : "0");
            }
        }

        void appendCsvField(std::string& out, std::string_view text, char delimiter)
        {
            bool needsQuotes = false;
            for(const char c : text)
            {
                if(c == delimiter || c == '"' || c == '\n' || c == '\r')
                {
                    needsQuotes = true;
                    break;
                }
            }
            if(!needsQuotes)
            {
                out.append(text);
                return;
            }
            out.push_back('"');
            for(const char c : text)
            {
                if(c == '"')
                {
                    out.push_back('"');
                }
                out.push_back(c);
            }
            out.push_back('"');
        }

        void appendJsonString(std::string& out, std::string_view text)
        {
            static constexpr char Hex[] = "0123456789abcdef";
            out.push_back('"');
            for(const char raw : text)
            {
                const unsigned char c = static_cast<unsigned char>(raw);
                switch(c)
                {
                case '"':
                    out.append("\\\"");
                    break;
                case '\\':
                    out.append("\\\\");
                    break;
                case '\b':
                    out.append("\\b");
                    break;
                case '\f':
                    out.append("\\f");
                    break;
                case '\n':
                    out.append("\\n");
                    break;
                case '\r':
                    out.append("\\r");
                    break;
                case '\t':
                    out.append("\\t");
                    break;
                default:
                    if(c < 0x20u)
                    {
                        out.append("\\u00");
                        out.push_back(Hex[(c >> 4) & 0x0fu]);
                        out.push_back(Hex[c & 0x0fu]);
                    }
                    else
                    {
                        out.push_back(raw);
                    }
                    break;
                }
            }
            out.push_back('"');
        }

        void appendLe16(std::vector<uint8_t>& out, uint16_t value)
        {
            out.push_back(static_cast<uint8_t>(value & 0xffu));
            out.push_back(static_cast<uint8_t>((value >> 8) & 0xffu));
        }

        void appendLe32(std::vector<uint8_t>& out, uint32_t value)
        {
            out.push_back(static_cast<uint8_t>(value & 0xffu));
            out.push_back(static_cast<uint8_t>((value >> 8) & 0xffu));
            out.push_back(static_cast<uint8_t>((value >> 16) & 0xffu));
            out.push_back(static_cast<uint8_t>((value >> 24) & 0xffu));
        }

        void appendLe64(std::vector<uint8_t>& out, uint64_t value)
        {
            for(uint32_t shift = 0; shift < 64; shift += 8)
            {
                out.push_back(static_cast<uint8_t>((value >> shift) & 0xffu));
            }
        }
    }

    std::string_view getBlockOutputFormatName(BlockOutputFormat format)
    {
        switch(format)
        {
        case BlockOutputFormat::CSV:
            return "csv";
        case BlockOutputFormat::TSV:
            return "tsv";
        case BlockOutputFormat::JSON_OBJECT:
            return "json_object";
        case BlockOutputFormat::JSON_ARRAY:
            return "json_array";
        case BlockOutputFormat::BINARY_F64:
            return "binary_f64";
        case BlockOutputFormat::BINARY_F32:
            return "binary_f32";
        }
        return "csv";
    }

    OutputChannelSpec resolveOutputChannels(std::span<const std::string> inferredLabels, std::string_view outputFieldsOverride)
    {
        std::vector<std::string> overrides;
        if(!outputFieldsOverride.empty())
        {
            uint64_t start = 0;
            while(start <= outputFieldsOverride.size())
            {
                const uint64_t comma = outputFieldsOverride.find(',', start);
                const std::string_view piece = comma == std::string_view::npos ? outputFieldsOverride.substr(start) : outputFieldsOverride.substr(start, comma - start);
                overrides.emplace_back(trimAscii(piece));
                if(comma == std::string_view::npos)
                {
                    break;
                }
                start = comma + 1;
            }
        }
        OutputChannelSpec spec;
        spec.Names.reserve(inferredLabels.size());
        std::unordered_set<std::string> seen;
        seen.reserve(inferredLabels.size() * 2u + 1u);
        for(uint64_t i = 0; i < inferredLabels.size(); ++i)
        {
            std::string base;
            if(i < overrides.size() && !overrides[i].empty())
            {
                base = overrides[i];
            }
            else if(!inferredLabels[i].empty())
            {
                base = inferredLabels[i];
            }
            else
            {
                base = "ch" + std::to_string(i + 1u);
            }
            std::string unique = base;
            uint32_t suffix = 2u;
            while(!seen.insert(unique).second)
            {
                unique = base + "_" + std::to_string(suffix++);
            }
            spec.Names.push_back(std::move(unique));
        }
        return spec;
    }

    void decodeEscapeDelimiter(std::string_view raw, std::string& out)
    {
        out.clear();
        for(uint64_t i = 0; i < raw.size(); ++i)
        {
            if(raw[i] == '\\' && i + 1 < raw.size())
            {
                const char next = raw[i + 1];
                if(next == 'n')
                {
                    out.push_back('\n');
                    ++i;
                    continue;
                }
                if(next == 'r')
                {
                    out.push_back('\r');
                    ++i;
                    continue;
                }
                if(next == 't')
                {
                    out.push_back('\t');
                    ++i;
                    continue;
                }
                if(next == '\\')
                {
                    out.push_back('\\');
                    ++i;
                    continue;
                }
            }
            out.push_back(raw[i]);
        }
    }

    void formatCsvHeader(std::span<const std::string> channels, bool includeTime, char delimiter, std::string& out)
    {
        out.clear();
        bool first = true;
        if(includeTime)
        {
            out.append("time");
            first = false;
        }
        for(const std::string& name : channels)
        {
            if(!first)
            {
                out.push_back(delimiter);
            }
            appendCsvField(out, name, delimiter);
            first = false;
        }
        out.push_back('\n');
    }

    void formatCsvRow(double time, std::span<const double> values, bool includeTime, char delimiter, std::string& out)
    {
        out.clear();
        bool first = true;
        if(includeTime)
        {
            appendDouble(out, time, false);
            first = false;
        }
        for(const double value : values)
        {
            if(!first)
            {
                out.push_back(delimiter);
            }
            appendDouble(out, value, false);
            first = false;
        }
        out.push_back('\n');
    }

    void formatJsonObject(double time, uint64_t step, std::span<const std::string> channels, std::span<const double> values, bool includeTime, std::string& out)
    {
        out.clear();
        out.push_back('{');
        if(includeTime)
        {
            out.append("\"t\":");
            appendDouble(out, time, true);
            out.push_back(',');
        }
        out.append("\"step\":");
        appendUint64(out, step);
        out.append(",\"signals\":{");
        const uint64_t count = values.size();
        for(uint64_t i = 0; i < count; ++i)
        {
            if(i > 0)
            {
                out.push_back(',');
            }
            if(i < channels.size())
            {
                appendJsonString(out, channels[i]);
            }
            else
            {
                out.append("\"ch");
                appendUint64(out, i + 1u);
                out.push_back('"');
            }
            out.push_back(':');
            appendDouble(out, values[i], true);
        }
        out.append("}}\n");
    }

    void formatJsonArray(double time, uint64_t step, std::span<const double> values, bool includeTime, std::string& out)
    {
        out.clear();
        if(includeTime)
        {
            out.append("{\"t\":");
            appendDouble(out, time, true);
            out.append(",\"step\":");
            appendUint64(out, step);
            out.append(",\"values\":[");
        }
        else
        {
            out.push_back('[');
        }
        for(uint64_t i = 0; i < values.size(); ++i)
        {
            if(i > 0)
            {
                out.push_back(',');
            }
            appendDouble(out, values[i], true);
        }
        out.append(includeTime ? "]}\n" : "]\n");
    }

    void formatBinaryFrame(double time, uint64_t step, std::span<const double> values, bool includeTime, bool float32, std::vector<uint8_t>& out)
    {
        out.clear();
        out.push_back(static_cast<uint8_t>(BinaryFrameMagic[0]));
        out.push_back(static_cast<uint8_t>(BinaryFrameMagic[1]));
        out.push_back(static_cast<uint8_t>(BinaryFrameMagic[2]));
        out.push_back(static_cast<uint8_t>(BinaryFrameMagic[3]));
        out.push_back(BinaryFrameVersion);
        const uint8_t flags = static_cast<uint8_t>((float32 ? BinaryFlagFloat32 : 0u) | (includeTime ? BinaryFlagIncludeTime : 0u));
        out.push_back(flags);
        appendLe16(out, static_cast<uint16_t>(values.size()));
        appendLe64(out, step);
        if(includeTime)
        {
            appendLe64(out, std::bit_cast<uint64_t>(time));
        }
        if(float32)
        {
            for(const double value : values)
            {
                const float f = static_cast<float>(value);
                appendLe32(out, std::bit_cast<uint32_t>(f));
            }
        }
        else
        {
            for(const double value : values)
            {
                appendLe64(out, std::bit_cast<uint64_t>(value));
            }
        }
    }
}
