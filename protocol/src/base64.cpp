#include "base64.h"

#include <array>

namespace mse::protocol
{
    namespace
    {
        constexpr std::string_view Alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

        // The value of a character of the alphabet, or 255.
        std::array<uint8_t, 256> makeValues()
        {
            std::array<uint8_t, 256> values{};
            values.fill(255);
            for(uint32_t i = 0; i < Alphabet.size(); ++i)
            {
                values[static_cast<uint8_t>(Alphabet[i])] = static_cast<uint8_t>(i);
            }
            return values;
        }
    }

    uint64_t getBase64Length(uint64_t bytes)
    {
        return (bytes + 2) / 3 * 4;
    }

    std::string encodeBase64(std::span<const uint8_t> data)
    {
        std::string text;
        text.reserve(getBase64Length(data.size()));
        uint64_t i = 0;
        for(; i + 3 <= data.size(); i += 3)
        {
            const uint32_t group = (static_cast<uint32_t>(data[i]) << 16) | (static_cast<uint32_t>(data[i + 1]) << 8) | data[i + 2];
            text += Alphabet[(group >> 18) & 63];
            text += Alphabet[(group >> 12) & 63];
            text += Alphabet[(group >> 6) & 63];
            text += Alphabet[group & 63];
        }
        const uint64_t rest = data.size() - i;
        if(rest == 1)
        {
            const uint32_t group = static_cast<uint32_t>(data[i]) << 16;
            text += Alphabet[(group >> 18) & 63];
            text += Alphabet[(group >> 12) & 63];
            text += "==";
        }
        else if(rest == 2)
        {
            const uint32_t group = (static_cast<uint32_t>(data[i]) << 16) | (static_cast<uint32_t>(data[i + 1]) << 8);
            text += Alphabet[(group >> 18) & 63];
            text += Alphabet[(group >> 12) & 63];
            text += Alphabet[(group >> 6) & 63];
            text += '=';
        }
        return text;
    }

    bool decodeBase64(std::string_view text, std::vector<uint8_t>& data)
    {
        static const std::array<uint8_t, 256> values = makeValues();
        data.clear();
        if(text.size() % 4 != 0)
        {
            return false;
        }
        data.reserve(text.size() / 4 * 3);
        for(uint64_t i = 0; i < text.size(); i += 4)
        {
            const bool last = i + 4 == text.size();
            //padding: "xx==" or "xxx=", in the last group only
            const uint32_t padding = last ? (text[i + 3] == '=' ? (text[i + 2] == '=' ? 2u : 1u) : 0u) : 0u;
            uint32_t group = 0;
            for(uint32_t k = 0; k < 4; ++k)
            {
                uint8_t value = 0;
                if(k < 4 - padding)
                {
                    value = values[static_cast<uint8_t>(text[i + k])];
                    if(value == 255)
                    {
                        data.clear();
                        return false;
                    }
                }
                group = (group << 6) | value;
            }
            //the bits beyond the last byte must be zero: one text per byte sequence
            if((padding == 2 && (group & 0xffff) != 0) || (padding == 1 && (group & 0xff) != 0))
            {
                data.clear();
                return false;
            }
            data.push_back(static_cast<uint8_t>(group >> 16));
            if(padding < 2)
            {
                data.push_back(static_cast<uint8_t>((group >> 8) & 0xff));
            }
            if(padding < 1)
            {
                data.push_back(static_cast<uint8_t>(group & 0xff));
            }
        }
        return true;
    }
}
