#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mse::protocol
{
    // Base64 with the standard alphabet and padding (RFC 4648, section 4), without line breaks: how a picture
    // travels inside a JSON string.
    std::string encodeBase64(std::span<const uint8_t> data);
    // Returns false (and leaves `data` empty) if the text is not base64 as encodeBase64 writes it: a character
    // outside the alphabet, a length that is no multiple of 4, padding anywhere but at the end, or bits that are
    // not zero after the last byte.
    bool decodeBase64(std::string_view text, std::vector<uint8_t>& data);
    // Number of characters encodeBase64 writes for `bytes` bytes.
    uint64_t getBase64Length(uint64_t bytes);
}
