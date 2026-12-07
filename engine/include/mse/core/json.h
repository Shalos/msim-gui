#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include <nlohmann/json.hpp>

namespace mse
{
    // The JSON value of the project: model files, command parameters and results, and the agent protocol use it.
    // It is nlohmann's ordered_json: an object keeps its keys in the order they were added, so what is written is in
    // the order the code builds it.
    //
    // nlohmann/json throws on misuse (operator[] on a value of the wrong type, at(), get<T>() with the wrong type,
    // parse(), dump() of invalid UTF-8). Project code throws nothing, so it follows these rules:
    //   - text is parsed with parseJson and written with formatJson, never with Json::parse or dump;
    //   - a value that came from outside (a file, a request) is read only through the functions below and through the
    //     is_*() tests, size(), and iteration over a value that was tested to be an array or an object;
    //   - operator[] with a key, push_back and assignment are used only on values the code itself built as an object
    //     or array (Json::object(), Json::array()).
    using Json = nlohmann::ordered_json;

    // Deepest nesting of arrays and objects parseJson accepts. Deeper text is refused before it is parsed, so code
    // that walks a value recursively cannot run out of stack. Model files and requests nest less than ten levels.
    inline constexpr uint32_t MaxJsonDepth = 128;
    // Most members of one object parseJson accepts. The JSON library finds a member of an ordered object by
    // searching the ones before it, so the time to parse an object grows with the square of its members (200,000
    // members took 25 s); a wider object is refused before it is parsed. A model's objects have tens of members (a
    // parameter list at most 1024); arrays are not limited by this.
    inline constexpr uint32_t MaxJsonObjectMembers = 10000;

    // Parses one JSON value (surrounding white space allowed). Returns nothing and sets `error` (with the byte offset
    // where it applies) if the text is not valid JSON, not valid UTF-8, nested deeper than MaxJsonDepth or has an
    // object of more than MaxJsonObjectMembers members. If an
    // object names a key twice, the last value wins. Numbers without fraction and exponent that fit 64 bits are
    // integers, all others doubles, converted with correct rounding.
    std::optional<Json> parseJson(std::string_view text, std::string& error);

    enum class JsonStyle : uint8_t
    {
        // One line, no spaces: the agent protocol.
        COMPACT,
        // Two spaces per level, one object member per line, an array of scalars on one line, any other array one
        // element per line, a line feed at the end: files.
        PRETTY
    };

    // Writes a value as text. The output is a function of the value alone (same value, same bytes).
    // Doubles are written with the fewest digits that read back as the same double, and always with a fraction or an
    // exponent ("3.0", "1e+22"), so a double stays a double when the text is parsed again; integers are written as
    // integers. Strings are escaped as JSON requires; bytes above 0x7f pass through.
    // Returns false if the value could not be written exactly: a number that is not finite (written as null) or a
    // string that is not valid UTF-8 (the invalid bytes written as U+FFFD). The text is valid JSON either way.
    bool formatJson(const Json& value, JsonStyle style, std::string& text);

    // The text formatJson writes for one double: shortest round trip, with a fraction or an exponent. "null" for a
    // value that is not finite.
    std::string formatDouble(double value);

    // The member of an object, or nullptr if `object` is not an object or has no such member.
    const Json* jsonFind(const Json& object, std::string_view key);

    // Conversions that fail instead of throwing: they return false and leave `out` alone if the value has another type.
    // jsonToDouble takes any number; an integer becomes the nearest double (exact up to 2^53).
    bool jsonToDouble(const Json& value, double& out);
    // jsonToInt takes an integer, or a double with an integral value, inside the range of int64_t.
    bool jsonToInt(const Json& value, int64_t& out);
    bool jsonToBool(const Json& value, bool& out);
    bool jsonToString(const Json& value, std::string& out);

    // True if the bytes are well-formed UTF-8 (RFC 3629). formatJson writes only such strings exactly.
    bool isValidUtf8(std::string_view text);

    // "null", "boolean", "integer", "number", "string", "array" or "object": for error messages.
    std::string_view getJsonTypeName(const Json& value);
}
