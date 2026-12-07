#include "json.h"

#include <array>
#include <charconv>
#include <cmath>
#include <exception>
#include <limits>
#include <system_error>

namespace mse
{
    namespace
    {
        // Nesting formatJson follows before it gives up on a value (written as null, result false). Values from
        // parseJson are at most MaxJsonDepth deep; values built by code are far shallower.
        constexpr uint32_t MaxFormatDepth = 2 * MaxJsonDepth;

        // 2^63 as a double: the first value above the range of int64_t.
        constexpr double Int64Limit = 9223372036854775808.0;

        // Checks the nesting of arrays and objects without parsing: brackets outside strings are counted.
        // The nesting and the width of the objects, counted without parsing: false at the first byte beyond
        // MaxJsonDepth (`wide` false) or at the member beyond MaxJsonObjectMembers (`wide` true).
        bool checkDepth(std::string_view text, uint64_t& offset, bool& wide)
        {
            uint32_t depth = 0;
            //per level: an object, and the members counted in it (commas at that level plus one)
            std::array<bool, MaxJsonDepth + 1> isObject{};
            std::array<uint32_t, MaxJsonDepth + 1> members{};
            wide = false;
            bool inString = false;
            bool escaped = false;
            for(uint64_t i = 0; i < text.size(); ++i)
            {
                const char c = text[i];
                if(inString)
                {
                    if(escaped)
                    {
                        escaped = false;
                    }
                    else if(c == '\\')
                    {
                        escaped = true;
                    }
                    else if(c == '"')
                    {
                        inString = false;
                    }
                }
                else if(c == '"')
                {
                    inString = true;
                }
                else if(c == '[' || c == '{')
                {
                    depth++;
                    if(depth > MaxJsonDepth)
                    {
                        offset = i;
                        return false;
                    }
                    isObject[depth] = c == '{';
                    members[depth] = 1;
                }
                else if((c == ']' || c == '}') && depth > 0)
                {
                    depth--;
                }
                else if(c == ',' && depth > 0 && isObject[depth] && ++members[depth] > MaxJsonObjectMembers)
                {
                    offset = i;
                    wide = true;
                    return false;
                }
            }
            return true;
        }

        // Length of the valid UTF-8 sequence at text[i], or 0 if there is none (RFC 3629: no overlong forms, no
        // surrogates, nothing above U+10FFFF).
        uint32_t utf8Length(std::string_view text, uint64_t i)
        {
            const auto byte = [&](uint64_t k)
            {
                return static_cast<uint8_t>(text[k]);
            };
            const auto continuation = [&](uint64_t k, uint8_t low, uint8_t high)
            {
                return k < text.size() && byte(k) >= low && byte(k) <= high;
            };
            const uint8_t b = byte(i);
            if(b < 0x80)
            {
                return 1;
            }
            if(b >= 0xc2 && b <= 0xdf)
            {
                return continuation(i + 1, 0x80, 0xbf) ? 2 : 0;
            }
            if(b >= 0xe0 && b <= 0xef)
            {
                const uint8_t low = b == 0xe0 ? 0xa0 : 0x80;
                const uint8_t high = b == 0xed ? 0x9f : 0xbf;
                return continuation(i + 1, low, high) && continuation(i + 2, 0x80, 0xbf) ? 3 : 0;
            }
            if(b >= 0xf0 && b <= 0xf4)
            {
                const uint8_t low = b == 0xf0 ? 0x90 : 0x80;
                const uint8_t high = b == 0xf4 ? 0x8f : 0xbf;
                return continuation(i + 1, low, high) && continuation(i + 2, 0x80, 0xbf) && continuation(i + 3, 0x80, 0xbf) ? 4 : 0;
            }
            return 0;
        }

        bool writeString(std::string_view value, std::string& text)
        {
            static const char* const Digits = "0123456789abcdef";
            bool exact = true;
            text += '"';
            uint64_t i = 0;
            while(i < value.size())
            {
                const char c = value[i];
                const uint8_t b = static_cast<uint8_t>(c);
                if(c == '"')
                {
                    text += "\\\"";
                    i++;
                }
                else if(c == '\\')
                {
                    text += "\\\\";
                    i++;
                }
                else if(c == '\n')
                {
                    text += "\\n";
                    i++;
                }
                else if(c == '\r')
                {
                    text += "\\r";
                    i++;
                }
                else if(c == '\t')
                {
                    text += "\\t";
                    i++;
                }
                else if(b < 0x20)
                {
                    text += "\\u00";
                    text += Digits[b >> 4];
                    text += Digits[b & 0x0f];
                    i++;
                }
                else
                {
                    const uint32_t length = utf8Length(value, i);
                    if(length == 0)
                    {
                        //U+FFFD, the replacement character
                        text += "\xef\xbf\xbd";
                        exact = false;
                        i++;
                    }
                    else
                    {
                        text.append(value.substr(i, length));
                        i += length;
                    }
                }
            }
            text += '"';
            return exact;
        }

        bool isScalar(const Json& value)
        {
            return !value.is_array() && !value.is_object();
        }

        void writeIndent(std::string& text, uint32_t level)
        {
            text.append(static_cast<uint64_t>(level) * 2, ' ');
        }

        bool writeValue(const Json& value, bool pretty, uint32_t level, std::string& text)
        {
            if(level > MaxFormatDepth)
            {
                text += "null";
                return false;
            }
            if(const Json::string_t* string = value.get_ptr<const Json::string_t*>())
            {
                return writeString(*string, text);
            }
            if(const Json::boolean_t* boolean = value.get_ptr<const Json::boolean_t*>())
            {
                text += *boolean ? "true" : "false";
                return true;
            }
            if(const Json::number_unsigned_t* number = value.get_ptr<const Json::number_unsigned_t*>())
            {
                text += std::to_string(*number);
                return true;
            }
            if(const Json::number_integer_t* number = value.get_ptr<const Json::number_integer_t*>())
            {
                text += std::to_string(*number);
                return true;
            }
            if(const Json::number_float_t* number = value.get_ptr<const Json::number_float_t*>())
            {
                text += formatDouble(*number);
                return std::isfinite(*number);
            }
            bool exact = true;
            if(value.is_array())
            {
                if(value.empty())
                {
                    text += "[]";
                    return true;
                }
                bool oneLine = true;
                for(const Json& element : value)
                {
                    oneLine = oneLine && isScalar(element);
                }
                text += '[';
                bool first = true;
                for(const Json& element : value)
                {
                    if(!first)
                    {
                        text += pretty && oneLine ? ", " : ",";
                    }
                    first = false;
                    if(pretty && !oneLine)
                    {
                        text += '\n';
                        writeIndent(text, level + 1);
                    }
                    exact = writeValue(element, pretty, level + 1, text) && exact;
                }
                if(pretty && !oneLine)
                {
                    text += '\n';
                    writeIndent(text, level);
                }
                text += ']';
                return exact;
            }
            if(value.is_object())
            {
                if(value.empty())
                {
                    text += "{}";
                    return true;
                }
                text += '{';
                bool first = true;
                for(auto member = value.begin(); member != value.end(); ++member)
                {
                    if(!first)
                    {
                        text += ',';
                    }
                    first = false;
                    if(pretty)
                    {
                        text += '\n';
                        writeIndent(text, level + 1);
                    }
                    exact = writeString(member.key(), text) && exact;
                    text += pretty ? ": " : ":";
                    exact = writeValue(member.value(), pretty, level + 1, text) && exact;
                }
                if(pretty)
                {
                    text += '\n';
                    writeIndent(text, level);
                }
                text += '}';
                return exact;
            }
            //null; a discarded or binary value has no JSON spelling
            text += "null";
            return value.is_null();
        }
    }

    std::optional<Json> parseJson(std::string_view text, std::string& error)
    {
        uint64_t offset = 0;
        bool wide = false;
        if(!checkDepth(text, offset, wide))
        {
            error = "JSON error at byte " + std::to_string(offset) + (wide ? ": an object of more than " + std::to_string(MaxJsonObjectMembers) + " members" : ": nested deeper than " + std::to_string(MaxJsonDepth) + " levels");
            return std::nullopt;
        }
        //without exceptions: a syntax error gives a discarded value
        Json value = Json::parse(text.begin(), text.end(), nullptr, false);
        if(!value.is_discarded())
        {
            return value;
        }
        //The parser reports where and why only through its exception: parse once more for the message, and catch it
        //here.
        error = "JSON error";
        try
        {
            const Json again = Json::parse(text.begin(), text.end());
            static_cast<void>(again);
        }
        catch(const Json::parse_error& exception)
        {
            //"[json.exception.parse_error.101] parse error at line 1, column 3: syntax error ...": keep the part
            //after the identifier, and give the byte offset (1-based in the exception, 0 for "at the end")
            std::string_view what = exception.what();
            const uint64_t bracket = what.find("] ");
            if(bracket != std::string_view::npos)
            {
                what.remove_prefix(bracket + 2);
            }
            const uint64_t byte = exception.byte > 0 ? static_cast<uint64_t>(exception.byte) - 1 : 0;
            error = "JSON error at byte " + std::to_string(byte) + ": " + std::string(what);
        }
        catch(const std::exception& exception)
        {
            error = std::string("JSON error: ") + exception.what();
        }
        return std::nullopt;
    }

    bool formatJson(const Json& value, JsonStyle style, std::string& text)
    {
        text.clear();
        const bool pretty = style == JsonStyle::PRETTY;
        const bool exact = writeValue(value, pretty, 0, text);
        if(pretty)
        {
            text += '\n';
        }
        return exact;
    }

    std::string formatDouble(double value)
    {
        if(!std::isfinite(value))
        {
            return "null";
        }
        //the shortest text that reads back as the same double; 32 characters hold every double ("-2.2250738585072014e-308")
        char buffer[32];
        const std::to_chars_result result = std::to_chars(buffer, buffer + sizeof(buffer), value);
        if(result.ec != std::errc())
        {
            return "null";
        }
        std::string text(buffer, result.ptr);
        //"3" would be read back as an integer: keep the type visible in the text
        if(text.find_first_of(".e") == std::string::npos)
        {
            text += ".0";
        }
        return text;
    }

    const Json* jsonFind(const Json& object, std::string_view key)
    {
        if(!object.is_object())
        {
            return nullptr;
        }
        const auto member = object.find(std::string(key));
        return member == object.end() ? nullptr : &member.value();
    }

    bool jsonToDouble(const Json& value, double& out)
    {
        if(const Json::number_float_t* number = value.get_ptr<const Json::number_float_t*>())
        {
            out = *number;
            return true;
        }
        if(const Json::number_unsigned_t* number = value.get_ptr<const Json::number_unsigned_t*>())
        {
            out = static_cast<double>(*number);
            return true;
        }
        if(const Json::number_integer_t* number = value.get_ptr<const Json::number_integer_t*>())
        {
            out = static_cast<double>(*number);
            return true;
        }
        return false;
    }

    bool jsonToInt(const Json& value, int64_t& out)
    {
        if(const Json::number_unsigned_t* number = value.get_ptr<const Json::number_unsigned_t*>())
        {
            if(*number > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
            {
                return false;
            }
            out = static_cast<int64_t>(*number);
            return true;
        }
        if(const Json::number_integer_t* number = value.get_ptr<const Json::number_integer_t*>())
        {
            out = *number;
            return true;
        }
        if(const Json::number_float_t* number = value.get_ptr<const Json::number_float_t*>())
        {
            //an integral double inside [-2^63, 2^63) converts exactly
            if(!std::isfinite(*number) || std::trunc(*number) != *number || *number < -Int64Limit || *number >= Int64Limit)
            {
                return false;
            }
            out = static_cast<int64_t>(*number);
            return true;
        }
        return false;
    }

    bool jsonToBool(const Json& value, bool& out)
    {
        if(const Json::boolean_t* boolean = value.get_ptr<const Json::boolean_t*>())
        {
            out = *boolean;
            return true;
        }
        return false;
    }

    bool jsonToString(const Json& value, std::string& out)
    {
        if(const Json::string_t* string = value.get_ptr<const Json::string_t*>())
        {
            out = *string;
            return true;
        }
        return false;
    }

    bool isValidUtf8(std::string_view text)
    {
        uint64_t i = 0;
        while(i < text.size())
        {
            const uint32_t length = utf8Length(text, i);
            if(length == 0)
            {
                return false;
            }
            i += length;
        }
        return true;
    }

    std::string_view getJsonTypeName(const Json& value)
    {
        if(value.is_null())
        {
            return "null";
        }
        if(value.is_boolean())
        {
            return "boolean";
        }
        if(value.is_number_integer())
        {
            return "integer";
        }
        if(value.is_number())
        {
            return "number";
        }
        if(value.is_string())
        {
            return "string";
        }
        if(value.is_array())
        {
            return "array";
        }
        if(value.is_object())
        {
            return "object";
        }
        return "invalid";
    }
}
