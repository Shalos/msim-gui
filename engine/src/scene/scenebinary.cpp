#include "scenefile.h"

#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <unordered_map>

// The compiled model ".msimb": the document of sceneToJson in a binary encoding. All integers are little-endian.
//
//   offset  size  content
//        0     8  magic: 'M' 'S' 'I' 'M' 'B' 0x0d 0x0a 0x1a
//        8     4  format version (SceneFormatVersion)
//       12     4  reserved, 0
//       16     8  payload size in bytes
//       24     4  CRC-32 of the payload
//       28     4  CRC-32 of the bytes 0 to 27
//       32        payload
//
// Payload: the string table (u32 count; per string u32 length and the UTF-8 bytes; every key and string value once,
// in order of first use), then the root node. A node is a tag byte and its data:
//   0 null   1 false   2 true   3 i64   4 u64   5 double as its 64 bits   6 string: u32 index into the table
//   7 array: u32 count, then the nodes   8 object: u32 count, then per member u32 key index and the node
namespace mse
{
    namespace
    {
        constexpr std::array<uint8_t, 8> Magic = {'M', 'S', 'I', 'M', 'B', 0x0d, 0x0a, 0x1a};
        constexpr uint64_t HeaderSize = 32;

        enum Tag : uint8_t
        {
            TAG_NULL = 0,
            TAG_FALSE = 1,
            TAG_TRUE = 2,
            TAG_INT = 3,
            TAG_UNSIGNED = 4,
            TAG_DOUBLE = 5,
            TAG_STRING = 6,
            TAG_ARRAY = 7,
            TAG_OBJECT = 8
        };

        void put32(std::vector<uint8_t>& out, uint32_t value)
        {
            for(uint32_t i = 0; i < 4; ++i)
            {
                out.push_back(static_cast<uint8_t>(value >> (8 * i)));
            }
        }

        void put64(std::vector<uint8_t>& out, uint64_t value)
        {
            for(uint32_t i = 0; i < 8; ++i)
            {
                out.push_back(static_cast<uint8_t>(value >> (8 * i)));
            }
        }

        uint32_t get32(const uint8_t* bytes)
        {
            return static_cast<uint32_t>(bytes[0]) | (static_cast<uint32_t>(bytes[1]) << 8) | (static_cast<uint32_t>(bytes[2]) << 16) | (static_cast<uint32_t>(bytes[3]) << 24);
        }

        uint64_t get64(const uint8_t* bytes)
        {
            return static_cast<uint64_t>(get32(bytes)) | (static_cast<uint64_t>(get32(bytes + 4)) << 32);
        }

        class Encoder
        {
            public:
            // Returns false if the document cannot be encoded (more than 2^32 - 1 strings or members: not reachable
            // below the file size limit, but checked).
            bool Run(const Json& document, std::vector<uint8_t>& payload)
            {
                Collect(document);
                if(mStrings.size() > 0xffffffffull)
                {
                    return false;
                }
                put32(payload, static_cast<uint32_t>(mStrings.size()));
                for(const std::string* string : mStrings)
                {
                    if(string->size() > 0xffffffffull)
                    {
                        return false;
                    }
                    put32(payload, static_cast<uint32_t>(string->size()));
                    payload.insert(payload.end(), string->begin(), string->end());
                }
                return Write(document, payload);
            }

            private:
            void Add(const std::string& string)
            {
                if(mIndex.emplace(string, static_cast<uint32_t>(mStrings.size())).second)
                {
                    mStrings.push_back(&string);
                }
            }

            // The strings of the document in order of first use. The depth is bounded by what builds the document
            // (sceneToJson: five levels).
            void Collect(const Json& value)
            {
                if(const Json::string_t* string = value.get_ptr<const Json::string_t*>())
                {
                    Add(*string);
                }
                else if(value.is_array())
                {
                    for(const Json& element : value)
                    {
                        Collect(element);
                    }
                }
                else if(value.is_object())
                {
                    for(auto member = value.begin(); member != value.end(); ++member)
                    {
                        Add(member.key());
                        Collect(member.value());
                    }
                }
            }

            bool Write(const Json& value, std::vector<uint8_t>& out)
            {
                if(const Json::string_t* string = value.get_ptr<const Json::string_t*>())
                {
                    out.push_back(TAG_STRING);
                    put32(out, mIndex.at(*string));
                    return true;
                }
                if(const Json::boolean_t* boolean = value.get_ptr<const Json::boolean_t*>())
                {
                    out.push_back(*boolean ? TAG_TRUE : TAG_FALSE);
                    return true;
                }
                if(const Json::number_unsigned_t* number = value.get_ptr<const Json::number_unsigned_t*>())
                {
                    out.push_back(TAG_UNSIGNED);
                    put64(out, *number);
                    return true;
                }
                if(const Json::number_integer_t* number = value.get_ptr<const Json::number_integer_t*>())
                {
                    out.push_back(TAG_INT);
                    put64(out, static_cast<uint64_t>(*number));
                    return true;
                }
                if(const Json::number_float_t* number = value.get_ptr<const Json::number_float_t*>())
                {
                    out.push_back(TAG_DOUBLE);
                    put64(out, std::bit_cast<uint64_t>(*number));
                    return true;
                }
                if(value.is_array())
                {
                    if(value.size() > 0xffffffffull)
                    {
                        return false;
                    }
                    out.push_back(TAG_ARRAY);
                    put32(out, static_cast<uint32_t>(value.size()));
                    for(const Json& element : value)
                    {
                        if(!Write(element, out))
                        {
                            return false;
                        }
                    }
                    return true;
                }
                if(value.is_object())
                {
                    if(value.size() > 0xffffffffull)
                    {
                        return false;
                    }
                    out.push_back(TAG_OBJECT);
                    put32(out, static_cast<uint32_t>(value.size()));
                    for(auto member = value.begin(); member != value.end(); ++member)
                    {
                        put32(out, mIndex.at(member.key()));
                        if(!Write(member.value(), out))
                        {
                            return false;
                        }
                    }
                    return true;
                }
                out.push_back(TAG_NULL);
                return value.is_null();
            }

            std::unordered_map<std::string, uint32_t> mIndex;
            std::vector<const std::string*> mStrings;
        };

        // Reads the payload. Every read is checked against the end, and every count against the bytes that are left,
        // so damaged data gives an error and never a large allocation.
        class Decoder
        {
            public:
            explicit Decoder(std::span<const uint8_t> payload)
                : mData(payload)
            {
            }

            bool Run(Json& document, std::string& error)
            {
                uint32_t count = 0;
                //a string takes at least its 4 length bytes
                if(!Read32(count) || count > Remaining() / 4)
                {
                    return Fail("the string table is damaged", error);
                }
                mStrings.reserve(count);
                for(uint32_t i = 0; i < count; ++i)
                {
                    uint32_t length = 0;
                    if(!Read32(length) || length > Remaining())
                    {
                        return Fail("the string table is damaged", error);
                    }
                    const std::string_view text(reinterpret_cast<const char*>(mData.data() + mPosition), length);  // bytes as characters
                    if(!isValidUtf8(text))
                    {
                        return Fail("a string is not valid UTF-8", error);
                    }
                    mStrings.emplace_back(text);
                    mPosition += length;
                }
                if(!ReadNode(document, 0))
                {
                    return Fail(mProblem.empty() ? "the document is damaged" : mProblem.c_str(), error);
                }
                if(Remaining() != 0)
                {
                    return Fail("there are bytes after the document", error);
                }
                return true;
            }

            private:
            uint64_t Remaining() const { return mData.size() - mPosition; }

            bool Fail(const char* problem, std::string& error) const
            {
                error = std::string("compiled model: ") + problem + " (at byte " + std::to_string(HeaderSize + mPosition) + ")";
                return false;
            }

            bool Read32(uint32_t& value)
            {
                if(Remaining() < 4)
                {
                    return false;
                }
                value = get32(mData.data() + mPosition);
                mPosition += 4;
                return true;
            }

            bool Read64(uint64_t& value)
            {
                if(Remaining() < 8)
                {
                    return false;
                }
                value = get64(mData.data() + mPosition);
                mPosition += 8;
                return true;
            }

            bool ReadString(const std::string*& string)
            {
                uint32_t index = 0;
                if(!Read32(index) || index >= mStrings.size())
                {
                    return false;
                }
                string = &mStrings[index];
                //every use copies the entry into the document: a few bytes of the file may name a long entry again
                //and again (1.5 MB of file made gigabytes), so the copies are counted against four times the size a
                //model's text may have - a model whose text fits has fewer bytes of strings than that
                mCopiedBytes += string->size();
                if(mCopiedBytes > MaxCopiedStringBytes)
                {
                    mProblem = "the decoded model would hold more than " + std::to_string(MaxCopiedStringBytes) + " bytes of text";
                    return false;
                }
                return true;
            }

            bool ReadNode(Json& node, uint32_t depth)
            {
                if(depth > MaxJsonDepth || Remaining() < 1)
                {
                    return false;
                }
                const uint8_t tag = mData[mPosition++];
                uint64_t bits = 0;
                uint32_t count = 0;
                const std::string* string = nullptr;
                switch(tag)
                {
                case TAG_NULL:
                    node = nullptr;
                    return true;
                case TAG_FALSE:
                    node = false;
                    return true;
                case TAG_TRUE:
                    node = true;
                    return true;
                case TAG_INT:
                    if(!Read64(bits))
                    {
                        return false;
                    }
                    node = static_cast<int64_t>(bits);
                    return true;
                case TAG_UNSIGNED:
                    if(!Read64(bits))
                    {
                        return false;
                    }
                    node = bits;
                    return true;
                case TAG_DOUBLE:
                    if(!Read64(bits))
                    {
                        return false;
                    }
                    if(!std::isfinite(std::bit_cast<double>(bits)))
                    {
                        mProblem = "a number is not finite";
                        return false;
                    }
                    node = std::bit_cast<double>(bits);
                    return true;
                case TAG_STRING:
                    if(!ReadString(string))
                    {
                        return false;
                    }
                    node = *string;
                    return true;
                case TAG_ARRAY:
                    //an element takes at least its tag byte
                    if(!Read32(count) || count > Remaining())
                    {
                        return false;
                    }
                    node = Json::array();
                    for(uint32_t i = 0; i < count; ++i)
                    {
                        Json element;
                        if(!ReadNode(element, depth + 1))
                        {
                            return false;
                        }
                        node.push_back(std::move(element));
                    }
                    return true;
                case TAG_OBJECT:
                    //a member takes at least its key index and a tag byte
                    if(!Read32(count) || count > Remaining() / 5)
                    {
                        return false;
                    }
                    node = Json::object();
                    for(uint32_t i = 0; i < count; ++i)
                    {
                        Json member;
                        if(!ReadString(string) || !ReadNode(member, depth + 1))
                        {
                            return false;
                        }
                        node[*string] = std::move(member);
                    }
                    return true;
                default:
                    return false;
                }
            }

            std::span<const uint8_t> mData;
            uint64_t mPosition = 0;
            std::vector<std::string> mStrings;
            std::string mProblem;
            uint64_t mCopiedBytes = 0;  // bytes of string entries copied into the document so far
            static constexpr uint64_t MaxCopiedStringBytes = 4 * MaxSceneFileBytes;
        };

        SceneLoadResult fail(std::string error)
        {
            SceneLoadResult result;
            result.Error = std::move(error);
            result.Binary = true;
            return result;
        }
    }

    bool isSceneBinary(std::span<const uint8_t> data)
    {
        return data.size() >= Magic.size() && std::memcmp(data.data(), Magic.data(), Magic.size()) == 0;
    }

    bool writeSceneBinary(const Scene& scene, std::vector<uint8_t>& data, std::string& error)
    {
        std::vector<uint8_t> payload;
        if(!Encoder().Run(sceneToJson(scene), payload))
        {
            error = "the scene cannot be written as a compiled model";
            return false;
        }
        data.clear();
        data.reserve(HeaderSize + payload.size());
        data.insert(data.end(), Magic.begin(), Magic.end());
        put32(data, SceneFormatVersion);
        put32(data, 0);
        put64(data, payload.size());
        put32(data, crc32(payload));
        put32(data, crc32(std::span<const uint8_t>(data.data(), HeaderSize - 4)));
        data.insert(data.end(), payload.begin(), payload.end());
        return true;
    }

    SceneLoadResult readSceneBinary(std::span<const uint8_t> data)
    {
        if(!isSceneBinary(data))
        {
            return fail("not a compiled model: the file does not start with the .msimb signature");
        }
        if(data.size() > MaxSceneFileBytes)
        {
            return fail("the compiled model is larger than " + std::to_string(MaxSceneFileBytes) + " bytes");
        }
        if(data.size() < HeaderSize)
        {
            return fail("compiled model: the file ends inside its header");
        }
        if(get32(data.data() + 28) != crc32(data.first(HeaderSize - 4)))
        {
            return fail("compiled model: the header is damaged (checksum mismatch)");
        }
        const uint32_t version = get32(data.data() + 8);
        if(version < 1 || version > SceneFormatVersion)
        {
            return fail("the compiled model has format version " + std::to_string(version) + "; this program reads version 1 to " + std::to_string(SceneFormatVersion));
        }
        const std::span<const uint8_t> payload = data.subspan(HeaderSize);
        if(get64(data.data() + 16) != payload.size())
        {
            return fail("compiled model: the file is " + std::to_string(data.size()) + " bytes long, but its header says " + std::to_string(get64(data.data() + 16)) + " bytes of content: it is cut off or has bytes appended");
        }
        if(get32(data.data() + 24) != crc32(payload))
        {
            return fail("compiled model: the content is damaged (checksum mismatch)");
        }
        Json document;
        std::string error;
        if(!Decoder(payload).Run(document, error))
        {
            return fail(std::move(error));
        }
        SceneLoadResult result = sceneFromJson(document);
        result.Binary = true;
        return result;
    }
}
