#pragma once

#include <compare>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>

namespace mse
{
    // 128-bit identifier (random, RFC 4122 version 4). The value with all bits zero is the nil identifier, which
    // stands for "no object".
    class Uuid
    {
        public:
        Uuid() = default;
        Uuid(uint64_t high, uint64_t low);

        // A new random identifier, never nil.
        static Uuid Generate();
        // Seeds the generator used by Generate, so that tests and recorded sessions get the same identifiers again.
        // Without a call the generator is seeded from std::random_device.
        static void SetSeed(uint64_t seed);

        // Parses the form written by ToString (upper or lower case). Returns nothing for any other text.
        static std::optional<Uuid> Parse(std::string_view text);
        // "xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx", lower case, 36 characters.
        std::string ToString() const;

        bool IsNil() const;
        uint64_t GetHigh() const;
        uint64_t GetLow() const;

        friend auto operator<=>(const Uuid&, const Uuid&) = default;

        private:
        uint64_t mHigh = 0;
        uint64_t mLow = 0;
    };
}

template <>
struct std::hash<mse::Uuid>
{
    size_t operator()(const mse::Uuid& uuid) const
    {
        return std::hash<uint64_t>()(uuid.GetHigh() ^ (uuid.GetLow() * 0x9e3779b97f4a7c15ull));
    }
};
