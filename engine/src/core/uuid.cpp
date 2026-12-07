#include "uuid.h"

#include <mutex>
#include <random>

namespace mse
{
    namespace
    {
        struct Generator
        {
            std::mutex Mutex;
            std::mt19937_64 Engine;
            bool Seeded = false;
        };

        Generator& getGenerator()
        {
            static Generator generator;
            return generator;
        }

        // Value of a hexadecimal digit, or 16 if the character is not one.
        uint32_t getHexValue(char character)
        {
            if(character >= '0' && character <= '9')
            {
                return static_cast<uint32_t>(character - '0');
            }
            if(character >= 'a' && character <= 'f')
            {
                return static_cast<uint32_t>(character - 'a') + 10;
            }
            if(character >= 'A' && character <= 'F')
            {
                return static_cast<uint32_t>(character - 'A') + 10;
            }
            return 16;
        }
    }

    Uuid::Uuid(uint64_t high, uint64_t low) : mHigh(high), mLow(low)
    {
    }

    Uuid Uuid::Generate()
    {
        Generator& generator = getGenerator();
        std::lock_guard<std::mutex> lock(generator.Mutex);
        if(!generator.Seeded)
        {
            std::random_device device;
            generator.Engine.seed((static_cast<uint64_t>(device()) << 32) ^ static_cast<uint64_t>(device()));
            generator.Seeded = true;
        }
        // Version 4 in bits 12..15 of the high half, variant "10" in the top two bits of the low half. The version
        // bits are never zero, so the result is never nil.
        const uint64_t high = (generator.Engine() & 0xffffffffffff0fffull) | 0x0000000000004000ull;
        const uint64_t low = (generator.Engine() & 0x3fffffffffffffffull) | 0x8000000000000000ull;
        return Uuid(high, low);
    }

    void Uuid::SetSeed(uint64_t seed)
    {
        Generator& generator = getGenerator();
        std::lock_guard<std::mutex> lock(generator.Mutex);
        generator.Engine.seed(seed);
        generator.Seeded = true;
    }

    std::optional<Uuid> Uuid::Parse(std::string_view text)
    {
        if(text.size() != 36)
        {
            return std::nullopt;
        }
        uint64_t halves[2] = {0, 0};
        uint32_t digitCount = 0;
        for(uint32_t i = 0; i < 36; ++i)
        {
            const char character = text[i];
            if(i == 8 || i == 13 || i == 18 || i == 23)
            {
                if(character != '-')
                {
                    return std::nullopt;
                }
                continue;
            }
            const uint32_t value = getHexValue(character);
            if(value > 15)
            {
                return std::nullopt;
            }
            uint64_t& half = halves[digitCount / 16];
            half = (half << 4) | value;
            ++digitCount;
        }
        return Uuid(halves[0], halves[1]);
    }

    std::string Uuid::ToString() const
    {
        static const char Digits[] = "0123456789abcdef";
        std::string text;
        text.reserve(36);
        for(uint32_t i = 0; i < 32; ++i)
        {
            if(i == 8 || i == 12 || i == 16 || i == 20)
            {
                text.push_back('-');
            }
            const uint64_t half = i < 16 ? mHigh : mLow;
            const uint32_t shift = (15 - (i % 16)) * 4;
            text.push_back(Digits[(half >> shift) & 0xf]);
        }
        return text;
    }

    bool Uuid::IsNil() const
    {
        return mHigh == 0 && mLow == 0;
    }

    uint64_t Uuid::GetHigh() const
    {
        return mHigh;
    }

    uint64_t Uuid::GetLow() const
    {
        return mLow;
    }
}
