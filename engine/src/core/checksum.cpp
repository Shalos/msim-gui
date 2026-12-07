#include "checksum.h"

#include <cstring>

namespace mse
{
    namespace
    {
        const std::array<uint32_t, 256>& crcTable()
        {
            //the table of the reflected polynomial 0xEDB88320, built on first use
            static const std::array<uint32_t, 256> Table = []
            {
                std::array<uint32_t, 256> table{};
                for(uint32_t i = 0; i < 256; ++i)
                {
                    uint32_t value = i;
                    for(uint32_t k = 0; k < 8; ++k)
                    {
                        value = (value & 1) != 0 ? 0xedb88320u ^ (value >> 1) : value >> 1;
                    }
                    table[i] = value;
                }
                return table;
            }();
            return Table;
        }

        // The round constants of SHA-256: the first 32 bits of the fractional parts of the cube roots of the first
        // 64 primes (FIPS 180-4, 4.2.2).
        constexpr std::array<uint32_t, 64> Sha256K = {
            0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
            0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
            0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
            0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u, 0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};

        uint32_t rotateRight(uint32_t value, uint32_t bits)
        {
            return (value >> bits) | (value << (32 - bits));
        }
    }

    uint32_t crc32Begin()
    {
        return 0xffffffffu;
    }

    uint32_t crc32Update(uint32_t state, std::span<const uint8_t> data)
    {
        const std::array<uint32_t, 256>& table = crcTable();
        for(uint8_t byte : data)
        {
            state = table[(state ^ byte) & 0xff] ^ (state >> 8);
        }
        return state;
    }

    uint32_t crc32End(uint32_t state)
    {
        return state ^ 0xffffffffu;
    }

    uint32_t crc32(std::span<const uint8_t> data)
    {
        return crc32End(crc32Update(crc32Begin(), data));
    }

    Sha256::Sha256()
        //the initial hash value: the first 32 bits of the fractional parts of the square roots of the first 8 primes
        //(FIPS 180-4, 5.3.3)
        : mState{0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u}, mBlock{}
    {
    }

    void Sha256::Compress(const uint8_t* block)
    {
        std::array<uint32_t, 64> w{};
        for(uint32_t i = 0; i < 16; ++i)
        {
            w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) | (static_cast<uint32_t>(block[i * 4 + 1]) << 16) | (static_cast<uint32_t>(block[i * 4 + 2]) << 8) | static_cast<uint32_t>(block[i * 4 + 3]);
        }
        for(uint32_t i = 16; i < 64; ++i)
        {
            const uint32_t s0 = rotateRight(w[i - 15], 7) ^ rotateRight(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const uint32_t s1 = rotateRight(w[i - 2], 17) ^ rotateRight(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }
        std::array<uint32_t, 8> v = mState;
        for(uint32_t i = 0; i < 64; ++i)
        {
            const uint32_t s1 = rotateRight(v[4], 6) ^ rotateRight(v[4], 11) ^ rotateRight(v[4], 25);
            const uint32_t choose = (v[4] & v[5]) ^ (~v[4] & v[6]);
            const uint32_t t1 = v[7] + s1 + choose + Sha256K[i] + w[i];
            const uint32_t s0 = rotateRight(v[0], 2) ^ rotateRight(v[0], 13) ^ rotateRight(v[0], 22);
            const uint32_t majority = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            const uint32_t t2 = s0 + majority;
            v[7] = v[6];
            v[6] = v[5];
            v[5] = v[4];
            v[4] = v[3] + t1;
            v[3] = v[2];
            v[2] = v[1];
            v[1] = v[0];
            v[0] = t1 + t2;
        }
        for(uint32_t i = 0; i < 8; ++i)
        {
            mState[i] += v[i];
        }
    }

    void Sha256::Update(std::span<const uint8_t> data)
    {
        mTotalBytes += data.size();
        uint64_t position = 0;
        if(mBlockSize > 0)
        {
            const uint64_t take = std::min<uint64_t>(64 - mBlockSize, data.size());
            std::memcpy(mBlock.data() + mBlockSize, data.data(), take);
            mBlockSize += static_cast<uint32_t>(take);
            position = take;
            if(mBlockSize < 64)
            {
                return;
            }
            Compress(mBlock.data());
            mBlockSize = 0;
        }
        for(; position + 64 <= data.size(); position += 64)
        {
            Compress(data.data() + position);
        }
        if(position < data.size())
        {
            mBlockSize = static_cast<uint32_t>(data.size() - position);
            std::memcpy(mBlock.data(), data.data() + position, mBlockSize);
        }
    }

    std::array<uint8_t, 32> Sha256::Finish()
    {
        //padding: a 1 bit, zeros up to 56 bytes modulo 64, the length in bits as 64 bits, big-endian
        const uint64_t bits = mTotalBytes * 8;
        mBlock[mBlockSize++] = 0x80;
        if(mBlockSize > 56)
        {
            std::memset(mBlock.data() + mBlockSize, 0, 64 - mBlockSize);
            Compress(mBlock.data());
            mBlockSize = 0;
        }
        std::memset(mBlock.data() + mBlockSize, 0, 56 - mBlockSize);
        for(uint32_t i = 0; i < 8; ++i)
        {
            mBlock[56 + i] = static_cast<uint8_t>(bits >> (56 - 8 * i));
        }
        Compress(mBlock.data());
        std::array<uint8_t, 32> digest{};
        for(uint32_t i = 0; i < 8; ++i)
        {
            digest[i * 4] = static_cast<uint8_t>(mState[i] >> 24);
            digest[i * 4 + 1] = static_cast<uint8_t>(mState[i] >> 16);
            digest[i * 4 + 2] = static_cast<uint8_t>(mState[i] >> 8);
            digest[i * 4 + 3] = static_cast<uint8_t>(mState[i]);
        }
        return digest;
    }

    std::string toHex(std::span<const uint8_t> bytes)
    {
        static constexpr char Digits[] = "0123456789abcdef";
        std::string text;
        text.reserve(bytes.size() * 2);
        for(uint8_t byte : bytes)
        {
            text.push_back(Digits[byte >> 4]);
            text.push_back(Digits[byte & 15]);
        }
        return text;
    }

    std::string sha256Hex(std::span<const uint8_t> data)
    {
        Sha256 hash;
        hash.Update(data);
        const std::array<uint8_t, 32> digest = hash.Finish();
        return toHex(digest);
    }
}
