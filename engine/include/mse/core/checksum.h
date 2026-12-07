#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>

// Checksums: CRC-32 (what the binary file formats guard their sections with) and SHA-256 (the identity of a pack
// and of a recording, as a number two programs and sha256sum agree on).
namespace mse
{
    // CRC-32 as used by zlib and PNG (polynomial 0xEDB88320, reflected, initial value and final XOR 0xFFFFFFFF).
    uint32_t crc32(std::span<const uint8_t> data);
    // The same over data that arrives in pieces: start with crc32Begin(), feed every piece, finish with crc32End.
    // crc32End(crc32Update(crc32Begin(), data)) == crc32(data).
    uint32_t crc32Begin();
    uint32_t crc32Update(uint32_t state, std::span<const uint8_t> data);
    uint32_t crc32End(uint32_t state);

    // SHA-256 (FIPS 180-4) over data that arrives in pieces.
    class Sha256
    {
        public:
        Sha256();

        void Update(std::span<const uint8_t> data);
        // The digest of everything given so far. The object is finished by it: Update must not be called again.
        std::array<uint8_t, 32> Finish();

        private:
        void Compress(const uint8_t* block);

        std::array<uint32_t, 8> mState;
        std::array<uint8_t, 64> mBlock;  // bytes not yet compressed
        uint32_t mBlockSize = 0;
        uint64_t mTotalBytes = 0;
    };

    // The digest as 64 lower-case hexadecimal digits, the form sha256sum prints.
    std::string sha256Hex(std::span<const uint8_t> data);
    std::string toHex(std::span<const uint8_t> bytes);
}
