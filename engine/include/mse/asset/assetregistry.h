#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "mse/asset/hdrimage.h"
#include "mse/asset/modelasset.h"
#include "mse/core/filesource.h"

// The asset registry: from the reference a component holds (a string) to the loaded data, with a cache.
//
// A reference is one of
//   - "primitive:<name>"            a mesh generated in code (meshprimitives.h);
//   - "<path>"                      a glTF file (.gltf, .glb), an image file (.png, .jpg, .jpeg) or a high dynamic
//                                   range image (.hdr, an environment), relative to the base directory, which is
//                                   the directory of the model file - or, in an exported program, the name of an
//                                   entry of its pack;
//   - "<path>#texture<N>"           texture N of a glTF file: its image with its sampler.
// Paths use "/" and are compared after lexical normalization ("a/./b" and "a/b" are one asset). There are no asset
// identifiers besides the path.
namespace mse
{
    inline constexpr std::string_view PrimitivePrefix = "primitive:";
    inline constexpr std::string_view TextureMarker = "#texture";

    // A texture as a material uses it.
    struct TextureSource
    {
        std::shared_ptr<const ImageData> Image;
        SamplerState Sampler;
    };

    struct AssetInfo
    {
        std::string Reference;
        // "model", "image" or "hdri".
        std::string Kind;
        bool Loaded = false;
        // Why it is not loaded.
        std::string Error;
        uint64_t Bytes = 0;
        uint32_t Submeshes = 0;
        uint32_t Materials = 0;
        uint32_t Textures = 0;
        uint32_t Warnings = 0;
        // True if something besides the registry holds the data (a renderer, a caller).
        bool InUse = false;
    };

    class AssetRegistry
    {
        public:
        // Loaded data the registry keeps although nothing else uses it: 256 MiB, a few large models.
        static constexpr uint64_t DefaultBudgetBytes = 256ull * 1024 * 1024;
        // Most entries (loaded assets and remembered failures) kept although nothing else uses them.
        static constexpr uint32_t MaxIdleEntries = 1024;
        // Unknown primitive names that get a line in the log, each once while the registry lives; further ones are
        // remembered and reported by GetError like every failure, without a line.
        static constexpr uint32_t MaxWarnedPrimitives = 256;

        explicit AssetRegistry(uint64_t budgetBytes = DefaultBudgetBytes);

        // The directory relative references are resolved against. Changing it empties the cache: the same
        // reference may now name another file.
        void SetBaseDirectory(const std::filesystem::path& directory);
        const std::filesystem::path& GetBaseDirectory() const;
        // A directory (links resolved) outside which no file is read through the base directory, whatever a
        // reference names - absolute paths and "../" included (the editor's --sandbox-dir). Empty: none. Changing
        // it empties the cache.
        void SetFence(const std::filesystem::path& fence);
        // Where the files of references are read from (mse/core/filesource.h). Every file the registry reads - a
        // glTF file with its buffers and images, an image, an environment - is read through it and in no other
        // way. SetBaseDirectory makes it that directory on disk; a pack is given here (the base directory is then
        // empty). Changing it empties the cache.
        void SetFileSource(std::shared_ptr<const FileSource> files);
        const FileSource& GetFileSource() const;

        // The model a reference names, loaded on first use. Returns nullptr if it cannot be loaded; GetError then
        // says why. A failure is remembered, so asking again (every frame) does not read the file again; Reload
        // forgets it. A failed load writes one warning into the log; an unknown primitive ("primitive:<name>") only
        // the first time it is asked for while the registry lives, however often the cache forgets it.
        std::shared_ptr<const ModelAsset> GetModel(std::string_view reference);
        // The texture a reference names: an image file with the default sampler, or a texture of a glTF file.
        std::optional<TextureSource> GetTexture(std::string_view reference);
        // The high dynamic range image a reference names (a Radiance .hdr file): an environment. Returns nullptr if
        // it cannot be loaded; a failure is remembered like a model's.
        std::shared_ptr<const HdrImageData> GetHdrImage(std::string_view reference);
        // The error of the reference's last failed load; empty if there is none.
        std::string GetError(std::string_view reference) const;

        // Forgets one reference (data in use elsewhere stays alive there) or everything. Reload returns whether
        // the registry had an entry for the reference (a loaded asset or a remembered failure).
        bool Reload(std::string_view reference);
        void Clear();

        // The entries in order of reference.
        std::vector<AssetInfo> List() const;
        uint32_t GetEntryCount() const;
        // Bytes of all loaded entries.
        uint64_t GetLoadedBytes() const;
        uint64_t GetBudgetBytes() const;
        // Number of files read and decoded since creation (cache misses), for tests.
        uint64_t GetLoadCount() const;
        // Changes whenever an entry is forgotten (Reload, Clear, a new base directory, an idle entry dropped):
        // who keeps what the registry returned compares it to know when to ask again.
        uint64_t GetGeneration() const;

        // The key under which a reference is cached: the path part lexically normalized with "/" separators.
        // Nothing for an empty reference or one with a NUL or a control character.
        static std::optional<std::string> Normalize(std::string_view reference);

        private:
        struct Entry
        {
            std::shared_ptr<const ModelAsset> Model;
            std::shared_ptr<const ImageData> Image;
            std::shared_ptr<const HdrImageData> Hdr;
            bool IsImage = false;
            bool IsHdr = false;
            std::string Error;
            uint64_t Bytes = 0;
            uint64_t LastUse = 0;
        };

        Entry* Load(const std::string& key);
        // Drops the least recently used entries that nothing else holds while the loaded bytes are above the budget
        // or the number of such idle entries above MaxIdleEntries. `keep` is never dropped.
        void Trim(const Entry* keep);

        std::filesystem::path mBaseDirectory;
        std::filesystem::path mFence;
        std::shared_ptr<const FileSource> mFiles;  // never null
        std::unordered_map<std::string, Entry> mEntries;
        uint64_t mBudgetBytes;
        uint64_t mUseCounter = 0;
        uint64_t mLoadCount = 0;
        uint64_t mGeneration = 0;
        // The unknown primitives a warning was logged for (at most MaxWarnedPrimitives): each is logged once.
        std::set<std::string> mWarnedPrimitives;
    };
}
