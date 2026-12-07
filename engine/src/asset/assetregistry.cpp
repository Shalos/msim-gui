#include "assetregistry.h"

#include <algorithm>
#include <charconv>

#include "mse/asset/gltfimport.h"
#include "mse/asset/meshprimitives.h"
#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        // Largest image file read on its own (a texture named by a material): 256 MiB, far above any PNG or JPEG of
        // MaxImageDimension squared texels that compresses at all.
        constexpr uint64_t MaxImageFileBytes = 256ull * 1024 * 1024;

        std::string lowerExtension(const std::string& path)
        {
            std::string extension = std::filesystem::path(path).extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(), [](char c)
                           {
                               return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                           });
            return extension;
        }

        // Why a file was not read. On disk the text is what it always was; a pack says what it lacks.
        std::string unreadable(const FileSource& files, const std::string& key, uint64_t maxBytes, const std::string& readError)
        {
            if(files.IsPack() || readError.find("outside the sandbox") != std::string::npos)
            {
                return key + ": " + readError;
            }
            return key + ": the file cannot be read or is larger than " + std::to_string(maxBytes) + " bytes";
        }

        // Largest .hdr file read: an 8k environment is about 100 MiB.
        constexpr uint64_t MaxHdrFileBytes = 256ull * 1024 * 1024;

        bool isIdle(const std::shared_ptr<const ModelAsset>& model, const std::shared_ptr<const ImageData>& image, const std::shared_ptr<const HdrImageData>& hdr = nullptr)
        {
            if(hdr != nullptr && hdr.use_count() > 1)
            {
                return false;
            }
            if(model != nullptr)
            {
                if(model.use_count() > 1)
                {
                    return false;
                }
                // The images of a model are handed out one by one as textures.
                for(const std::shared_ptr<const ImageData>& modelImage : model->Images)
                {
                    if(modelImage != nullptr && modelImage.use_count() > 1)
                    {
                        return false;
                    }
                }
            }
            return image == nullptr || image.use_count() <= 1;
        }
    }

    AssetRegistry::AssetRegistry(uint64_t budgetBytes)
        : mFiles(std::make_shared<DirectoryFileSource>(std::filesystem::path(), false)), mBudgetBytes(budgetBytes)
    {
    }

    void AssetRegistry::SetBaseDirectory(const std::filesystem::path& directory)
    {
        if(directory != mBaseDirectory)
        {
            mBaseDirectory = directory;
            mFiles = std::make_shared<DirectoryFileSource>(directory, false, mFence);
            mEntries.clear();
            ++mGeneration;
        }
    }

    void AssetRegistry::SetFence(const std::filesystem::path& fence)
    {
        if(fence != mFence)
        {
            mFence = fence;
            //a pack given as the source is not a directory: only the directory sources are fenced
            if(mFiles->GetKind() == FileSourceKind::DIRECTORY)
            {
                mFiles = std::make_shared<DirectoryFileSource>(mBaseDirectory, false, mFence);
            }
            mEntries.clear();
            ++mGeneration;
        }
    }

    void AssetRegistry::SetFileSource(std::shared_ptr<const FileSource> files)
    {
        if(files != nullptr && files != mFiles)
        {
            mBaseDirectory.clear();
            mFiles = std::move(files);
            mEntries.clear();
            ++mGeneration;
        }
    }

    const FileSource& AssetRegistry::GetFileSource() const
    {
        return *mFiles;
    }

    const std::filesystem::path& AssetRegistry::GetBaseDirectory() const
    {
        return mBaseDirectory;
    }

    std::optional<std::string> AssetRegistry::Normalize(std::string_view reference)
    {
        if(reference.empty())
        {
            return std::nullopt;
        }
        for(char c : reference)
        {
            if(static_cast<uint8_t>(c) < 0x20)
            {
                return std::nullopt;
            }
        }
        if(reference.substr(0, PrimitivePrefix.size()) == PrimitivePrefix)
        {
            return std::string(reference);
        }
        std::string normalized = std::filesystem::path(reference).lexically_normal().generic_string();
        if(normalized.empty() || normalized == ".")
        {
            return std::nullopt;
        }
        return normalized;
    }

    AssetRegistry::Entry* AssetRegistry::Load(const std::string& key)
    {
        const auto found = mEntries.find(key);
        if(found != mEntries.end())
        {
            found->second.LastUse = ++mUseCounter;
            return &found->second;
        }

        Entry entry;
        ++mLoadCount;
        if(key.substr(0, PrimitivePrefix.size()) == PrimitivePrefix)
        {
            std::optional<MeshData> mesh = makePrimitive(std::string_view(key).substr(PrimitivePrefix.size()));
            if(mesh.has_value())
            {
                std::shared_ptr<ModelAsset> model = std::make_shared<ModelAsset>();
                model->Source = key;
                model->Geometry = std::move(*mesh);
                MeshGroup group;
                group.Name = model->Geometry.Submeshes.front().Name;
                group.SubmeshCount = 1;
                model->Meshes.push_back(group);
                entry.Model = std::move(model);
            }
            else
            {
                entry.Error = "there is no primitive '" + key.substr(PrimitivePrefix.size(), 64) + "'";
            }
        }
        else
        {
            const std::string extension = lowerExtension(key);
            if(extension == ".gltf" || extension == ".glb")
            {
                ModelImportResult imported = importGltfFrom(*mFiles, key);
                entry.Model = std::move(imported.Model);
                entry.Error = std::move(imported.Error);
            }
            else if(extension == ".png" || extension == ".jpg" || extension == ".jpeg")
            {
                entry.IsImage = true;
                std::string readError;
                const std::optional<std::vector<uint8_t>> data = mFiles->Read(key, MaxImageFileBytes, readError);
                if(!data.has_value())
                {
                    entry.Error = unreadable(*mFiles, key, MaxImageFileBytes, readError);
                }
                else
                {
                    std::string error;
                    std::optional<ImageData> image = decodeImage(*data, error);
                    if(image.has_value())
                    {
                        entry.Image = std::make_shared<const ImageData>(std::move(*image));
                    }
                    else
                    {
                        entry.Error = key + ": " + error;
                    }
                }
            }
            else if(extension == ".hdr")
            {
                entry.IsHdr = true;
                std::string readError;
                const std::optional<std::vector<uint8_t>> data = mFiles->Read(key, MaxHdrFileBytes, readError);
                if(!data.has_value())
                {
                    entry.Error = unreadable(*mFiles, key, MaxHdrFileBytes, readError);
                }
                else
                {
                    std::string error;
                    std::optional<HdrImageData> image = decodeHdr(*data, error);
                    if(image.has_value())
                    {
                        entry.Hdr = std::make_shared<const HdrImageData>(std::move(*image));
                    }
                    else
                    {
                        entry.Error = key + ": " + error;
                    }
                }
            }
            else
            {
                entry.Error = key + ": not a supported asset (glTF: .gltf, .glb; images: .png, .jpg, .jpeg; environments: .hdr; or primitive:<name>)";
            }
        }
        if(entry.Model != nullptr)
        {
            entry.Bytes = entry.Model->GetByteSize();
        }
        else if(entry.Image != nullptr)
        {
            entry.Bytes = entry.Image->GetByteSize();
        }
        else if(entry.Hdr != nullptr)
        {
            entry.Bytes = entry.Hdr->GetByteSize();
        }
        else if(key.substr(0, PrimitivePrefix.size()) != PrimitivePrefix)
        {
            logWarn("asset", "{}", entry.Error);
        }
        else if(!mWarnedPrimitives.contains(key) && mWarnedPrimitives.size() < MaxWarnedPrimitives)
        {
            //What a primitive name gives never changes, so an unknown one is logged once while the registry lives:
            //also after Reload, Clear, a new base directory, or when the remembered failure was dropped as idle.
            mWarnedPrimitives.insert(key);
            logWarn("asset", "{}", entry.Error);
            if(mWarnedPrimitives.size() == MaxWarnedPrimitives)
            {
                logWarn("asset", "{} unknown primitives were asked for; further ones are not logged (GetError still names them)", MaxWarnedPrimitives);
            }
        }
        entry.LastUse = ++mUseCounter;
        Entry* stored = &mEntries.emplace(key, std::move(entry)).first->second;
        Trim(stored);
        return stored;
    }

    void AssetRegistry::Trim(const Entry* keep)
    {
        // Bounded: every round removes one entry or ends the loop.
        while(true)
        {
            uint64_t bytes = 0;
            uint32_t idle = 0;
            auto oldest = mEntries.end();
            for(auto it = mEntries.begin(); it != mEntries.end(); ++it)
            {
                bytes += it->second.Bytes;
                if(&it->second == keep || !isIdle(it->second.Model, it->second.Image, it->second.Hdr))
                {
                    continue;
                }
                ++idle;
                if(oldest == mEntries.end() || it->second.LastUse < oldest->second.LastUse)
                {
                    oldest = it;
                }
            }
            if(oldest == mEntries.end() || (bytes <= mBudgetBytes && idle <= MaxIdleEntries))
            {
                return;
            }
            mEntries.erase(oldest);
            ++mGeneration;
        }
    }

    std::shared_ptr<const ModelAsset> AssetRegistry::GetModel(std::string_view reference)
    {
        const std::optional<std::string> key = Normalize(reference);
        if(!key.has_value())
        {
            return nullptr;
        }
        const Entry* entry = Load(*key);
        return entry->Model;
    }

    std::optional<TextureSource> AssetRegistry::GetTexture(std::string_view reference)
    {
        // "<model>#texture<N>"
        const uint64_t marker = reference.rfind(TextureMarker);
        if(marker != std::string_view::npos)
        {
            const std::string_view number = reference.substr(marker + TextureMarker.size());
            uint32_t index = 0;
            const std::from_chars_result parsed = std::from_chars(number.data(), number.data() + number.size(), index);
            if(number.empty() || parsed.ec != std::errc() || parsed.ptr != number.data() + number.size())
            {
                return std::nullopt;
            }
            const std::shared_ptr<const ModelAsset> model = GetModel(reference.substr(0, marker));
            if(model == nullptr || index >= model->Textures.size())
            {
                return std::nullopt;
            }
            const TextureData& texture = model->Textures[index];
            if(texture.Image < 0 || static_cast<uint64_t>(texture.Image) >= model->Images.size() || model->Images[static_cast<uint32_t>(texture.Image)] == nullptr)
            {
                return std::nullopt;
            }
            return TextureSource{model->Images[static_cast<uint32_t>(texture.Image)], texture.Sampler};
        }
        const std::optional<std::string> key = Normalize(reference);
        if(!key.has_value())
        {
            return std::nullopt;
        }
        const Entry* entry = Load(*key);
        if(entry->Image == nullptr)
        {
            return std::nullopt;
        }
        return TextureSource{entry->Image, SamplerState()};
    }

    std::shared_ptr<const HdrImageData> AssetRegistry::GetHdrImage(std::string_view reference)
    {
        const std::optional<std::string> key = Normalize(reference);
        if(!key.has_value())
        {
            return nullptr;
        }
        const Entry* entry = Load(*key);
        return entry->Hdr;
    }

    std::string AssetRegistry::GetError(std::string_view reference) const
    {
        const uint64_t marker = reference.rfind(TextureMarker);
        const std::optional<std::string> key = Normalize(marker != std::string_view::npos ? reference.substr(0, marker) : reference);
        if(!key.has_value())
        {
            return "not a valid asset reference";
        }
        const auto found = mEntries.find(*key);
        return found != mEntries.end() ? found->second.Error : std::string();
    }

    bool AssetRegistry::Reload(std::string_view reference)
    {
        const std::optional<std::string> key = Normalize(reference);
        if(!key.has_value() || mEntries.erase(*key) == 0)
        {
            return false;
        }
        ++mGeneration;
        return true;
    }

    void AssetRegistry::Clear()
    {
        mEntries.clear();
        ++mGeneration;
    }

    std::vector<AssetInfo> AssetRegistry::List() const
    {
        std::vector<AssetInfo> list;
        list.reserve(mEntries.size());
        for(const auto& [key, entry] : mEntries)
        {
            AssetInfo info;
            info.Reference = key;
            info.Kind = entry.IsHdr ? "hdri" : entry.IsImage ? "image"
                                                             : "model";
            info.Loaded = entry.Model != nullptr || entry.Image != nullptr || entry.Hdr != nullptr;
            info.Error = entry.Error;
            info.Bytes = entry.Bytes;
            if(entry.Model != nullptr)
            {
                info.Submeshes = static_cast<uint32_t>(entry.Model->Geometry.Submeshes.size());
                info.Materials = static_cast<uint32_t>(entry.Model->Materials.size());
                info.Textures = static_cast<uint32_t>(entry.Model->Textures.size());
                info.Warnings = static_cast<uint32_t>(entry.Model->Warnings.size());
            }
            info.InUse = !isIdle(entry.Model, entry.Image, entry.Hdr);
            list.push_back(std::move(info));
        }
        std::sort(list.begin(), list.end(), [](const AssetInfo& a, const AssetInfo& b)
                  {
                      return a.Reference < b.Reference;
                  });
        return list;
    }

    uint32_t AssetRegistry::GetEntryCount() const
    {
        return static_cast<uint32_t>(mEntries.size());
    }

    uint64_t AssetRegistry::GetLoadedBytes() const
    {
        uint64_t bytes = 0;
        for(const auto& [key, entry] : mEntries)
        {
            bytes += entry.Bytes;
        }
        return bytes;
    }

    uint64_t AssetRegistry::GetBudgetBytes() const
    {
        return mBudgetBytes;
    }

    uint64_t AssetRegistry::GetLoadCount() const
    {
        return mLoadCount;
    }

    uint64_t AssetRegistry::GetGeneration() const
    {
        return mGeneration;
    }
}
