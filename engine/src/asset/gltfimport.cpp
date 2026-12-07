#include "gltfimport.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <cgltf.h>

#include "mse/core/json.h"

namespace mse
{
    namespace
    {
        // Bounds on single numbers of a file, so that the size computations below cannot overflow 64 bits:
        // an offset below 2^40, a stride below 2^16 and a count below 2^32 give products and sums below 2^50.
        constexpr uint64_t MaxOffset = 1ull << 40;
        constexpr uint64_t MaxStride = 1ull << 16;
        constexpr uint64_t MaxCount = 1ull << 32;
        // Longest name taken from a file (the scene keeps names of up to 256 bytes).
        constexpr uint64_t MaxNameBytes = 200;
        // Longest reference to another file.
        constexpr uint64_t MaxUriBytes = 1024;

        // Extensions a file may require: the ones the importer implements, and the ones whose absence only loses
        // detail that a warning names.
        const char* const KnownExtensions[] = {"KHR_lights_punctual", "KHR_materials_emissive_strength", "KHR_texture_transform", "KHR_mesh_quantization"};

        struct DataDeleter
        {
            void operator()(cgltf_data* data) const
            {
                cgltf_free(data);
            }
        };

        const char* resultText(cgltf_result result)
        {
            switch(result)
            {
            case cgltf_result_data_too_short:
                return "the data ends too early";
            case cgltf_result_unknown_format:
                return "neither glTF JSON nor a GLB container";
            case cgltf_result_invalid_json:
                return "the JSON is malformed";
            case cgltf_result_invalid_gltf:
                return "the JSON is not a valid glTF document";
            case cgltf_result_out_of_memory:
                return "out of memory";
            case cgltf_result_legacy_gltf:
                return "glTF 1.0 is not supported";
            default:
                return "the file cannot be read";
            }
        }

        // A name from the file made safe for the scene: at most MaxNameBytes bytes, valid UTF-8, or empty.
        std::string cleanName(const char* text)
        {
            if(text == nullptr)
            {
                return {};
            }
            std::string name(text, strnlen(text, MaxNameBytes + 1));
            if(name.size() > MaxNameBytes)
            {
                name.resize(MaxNameBytes);
                //do not cut a UTF-8 sequence in two: drop continuation bytes at the end, then the lead byte
                while(!name.empty() && (static_cast<uint8_t>(name.back()) & 0xc0) == 0x80)
                {
                    name.pop_back();
                }
                if(!name.empty() && (static_cast<uint8_t>(name.back()) & 0x80) != 0)
                {
                    name.pop_back();
                }
            }
            for(char c : name)
            {
                if(static_cast<uint8_t>(c) < 0x20)
                {
                    return {};
                }
            }
            return isValidUtf8(name) ? name : std::string();
        }

        bool isFinite(double value)
        {
            return std::isfinite(value);
        }

        double finiteOr(double value, double fallback)
        {
            return std::isfinite(value) ? value : fallback;
        }

        // Standard base64 with optional padding. Returns false for a character outside the alphabet or more than
        // maxBytes of output.
        bool decodeBase64(std::string_view text, uint64_t maxBytes, std::vector<uint8_t>& out)
        {
            out.clear();
            out.reserve(std::min<uint64_t>(maxBytes, text.size() / 4 * 3 + 3));
            uint32_t buffer = 0;
            uint32_t bits = 0;
            for(char c : text)
            {
                uint32_t value = 0;
                if(c >= 'A' && c <= 'Z')
                {
                    value = static_cast<uint32_t>(c - 'A');
                }
                else if(c >= 'a' && c <= 'z')
                {
                    value = static_cast<uint32_t>(c - 'a') + 26;
                }
                else if(c >= '0' && c <= '9')
                {
                    value = static_cast<uint32_t>(c - '0') + 52;
                }
                else if(c == '+')
                {
                    value = 62;
                }
                else if(c == '/')
                {
                    value = 63;
                }
                else if(c == '=')
                {
                    break;
                }
                else
                {
                    return false;
                }
                buffer = (buffer << 6) | value;
                bits += 6;
                if(bits >= 8)
                {
                    bits -= 8;
                    if(out.size() >= maxBytes)
                    {
                        return false;
                    }
                    out.push_back(static_cast<uint8_t>((buffer >> bits) & 0xff));
                }
            }
            return true;
        }

        // A reference that may be handed to the file reader: relative, no "..", no scheme, no backslash.
        bool isSafeRelativeUri(std::string_view uri)
        {
            if(uri.empty() || uri.size() > MaxUriBytes || uri.front() == '/' || uri.find('\\') != std::string_view::npos || uri.find(':') != std::string_view::npos || uri.find('\0') != std::string_view::npos)
            {
                return false;
            }
            uint64_t start = 0;
            while(start <= uri.size())
            {
                uint64_t end = uri.find('/', start);
                if(end == std::string_view::npos)
                {
                    end = uri.size();
                }
                if(uri.substr(start, end - start) == "..")
                {
                    return false;
                }
                start = end + 1;
            }
            return true;
        }

        class Importer
        {
            public:
            Importer(const cgltf_data* data, std::string_view name, const ExternalFileReader& readFile, const ImportLimits& limits)
                : mData(data), mReadFile(readFile), mLimits(limits), mModel(std::make_shared<ModelAsset>())
            {
                mModel->Source = std::string(name);
            }

            bool Run();
            std::shared_ptr<ModelAsset> TakeModel() { return std::move(mModel); }
            const std::string& GetError() const { return mError; }
            // Loads every buffer of the file into Buffers and points cgltf's buffer objects at them (so it takes the
            // document itself, not the const view Run reads). Called before Run.
            bool LoadBuffers(cgltf_data* data);

            // Buffers the importer loaded itself; cgltf's buffer objects point into them.
            std::vector<std::vector<uint8_t>> Buffers;

            private:
            bool Fail(std::string message)
            {
                mError = std::move(message);
                return false;
            }
            void Warn(std::string message)
            {
                if(mModel->Warnings.size() < MaxImportWarnings)
                {
                    mModel->Warnings.push_back(std::move(message));
                }
                else if(mModel->Warnings.size() == MaxImportWarnings)
                {
                    mModel->Warnings.push_back("more warnings were dropped");
                }
            }
            void WarnOnce(bool& flag, std::string message)
            {
                if(!flag)
                {
                    flag = true;
                    Warn(std::move(message));
                }
            }

            bool CheckExtensions();
            bool CheckCounts();
            bool CheckViewsAndAccessors();
            bool ReadSource(const char* uri, uint64_t maxBytes, std::vector<uint8_t>& bytes, std::string& reason);
            void ReadImages();
            void ReadTextures();
            void ReadMaterials();
            bool ReadMeshes();
            bool ReadPrimitive(const cgltf_mesh& mesh, uint32_t meshIndex, uint32_t primitiveIndex);
            bool ReadFloats(const cgltf_accessor* accessor, cgltf_type type, uint32_t components, std::vector<float>& values);
            bool ReadNodes();
            void ReadLightsAndCameras();
            int32_t TextureIndex(const cgltf_texture_view& view, const char* what, const std::string& material);

            const cgltf_data* mData;
            const ExternalFileReader& mReadFile;
            const ImportLimits& mLimits;
            std::shared_ptr<ModelAsset> mModel;
            std::string mError;
            uint64_t mTexels = 0;
            bool mWarnedMode = false;
            bool mWarnedTargets = false;
            bool mWarnedTexcoord = false;
            bool mWarnedTransform = false;
            bool mWarnedSkin = false;
            bool mWarnedNonFinite = false;
        };

        bool Importer::CheckExtensions()
        {
            for(cgltf_size i = 0; i < mData->extensions_required_count; ++i)
            {
                const char* required = mData->extensions_required[i];
                bool known = false;
                for(const char* extension : KnownExtensions)
                {
                    known = known || (required != nullptr && std::strcmp(required, extension) == 0);
                }
                if(!known)
                {
                    return Fail("the file requires the extension '" + cleanName(required) + "', which is not supported");
                }
            }
            return true;
        }

        bool Importer::CheckCounts()
        {
            uint64_t primitives = 0;
            for(cgltf_size i = 0; i < mData->meshes_count; ++i)
            {
                primitives += mData->meshes[i].primitives_count;
            }
            if(mData->nodes_count > mLimits.MaxNodes)
            {
                return Fail("the file has " + std::to_string(mData->nodes_count) + " nodes; the limit is " + std::to_string(mLimits.MaxNodes));
            }
            if(primitives > mLimits.MaxSubmeshes || mData->meshes_count > mLimits.MaxSubmeshes)
            {
                return Fail("the file has " + std::to_string(primitives) + " mesh primitives; the limit is " + std::to_string(mLimits.MaxSubmeshes));
            }
            if(mData->materials_count > mLimits.MaxMaterials)
            {
                return Fail("the file has " + std::to_string(mData->materials_count) + " materials; the limit is " + std::to_string(mLimits.MaxMaterials));
            }
            if(mData->textures_count > mLimits.MaxTextures)
            {
                return Fail("the file has " + std::to_string(mData->textures_count) + " textures; the limit is " + std::to_string(mLimits.MaxTextures));
            }
            if(mData->images_count > mLimits.MaxImages)
            {
                return Fail("the file has " + std::to_string(mData->images_count) + " images; the limit is " + std::to_string(mLimits.MaxImages));
            }
            return true;
        }

        bool Importer::ReadSource(const char* uri, uint64_t maxBytes, std::vector<uint8_t>& bytes, std::string& reason)
        {
            if(uri == nullptr)
            {
                reason = "it names no data";
                return false;
            }
            const uint64_t length = strnlen(uri, mLimits.MaxFileBytes + 1);
            const std::string_view text(uri, length);
            if(text.substr(0, 5) == "data:")
            {
                const uint64_t comma = text.find(',');
                if(comma == std::string_view::npos || text.substr(0, comma).find(";base64") == std::string_view::npos)
                {
                    reason = "its data URI is not base64";
                    return false;
                }
                if(!decodeBase64(text.substr(comma + 1), maxBytes, bytes))
                {
                    reason = "its data URI is malformed or too large";
                    return false;
                }
                return true;
            }
            if(length > MaxUriBytes)
            {
                reason = "its reference is too long";
                return false;
            }
            //percent-decoding happens in place
            std::string decoded(text);
            decoded.resize(cgltf_decode_uri(decoded.data()));
            if(!isSafeRelativeUri(decoded))
            {
                reason = "its reference '" + cleanName(decoded.c_str()) + "' is not a relative path below the file's directory";
                return false;
            }
            if(!mReadFile)
            {
                reason = "the file '" + cleanName(decoded.c_str()) + "' it refers to cannot be read from here";
                return false;
            }
            std::optional<std::vector<uint8_t>> read = mReadFile(decoded, maxBytes);
            if(!read.has_value() || read->size() > maxBytes)
            {
                reason = "the file '" + cleanName(decoded.c_str()) + "' cannot be read or is too large";
                return false;
            }
            bytes = std::move(*read);
            return true;
        }

        bool Importer::LoadBuffers(cgltf_data* data)
        {
            uint64_t total = 0;
            Buffers.resize(data->buffers_count);
            for(cgltf_size i = 0; i < data->buffers_count; ++i)
            {
                cgltf_buffer& buffer = data->buffers[i];
                if(buffer.size > mLimits.MaxBufferBytes || total + buffer.size > mLimits.MaxBufferBytes)
                {
                    return Fail("the buffers of the file are larger than the limit of " + std::to_string(mLimits.MaxBufferBytes) + " bytes");
                }
                total += buffer.size;
                buffer.data_free_method = cgltf_data_free_method_none;
                if(buffer.uri == nullptr)
                {
                    //the binary chunk of a GLB container is the first buffer
                    if(i != 0 || data->bin == nullptr || data->bin_size < buffer.size)
                    {
                        return Fail("buffer " + std::to_string(i) + " has no data, or less than it declares");
                    }
                    if(reinterpret_cast<uintptr_t>(data->bin) % 4 != 0)  // the address, for its alignment
                    {
                        //cgltf reads 16-bit and 32-bit values through pointers of those types: the chunk must start
                        //at an aligned address, which a container with an odd JSON length does not give
                        const uint8_t* bytes = static_cast<const uint8_t*>(data->bin);
                        Buffers[i].assign(bytes, bytes + buffer.size);
                        buffer.data = Buffers[i].data();
                        continue;
                    }
                    //cgltf's data pointer is not const; the importer only reads through it
                    buffer.data = const_cast<void*>(data->bin);
                    continue;
                }
                std::string reason;
                if(!ReadSource(buffer.uri, mLimits.MaxBufferBytes - (total - buffer.size), Buffers[i], reason))
                {
                    return Fail("buffer " + std::to_string(i) + " cannot be loaded: " + reason);
                }
                if(Buffers[i].size() < buffer.size)
                {
                    return Fail("buffer " + std::to_string(i) + " holds " + std::to_string(Buffers[i].size()) + " bytes, but the file declares " + std::to_string(buffer.size));
                }
                buffer.data = Buffers[i].data();
            }
            return true;
        }

        // Every buffer view inside its buffer, every accessor inside its buffer view, with arithmetic that cannot
        // overflow. cgltf_validate makes the same checks, but with sums that wrap for numbers near 2^64; after this
        // function they cannot.
        bool Importer::CheckViewsAndAccessors()
        {
            for(cgltf_size i = 0; i < mData->buffer_views_count; ++i)
            {
                const cgltf_buffer_view& view = mData->buffer_views[i];
                if(view.buffer == nullptr || view.buffer->data == nullptr || view.offset > MaxOffset || view.size > MaxOffset || view.stride > MaxStride || view.offset + view.size > view.buffer->size)
                {
                    return Fail("buffer view " + std::to_string(i) + " reaches beyond its buffer");
                }
            }
            for(cgltf_size i = 0; i < mData->accessors_count; ++i)
            {
                const cgltf_accessor& accessor = mData->accessors[i];
                if(accessor.component_type == cgltf_component_type_invalid || accessor.type == cgltf_type_invalid)
                {
                    return Fail("accessor " + std::to_string(i) + " has an unknown type");
                }
                const uint64_t elementSize = cgltf_calc_size(accessor.type, accessor.component_type);
                if(accessor.count > MaxCount || accessor.offset > MaxOffset || accessor.stride > MaxStride)
                {
                    return Fail("accessor " + std::to_string(i) + " has a count, offset or stride beyond every limit");
                }
                // glTF requires every accessor to be aligned to its component type; cgltf relies on it (it reads
                // components through pointers of their type).
                const uint64_t componentSize = cgltf_component_size(accessor.component_type);
                if(componentSize == 0 || (accessor.buffer_view != nullptr && ((accessor.buffer_view->offset + accessor.offset) % componentSize != 0 || accessor.stride % componentSize != 0)))
                {
                    return Fail("accessor " + std::to_string(i) + " is not aligned to its component type");
                }
                if(accessor.buffer_view != nullptr && accessor.count != 0)
                {
                    if(accessor.offset + accessor.stride * (accessor.count - 1) + elementSize > accessor.buffer_view->size)
                    {
                        return Fail("accessor " + std::to_string(i) + " reaches beyond its buffer view");
                    }
                }
                if(accessor.is_sparse)
                {
                    const cgltf_accessor_sparse& sparse = accessor.sparse;
                    const uint64_t indexSize = cgltf_component_size(sparse.indices_component_type);
                    if(sparse.indices_buffer_view == nullptr || sparse.values_buffer_view == nullptr || indexSize == 0 || sparse.count > MaxCount || sparse.indices_byte_offset > MaxOffset || sparse.values_byte_offset > MaxOffset
                       || sparse.indices_byte_offset + indexSize * sparse.count > sparse.indices_buffer_view->size || sparse.values_byte_offset + elementSize * sparse.count > sparse.values_buffer_view->size)
                    {
                        return Fail("the sparse data of accessor " + std::to_string(i) + " reaches beyond its buffer views");
                    }
                    if((sparse.indices_buffer_view->offset + sparse.indices_byte_offset) % indexSize != 0 || (sparse.values_buffer_view->offset + sparse.values_byte_offset) % componentSize != 0)
                    {
                        return Fail("the sparse data of accessor " + std::to_string(i) + " is not aligned to its component type");
                    }
                }
            }
            return true;
        }

        void Importer::ReadImages()
        {
            mModel->Images.resize(mData->images_count);
            for(cgltf_size i = 0; i < mData->images_count; ++i)
            {
                const cgltf_image& image = mData->images[i];
                std::string label = "image " + std::to_string(i);
                std::vector<uint8_t> owned;
                std::span<const uint8_t> bytes;
                std::string reason;
                if(image.buffer_view != nullptr)
                {
                    const cgltf_buffer_view& view = *image.buffer_view;
                    if(view.has_meshopt_compression)
                    {
                        Warn(label + " was skipped: its buffer view is compressed");
                        continue;
                    }
                    //checked by CheckViewsAndAccessors
                    bytes = std::span<const uint8_t>(static_cast<const uint8_t*>(view.buffer->data) + view.offset, view.size);
                }
                else if(ReadSource(image.uri, mLimits.MaxFileBytes, owned, reason))
                {
                    bytes = owned;
                }
                else
                {
                    Warn(label + " was skipped: " + reason);
                    continue;
                }
                //the texel budget from the image's header, before it is decoded (a header-only JPEG of 8192 x 8192
                //decoded to 256 MiB first)
                uint32_t headerWidth = 0;
                uint32_t headerHeight = 0;
                if(readImageSize(bytes, headerWidth, headerHeight) && mTexels + static_cast<uint64_t>(headerWidth) * headerHeight > mLimits.MaxTexels)
                {
                    Warn(label + " was skipped: the images of the file together are larger than the limit of " + std::to_string(mLimits.MaxTexels) + " texels");
                    continue;
                }
                std::optional<ImageData> decoded = decodeImage(bytes, reason);
                if(!decoded.has_value())
                {
                    Warn(label + " was skipped: " + reason);
                    continue;
                }
                const uint64_t texels = static_cast<uint64_t>(decoded->Width) * decoded->Height;
                if(mTexels + texels > mLimits.MaxTexels)
                {
                    Warn(label + " was skipped: the images of the file together are larger than the limit of " + std::to_string(mLimits.MaxTexels) + " texels");
                    continue;
                }
                mTexels += texels;
                mModel->Images[i] = std::make_shared<const ImageData>(std::move(*decoded));
            }
        }

        void Importer::ReadTextures()
        {
            mModel->Textures.resize(mData->textures_count);
            for(cgltf_size i = 0; i < mData->textures_count; ++i)
            {
                const cgltf_texture& source = mData->textures[i];
                TextureData& texture = mModel->Textures[i];
                texture.Name = cleanName(source.name);
                if(source.image != nullptr)
                {
                    texture.Image = static_cast<int32_t>(source.image - mData->images);
                }
                else
                {
                    Warn("texture " + std::to_string(i) + " has no PNG or JPEG image");
                }
                if(source.sampler == nullptr)
                {
                    continue;
                }
                // The file's numbers are read as integers: cgltf stores whatever number the file has in its
                // enumeration types, and loading a value outside an enumeration's range is undefined.
                int32_t magFilter = 0;
                int32_t minFilter = 0;
                int32_t wrapS = 0;
                int32_t wrapT = 0;
                static_assert(sizeof(source.sampler->mag_filter) == sizeof(int32_t) && sizeof(source.sampler->wrap_s) == sizeof(int32_t));
                std::memcpy(&magFilter, &source.sampler->mag_filter, sizeof(magFilter));
                std::memcpy(&minFilter, &source.sampler->min_filter, sizeof(minFilter));
                std::memcpy(&wrapS, &source.sampler->wrap_s, sizeof(wrapS));
                std::memcpy(&wrapT, &source.sampler->wrap_t, sizeof(wrapT));
                SamplerState& sampler = texture.Sampler;
                sampler.Mag = magFilter == cgltf_filter_type_nearest ? TextureFilter::NEAREST : TextureFilter::LINEAR;
                switch(minFilter)
                {
                case cgltf_filter_type_nearest:
                    sampler.Min = TextureFilter::NEAREST;
                    sampler.Mipmaps = false;
                    break;
                case cgltf_filter_type_linear:
                    sampler.Min = TextureFilter::LINEAR;
                    sampler.Mipmaps = false;
                    break;
                case cgltf_filter_type_nearest_mipmap_nearest:
                    sampler.Min = TextureFilter::NEAREST;
                    sampler.Mip = TextureFilter::NEAREST;
                    break;
                case cgltf_filter_type_linear_mipmap_nearest:
                    sampler.Min = TextureFilter::LINEAR;
                    sampler.Mip = TextureFilter::NEAREST;
                    break;
                case cgltf_filter_type_nearest_mipmap_linear:
                    sampler.Min = TextureFilter::NEAREST;
                    sampler.Mip = TextureFilter::LINEAR;
                    break;
                default:
                    break;
                }
                const auto wrap = [](int32_t mode)
                {
                    return mode == cgltf_wrap_mode_clamp_to_edge ? TextureWrap::CLAMP : (mode == cgltf_wrap_mode_mirrored_repeat ? TextureWrap::MIRROR : TextureWrap::REPEAT);
                };
                sampler.WrapU = wrap(wrapS);
                sampler.WrapV = wrap(wrapT);
            }
        }

        int32_t Importer::TextureIndex(const cgltf_texture_view& view, const char* what, const std::string& material)
        {
            if(view.texture == nullptr)
            {
                return -1;
            }
            if(view.texcoord != 0)
            {
                WarnOnce(mWarnedTexcoord, "the " + std::string(what) + " texture of material '" + material + "' uses texture coordinate set " + std::to_string(view.texcoord) + "; only set 0 is read (further cases are not listed)");
            }
            if(view.has_transform)
            {
                WarnOnce(mWarnedTransform, "the " + std::string(what) + " texture of material '" + material + "' has a KHR_texture_transform, which is ignored (further cases are not listed)");
            }
            return static_cast<int32_t>(view.texture - mData->textures);
        }

        void Importer::ReadMaterials()
        {
            mModel->Materials.resize(mData->materials_count);
            for(cgltf_size i = 0; i < mData->materials_count; ++i)
            {
                const cgltf_material& source = mData->materials[i];
                MaterialData& material = mModel->Materials[i];
                material.Name = cleanName(source.name);
                const std::string label = material.Name.empty() ? std::to_string(i) : material.Name;
                if(source.has_pbr_metallic_roughness)
                {
                    const cgltf_pbr_metallic_roughness& pbr = source.pbr_metallic_roughness;
                    for(int32_t c = 0; c < 4; ++c)
                    {
                        material.BaseColor[c] = std::clamp(finiteOr(pbr.base_color_factor[c], 1.0), 0.0, 1.0);
                    }
                    material.Metallic = std::clamp(finiteOr(pbr.metallic_factor, 1.0), 0.0, 1.0);
                    material.Roughness = std::clamp(finiteOr(pbr.roughness_factor, 1.0), 0.0, 1.0);
                    material.BaseColorTexture = TextureIndex(pbr.base_color_texture, "base color", label);
                    material.MetallicRoughnessTexture = TextureIndex(pbr.metallic_roughness_texture, "metallic-roughness", label);
                }
                else
                {
                    Warn("material '" + label + "' has no pbrMetallicRoughness; the default values are used");
                }
                material.NormalTexture = TextureIndex(source.normal_texture, "normal", label);
                material.NormalScale = finiteOr(source.normal_texture.scale, 1.0);
                material.OcclusionTexture = TextureIndex(source.occlusion_texture, "occlusion", label);
                material.OcclusionStrength = std::clamp(finiteOr(source.occlusion_texture.scale, 1.0), 0.0, 1.0);
                material.EmissiveTexture = TextureIndex(source.emissive_texture, "emissive", label);
                for(int32_t c = 0; c < 3; ++c)
                {
                    material.Emissive[c] = std::max(0.0, finiteOr(source.emissive_factor[c], 0.0));
                }
                if(source.has_emissive_strength)
                {
                    material.EmissiveStrength = std::max(0.0, finiteOr(source.emissive_strength.emissive_strength, 1.0));
                }
                material.Alpha = source.alpha_mode == cgltf_alpha_mode_mask ? AlphaMode::MASK : (source.alpha_mode == cgltf_alpha_mode_blend ? AlphaMode::BLEND : AlphaMode::SOLID);
                material.AlphaCutoff = std::clamp(finiteOr(source.alpha_cutoff, 0.5), 0.0, 1.0);
                material.DoubleSided = source.double_sided != 0;
                if(source.unlit)
                {
                    Warn("material '" + label + "' is unlit (KHR_materials_unlit); it is shaded like any other");
                }
            }
        }

        // Reads an accessor as `components` floats per element (normalized integers become [0, 1] or [-1, 1]).
        // Returns false if the accessor has another type or its data cannot be read.
        bool Importer::ReadFloats(const cgltf_accessor* accessor, cgltf_type type, uint32_t components, std::vector<float>& values)
        {
            values.clear();
            if(accessor == nullptr || accessor->type != type || accessor->count == 0 || accessor->count > mLimits.MaxVertices)
            {
                return false;
            }
            //an accessor without data (no buffer view, no sparse values) is all zeros in glTF: as an attribute it holds
            //nothing a model can use, while its count alone would make a vertex array of any size from a few bytes
            if(accessor->buffer_view == nullptr && !accessor->is_sparse)
            {
                return false;
            }
            if(accessor->buffer_view != nullptr && accessor->buffer_view->has_meshopt_compression)
            {
                return false;
            }
            const uint64_t count = accessor->count * components;
            values.resize(count);
            if(cgltf_accessor_unpack_floats(accessor, values.data(), count) != count)
            {
                values.clear();
                return false;
            }
            return true;
        }

        bool Importer::ReadPrimitive(const cgltf_mesh& mesh, uint32_t meshIndex, uint32_t primitiveIndex)
        {
            const cgltf_primitive& primitive = mesh.primitives[primitiveIndex];
            const std::string label = "primitive " + std::to_string(primitiveIndex) + " of mesh " + std::to_string(meshIndex);
            if(primitive.type != cgltf_primitive_type_triangles)
            {
                WarnOnce(mWarnedMode, label + " was skipped: only triangle lists are read (further cases are not listed)");
                return true;
            }
            if(primitive.has_draco_mesh_compression)
            {
                Warn(label + " was skipped: Draco compression is not supported");
                return true;
            }
            if(primitive.targets_count != 0)
            {
                WarnOnce(mWarnedTargets, label + " has morph targets, which are ignored (further cases are not listed)");
            }
            const cgltf_accessor* accessors[5] = {};  //position, normal, tangent, texcoord 0, color 0
            for(cgltf_size i = 0; i < primitive.attributes_count; ++i)
            {
                const cgltf_attribute& attribute = primitive.attributes[i];
                if(attribute.index != 0)
                {
                    continue;
                }
                switch(attribute.type)
                {
                case cgltf_attribute_type_position:
                    accessors[0] = attribute.data;
                    break;
                case cgltf_attribute_type_normal:
                    accessors[1] = attribute.data;
                    break;
                case cgltf_attribute_type_tangent:
                    accessors[2] = attribute.data;
                    break;
                case cgltf_attribute_type_texcoord:
                    accessors[3] = attribute.data;
                    break;
                case cgltf_attribute_type_color:
                    accessors[4] = attribute.data;
                    break;
                default:
                    break;
                }
            }

            std::vector<float> positions;
            if(!ReadFloats(accessors[0], cgltf_type_vec3, 3, positions))
            {
                Warn(label + " was skipped: it has no readable POSITION attribute of type VEC3");
                return true;
            }
            const uint32_t vertexCount = static_cast<uint32_t>(positions.size() / 3);
            std::vector<float> normals;
            std::vector<float> tangents;
            std::vector<float> uvs;
            std::vector<float> colors;
            const bool hasNormals = accessors[1] != nullptr && accessors[1]->count == vertexCount && ReadFloats(accessors[1], cgltf_type_vec3, 3, normals);
            const bool hasTangents = hasNormals && accessors[2] != nullptr && accessors[2]->count == vertexCount && ReadFloats(accessors[2], cgltf_type_vec4, 4, tangents);
            const bool hasUvs = accessors[3] != nullptr && accessors[3]->count == vertexCount && ReadFloats(accessors[3], cgltf_type_vec2, 2, uvs);
            uint32_t colorComponents = 0;
            if(accessors[4] != nullptr && accessors[4]->count == vertexCount)
            {
                if(ReadFloats(accessors[4], cgltf_type_vec4, 4, colors))
                {
                    colorComponents = 4;
                }
                else if(ReadFloats(accessors[4], cgltf_type_vec3, 3, colors))
                {
                    colorComponents = 3;
                }
            }

            std::vector<Vertex> vertices(vertexCount);
            bool nonFinite = false;
            for(uint32_t v = 0; v < vertexCount; ++v)
            {
                Vertex& vertex = vertices[v];
                for(uint32_t c = 0; c < 3; ++c)
                {
                    const float value = positions[v * 3 + c];
                    const bool usable = std::isfinite(value) && std::fabs(value) <= MaxCoordinate;
                    nonFinite = nonFinite || !usable;
                    vertex.Position[c] = usable ? value : 0.0f;
                }
                if(hasNormals)
                {
                    const glm::vec3 unit = safeNormalize(glm::vec3(normals[v * 3], normals[v * 3 + 1], normals[v * 3 + 2]), glm::vec3(0.0f, 1.0f, 0.0f));
                    vertex.Normal[0] = unit.x;
                    vertex.Normal[1] = unit.y;
                    vertex.Normal[2] = unit.z;
                }
                if(hasUvs)
                {
                    vertex.Uv[0] = std::isfinite(uvs[v * 2]) && std::fabs(uvs[v * 2]) <= MaxCoordinate ? uvs[v * 2] : 0.0f;
                    vertex.Uv[1] = std::isfinite(uvs[v * 2 + 1]) && std::fabs(uvs[v * 2 + 1]) <= MaxCoordinate ? uvs[v * 2 + 1] : 0.0f;
                }
                for(uint32_t c = 0; c < colorComponents; ++c)
                {
                    const float value = colors[v * colorComponents + c];
                    vertex.Color[c] = std::isfinite(value) ? std::clamp(value, 0.0f, MaxCoordinate) : 1.0f;
                }
            }
            if(nonFinite)
            {
                WarnOnce(mWarnedNonFinite, label + " has positions that are not finite or beyond 1e18; they were set to 0 (further cases are not listed)");
            }

            std::vector<uint32_t> indices;
            if(primitive.indices != nullptr)
            {
                const cgltf_accessor& accessor = *primitive.indices;
                if(accessor.type != cgltf_type_scalar || accessor.is_sparse || accessor.buffer_view == nullptr || accessor.buffer_view->has_meshopt_compression
                   || (accessor.component_type != cgltf_component_type_r_8u && accessor.component_type != cgltf_component_type_r_16u && accessor.component_type != cgltf_component_type_r_32u))
                {
                    Warn(label + " was skipped: its indices are not plain unsigned integers");
                    return true;
                }
                if(accessor.count > mLimits.MaxIndices)
                {
                    return Fail(label + " has " + std::to_string(accessor.count) + " indices; the limit is " + std::to_string(mLimits.MaxIndices));
                }
                indices.resize(accessor.count);
                for(cgltf_size i = 0; i < accessor.count; ++i)
                {
                    const cgltf_size index = cgltf_accessor_read_index(&accessor, i);
                    if(index >= vertexCount)
                    {
                        Warn(label + " was skipped: index " + std::to_string(i) + " names a vertex that does not exist");
                        return true;
                    }
                    indices[i] = static_cast<uint32_t>(index);
                }
            }
            else
            {
                indices.resize(vertexCount);
                for(uint32_t i = 0; i < vertexCount; ++i)
                {
                    indices[i] = i;
                }
            }
            if(indices.size() % 3 != 0)
            {
                Warn(label + ": the number of indices is not a multiple of 3; the rest is dropped");
                indices.resize(indices.size() - indices.size() % 3);
            }
            if(indices.empty())
            {
                Warn(label + " was skipped: it has no triangle");
                return true;
            }

            //the flat-shaded copy has a vertex per index: the limit is checked before it is made
            if(!hasNormals && mModel->Geometry.Vertices.size() + indices.size() > mLimits.MaxVertices)
            {
                return Fail("the file has more than " + std::to_string(mLimits.MaxVertices) + " vertices (a primitive without normals has a vertex per index)");
            }
            if(!hasNormals)
            {
                computeFlatNormals(vertices, indices);
            }
            if(mModel->Geometry.Vertices.size() + vertices.size() > mLimits.MaxVertices)
            {
                return Fail("the file has more than " + std::to_string(mLimits.MaxVertices) + " vertices");
            }
            if(mModel->Geometry.Indices.size() + indices.size() > mLimits.MaxIndices)
            {
                return Fail("the file has more than " + std::to_string(mLimits.MaxIndices) + " indices");
            }
            bool tangentsOk = hasTangents;
            if(hasTangents)
            {
                for(uint32_t v = 0; v < vertexCount && tangentsOk; ++v)
                {
                    const glm::vec3 t = safeNormalize(glm::vec3(tangents[v * 4], tangents[v * 4 + 1], tangents[v * 4 + 2]), glm::vec3(0.0f));
                    if(t == glm::vec3(0.0f) || !std::isfinite(tangents[v * 4 + 3]))
                    {
                        tangentsOk = false;
                        break;
                    }
                    Vertex& vertex = vertices[v];
                    vertex.Tangent[0] = t.x;
                    vertex.Tangent[1] = t.y;
                    vertex.Tangent[2] = t.z;
                    vertex.Tangent[3] = tangents[v * 4 + 3] < 0.0f ? -1.0f : 1.0f;
                }
            }
            if(!tangentsOk)
            {
                generateTangents(vertices, indices);
            }

            std::string name = cleanName(mesh.name);
            if(name.empty())
            {
                name = "mesh" + std::to_string(meshIndex);
            }
            if(mesh.primitives_count > 1)
            {
                name += "." + std::to_string(primitiveIndex);
            }
            const int32_t material = primitive.material != nullptr ? static_cast<int32_t>(primitive.material - mData->materials) : -1;
            appendSubmesh(mModel->Geometry, std::move(name), vertices, indices, material);
            return true;
        }

        bool Importer::ReadMeshes()
        {
            mModel->Meshes.resize(mData->meshes_count);
            for(cgltf_size i = 0; i < mData->meshes_count; ++i)
            {
                const cgltf_mesh& mesh = mData->meshes[i];
                MeshGroup& group = mModel->Meshes[i];
                group.Name = cleanName(mesh.name);
                group.FirstSubmesh = static_cast<uint32_t>(mModel->Geometry.Submeshes.size());
                for(cgltf_size p = 0; p < mesh.primitives_count; ++p)
                {
                    if(!ReadPrimitive(mesh, static_cast<uint32_t>(i), static_cast<uint32_t>(p)))
                    {
                        return false;
                    }
                }
                group.SubmeshCount = static_cast<uint32_t>(mModel->Geometry.Submeshes.size()) - group.FirstSubmesh;
            }
            return true;
        }

        bool Importer::ReadNodes()
        {
            const uint32_t count = static_cast<uint32_t>(mData->nodes_count);
            mModel->Nodes.resize(count);
            for(uint32_t i = 0; i < count; ++i)
            {
                const cgltf_node& source = mData->nodes[i];
                NodeData& node = mModel->Nodes[i];
                node.Name = cleanName(source.name);
                node.Parent = source.parent != nullptr ? static_cast<int32_t>(source.parent - mData->nodes) : -1;
                // A node is taken as a child only by the parent cgltf recorded for it and only once, so the
                // children form a forest even if the file lists a node under several parents.
                for(cgltf_size c = 0; c < source.children_count; ++c)
                {
                    const cgltf_node* child = source.children[c];
                    if(child == nullptr || child->parent != &source)
                    {
                        continue;
                    }
                    const uint32_t childIndex = static_cast<uint32_t>(child - mData->nodes);
                    if(std::find(node.Children.begin(), node.Children.end(), childIndex) == node.Children.end())
                    {
                        node.Children.push_back(childIndex);
                    }
                }
                bool transformOk = true;
                if(source.has_matrix)
                {
                    //column-major 4x4: translation in the last column, rotation times scale in the upper 3x3
                    glm::dvec3 columns[3];
                    for(int32_t c = 0; c < 3; ++c)
                    {
                        columns[c] = glm::dvec3(source.matrix[c * 4], source.matrix[c * 4 + 1], source.matrix[c * 4 + 2]);
                    }
                    node.Translation = glm::dvec3(source.matrix[12], source.matrix[13], source.matrix[14]);
                    glm::dvec3 scale(glm::length(columns[0]), glm::length(columns[1]), glm::length(columns[2]));
                    if(glm::dot(glm::cross(columns[0], columns[1]), columns[2]) < 0.0)
                    {
                        //a mirrored matrix: put the mirror into the x scale
                        scale.x = -scale.x;
                    }
                    transformOk = isFinite(scale.x + scale.y + scale.z) && scale.x != 0.0 && scale.y != 0.0 && scale.z != 0.0;
                    if(transformOk)
                    {
                        const glm::dmat3 rotation(columns[0] / scale.x, columns[1] / scale.y, columns[2] / scale.z);
                        node.Rotation = glm::normalize(glm::quat_cast(rotation));
                        node.Scale = scale;
                        const double shear = std::fabs(glm::dot(rotation[0], rotation[1])) + std::fabs(glm::dot(rotation[0], rotation[2])) + std::fabs(glm::dot(rotation[1], rotation[2]));
                        if(shear > 1e-4)
                        {
                            Warn("the matrix of node " + std::to_string(i) + " is sheared; it was replaced by the nearest translation, rotation and scale");
                        }
                    }
                }
                else
                {
                    if(source.has_translation)
                    {
                        node.Translation = glm::dvec3(source.translation[0], source.translation[1], source.translation[2]);
                    }
                    if(source.has_rotation)
                    {
                        //glTF stores x, y, z, w
                        const glm::dquat rotation(source.rotation[3], source.rotation[0], source.rotation[1], source.rotation[2]);
                        const double length = glm::length(rotation);
                        transformOk = length > 0.0 && isFinite(length);
                        if(transformOk)
                        {
                            node.Rotation = rotation / length;
                        }
                    }
                    if(source.has_scale)
                    {
                        node.Scale = glm::dvec3(source.scale[0], source.scale[1], source.scale[2]);
                    }
                }
                if(!transformOk || !isFinite(node.Translation.x + node.Translation.y + node.Translation.z) || !isFinite(node.Scale.x + node.Scale.y + node.Scale.z) || !isFinite(node.Rotation.w + node.Rotation.x + node.Rotation.y + node.Rotation.z))
                {
                    Warn("the transform of node " + std::to_string(i) + " is not usable (zero scale or rotation, or a value that is not finite); the identity is used");
                    node.Translation = glm::dvec3(0.0);
                    node.Rotation = glm::dquat(1.0, 0.0, 0.0, 0.0);
                    node.Scale = glm::dvec3(1.0);
                }
                if(source.mesh != nullptr)
                {
                    node.Mesh = static_cast<int32_t>(source.mesh - mData->meshes);
                }
                if(source.light != nullptr)
                {
                    node.Light = static_cast<int32_t>(source.light - mData->lights);
                }
                if(source.camera != nullptr)
                {
                    node.Camera = static_cast<int32_t>(source.camera - mData->cameras);
                }
                if(source.skin != nullptr)
                {
                    WarnOnce(mWarnedSkin, "node " + std::to_string(i) + " has a skin, which is ignored: the mesh is drawn in its bind pose (further cases are not listed)");
                }
            }

            // Depth of every node by walking up at most MaxDepth parents: bounds the hierarchy and refuses cycles.
            for(uint32_t i = 0; i < count; ++i)
            {
                uint32_t depth = 1;
                int32_t parent = mModel->Nodes[i].Parent;
                while(parent >= 0 && depth <= mLimits.MaxDepth)
                {
                    ++depth;
                    parent = mModel->Nodes[static_cast<uint32_t>(parent)].Parent;
                }
                if(depth > mLimits.MaxDepth)
                {
                    return Fail("the node hierarchy is deeper than " + std::to_string(mLimits.MaxDepth) + " levels, or has a cycle");
                }
            }

            // The roots: those of the file's scene, else every node without a parent.
            const cgltf_scene* scene = mData->scene != nullptr ? mData->scene : (mData->scenes_count != 0 ? &mData->scenes[0] : nullptr);
            if(scene != nullptr)
            {
                for(cgltf_size i = 0; i < scene->nodes_count; ++i)
                {
                    const cgltf_node* root = scene->nodes[i];
                    if(root == nullptr || root->parent != nullptr)
                    {
                        continue;
                    }
                    const uint32_t index = static_cast<uint32_t>(root - mData->nodes);
                    if(std::find(mModel->RootNodes.begin(), mModel->RootNodes.end(), index) == mModel->RootNodes.end())
                    {
                        mModel->RootNodes.push_back(index);
                    }
                }
                if(mData->scenes_count > 1)
                {
                    Warn("the file has " + std::to_string(mData->scenes_count) + " scenes; only its default scene is read");
                }
            }
            else
            {
                for(uint32_t i = 0; i < count; ++i)
                {
                    if(mModel->Nodes[i].Parent < 0)
                    {
                        mModel->RootNodes.push_back(i);
                    }
                }
            }
            return true;
        }

        void Importer::ReadLightsAndCameras()
        {
            mModel->Lights.resize(mData->lights_count);
            for(cgltf_size i = 0; i < mData->lights_count; ++i)
            {
                const cgltf_light& source = mData->lights[i];
                LightData& light = mModel->Lights[i];
                light.Name = cleanName(source.name);
                light.Type = source.type == cgltf_light_type_point ? LightType::POINT : (source.type == cgltf_light_type_spot ? LightType::SPOT : LightType::DIRECTIONAL);
                for(int32_t c = 0; c < 3; ++c)
                {
                    light.Color[c] = std::max(0.0, finiteOr(source.color[c], 1.0));
                }
                light.Intensity = std::max(0.0, finiteOr(source.intensity, 1.0));
                light.Range = std::max(0.0, finiteOr(source.range, 0.0));
                const double halfPi = 1.5707963267948966;
                light.InnerConeAngle = std::clamp(finiteOr(source.spot_inner_cone_angle, 0.0), 0.0, halfPi);
                light.OuterConeAngle = std::clamp(finiteOr(source.spot_outer_cone_angle, halfPi / 2.0), light.InnerConeAngle, halfPi);
            }
            mModel->Cameras.resize(mData->cameras_count);
            for(cgltf_size i = 0; i < mData->cameras_count; ++i)
            {
                const cgltf_camera& source = mData->cameras[i];
                CameraData& camera = mModel->Cameras[i];
                camera.Name = cleanName(source.name);
                if(source.type == cgltf_camera_type_orthographic)
                {
                    const cgltf_camera_orthographic& orthographic = source.data.orthographic;
                    camera.Projection = CameraProjection::ORTHOGRAPHIC;
                    const double size = 2.0 * finiteOr(orthographic.ymag, 5.0);
                    camera.OrthographicSize = size > 0.0 ? size : 10.0;
                    camera.NearPlane = finiteOr(orthographic.znear, 0.1);
                    camera.FarPlane = finiteOr(orthographic.zfar, 1000.0);
                }
                else if(source.type == cgltf_camera_type_perspective)
                {
                    const cgltf_camera_perspective& perspective = source.data.perspective;
                    const double fov = finiteOr(perspective.yfov, 0.8);
                    camera.FieldOfView = fov > 0.0 && fov < 3.14 ? fov : 0.8;
                    camera.NearPlane = finiteOr(perspective.znear, 0.1);
                    camera.FarPlane = perspective.has_zfar ? finiteOr(perspective.zfar, 1000.0) : 1000.0;
                }
                if(!(camera.NearPlane > 0.0))
                {
                    camera.NearPlane = 0.1;
                }
                if(!(camera.FarPlane > camera.NearPlane))
                {
                    camera.FarPlane = camera.NearPlane * 10000.0;
                }
            }
        }

        bool Importer::Run()
        {
            if(!CheckExtensions() || !CheckCounts() || !CheckViewsAndAccessors())
            {
                return false;
            }
            // cgltf's own consistency checks (indices inside the vertex range, attribute counts, sparse indices,
            // parents without cycles). The bounds above keep its size arithmetic from overflowing.
            const cgltf_result valid = cgltf_validate(const_cast<cgltf_data*>(mData));
            if(valid != cgltf_result_success)
            {
                return Fail(std::string("the file is not consistent: ") + (valid == cgltf_result_data_too_short ? "an accessor or an index reaches beyond its data" : "its meshes, nodes or accessors contradict each other"));
            }
            for(cgltf_size i = 0; i < mData->extensions_used_count; ++i)
            {
                const char* used = mData->extensions_used[i];
                bool known = false;
                for(const char* extension : KnownExtensions)
                {
                    known = known || (used != nullptr && std::strcmp(used, extension) == 0);
                }
                if(!known)
                {
                    Warn("the extension '" + cleanName(used) + "' is not supported; what it describes is ignored");
                }
            }
            if(mData->animations_count != 0)
            {
                Warn("the file has " + std::to_string(mData->animations_count) + " animations, which are ignored");
            }
            ReadImages();
            ReadTextures();
            ReadMaterials();
            if(!ReadMeshes() || !ReadNodes())
            {
                return false;
            }
            ReadLightsAndCameras();
            return true;
        }
    }

    ModelImportResult importGltf(std::span<const uint8_t> data, std::string_view name, const ExternalFileReader& readFile, const ImportLimits& limits)
    {
        ModelImportResult result;
        const std::string label = cleanName(std::string(name).c_str());
        if(data.empty())
        {
            result.Error = label + ": the file is empty";
            return result;
        }
        // A GLB container: 12 bytes of header, then the JSON chunk's length at offset 12. Plain glTF is JSON only.
        const bool binary = data.size() >= 20 && std::memcmp(data.data(), "glTF", 4) == 0;
        uint64_t jsonBytes = data.size();
        if(binary)
        {
            jsonBytes = static_cast<uint64_t>(data[12]) | (static_cast<uint64_t>(data[13]) << 8) | (static_cast<uint64_t>(data[14]) << 16) | (static_cast<uint64_t>(data[15]) << 24);
        }
        if(jsonBytes > limits.MaxFileBytes || data.size() > limits.MaxFileBytes + limits.MaxBufferBytes)
        {
            result.Error = label + ": the file is larger than the limit (" + std::to_string(limits.MaxFileBytes) + " bytes of JSON, " + std::to_string(limits.MaxBufferBytes) + " bytes of buffers)";
            return result;
        }

        cgltf_options options;
        std::memset(&options, 0, sizeof(options));
        cgltf_data* parsed = nullptr;
        const cgltf_result parseResult = cgltf_parse(&options, data.data(), data.size(), &parsed);
        std::unique_ptr<cgltf_data, DataDeleter> document(parsed);
        if(parseResult != cgltf_result_success || document == nullptr)
        {
            result.Error = label + ": " + resultText(parseResult);
            return result;
        }

        // The importer (and with it the buffers cgltf's objects point into) lives until the document is freed.
        Importer importer(document.get(), label, readFile, limits);
        if(!importer.LoadBuffers(document.get()) || !importer.Run())
        {
            result.Error = label + ": " + importer.GetError();
            return result;
        }
        result.Model = importer.TakeModel();
        return result;
    }

    ModelImportResult importGltfFrom(const FileSource& files, std::string_view name, const ImportLimits& limits)
    {
        ModelImportResult result;
        const std::string label = std::filesystem::path(name).filename().string();
        const FileStat stat = files.Stat(name);
        if(stat.Status == FileStatus::OUTSIDE && !files.IsPack())
        {
            //the source's own words (outside the sandbox directory, or outside the confined root), as images say
            std::string outside;
            files.Read(name, 0, outside);
            result.Error = label + ": " + outside;
            return result;
        }
        if(stat.Status != FileStatus::OK)
        {
            result.Error = label + (files.IsPack() ? ": the file is not in the pack" : ": the file cannot be read");
            return result;
        }
        if(stat.Size > limits.MaxFileBytes + limits.MaxBufferBytes)
        {
            result.Error = label + ": the file is larger than the limit of " + std::to_string(limits.MaxFileBytes + limits.MaxBufferBytes) + " bytes";
            return result;
        }
        std::string error;
        const std::optional<std::vector<uint8_t>> data = files.Read(name, limits.MaxFileBytes + limits.MaxBufferBytes, error);
        if(!data.has_value())
        {
            result.Error = label + (files.IsPack() ? ": " + error : ": the file cannot be read");
            return result;
        }
        //buffers and images lie relative to the file's directory, in the same source
        const std::filesystem::path directory = std::filesystem::path(name).parent_path();
        const ExternalFileReader reader = [&directory, &files](std::string_view uri, uint64_t maxBytes) -> std::optional<std::vector<uint8_t>>
        {
            std::string ignored;
            return files.Read((directory / std::filesystem::path(uri)).generic_string(), maxBytes, ignored);
        };
        return importGltf(*data, label, reader, limits);
    }

    ModelImportResult importGltfFile(const std::filesystem::path& path, const ImportLimits& limits)
    {
        const DirectoryFileSource directory(path.parent_path(), false);
        return importGltfFrom(directory, path.filename().generic_string(), limits);
    }
}
