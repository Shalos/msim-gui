#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/asset/modelasset.h"
#include "mse/core/filesource.h"

// glTF 2.0 import (.gltf with external or embedded buffers and images, and binary .glb), through cgltf.
//
// What is read: triangle meshes (POSITION, NORMAL, TANGENT, TEXCOORD_0, COLOR_0, indices of any type, normalized
// integer attributes), the node hierarchy with transforms, the scene's roots, materials (pbrMetallicRoughness with
// all five textures, normal scale, occlusion strength, emissive with KHR_materials_emissive_strength, alpha mode and
// cutoff, double sided), textures with their samplers, PNG and JPEG images, KHR_lights_punctual lights and cameras.
// Generated when missing: normals (flat, as the specification asks) and tangents (generateTangents, meshdata.h).
// Sparse attribute accessors are read (their values replace the base data, which may be absent: zeros). An attribute
// accessor without any data (no buffer view, no sparse values) is all zeros and is treated as missing.
// Not read (each named in a warning when the file uses it): points, lines, strips and fans, morph targets, skins,
// animations, texture coordinate sets other than 0, KHR_texture_transform, and every extension not named above. A file that requires an extension the importer does not implement (extensionsRequired) is refused.
//
// The importer trusts nothing in the file: every count, offset and index is checked against the data that is
// there before it is used, sizes and counts are bounded by ImportLimits, and a malformed file gives an error or a
// warning, never a crash. References to files (buffers, images) must be relative paths without ".." that stay
// below the directory of the glTF file.
namespace mse
{
    // Most warnings an import keeps; if there are more, the last entry says so.
    inline constexpr uint32_t MaxImportWarnings = 100;

    // Bounds of one import. The defaults are far above what a model of a mechanism needs and far below what would
    // exhaust memory: 64 MiB of JSON, 512 MiB of buffers, 16 million vertices and 48 million indices (1 GiB and
    // 192 MiB in memory), 256 million texels (1 GiB decoded).
    struct ImportLimits
    {
        uint64_t MaxFileBytes = 64ull * 1024 * 1024;
        uint64_t MaxBufferBytes = 512ull * 1024 * 1024;
        uint32_t MaxVertices = 16u * 1024 * 1024;
        uint32_t MaxIndices = 48u * 1024 * 1024;
        uint32_t MaxSubmeshes = 65536;
        uint32_t MaxNodes = 100000;
        uint32_t MaxMaterials = 65536;
        uint32_t MaxTextures = 65536;
        uint32_t MaxImages = 4096;
        uint64_t MaxTexels = 256ull * 1024 * 1024;
        // Deepest node hierarchy; deeper files are refused (the scene's own limit is MaxHierarchyDepth = 256, and
        // an imported model gets one more level above it).
        uint32_t MaxDepth = 200;
    };

    struct ModelImportResult
    {
        // The model, or nullptr with Error set.
        std::shared_ptr<ModelAsset> Model;
        std::string Error;
    };

    // Reads a file the glTF refers to: `uri` is the reference after percent-decoding, already checked to be a relative
    // path without "..", and `maxBytes` the most the importer accepts. Returns nothing if it cannot be read.
    using ExternalFileReader = std::function<std::optional<std::vector<uint8_t>>(std::string_view uri, uint64_t maxBytes)>;

    // Imports a glTF from memory (.gltf JSON text or .glb, told apart by content). `name` is used in messages;
    // `readFile` supplies buffers and images that are not embedded (it may be empty: such references then fail).
    ModelImportResult importGltf(std::span<const uint8_t> data, std::string_view name, const ExternalFileReader& readFile, const ImportLimits& limits = {});

    // Imports the glTF file `name` of a file source; buffers and images are read from the same source, relative to
    // the file's directory.
    ModelImportResult importGltfFrom(const FileSource& files, std::string_view name, const ImportLimits& limits = {});
    // Imports a glTF file on disk; buffers and images are read relative to its directory.
    ModelImportResult importGltfFile(const std::filesystem::path& path, const ImportLimits& limits = {});
}
