#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "mse/asset/imagedata.h"
#include "mse/asset/meshdata.h"
#include "mse/scene/components.h"

// A model as the importer hands it over: geometry, materials, textures and the node hierarchy of one file, all in
// memory and independent of any graphics device. The renderer makes device resources from it; instantiateModel makes
// entities from it.
namespace mse
{
    enum class TextureFilter : uint8_t
    {
        NEAREST,
        LINEAR
    };

    enum class TextureWrap : uint8_t
    {
        REPEAT,
        CLAMP,
        MIRROR
    };

    // How a texture is sampled (glTF's sampler). The default is glTF's for a texture without a sampler as renderers
    // commonly read it: repeat, linear, trilinear mips.
    struct SamplerState
    {
        TextureFilter Mag = TextureFilter::LINEAR;
        TextureFilter Min = TextureFilter::LINEAR;
        // Whether the mip chain is used, and how neighbouring levels are mixed.
        bool Mipmaps = true;
        TextureFilter Mip = TextureFilter::LINEAR;
        TextureWrap WrapU = TextureWrap::REPEAT;
        TextureWrap WrapV = TextureWrap::REPEAT;

        friend bool operator==(const SamplerState&, const SamplerState&) = default;
    };

    struct TextureData
    {
        std::string Name;
        // Index into ModelAsset::Images; -1 if the texture names no image the importer can read.
        int32_t Image = -1;
        SamplerState Sampler;
    };

    // The values of a glTF material (pbrMetallicRoughness). Texture members index ModelAsset::Textures; -1: none.
    struct MaterialData
    {
        std::string Name;
        glm::dvec4 BaseColor = glm::dvec4(1.0);
        int32_t BaseColorTexture = -1;
        double Metallic = 1.0;
        double Roughness = 1.0;
        int32_t MetallicRoughnessTexture = -1;
        int32_t NormalTexture = -1;
        double NormalScale = 1.0;
        int32_t OcclusionTexture = -1;
        double OcclusionStrength = 1.0;
        glm::dvec3 Emissive = glm::dvec3(0.0);
        double EmissiveStrength = 1.0;
        int32_t EmissiveTexture = -1;
        AlphaMode Alpha = AlphaMode::SOLID;
        double AlphaCutoff = 0.5;
        bool DoubleSided = false;
    };

    // KHR_lights_punctual. Range 0: no limit.
    struct LightData
    {
        std::string Name;
        LightType Type = LightType::DIRECTIONAL;
        glm::dvec3 Color = glm::dvec3(1.0);
        double Intensity = 1.0;
        double Range = 0.0;
        double InnerConeAngle = 0.0;
        double OuterConeAngle = 0.7853981633974483;
    };

    struct CameraData
    {
        std::string Name;
        CameraProjection Projection = CameraProjection::PERSPECTIVE;
        // Vertical field of view in radians (perspective); height of the view volume (orthographic).
        double FieldOfView = 0.8;
        double OrthographicSize = 10.0;
        double NearPlane = 0.1;
        double FarPlane = 1000.0;
    };

    // A mesh of the file: a run of submeshes (glTF: the primitives of the mesh).
    struct MeshGroup
    {
        std::string Name;
        uint32_t FirstSubmesh = 0;
        uint32_t SubmeshCount = 0;
    };

    struct NodeData
    {
        std::string Name;
        // -1 for a root.
        int32_t Parent = -1;
        std::vector<uint32_t> Children;
        glm::dvec3 Translation = glm::dvec3(0.0);
        glm::dquat Rotation = glm::dquat(1.0, 0.0, 0.0, 0.0);
        glm::dvec3 Scale = glm::dvec3(1.0);
        // Indices into Meshes, Lights, Cameras; -1: none.
        int32_t Mesh = -1;
        int32_t Light = -1;
        int32_t Camera = -1;
    };

    struct ModelAsset
    {
        // What the model was made from, for messages: a file name or "primitive:<name>".
        std::string Source;
        MeshData Geometry;
        std::vector<MeshGroup> Meshes;
        std::vector<MaterialData> Materials;
        std::vector<TextureData> Textures;
        // An entry is null if the image could not be read (Warnings says why).
        std::vector<std::shared_ptr<const ImageData>> Images;
        std::vector<NodeData> Nodes;
        // The roots of the file's scene, in order.
        std::vector<uint32_t> RootNodes;
        std::vector<LightData> Lights;
        std::vector<CameraData> Cameras;
        // What the importer skipped or replaced; at most MaxImportWarnings entries.
        std::vector<std::string> Warnings;

        // Bytes of vertex, index and image data: what the asset registry counts against its budget.
        uint64_t GetByteSize() const;
    };
}
