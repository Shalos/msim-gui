#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "mse/asset/modelasset.h"
#include "mse/scene/scene.h"

namespace mse
{
    struct InstantiateResult
    {
        // The entity that holds the model, or NullEntity with Error set (the scene is then unchanged).
        Entity Root = NullEntity;
        // Entities created, the root included.
        uint32_t EntityCount = 0;
        std::string Error;
    };

    // The Material component a material of a model gives: its values, and its textures as references
    // "<reference>#texture<N>" (empty where the model has no usable image). `material` -1 or out of range gives
    // glTF's default material (white, metallic 1, roughness 1).
    MaterialComponent makeMaterialComponent(const ModelAsset& model, int32_t material, std::string_view reference);

    // Creates the entities of a model in a scene through the scene's own interface: one root entity named `name`
    // under `parent`, below it one entity per node of the model's scene with the node's Transform and Hierarchy,
    // a Mesh (asset `reference`, the submesh's index) and a Material for a node whose mesh has one part - a node
    // whose mesh has several parts gets one child entity per part -, and a Light or Camera where the node has one.
    // `reference` is how the scene will find the model again: the path of the file relative to the model file.
    InstantiateResult instantiateModel(Scene& scene, const ModelAsset& model, std::string_view reference, std::string_view name, Entity parent = NullEntity);
}
