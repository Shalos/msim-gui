#include "modelinstance.h"

#include <utility>
#include <vector>

#include "mse/asset/assetregistry.h"

namespace mse
{
    namespace
    {
        std::string textureReference(const ModelAsset& model, int32_t texture, std::string_view reference)
        {
            if(texture < 0 || static_cast<uint64_t>(texture) >= model.Textures.size())
            {
                return {};
            }
            const int32_t image = model.Textures[static_cast<uint32_t>(texture)].Image;
            if(image < 0 || static_cast<uint64_t>(image) >= model.Images.size() || model.Images[static_cast<uint32_t>(image)] == nullptr)
            {
                return {};
            }
            return std::string(reference) + std::string(TextureMarker) + std::to_string(texture);
        }

        void addMesh(Scene& scene, Entity entity, const ModelAsset& model, uint32_t submesh, std::string_view reference)
        {
            MeshComponent& mesh = scene.Add<MeshComponent>(entity);
            mesh.Asset = std::string(reference);
            mesh.Submesh = static_cast<int32_t>(submesh);
            scene.Add<MaterialComponent>(entity) = makeMaterialComponent(model, model.Geometry.Submeshes[submesh].Material, reference);
        }
    }

    MaterialComponent makeMaterialComponent(const ModelAsset& model, int32_t material, std::string_view reference)
    {
        MaterialData data;
        if(material >= 0 && static_cast<uint64_t>(material) < model.Materials.size())
        {
            data = model.Materials[static_cast<uint32_t>(material)];
        }
        MaterialComponent component;
        component.BaseColor = data.BaseColor;
        component.BaseColorTexture = textureReference(model, data.BaseColorTexture, reference);
        component.Metallic = data.Metallic;
        component.Roughness = data.Roughness;
        component.MetallicRoughnessTexture = textureReference(model, data.MetallicRoughnessTexture, reference);
        component.NormalTexture = textureReference(model, data.NormalTexture, reference);
        component.NormalScale = data.NormalScale;
        component.OcclusionTexture = textureReference(model, data.OcclusionTexture, reference);
        component.OcclusionStrength = data.OcclusionStrength;
        component.Emissive = data.Emissive;
        component.EmissiveStrength = data.EmissiveStrength;
        component.EmissiveTexture = textureReference(model, data.EmissiveTexture, reference);
        component.Alpha = data.Alpha;
        component.AlphaCutoff = data.AlphaCutoff;
        component.DoubleSided = data.DoubleSided;
        return component;
    }

    InstantiateResult instantiateModel(Scene& scene, const ModelAsset& model, std::string_view reference, std::string_view name, Entity parent)
    {
        InstantiateResult result;
        const Entity root = scene.CreateEntity(name, Uuid(), parent);
        if(root == NullEntity)
        {
            result.Error = "the scene cannot take another entity here (it is full, or the hierarchy would get too deep)";
            return result;
        }
        uint32_t created = 1;
        bool ok = true;
        // Nodes still to create, with the entity they go under. Every node is pushed at most once (the importer
        // made the children a forest), so the loop ends after at most Nodes.size() rounds.
        std::vector<std::pair<uint32_t, Entity>> pending;
        for(auto it = model.RootNodes.rbegin(); it != model.RootNodes.rend(); ++it)
        {
            pending.emplace_back(*it, root);
        }
        if(model.Nodes.empty())
        {
            // A model without nodes (a primitive): the root itself shows all of it.
            if(!model.Geometry.Submeshes.empty())
            {
                MeshComponent& mesh = scene.Add<MeshComponent>(root);
                mesh.Asset = std::string(reference);
                scene.Add<MaterialComponent>(root) = makeMaterialComponent(model, model.Geometry.Submeshes.front().Material, reference);
            }
        }
        uint64_t rounds = 0;
        while(ok && !pending.empty() && rounds <= model.Nodes.size())
        {
            ++rounds;
            const auto [nodeIndex, parentEntity] = pending.back();
            pending.pop_back();
            if(nodeIndex >= model.Nodes.size())
            {
                continue;
            }
            const NodeData& node = model.Nodes[nodeIndex];
            const Entity entity = scene.CreateEntity(node.Name.empty() ? "node" + std::to_string(nodeIndex) : node.Name, Uuid(), parentEntity);
            if(entity == NullEntity)
            {
                ok = false;
                break;
            }
            ++created;
            TransformComponent& transform = *scene.TryGet<TransformComponent>(entity);
            transform.Position = node.Translation;
            transform.Rotation = node.Rotation;
            transform.Scale = node.Scale;

            if(node.Mesh >= 0 && static_cast<uint64_t>(node.Mesh) < model.Meshes.size())
            {
                const MeshGroup& group = model.Meshes[static_cast<uint32_t>(node.Mesh)];
                if(group.SubmeshCount == 1)
                {
                    addMesh(scene, entity, model, group.FirstSubmesh, reference);
                }
                else
                {
                    for(uint32_t s = 0; s < group.SubmeshCount && ok; ++s)
                    {
                        const uint32_t submesh = group.FirstSubmesh + s;
                        const Entity part = scene.CreateEntity(model.Geometry.Submeshes[submesh].Name, Uuid(), entity);
                        if(part == NullEntity)
                        {
                            ok = false;
                            break;
                        }
                        ++created;
                        addMesh(scene, part, model, submesh, reference);
                    }
                }
            }
            if(node.Light >= 0 && static_cast<uint64_t>(node.Light) < model.Lights.size())
            {
                const LightData& source = model.Lights[static_cast<uint32_t>(node.Light)];
                LightComponent& light = scene.Add<LightComponent>(entity);
                light.Type = source.Type;
                light.Color = source.Color;
                light.Intensity = source.Intensity;
                light.Range = source.Range;
                light.InnerConeAngle = source.InnerConeAngle;
                light.OuterConeAngle = source.OuterConeAngle;
            }
            if(node.Camera >= 0 && static_cast<uint64_t>(node.Camera) < model.Cameras.size())
            {
                const CameraData& source = model.Cameras[static_cast<uint32_t>(node.Camera)];
                CameraComponent& camera = scene.Add<CameraComponent>(entity);
                camera.Projection = source.Projection;
                camera.FieldOfView = source.FieldOfView;
                camera.OrthographicSize = source.OrthographicSize;
                camera.NearPlane = source.NearPlane;
                camera.FarPlane = source.FarPlane;
            }
            for(auto it = node.Children.rbegin(); it != node.Children.rend(); ++it)
            {
                pending.emplace_back(*it, entity);
            }
        }
        if(!ok)
        {
            scene.DestroyEntity(root);
            result.Error = "the scene cannot take all entities of the model (it is full, or the hierarchy would get too deep)";
            return result;
        }
        result.Root = root;
        result.EntityCount = created;
        return result;
    }
}
