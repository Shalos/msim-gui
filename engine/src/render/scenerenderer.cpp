#include "scenerenderer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include <unordered_map>

#include <glm/gtc/matrix_transform.hpp>

#include "mse/asset/meshprimitives.h"
#include "mse/core/log.h"
#include "mse/render/mechanismoverlay.h"

namespace mse
{
    namespace
    {
        // The structures of engine/shaders/scene.glsl. Every member is a multiple of 16 bytes, so std140 and
        // std430 lay them out as C++ does.
        struct LightDataGpu
        {
            float PositionType[4];
            float DirectionRange[4];
            float Radiance[4];
            float Spot[4];
        };

        struct FrameConstants
        {
            float ViewProjection[16];
            float View[16];
            float CameraPosition[4];
            float ViewDirection[4];
            float Environment[4];
            float EnvironmentRotation[4];
            uint32_t Counts[4];
            float ShadowSettings[4];
            float ShadowSampling[4];
            float CascadeSplits[4];
            float LightAxisX[4];
            float LightAxisY[4];
            float CascadeMatrices[MaxCascades][16];
            float CascadeParams[MaxCascades][4];
            float SpotMatrices[MaxSpotShadows][16];
            float SpotParams[MaxSpotShadows][4];
            float SpotAxisX[MaxSpotShadows][4];
            float SpotAxisY[MaxSpotShadows][4];
            LightDataGpu Lights[MaxLights];
        };

        struct DrawData
        {
            float Model[16];
            float NormalMatrix[16];
            float BaseColor[4];
            float EmissiveRoughness[4];
            float Parameters[4];
            uint32_t Flags[4];
        };

        static_assert(sizeof(LightDataGpu) == 64);
        static_assert(sizeof(FrameConstants) == 288 + 80 * MaxCascades + 112 * MaxSpotShadows + 64 * MaxLights);
        static_assert(MaxCascades == 4 && MaxSpotShadows == 4, "MAX_CASCADES and MAX_SPOT_SHADOWS in engine/shaders/scene.glsl must be the same numbers");
        static_assert(sizeof(DrawData) == 192);
        static_assert(MaxLights == 16, "MAX_LIGHTS in engine/shaders/scene.glsl must be the same number");

        // DrawData::Flags[0], as in scene.glsl.
        constexpr uint32_t DrawAlphaMask = 1;
        constexpr uint32_t DrawAlphaBlend = 2;
        constexpr uint32_t DrawDoubleSided = 4;
        constexpr uint32_t DrawNormalMap = 8;
        // FrameConstants::Counts[3], as in scene.glsl.
        constexpr uint32_t FrameAmbientOcclusion = 1;

        // Draws the buffer has room for at first; it doubles when a frame needs more.
        constexpr uint32_t InitialDrawCapacity = 256;
        // Entries of the per-renderer lookup tables (asset reference to data) before they are emptied.
        constexpr uint64_t MaxLookupEntries = 4096;
        // Field of view of the framing view.
        constexpr double FramingFieldOfView = 0.7;

        void copyMatrix(float* target, const glm::dmat4& matrix)
        {
            const glm::mat4 single(matrix);
            std::memcpy(target, &single[0][0], sizeof(float) * 16);
        }

        void copyVector(float* target, const glm::dvec3& vector, double w)
        {
            target[0] = static_cast<float>(vector.x);
            target[1] = static_cast<float>(vector.y);
            target[2] = static_cast<float>(vector.z);
            target[3] = static_cast<float>(w);
        }

        // The matrix without scale: rotation and translation only. A degenerate axis is replaced by the unit axis.
        glm::dmat4 removeScale(const glm::dmat4& matrix)
        {
            glm::dmat4 rigid = matrix;
            for(int32_t c = 0; c < 3; ++c)
            {
                glm::dvec3 axis(matrix[c]);
                const double length = glm::length(axis);
                glm::dvec3 unit(0.0);
                unit[c] = 1.0;
                rigid[c] = glm::dvec4(length > 0.0 && std::isfinite(length) ? axis / length : unit, 0.0);
            }
            return rigid;
        }
    }

    std::shared_ptr<const ModelAsset> getGeneratedShapeModel(GeneratedShape shape)
    {
        // Made once, on the first call (thread-safe initialization of a local static).
        static const std::array<std::shared_ptr<const ModelAsset>, GeneratedShapeCount> models = []()
        {
            std::array<std::shared_ptr<const ModelAsset>, GeneratedShapeCount> made;
            const std::array<const char*, GeneratedShapeCount> names = {"generated:box", "generated:cylinder", "generated:sphere", "generated:coil", "generated:wedge"};
            for(uint32_t i = 0; i < GeneratedShapeCount; ++i)
            {
                std::shared_ptr<ModelAsset> model = std::make_shared<ModelAsset>();
                model->Source = names[i];
                switch(static_cast<GeneratedShape>(i))
                {
                case GeneratedShape::BOX:
                    model->Geometry = makeBox();
                    break;
                case GeneratedShape::CYLINDER:
                    model->Geometry = makeCylinder();
                    break;
                case GeneratedShape::SPHERE:
                    model->Geometry = makeSphere();
                    break;
                case GeneratedShape::COIL:
                    model->Geometry = makeSpringCoil(1.0f, 1.0f, GeneratedCoilTurns, GeneratedCoilWire);
                    break;
                case GeneratedShape::WEDGE:
                    model->Geometry = makeWedge();
                    break;
                }
                MeshGroup group;
                group.Name = model->Geometry.Submeshes.front().Name;
                group.SubmeshCount = 1;
                model->Meshes.push_back(group);
                made[i] = std::move(model);
            }
            return made;
        }();
        const uint32_t index = static_cast<uint32_t>(shape);
        return index < GeneratedShapeCount ? models[index] : nullptr;
    }

    RenderView makeCameraView(const glm::dmat4& world, const CameraComponent& camera, double aspect)
    {
        const glm::dmat4 rigid = removeScale(world);
        RenderView view;
        view.View = glm::inverse(rigid);
        view.Position = glm::dvec3(rigid[3]);
        view.Direction = -glm::dvec3(rigid[2]);
        const double safeAspect = aspect > 0.0 && std::isfinite(aspect) ? aspect : 1.0;
        const double nearPlane = camera.NearPlane > 0.0 ? camera.NearPlane : 0.1;
        const double farPlane = camera.FarPlane > nearPlane ? camera.FarPlane : nearPlane * 10000.0;
        if(camera.Projection == CameraProjection::ORTHOGRAPHIC)
        {
            const double halfHeight = 0.5 * (camera.OrthographicSize > 0.0 ? camera.OrthographicSize : 1.0);
            view.Projection = glm::orthoRH_ZO(-halfHeight * safeAspect, halfHeight * safeAspect, -halfHeight, halfHeight, nearPlane, farPlane);
            view.Orthographic = true;
        }
        else
        {
            const double fieldOfView = camera.FieldOfView > 0.0 && camera.FieldOfView < 3.14 ? camera.FieldOfView : 0.8;
            view.Projection = glm::perspectiveRH_ZO(fieldOfView, safeAspect, nearPlane, farPlane);
        }
        return view;
    }

    RenderView makeLookAtView(const glm::dvec3& eye, const glm::dvec3& target, const glm::dvec3& up, double fieldOfView, double aspect, double nearPlane, double farPlane)
    {
        RenderView view;
        view.View = glm::lookAtRH(eye, target, up);
        view.Position = eye;
        view.Direction = glm::normalize(target - eye);
        view.Projection = glm::perspectiveRH_ZO(fieldOfView, aspect > 0.0 ? aspect : 1.0, nearPlane, farPlane);
        return view;
    }

    Entity findViewCamera(const Scene& scene)
    {
        Entity first = NullEntity;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const CameraComponent* camera = scene.TryGet<CameraComponent>(entity);
            if(camera == nullptr)
            {
                continue;
            }
            if(camera->Primary)
            {
                return entity;
            }
            if(first == NullEntity)
            {
                first = entity;
            }
        }
        return first;
    }

    Bounds computeSceneBounds(const Scene& scene, AssetRegistry& assets)
    {
        Bounds bounds;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity);
            if(mesh == nullptr || !mesh->Visible || mesh->Asset.empty())
            {
                continue;
            }
            const std::shared_ptr<const ModelAsset> model = assets.GetModel(mesh->Asset);
            if(model == nullptr)
            {
                continue;
            }
            const glm::mat4 world(scene.GetWorldMatrix(entity));
            const std::vector<Submesh>& submeshes = model->Geometry.Submeshes;
            for(uint64_t i = 0; i < submeshes.size(); ++i)
            {
                if(mesh->Submesh < 0 || static_cast<uint64_t>(mesh->Submesh) == i)
                {
                    bounds.Add(submeshes[i].Box.Transformed(world));
                }
            }
        }
        return bounds;
    }

    RenderView makeFramingView(const Bounds& bounds, double aspect)
    {
        const double safeAspect = aspect > 0.0 && std::isfinite(aspect) ? aspect : 1.0;
        const glm::dvec3 center = bounds.Valid ? glm::dvec3(bounds.GetCenter()) : glm::dvec3(0.0);
        double radius = bounds.Valid ? static_cast<double>(bounds.GetRadius()) : 1.0;
        if(!(radius > 1e-6) || !std::isfinite(radius))
        {
            radius = 1.0;
        }
        // The sphere around the box must fit the narrower of the two fields of view.
        const double horizontal = 2.0 * std::atan(std::tan(0.5 * FramingFieldOfView) * safeAspect);
        const double halfAngle = 0.5 * std::min(FramingFieldOfView, horizontal);
        const double distance = radius / std::sin(halfAngle) * 1.05;
        // From the front (+Z: a planar model lies in the XY plane), a little to the right and from above.
        const glm::dvec3 direction = glm::normalize(glm::dvec3(0.45, 0.35, 1.0));
        const double nearPlane = std::max(distance - 1.5 * radius, distance * 1e-3);
        return makeLookAtView(center + direction * distance, center, glm::dvec3(0.0, 1.0, 0.0), FramingFieldOfView, safeAspect, nearPlane, distance + 1.5 * radius);
    }

    RenderView makeSceneView(const Scene& scene, AssetRegistry& assets, double aspect)
    {
        const Entity camera = findViewCamera(scene);
        if(camera != NullEntity)
        {
            return makeCameraView(scene.GetWorldMatrix(camera), *scene.TryGet<CameraComponent>(camera), aspect);
        }
        return makeFramingView(computeSceneBounds(scene, assets), aspect);
    }

    struct SceneRenderer::Impl
    {
        bool CreateResources();
        bool ReserveDraws(uint32_t count);
        bool UpdateFrameBindings(nvrhi::ITexture* brdfTable, nvrhi::ITexture* irradiance, nvrhi::ITexture* prefiltered, nvrhi::ITexture* shadowMaps);
        std::shared_ptr<const HdrImageData> FindPanorama(const std::string& reference);
        void CollectShadows(const RenderView& view, double shadowDistance);
        std::shared_ptr<const ModelAsset> FindModel(const std::string& reference);
        nvrhi::ITexture* FindTexture(nvrhi::ICommandList* commandList, const std::string& reference, bool srgb, nvrhi::ISampler*& sampler);
        void CollectLights(const Scene& scene, const std::vector<Entity>& entities, const RenderView& view);
        void CollectDraws(nvrhi::ICommandList* commandList, const Scene& scene, const std::vector<Entity>& entities, const RenderView& view);
        void CollectGeneratedDraws(nvrhi::ICommandList* commandList, const RenderView& view);
        bool ConfigureSamples(uint32_t samples);

        nvrhi::IDevice* Device = nullptr;
        ShaderLibrary* Shaders = nullptr;
        AssetRegistry* Assets = nullptr;
        SceneRenderSettings Settings;
        SceneRenderStats Stats;
        std::unique_ptr<GpuCache> Cache;
        std::unique_ptr<FrameGraph> Graph;
        std::unique_ptr<EnvironmentCache> Environments;
        ShadowPass* Shadow = nullptr;
        SsaoPass* Ssao = nullptr;
        SsaoBlurPass* SsaoBlur = nullptr;
        SkyPass* Sky = nullptr;
        RenderPass* Forward = nullptr;
        // The passes of a multisampled frame (renderpasses.h); in the graph only while Samples is above 1.
        uint32_t Samples = 1;
        SkyPass* SkyMs = nullptr;
        TonemapPass* Tonemap = nullptr;
        FxaaPass* Fxaa = nullptr;
        // The editor's passes (overlay.h): enabled per frame by the settings.
        EntityIdPass* EntityIds = nullptr;
        DebugViewPass* DebugNormal = nullptr;
        DebugViewPass* DebugOcclusion = nullptr;
        DebugViewPass* DebugCascades = nullptr;
        DebugIdPass* DebugIds = nullptr;
        OverlayPass* Overlay = nullptr;
        OverlayPass* OverlayIds = nullptr;
        OutlinePass* Outline = nullptr;
        // Sorted, for the lookup per draw.
        std::vector<Entity> Highlighted;
        const OverlayBatch* OverlayBatchOfFrame = nullptr;
        std::span<const GeneratedDraw> GeneratedOfFrame;
        SceneFrame Frame;
        ShadowFrame Shadows;
        nvrhi::SamplerHandle ShadowSampler;
        nvrhi::SamplerHandle PointSampler;
        // What the frame's binding set holds; a frame with other textures gets a new set.
        nvrhi::TextureHandle BoundBrdfTable;
        nvrhi::TextureHandle BoundIrradiance;
        nvrhi::TextureHandle BoundPrefiltered;
        nvrhi::TextureHandle BoundShadowMaps;
        nvrhi::BufferHandle ConstantBuffer;
        nvrhi::BufferHandle DrawBuffer;
        uint32_t DrawCapacity = 0;
        // Reused every frame: the draw data in the order of the draw buffer, the lights, the ambient radiance.
        std::vector<DrawData> Draws;
        std::vector<ShadingLight> Lights;
        glm::dvec3 Ambient = glm::dvec3(0.0);
        // What the asset registry returned for the references the scene uses, so that a frame does not normalize
        // and look up every reference again. Emptied when the registry forgets something, when they grow beyond
        // MaxLookupEntries, and every GpuCache::MaxIdleFrames frames (so that what the scene no longer uses is let go).
        std::unordered_map<std::string, std::shared_ptr<const ModelAsset>> Models;
        std::unordered_map<std::string, std::optional<TextureSource>> Textures;
        std::unordered_map<std::string, std::shared_ptr<const HdrImageData>> Panoramas;
        uint64_t AssetGeneration = 0;
        uint64_t FrameNumber = 0;
        bool WarnedLimits = false;
    };

    bool SceneRenderer::Impl::CreateResources()
    {
        Cache = std::make_unique<GpuCache>(Device);

        nvrhi::BufferDesc constantDesc;
        constantDesc.byteSize = sizeof(FrameConstants);
        constantDesc.isConstantBuffer = true;
        constantDesc.debugName = "scene frame constants";
        constantDesc.initialState = nvrhi::ResourceStates::ConstantBuffer;
        constantDesc.keepInitialState = true;
        ConstantBuffer = Device->createBuffer(constantDesc);

        nvrhi::BindingLayoutDesc layoutDesc;
        layoutDesc.visibility = nvrhi::ShaderType::Vertex | nvrhi::ShaderType::Pixel;
        // Descriptor set 0 of the scene shaders. Naming the set makes the binding numbers of the two layouts of a
        // pipeline independent of each other.
        layoutDesc.setRegisterSpaceAndDescriptorSet(0);
        layoutDesc.bindingOffsets.shaderResource = 0;
        layoutDesc.bindingOffsets.sampler = 0;
        layoutDesc.bindingOffsets.constantBuffer = 0;
        layoutDesc.bindingOffsets.unorderedAccess = 0;
        layoutDesc.addItem(nvrhi::BindingLayoutItem::ConstantBuffer(0));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::StructuredBuffer_SRV(1));
        // engine/shaders/lighting.glsl: the environment BRDF table, the irradiance and the prefiltered cube map,
        // the shadow map array; a trilinear, a comparison and a point sampler.
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(2));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(3));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(4));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Texture_SRV(5));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Sampler(6));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Sampler(7));
        layoutDesc.addItem(nvrhi::BindingLayoutItem::Sampler(8));
        Frame.FrameLayout = Device->createBindingLayout(layoutDesc);
        Frame.MaterialLayout = Cache->GetMaterialLayout();
        // The shadow lookup: the comparison is filtered between the four texels around a tap; the blocker search
        // reads single depths.
        nvrhi::SamplerDesc shadowDesc;
        shadowDesc.setAllFilters(true);
        shadowDesc.mipFilter = false;
        shadowDesc.setAllAddressModes(nvrhi::SamplerAddressMode::Clamp);
        shadowDesc.setReductionType(nvrhi::SamplerReductionType::Comparison);
        ShadowSampler = Device->createSampler(shadowDesc);
        nvrhi::SamplerDesc pointDesc;
        pointDesc.setAllFilters(false);
        pointDesc.setAllAddressModes(nvrhi::SamplerAddressMode::Clamp);
        PointSampler = Device->createSampler(pointDesc);
        Environments = EnvironmentCache::Create(Device, *Shaders);
        if(ConstantBuffer == nullptr || Frame.FrameLayout == nullptr || Frame.MaterialLayout == nullptr || ShadowSampler == nullptr || PointSampler == nullptr || Environments == nullptr || !ReserveDraws(InitialDrawCapacity))
        {
            logError("render", "cannot create the buffers, samplers and binding layouts of the scene renderer");
            return false;
        }

        Graph = std::make_unique<FrameGraph>(Device);
        FrameTargetDesc depth;
        depth.Name = std::string(DepthTargetName);
        depth.Format = nvrhi::Format::D32;
        depth.ClearDepth = 1.0f;
        FrameTargetDesc normal;
        normal.Name = std::string(NormalTargetName);
        normal.Format = nvrhi::Format::RGBA16_FLOAT;
        // The visible part of the surroundings and the distance from the eye (which needs more than a half float
        // holds), then the filtered occlusion.
        FrameTargetDesc aoRaw;
        aoRaw.Name = std::string(AoRawTargetName);
        aoRaw.Format = nvrhi::Format::RG32_FLOAT;
        aoRaw.ClearColor = nvrhi::Color(1.0f);
        aoRaw.Divisor = SsaoDivisor;
        FrameTargetDesc ao;
        ao.Name = std::string(AoTargetName);
        ao.Format = nvrhi::Format::RGBA8_UNORM;
        ao.ClearColor = nvrhi::Color(1.0f);
        FrameTargetDesc hdr;
        hdr.Name = std::string(HdrTargetName);
        hdr.Format = nvrhi::Format::RGBA16_FLOAT;
        FrameTargetDesc ldr;
        ldr.Name = std::string(LdrTargetName);
        ldr.Format = nvrhi::Format::RGBA8_UNORM;
        bool ok = Graph->AddTarget(depth) && Graph->AddTarget(normal) && Graph->AddTarget(aoRaw) && Graph->AddTarget(ao) && Graph->AddTarget(hdr) && Graph->AddTarget(ldr);
        ok = ok && Graph->AddPass(std::make_unique<DepthPrePass>(Device, *Shaders, &Frame)) != nullptr;
        Shadow = static_cast<ShadowPass*>(Graph->AddPass(std::make_unique<ShadowPass>(Device, *Shaders, &Frame, &Shadows)));
        Ssao = static_cast<SsaoPass*>(Graph->AddPass(std::make_unique<SsaoPass>(Device, *Shaders)));
        SsaoBlur = static_cast<SsaoBlurPass*>(Graph->AddPass(std::make_unique<SsaoBlurPass>(Device, *Shaders)));
        // The sky before the shaded geometry: the pre-pass has left the depth far where the sky shows, and
        // blended surfaces are then mixed over it.
        Sky = static_cast<SkyPass*>(Graph->AddPass(std::make_unique<SkyPass>(Device, *Shaders)));
        ok = ok && Shadow != nullptr && Ssao != nullptr && SsaoBlur != nullptr && Sky != nullptr;
        if(ok)
        {
            // Enabled per frame, when the scene asks for them.
            Ssao->SetEnabled(false);
            SsaoBlur->SetEnabled(false);
            Sky->SetEnabled(false);
        }
        Forward = Graph->AddPass(std::make_unique<ForwardPass>(Device, *Shaders, &Frame));
        ok = ok && Forward != nullptr;
        Tonemap = static_cast<TonemapPass*>(Graph->AddPass(std::make_unique<TonemapPass>(Device, *Shaders, HdrTargetName, LdrTargetName)));
        Fxaa = static_cast<FxaaPass*>(Graph->AddPass(std::make_unique<FxaaPass>(Device, *Shaders, LdrTargetName, OutputTargetName)));
        // The editor's passes, after the picture is finished. The debug views of the frame's own targets replace
        // the picture before the overlay is drawn; the view of the picking buffer comes after the overlay has
        // written its entities into it.
        FrameTargetDesc entityId;
        entityId.Name = std::string(EntityIdTargetName);
        entityId.Format = nvrhi::Format::RG32_UINT;
        ok = ok && Tonemap != nullptr && Fxaa != nullptr && Graph->AddTarget(entityId);
        EntityIds = static_cast<EntityIdPass*>(Graph->AddPass(std::make_unique<EntityIdPass>(Device, *Shaders, &Frame)));
        DebugNormal = static_cast<DebugViewPass*>(Graph->AddPass(std::make_unique<DebugViewPass>(std::string(DebugNormalPassName), Device, *Shaders, NormalTargetName, DebugViewPass::Mode::NORMALS)));
        DebugOcclusion = static_cast<DebugViewPass*>(Graph->AddPass(std::make_unique<DebugViewPass>(std::string(DebugOcclusionPassName), Device, *Shaders, AoTargetName, DebugViewPass::Mode::OCCLUSION)));
        DebugCascades = static_cast<DebugViewPass*>(Graph->AddPass(std::make_unique<DebugViewPass>(std::string(DebugCascadePassName), Device, *Shaders, DepthTargetName, DebugViewPass::Mode::CASCADES)));
        Overlay = static_cast<OverlayPass*>(Graph->AddPass(std::make_unique<OverlayPass>(Device, *Shaders, false, nullptr)));
        OverlayIds = static_cast<OverlayPass*>(Graph->AddPass(std::make_unique<OverlayPass>(Device, *Shaders, true, Overlay)));
        DebugIds = static_cast<DebugIdPass*>(Graph->AddPass(std::make_unique<DebugIdPass>(Device, *Shaders)));
        Outline = static_cast<OutlinePass*>(Graph->AddPass(std::make_unique<OutlinePass>(Device, *Shaders)));
        ok = ok && EntityIds != nullptr && DebugNormal != nullptr && DebugOcclusion != nullptr && DebugCascades != nullptr && Overlay != nullptr && OverlayIds != nullptr && DebugIds != nullptr && Outline != nullptr;
        if(ok)
        {
            for(RenderPass* pass : {static_cast<RenderPass*>(EntityIds), static_cast<RenderPass*>(DebugNormal), static_cast<RenderPass*>(DebugOcclusion), static_cast<RenderPass*>(DebugCascades), static_cast<RenderPass*>(Overlay), static_cast<RenderPass*>(OverlayIds), static_cast<RenderPass*>(DebugIds), static_cast<RenderPass*>(Outline)})
            {
                pass->SetEnabled(false);
            }
        }
        std::string error;
        if(!ok || !Graph->Compile(error))
        {
            logError("render", "cannot build the frame of the scene renderer: {}", error);
            return false;
        }
        return true;
    }

    bool SceneRenderer::Impl::ConfigureSamples(uint32_t samples)
    {
        if(samples != 1 && samples != 2 && samples != 4 && samples != 8)
        {
            logError("render", "the scene cannot be drawn with {} samples per pixel (1, 2, 4 or 8)", samples);
            return false;
        }
        if(samples == Samples)
        {
            return true;
        }
        if(samples == 1)
        {
            //back to the single-sampled frame: the graph as it is without multisampling, pass for pass
            const bool removed = Graph->RemovePass(ResolvePassName) && Graph->RemovePass(ForwardMsPassName) && Graph->RemovePass(SkyMsPassName) && Graph->RemovePass(PrePassMsName) && Graph->RemoveTarget(HdrMsTargetName) && Graph->RemoveTarget(DepthMsTargetName);
            SkyMs = nullptr;
            Sky->SetEnabled(false);
            Forward->SetEnabled(true);
            Samples = 1;
            if(!removed)
            {
                logError("render", "the passes of multisampling cannot be removed from the frame");
            }
            return removed;
        }
        if(Samples > 1)
        {
            Samples = samples;
            return Graph->SetSampleCount(DepthMsTargetName, samples) && Graph->SetSampleCount(HdrMsTargetName, samples);
        }
        FrameTargetDesc depth;
        depth.Name = std::string(DepthMsTargetName);
        depth.Format = nvrhi::Format::D32;
        depth.ClearDepth = 1.0f;
        depth.SampleCount = samples;
        FrameTargetDesc hdr;
        hdr.Name = std::string(HdrMsTargetName);
        hdr.Format = nvrhi::Format::RGBA16_FLOAT;
        hdr.SampleCount = samples;
        bool ok = Graph->AddTarget(depth) && Graph->AddTarget(hdr);
        ok = ok && Graph->InsertPassAfter(PrePassName, std::make_unique<DepthPrePass>(Device, *Shaders, &Frame, true)) != nullptr;
        SkyMs = ok ? static_cast<SkyPass*>(Graph->InsertPassAfter(SkyPassName, std::make_unique<SkyPass>(Device, *Shaders, true))) : nullptr;
        ok = ok && SkyMs != nullptr && Graph->InsertPassAfter(ForwardPassName, std::make_unique<ForwardPass>(Device, *Shaders, &Frame, true)) != nullptr;
        ok = ok && Graph->InsertPassAfter(ForwardMsPassName, std::make_unique<ResolvePass>()) != nullptr;
        if(!ok)
        {
            logError("render", "the passes of multisampling cannot be added to the frame");
            return false;
        }
        //the multisampled passes draw the sky and the shaded scene
        Sky->SetEnabled(false);
        Forward->SetEnabled(false);
        Samples = samples;
        return true;
    }

    bool SceneRenderer::Impl::ReserveDraws(uint32_t count)
    {
        if(count <= DrawCapacity)
        {
            return true;
        }
        uint32_t capacity = std::max(DrawCapacity, InitialDrawCapacity);
        while(capacity < count)
        {
            capacity *= 2;  //ends: count is at most MaxDraws
        }
        nvrhi::BufferDesc desc;
        desc.byteSize = static_cast<uint64_t>(capacity) * sizeof(DrawData);
        desc.structStride = sizeof(DrawData);
        desc.debugName = "scene draw data";
        desc.initialState = nvrhi::ResourceStates::ShaderResource;
        desc.keepInitialState = true;
        nvrhi::BufferHandle buffer = Device->createBuffer(desc);
        if(buffer == nullptr)
        {
            logError("render", "cannot create the draw buffer for {} draws", capacity);
            return false;
        }
        DrawBuffer = buffer;
        DrawCapacity = capacity;
        // The binding set names the buffer: UpdateFrameBindings makes a new one.
        Frame.FrameBindings = nullptr;
        return true;
    }

    bool SceneRenderer::Impl::UpdateFrameBindings(nvrhi::ITexture* brdfTable, nvrhi::ITexture* irradiance, nvrhi::ITexture* prefiltered, nvrhi::ITexture* shadowMaps)
    {
        if(brdfTable == nullptr || irradiance == nullptr || prefiltered == nullptr || shadowMaps == nullptr)
        {
            return false;
        }
        if(Frame.FrameBindings != nullptr && BoundBrdfTable == brdfTable && BoundIrradiance == irradiance && BoundPrefiltered == prefiltered && BoundShadowMaps == shadowMaps)
        {
            return true;
        }
        nvrhi::BindingSetDesc bindings;
        bindings.addItem(nvrhi::BindingSetItem::ConstantBuffer(0, ConstantBuffer));
        bindings.addItem(nvrhi::BindingSetItem::StructuredBuffer_SRV(1, DrawBuffer));
        bindings.addItem(nvrhi::BindingSetItem::Texture_SRV(2, brdfTable));
        bindings.addItem(nvrhi::BindingSetItem::Texture_SRV(3, irradiance));
        bindings.addItem(nvrhi::BindingSetItem::Texture_SRV(4, prefiltered));
        bindings.addItem(nvrhi::BindingSetItem::Texture_SRV(5, shadowMaps));
        bindings.addItem(nvrhi::BindingSetItem::Sampler(6, Environments->GetSampler()));
        bindings.addItem(nvrhi::BindingSetItem::Sampler(7, ShadowSampler));
        bindings.addItem(nvrhi::BindingSetItem::Sampler(8, PointSampler));
        Frame.FrameBindings = Device->createBindingSet(bindings, Frame.FrameLayout);
        if(Frame.FrameBindings == nullptr)
        {
            logError("render", "cannot create the binding set of the frame");
            return false;
        }
        BoundBrdfTable = brdfTable;
        BoundIrradiance = irradiance;
        BoundPrefiltered = prefiltered;
        BoundShadowMaps = shadowMaps;
        return true;
    }

    std::shared_ptr<const HdrImageData> SceneRenderer::Impl::FindPanorama(const std::string& reference)
    {
        const auto found = Panoramas.find(reference);
        if(found != Panoramas.end())
        {
            return found->second;
        }
        std::shared_ptr<const HdrImageData> image = Assets->GetHdrImage(reference);
        Panoramas.emplace(reference, image);
        return image;
    }

    void SceneRenderer::Impl::CollectShadows(const RenderView& view, double shadowDistance)
    {
        // The scene's own shadow distance (Environment.shadow_distance) goes before the renderer's setting.
        ShadowSettings settings = Settings.Shadows;
        if(shadowDistance > 0.0)
        {
            settings.Distance = shadowDistance;
        }
        Shadows = ShadowFrame();
        Shadows.MapSize = std::clamp<uint32_t>(Settings.Shadows.MapSize, 16, 8192);
        if(!Settings.Shadows.Enabled)
        {
            return;
        }
        // What casts shadows: the solid and masked geometry of the frame.
        Bounds casters;
        for(const DrawItem& item : Frame.Opaque)
        {
            casters.Add(item.WorldBounds);
        }
        if(!casters.Valid)
        {
            return;
        }
        for(uint64_t i = 0; i < Lights.size(); ++i)
        {
            const ShadingLight& light = Lights[i];
            if(!light.CastShadows)
            {
                continue;
            }
            if(light.Type == LightType::DIRECTIONAL && Shadows.Cascades.Count == 0)
            {
                Shadows.Cascades = computeCascades(view.View, view.Projection, light.Direction, casters, settings);
                Shadows.LightSlots[i] = Shadows.Cascades.Count != 0 ? 1 : 0;
            }
            else if(light.Type == LightType::SPOT && Shadows.SpotCount < MaxSpotShadows)
            {
                Shadows.Spots[Shadows.SpotCount] = computeSpotShadow(light, casters);
                ++Shadows.SpotCount;
                Shadows.LightSlots[i] = Shadows.SpotCount;
            }
        }
    }

    std::shared_ptr<const ModelAsset> SceneRenderer::Impl::FindModel(const std::string& reference)
    {
        const auto found = Models.find(reference);
        if(found != Models.end())
        {
            return found->second;
        }
        std::shared_ptr<const ModelAsset> model = Assets->GetModel(reference);
        Models.emplace(reference, model);
        return model;
    }

    nvrhi::ITexture* SceneRenderer::Impl::FindTexture(nvrhi::ICommandList* commandList, const std::string& reference, bool srgb, nvrhi::ISampler*& sampler)
    {
        nvrhi::ITexture* texture = nullptr;
        SamplerState state;
        if(!reference.empty())
        {
            auto found = Textures.find(reference);
            if(found == Textures.end())
            {
                found = Textures.emplace(reference, Assets->GetTexture(reference)).first;
            }
            if(found->second.has_value())
            {
                texture = Cache->GetTexture(commandList, found->second->Image, srgb);
                state = found->second->Sampler;
            }
        }
        if(texture == nullptr)
        {
            // No texture, or one that cannot be loaded: white leaves the material's factors as they are.
            texture = Cache->GetWhiteTexture(commandList);
            state = SamplerState();
        }
        sampler = Cache->GetSampler(state);
        return texture;
    }

    void SceneRenderer::Impl::CollectLights(const Scene& scene, const std::vector<Entity>& entities, const RenderView& view)
    {
        Lights.clear();
        for(Entity entity : entities)
        {
            const LightComponent* component = scene.TryGet<LightComponent>(entity);
            if(component == nullptr)
            {
                continue;
            }
            if(Lights.size() >= MaxLights)
            {
                ++Stats.SkippedLights;
                continue;
            }
            const glm::dmat4 world = removeScale(scene.GetWorldMatrix(entity));
            ShadingLight light;
            light.Type = component->Type;
            light.Radiance = component->Color * component->Intensity;
            light.Position = glm::dvec3(world[3]);
            light.Direction = -glm::dvec3(world[2]);
            light.Range = component->Type == LightType::DIRECTIONAL ? 0.0 : component->Range;
            light.InnerConeAngle = component->InnerConeAngle;
            light.OuterConeAngle = component->OuterConeAngle;
            light.CastShadows = component->CastShadows && component->Type != LightType::POINT;
            light.SourceSize = component->Type == LightType::DIRECTIONAL ? component->SourceAngle : component->SourceRadius;
            Lights.push_back(light);
        }
        if(Lights.empty() && Settings.HeadlightWithoutLights)
        {
            // From behind the viewer's left shoulder: along the view, a little to the right and downwards.
            const glm::dmat4 cameraWorld = glm::inverse(view.View);
            ShadingLight light;
            light.Radiance = glm::dvec3(3.0);
            light.Direction = glm::normalize(view.Direction + 0.4 * glm::dvec3(cameraWorld[0]) - 0.6 * glm::dvec3(cameraWorld[1]));
            Lights.push_back(light);
        }
        Stats.Lights = static_cast<uint32_t>(Lights.size());
    }

    void SceneRenderer::Impl::CollectDraws(nvrhi::ICommandList* commandList, const Scene& scene, const std::vector<Entity>& entities, const RenderView& view)
    {
        Draws.clear();
        Frame.Opaque.clear();
        Frame.Blended.clear();
        const MaterialComponent defaultMaterial;
        for(Entity entity : entities)
        {
            const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity);
            if(mesh == nullptr || !mesh->Visible || mesh->Asset.empty())
            {
                continue;
            }
            if(Settings.SuppressBodyMeshes && isBodyMeshEntity(scene, entity))
            {
                continue;
            }
            const std::shared_ptr<const ModelAsset> model = FindModel(mesh->Asset);
            const GpuMesh* gpuMesh = model != nullptr ? Cache->GetMesh(commandList, model) : nullptr;
            const uint64_t submeshCount = model != nullptr ? model->Geometry.Submeshes.size() : 0;
            if(gpuMesh == nullptr || (mesh->Submesh >= 0 && static_cast<uint64_t>(mesh->Submesh) >= submeshCount))
            {
                ++Stats.SkippedMeshes;
                continue;
            }
            const MaterialComponent* component = scene.TryGet<MaterialComponent>(entity);
            const MaterialComponent& material = component != nullptr ? *component : defaultMaterial;

            MaterialTextures textures;
            textures.Textures[0] = FindTexture(commandList, material.BaseColorTexture, true, textures.Samplers[0]);
            textures.Textures[1] = FindTexture(commandList, material.MetallicRoughnessTexture, false, textures.Samplers[1]);
            textures.Textures[2] = FindTexture(commandList, material.NormalTexture, false, textures.Samplers[2]);
            textures.Textures[3] = FindTexture(commandList, material.OcclusionTexture, false, textures.Samplers[3]);
            textures.Textures[4] = FindTexture(commandList, material.EmissiveTexture, true, textures.Samplers[4]);
            nvrhi::IBindingSet* bindings = Cache->GetMaterialBindings(textures);
            if(bindings == nullptr)
            {
                ++Stats.SkippedMeshes;
                continue;
            }
            // The normal map is used only if the material names one that loaded: the white stand-in is no normal.
            const bool normalMap = !material.NormalTexture.empty() && textures.Textures[2] != Cache->GetWhiteTexture(commandList);

            const glm::dmat4 world = scene.GetWorldMatrix(entity);
            const glm::dmat3 linear(world);
            const double determinant = glm::determinant(linear);
            const glm::dmat3 normalMatrix = determinant != 0.0 && std::isfinite(determinant) ? glm::transpose(glm::inverse(linear)) : glm::dmat3(1.0);
            const glm::mat4 worldSingle(world);

            DrawData data{};
            copyMatrix(data.Model, world);
            copyMatrix(data.NormalMatrix, glm::dmat4(normalMatrix));
            for(int32_t c = 0; c < 4; ++c)
            {
                data.BaseColor[c] = static_cast<float>(material.BaseColor[c]);
            }
            copyVector(data.EmissiveRoughness, material.Emissive * material.EmissiveStrength, material.Roughness);
            data.Parameters[0] = static_cast<float>(material.Metallic);
            data.Parameters[1] = static_cast<float>(material.NormalScale);
            data.Parameters[2] = static_cast<float>(material.OcclusionStrength);
            data.Parameters[3] = static_cast<float>(material.AlphaCutoff);
            data.Flags[0] = (material.Alpha == AlphaMode::MASK ? DrawAlphaMask : 0u) | (material.Alpha == AlphaMode::BLEND ? DrawAlphaBlend : 0u) | (material.DoubleSided ? DrawDoubleSided : 0u) | (normalMap ? DrawNormalMap : 0u);
            data.Flags[1] = static_cast<uint32_t>(entt::to_integral(entity));
            data.Flags[2] = std::binary_search(Highlighted.begin(), Highlighted.end(), entity) ? EntityIdHighlighted : 0u;
            data.Flags[3] = 0;

            const uint64_t first = mesh->Submesh >= 0 ? static_cast<uint64_t>(mesh->Submesh) : 0;
            const uint64_t last = mesh->Submesh >= 0 ? first + 1 : submeshCount;
            for(uint64_t s = first; s < last; ++s)
            {
                if(Draws.size() >= MaxDraws)
                {
                    ++Stats.SkippedMeshes;
                    break;
                }
                const Submesh& submesh = model->Geometry.Submeshes[s];
                DrawItem item;
                item.VertexBuffer = gpuMesh->VertexBuffer;
                item.IndexBuffer = gpuMesh->IndexBuffer;
                item.FirstIndex = submesh.FirstIndex;
                item.IndexCount = submesh.IndexCount;
                item.FirstVertex = submesh.FirstVertex;
                item.Material = bindings;
                item.DrawIndex = static_cast<uint32_t>(Draws.size());
                item.Alpha = material.Alpha;
                item.DoubleSided = material.DoubleSided;
                item.Mirrored = determinant < 0.0;
                item.Owner = entity;
                item.WorldBounds = submesh.Box.Transformed(worldSingle);
                item.ViewDepth = static_cast<float>(glm::dot(glm::dvec3(item.WorldBounds.GetCenter()) - view.Position, view.Direction));
                Draws.push_back(data);
                (material.Alpha == AlphaMode::BLEND ? Frame.Blended : Frame.Opaque).push_back(item);
                Stats.Triangles += submesh.IndexCount / 3;
            }
        }
        CollectGeneratedDraws(commandList, view);
        Stats.Draws = static_cast<uint32_t>(Draws.size());
        // Solid surfaces nearest first (the pre-pass then rejects most of what is hidden early), blended ones
        // farthest first (each is mixed over what lies behind it). Stable: equal depths keep the scene's order.
        std::stable_sort(Frame.Opaque.begin(), Frame.Opaque.end(), [](const DrawItem& a, const DrawItem& b)
                         {
                             return a.ViewDepth < b.ViewDepth;
                         });
        std::stable_sort(Frame.Blended.begin(), Frame.Blended.end(), [](const DrawItem& a, const DrawItem& b)
                         {
                             return a.ViewDepth > b.ViewDepth;
                         });
    }

    void SceneRenderer::Impl::CollectGeneratedDraws(nvrhi::ICommandList* commandList, const RenderView& view)
    {
        if(GeneratedOfFrame.empty())
        {
            return;
        }
        // One binding set for all of them: white textures leave the draw's factors as they are.
        MaterialTextures white;
        for(uint32_t i = 0; i < MaterialTextureCount; ++i)
        {
            white.Textures[i] = Cache->GetWhiteTexture(commandList);
            white.Samplers[i] = Cache->GetSampler(SamplerState());
        }
        nvrhi::IBindingSet* bindings = Cache->GetMaterialBindings(white);
        for(uint64_t i = 0; i < GeneratedOfFrame.size(); ++i)
        {
            if(i >= MaxGeneratedDraws || Draws.size() >= MaxDraws || bindings == nullptr)
            {
                ++Stats.DroppedGenerated;
                continue;
            }
            const GeneratedDraw& draw = GeneratedOfFrame[i];
            const double alpha = std::isfinite(draw.BaseColor.a) ? std::clamp(draw.BaseColor.a, 0.0, 1.0) : 0.0;
            if(alpha <= 1e-4)
            {
                continue;
            }
            const bool blended = alpha < 1.0 - 1e-4;
            const std::shared_ptr<const ModelAsset> model = getGeneratedShapeModel(draw.Shape);
            const GpuMesh* gpuMesh = model != nullptr ? Cache->GetMesh(commandList, model) : nullptr;
            if(gpuMesh == nullptr)
            {
                ++Stats.DroppedGenerated;
                continue;
            }
            // As for a mesh (CollectDraws): the normal matrix handles the non-uniform scales the shapes are made of.
            const glm::dmat4& world = draw.World;
            const glm::dmat3 linear(world);
            const double determinant = glm::determinant(linear);
            const glm::dmat3 normalMatrix = determinant != 0.0 && std::isfinite(determinant) ? glm::transpose(glm::inverse(linear)) : glm::dmat3(1.0);
            DrawData data{};
            copyMatrix(data.Model, world);
            copyMatrix(data.NormalMatrix, glm::dmat4(normalMatrix));
            for(int32_t c = 0; c < 3; ++c)
            {
                data.BaseColor[c] = static_cast<float>(draw.BaseColor[c]);
            }
            data.BaseColor[3] = blended ? static_cast<float>(alpha) : 1.0f;
            copyVector(data.EmissiveRoughness, glm::dvec3(0.0), draw.Roughness);
            data.Parameters[0] = static_cast<float>(draw.Metallic);
            data.Parameters[1] = 1.0f;
            data.Parameters[2] = 1.0f;
            data.Parameters[3] = 0.5f;
            data.Flags[0] = blended ? DrawAlphaBlend : 0u;
            data.Flags[1] = static_cast<uint32_t>(entt::to_integral(draw.Owner));
            data.Flags[2] = draw.Owner != NullEntity && std::binary_search(Highlighted.begin(), Highlighted.end(), draw.Owner) ? EntityIdHighlighted : 0u;
            data.Flags[3] = 0;

            const Submesh& submesh = model->Geometry.Submeshes.front();
            DrawItem item;
            item.VertexBuffer = gpuMesh->VertexBuffer;
            item.IndexBuffer = gpuMesh->IndexBuffer;
            item.FirstIndex = submesh.FirstIndex;
            item.IndexCount = submesh.IndexCount;
            item.FirstVertex = submesh.FirstVertex;
            item.Material = bindings;
            item.DrawIndex = static_cast<uint32_t>(Draws.size());
            item.Alpha = blended ? AlphaMode::BLEND : AlphaMode::SOLID;
            item.DoubleSided = false;
            item.Mirrored = determinant < 0.0;
            item.Owner = draw.Owner;
            item.WorldBounds = submesh.Box.Transformed(glm::mat4(world));
            item.ViewDepth = static_cast<float>(glm::dot(glm::dvec3(item.WorldBounds.GetCenter()) - view.Position, view.Direction));
            Draws.push_back(data);
            (blended ? Frame.Blended : Frame.Opaque).push_back(item);
            Stats.Triangles += submesh.IndexCount / 3;
            ++Stats.GeneratedDraws;
        }
    }

    SceneRenderer::SceneRenderer()
        : mImpl(std::make_unique<Impl>())
    {
    }

    SceneRenderer::~SceneRenderer() = default;

    std::unique_ptr<SceneRenderer> SceneRenderer::Create(nvrhi::IDevice* device, ShaderLibrary& shaders, AssetRegistry& assets)
    {
        if(device == nullptr)
        {
            logError("render", "the scene renderer needs a device");
            return nullptr;
        }
        std::unique_ptr<SceneRenderer> renderer(new SceneRenderer());
        renderer->mImpl->Device = device;
        renderer->mImpl->Shaders = &shaders;
        renderer->mImpl->Assets = &assets;
        if(!renderer->mImpl->CreateResources())
        {
            return nullptr;
        }
        return renderer;
    }

    bool SceneRenderer::Render(nvrhi::ICommandList* commandList, const Scene& scene, const RenderView& view, nvrhi::IFramebuffer* output)
    {
        Impl& impl = *mImpl;
        if(commandList == nullptr || output == nullptr)
        {
            logError("render", "the scene renderer needs a command list and an output framebuffer");
            return false;
        }
        ++impl.FrameNumber;
        impl.Cache->BeginFrame();
        impl.Environments->BeginFrame();
        if(impl.Assets->GetGeneration() != impl.AssetGeneration || impl.Models.size() + impl.Textures.size() + impl.Panoramas.size() > MaxLookupEntries || impl.FrameNumber % GpuCache::MaxIdleFrames == 0)
        {
            impl.Models.clear();
            impl.Textures.clear();
            impl.Panoramas.clear();
            impl.AssetGeneration = impl.Assets->GetGeneration();
        }
        impl.Stats = SceneRenderStats();

        const std::vector<Entity> entities = scene.GetEntitiesInOrder();
        // The first Environment of the scene; a scene without one is drawn as with a default one.
        EnvironmentComponent environment;
        for(Entity entity : entities)
        {
            const EnvironmentComponent* component = scene.TryGet<EnvironmentComponent>(entity);
            if(component != nullptr)
            {
                environment = *component;
                break;
            }
        }
        impl.CollectLights(scene, entities, view);
        impl.CollectDraws(commandList, scene, entities, view);
        if((impl.Stats.SkippedLights != 0 || impl.Draws.size() >= MaxDraws || impl.Stats.DroppedGenerated != 0) && !impl.WarnedLimits)
        {
            impl.WarnedLimits = true;
            logWarn("render", "the scene has more than {} lights, {} draws or {} generated draws; the rest is not drawn (reported once)", MaxLights, MaxDraws, MaxGeneratedDraws);
        }

        // The environment: the maps of the panorama (computed on first use), or the uniform one.
        const EnvironmentMaps* maps = nullptr;
        if(!environment.Hdri.empty())
        {
            const std::shared_ptr<const HdrImageData> panorama = impl.FindPanorama(environment.Hdri);
            if(panorama != nullptr)
            {
                maps = impl.Environments->GetEnvironment(commandList, panorama, impl.Settings.Ibl);
            }
        }
        impl.Stats.Panorama = maps != nullptr;
        impl.Ambient = glm::dvec3(environment.Intensity);
        if(maps == nullptr)
        {
            maps = impl.Environments->GetUniformEnvironment(commandList);
            impl.Ambient *= glm::dvec3(impl.Settings.DefaultEnvironment);
        }
        nvrhi::ITexture* brdfTable = impl.Environments->GetBrdfTable(commandList, impl.Settings.Ibl);
        if(maps == nullptr || brdfTable == nullptr)
        {
            logError("render", "the scene cannot be drawn: the environment's maps cannot be created");
            return false;
        }
        // The handles keep the textures alive beyond the cache's next call.
        const nvrhi::TextureHandle irradiance = maps->Irradiance;
        const nvrhi::TextureHandle prefiltered = maps->Prefiltered;
        const nvrhi::TextureHandle environmentCube = maps->Cube;
        const uint32_t prefilterLevels = maps->PrefilterLevels;

        impl.CollectShadows(view, environment.ShadowDistance);
        nvrhi::ITexture* shadowMaps = impl.Shadow->GetShadowMaps(impl.Shadows.MapSize);

        const bool sky = impl.Stats.Panorama && environment.SkyVisible && environmentCube != nullptr;
        const bool occlusion = impl.Settings.AmbientOcclusion && environment.SsaoEnabled && environment.SsaoRadius > 0.0 && !impl.Frame.Opaque.empty();
        impl.Stats.Sky = sky;
        impl.Stats.AmbientOcclusion = occlusion;

        FrameConstants constants{};
        std::memset(&constants, 0, sizeof(constants));
        copyMatrix(constants.ViewProjection, view.Projection * view.View);
        copyMatrix(constants.View, view.View);
        copyVector(constants.CameraPosition, view.Position, view.Orthographic ? 0.0 : 1.0);
        copyVector(constants.ViewDirection, view.Direction, 0.0);
        copyVector(constants.Environment, impl.Ambient, static_cast<double>(prefilterLevels - 1));
        constants.EnvironmentRotation[0] = static_cast<float>(std::cos(environment.Rotation));
        constants.EnvironmentRotation[1] = static_cast<float>(std::sin(environment.Rotation));
        constants.Counts[0] = static_cast<uint32_t>(impl.Lights.size());
        constants.Counts[1] = impl.Shadows.Cascades.Count;
        constants.Counts[2] = impl.Shadows.SpotCount;
        constants.Counts[3] = occlusion ? FrameAmbientOcclusion : 0u;
        const ShadowSettings& shadowSettings = impl.Settings.Shadows;
        constants.ShadowSettings[0] = 1.0f / static_cast<float>(impl.Shadows.MapSize);
        constants.ShadowSettings[1] = static_cast<float>(std::max(shadowSettings.DepthBias, 0.0));
        constants.ShadowSettings[2] = static_cast<float>(std::max(shadowSettings.NormalOffset, 0.0));
        constants.ShadowSettings[3] = static_cast<float>(std::max(shadowSettings.MinFilterRadius, 0.0));
        constants.ShadowSampling[0] = static_cast<float>(std::clamp<uint32_t>(shadowSettings.BlockerTaps, 1, 32));
        constants.ShadowSampling[1] = static_cast<float>(std::clamp<uint32_t>(shadowSettings.FilterTaps, 1, 32));
        constants.ShadowSampling[2] = static_cast<float>(std::clamp(shadowSettings.BlendFraction, 0.0, 0.5));
        constants.ShadowSampling[3] = static_cast<float>(std::max(shadowSettings.MaxFilterRadius, shadowSettings.MinFilterRadius));
        copyVector(constants.LightAxisX, impl.Shadows.Cascades.AxisX, 0.0);
        copyVector(constants.LightAxisY, impl.Shadows.Cascades.AxisY, 0.0);
        for(uint32_t i = 0; i < impl.Shadows.Cascades.Count; ++i)
        {
            const ShadowCascade& cascade = impl.Shadows.Cascades.Cascades[i];
            copyMatrix(constants.CascadeMatrices[i], cascade.WorldToShadow);
            constants.CascadeSplits[i] = static_cast<float>(cascade.SplitDepth);
            constants.CascadeParams[i][0] = static_cast<float>(cascade.Width);
            constants.CascadeParams[i][1] = static_cast<float>(cascade.DepthRange);
        }
        for(uint32_t i = 0; i < impl.Shadows.SpotCount; ++i)
        {
            const SpotShadow& spot = impl.Shadows.Spots[i];
            copyMatrix(constants.SpotMatrices[i], spot.WorldToClip);
            constants.SpotParams[i][0] = static_cast<float>(spot.Near);
            constants.SpotParams[i][1] = static_cast<float>(spot.Far);
            constants.SpotParams[i][2] = static_cast<float>(spot.WidthAtUnitDistance);
            copyVector(constants.SpotAxisX[i], spot.AxisX, 0.0);
            copyVector(constants.SpotAxisY[i], spot.AxisY, 0.0);
        }
        for(uint64_t i = 0; i < impl.Lights.size(); ++i)
        {
            const ShadingLight& light = impl.Lights[i];
            LightDataGpu& gpu = constants.Lights[i];
            copyVector(gpu.PositionType, light.Position, static_cast<double>(static_cast<uint8_t>(light.Type)));
            copyVector(gpu.DirectionRange, light.Direction, light.Range);
            copyVector(gpu.Radiance, light.Radiance, 0.0);
            //as spotAttenuation of the CPU reference
            const double cosOuter = std::cos(light.OuterConeAngle);
            const double scale = 1.0 / std::max(0.001, std::cos(light.InnerConeAngle) - cosOuter);
            gpu.Spot[0] = static_cast<float>(scale);
            gpu.Spot[1] = static_cast<float>(-cosOuter * scale);
            gpu.Spot[2] = static_cast<float>(impl.Shadows.LightSlots[i]);
            //the size of the source as the shadow lookup takes it: the tangent of a directional light's half angle
            gpu.Spot[3] = static_cast<float>(light.Type == LightType::DIRECTIONAL ? std::tan(std::clamp(light.SourceSize, 0.0, 1.5)) : std::max(light.SourceSize, 0.0));
        }
        if(!impl.ReserveDraws(static_cast<uint32_t>(impl.Draws.size())) || !impl.UpdateFrameBindings(brdfTable, irradiance, prefiltered, shadowMaps))
        {
            return false;
        }
        commandList->writeBuffer(impl.ConstantBuffer, &constants, sizeof(constants));
        if(!impl.Draws.empty())
        {
            commandList->writeBuffer(impl.DrawBuffer, impl.Draws.data(), impl.Draws.size() * sizeof(DrawData));
        }

        impl.Ssao->SetEnabled(occlusion);
        impl.SsaoBlur->SetEnabled(occlusion);
        if(occlusion)
        {
            impl.Ssao->Projection = glm::mat4(view.Projection);
            impl.Ssao->Radius = static_cast<float>(environment.SsaoRadius);
            impl.Ssao->Slices = impl.Settings.SsaoSlices;
            impl.Ssao->Steps = impl.Settings.SsaoSteps;
            impl.SsaoBlur->Projection = glm::mat4(view.Projection);
            impl.SsaoBlur->Radius = static_cast<float>(environment.SsaoRadius);
            impl.SsaoBlur->Intensity = static_cast<float>(environment.SsaoIntensity);
        }
        // Multisampling: the passes of renderpasses.h added or removed, the sky drawn by the pass of the frame's kind.
        if(!impl.ConfigureSamples(impl.Settings.Samples))
        {
            return false;
        }
        impl.Stats.Samples = impl.Samples;
        SkyPass* skyPass = impl.Samples > 1 ? impl.SkyMs : impl.Sky;
        skyPass->SetEnabled(sky);
        skyPass->Environment = sky ? environmentCube : nullptr;
        if(sky)
        {
            skyPass->View = glm::mat4(view.View);
            skyPass->Projection = glm::mat4(view.Projection);
            skyPass->ViewDirection = glm::vec3(view.Direction);
            skyPass->Orthographic = view.Orthographic;
            skyPass->Factor = glm::vec3(impl.Ambient);
            skyPass->Rotation = static_cast<float>(environment.Rotation);
        }
        impl.Tonemap->Settings.Exposure = static_cast<float>(environment.Exposure);
        impl.Tonemap->Settings.Curve = environment.Tonemap;
        //anti-aliasing is one choice: FXAA only without multisampling
        impl.Fxaa->Smooth = impl.Settings.AntiAliasing && impl.Samples == 1;
        const nvrhi::Color background(impl.Settings.Background.r, impl.Settings.Background.g, impl.Settings.Background.b, 1.0f);
        impl.Graph->SetClearColor(HdrTargetName, background);
        impl.Graph->SetClearColor(HdrMsTargetName, background);

        // The editor's passes.
        const SceneRenderSettings& settings = impl.Settings;
        const bool overlay = impl.OverlayBatchOfFrame != nullptr && (!impl.OverlayBatchOfFrame->Tested.empty() || !impl.OverlayBatchOfFrame->OnTop.empty());
        impl.EntityIds->SetEnabled(settings.EntityIds);
        impl.Overlay->SetBatch(overlay ? impl.OverlayBatchOfFrame : nullptr);
        impl.Overlay->SetEnabled(overlay);
        impl.OverlayIds->SetEnabled(overlay && settings.EntityIds);
        impl.Outline->SetEnabled(settings.EntityIds && settings.Outline);
        impl.Outline->Color = settings.OutlineColor;
        impl.DebugNormal->SetEnabled(settings.DebugView == SceneDebugView::NORMALS);
        impl.DebugOcclusion->SetEnabled(settings.DebugView == SceneDebugView::AMBIENT_OCCLUSION && occlusion);
        impl.DebugCascades->SetEnabled(settings.DebugView == SceneDebugView::SHADOW_CASCADES);
        impl.DebugIds->SetEnabled(settings.DebugView == SceneDebugView::ENTITY_IDS && settings.EntityIds);
        if(impl.DebugCascades->IsEnabled())
        {
            impl.DebugCascades->Projection = glm::mat4(view.Projection);
            impl.DebugCascades->Orthographic = view.Orthographic;
            impl.DebugCascades->CascadeCount = impl.Shadows.Cascades.Count;
            static_assert(MaxCascades <= 4, "the debug view shows four cascades at most");
            for(uint32_t i = 0; i < MaxCascades; ++i)
            {
                impl.DebugCascades->Splits[static_cast<int32_t>(i)] = static_cast<float>(impl.Shadows.Cascades.Cascades[i].SplitDepth);
            }
        }
        std::string error;
        if(!impl.Graph->Execute(commandList, output, error))
        {
            logError("render", "the scene cannot be drawn: {}", error);
            return false;
        }
        impl.Stats.ShadowLayers = impl.Shadow->GetDrawnLayers();
        impl.Stats.ShadowDraws = impl.Shadow->GetDrawCalls();
        // the batch belongs to the caller: it is not read again
        impl.Overlay->SetBatch(nullptr);
        return true;
    }

    SceneRenderSettings& SceneRenderer::GetSettings()
    {
        return mImpl->Settings;
    }

    void SceneRenderer::SetHighlighted(std::span<const Entity> entities)
    {
        mImpl->Highlighted.assign(entities.begin(), entities.end());
        std::sort(mImpl->Highlighted.begin(), mImpl->Highlighted.end());
    }

    void SceneRenderer::SetOverlay(const OverlayBatch* batch)
    {
        mImpl->OverlayBatchOfFrame = batch;
    }

    void SceneRenderer::SetGeneratedDraws(std::span<const GeneratedDraw> draws)
    {
        mImpl->GeneratedOfFrame = draws;
    }

    const SceneRenderStats& SceneRenderer::GetStats() const
    {
        return mImpl->Stats;
    }

    const std::vector<ShadingLight>& SceneRenderer::GetLights() const
    {
        return mImpl->Lights;
    }

    glm::dvec3 SceneRenderer::GetAmbient() const
    {
        return mImpl->Ambient;
    }

    const ShadowFrame& SceneRenderer::GetShadows() const
    {
        return mImpl->Shadows;
    }

    EnvironmentCache& SceneRenderer::GetEnvironments()
    {
        return *mImpl->Environments;
    }

    FrameGraph& SceneRenderer::GetFrameGraph()
    {
        return *mImpl->Graph;
    }

    const SceneFrame& SceneRenderer::GetSceneFrame() const
    {
        return mImpl->Frame;
    }

    GpuCache& SceneRenderer::GetGpuCache()
    {
        return *mImpl->Cache;
    }
}
