#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include <glm/glm.hpp>
#include <nvrhi/nvrhi.h>

#include "mse/asset/assetregistry.h"
#include "mse/render/environmentmaps.h"
#include "mse/render/framegraph.h"
#include "mse/render/gpucache.h"
#include "mse/render/overlay.h"
#include "mse/render/renderpasses.h"
#include "mse/render/shaderlibrary.h"
#include "mse/render/shadingmath.h"
#include "mse/render/shadowmap.h"
#include "mse/scene/scene.h"

// Draws a scene: the entities with a Mesh, shaded with their Material under the scene's Lights and its
// Environment (image-based lighting, sky, ambient occlusion), with shadows, seen through a view, tonemapped as
// the Environment says. The first Environment of the scene in scene order counts; a scene without one is drawn
// as with a default Environment. World: right-handed, Y up; a camera or a light looks along its
// -Z axis. Clip space has y up and depth from 0 (near) to 1.
namespace mse
{
    // From where and how the scene is seen.
    struct RenderView
    {
        glm::dmat4 View = glm::dmat4(1.0);
        glm::dmat4 Projection = glm::dmat4(1.0);
        // World position of the eye and the direction it looks in (unit).
        glm::dvec3 Position = glm::dvec3(0.0);
        glm::dvec3 Direction = glm::dvec3(0.0, 0.0, -1.0);
        bool Orthographic = false;
    };

    // The view of a camera whose world transform is `world` (translation and rotation are used, scale is not).
    // `aspect` is width over height of the picture.
    RenderView makeCameraView(const glm::dmat4& world, const CameraComponent& camera, double aspect);
    // A perspective view from `eye` towards `target`.
    RenderView makeLookAtView(const glm::dvec3& eye, const glm::dvec3& target, const glm::dvec3& up, double fieldOfView, double aspect, double nearPlane, double farPlane);
    // The camera a scene is looked through: the first entity in scene order with a Camera that is primary, else
    // the first with any Camera; NullEntity if the scene has no camera.
    Entity findViewCamera(const Scene& scene);
    // The box around everything the scene shows (visible meshes whose assets load), in world coordinates.
    Bounds computeSceneBounds(const Scene& scene, AssetRegistry& assets);
    // A view that shows the whole box from the front right above: the default when a scene has no camera.
    RenderView makeFramingView(const Bounds& bounds, double aspect);
    // The view the editor shows a scene through: findViewCamera's camera, or the framing view.
    RenderView makeSceneView(const Scene& scene, AssetRegistry& assets, double aspect);

    // The unit shapes of generated draws (mse/render/mechanismshapes.h draws a mechanism with them), each a mesh
    // the engine makes once (getGeneratedShapeModel), placed and sized by the draw's matrix:
    //   BOX       the unit cube, centred at the origin (makeBox)
    //   CYLINDER  radius 0.5 and height 1 along Y, centred at the origin, with its caps (makeCylinder)
    //   SPHERE    radius 0.5, centred at the origin (makeSphere)
    //   COIL      GeneratedCoilTurns turns of a helix of radius 1 around Y from y = 0 to y = 1, a wire of radius
    //             GeneratedCoilWire (makeSpringCoil): scaled by the coil's radius across and by a turn's pitch along
    //             Y; a spring is a row of them (the turns meet end to end), so that its wire stays round whatever its
    //             length
    //   WEDGE     the prism on the right triangle (0, 0), (1, 0), (0, 1), z from -0.5 to 0.5 (makeWedge): a
    //             triangle of any shape extruded along its normal is an affine image of it
    enum class GeneratedShape : uint8_t
    {
        BOX,
        CYLINDER,
        SPHERE,
        COIL,
        WEDGE
    };
    inline constexpr uint32_t GeneratedShapeCount = 5;
    // The coil's mesh, chosen with the mechanism's shapes (D101): one turn, a wire of radius 0.18 of the turn's radius
    // across and 0.18 of its pitch along it (round where the pitch is the radius).
    inline constexpr float GeneratedCoilTurns = 1.0f;
    inline constexpr float GeneratedCoilWire = 0.18f;

    // A shape drawn with the scene's meshes without an entity of its own (SceneRenderer::SetGeneratedDraws): lit
    // and shadowed like a mesh, in the ambient occlusion, in the picking buffer under its owner and outlined when the
    // owner is highlighted (SetHighlighted). Untextured and single-sided, with the material values given here:
    // BaseColor.a controls opacity (<= 0 omitted completely, < 1 alpha-blended via Frame.Blended, >= 1 opaque via
    // Frame.Opaque).
    struct GeneratedDraw
    {
        GeneratedShape Shape = GeneratedShape::BOX;
        glm::dmat4 World = glm::dmat4(1.0);
        glm::dvec4 BaseColor = glm::dvec4(1.0);
        double Metallic = 0.0;
        double Roughness = 0.6;
        // The entity a pick of the shape finds; NullEntity: it cannot be picked.
        Entity Owner = NullEntity;
    };

    // The mesh of a generated shape: the same object on every call (made on the first).
    std::shared_ptr<const ModelAsset> getGeneratedShapeModel(GeneratedShape shape);

    struct SceneRenderSettings
    {
        // Anti-aliasing (FXAA) of the tonemapped image; not with multisampling (Samples above 1).
        bool AntiAliasing = true;
        // Samples per pixel of the shaded scene: 1 none; 2, 4 or 8 multisampling (MSAA) - a second depth pre-pass,
        // the sky and the forward pass draw into multisampled targets, which are resolved (averaged) before
        // tonemapping; the single-sampled pre-pass stays for the ambient occlusion, the picking buffer and the
        // overlays. A count the device does not offer (DeviceManager::GetSampleCounts; raiseSampleCount) cannot be
        // drawn: the frame fails.
        uint32_t Samples = 1;
        // The environment of a scene whose Environment names no panorama (or whose panorama cannot be loaded):
        // this radiance from every direction, multiplied by the Environment's intensity. It lights the scene
        // through the same maps and formulas as a panorama; it is not drawn as a sky.
        glm::vec3 DefaultEnvironment = glm::vec3(0.3f);
        // Linear radiance where nothing is drawn and there is no sky.
        glm::vec3 Background = glm::vec3(0.02f, 0.022f, 0.027f);
        // Shade with a directional light from behind the viewer's left shoulder when the scene has no light, so
        // that a model without lights is not shown flat. It casts no shadow.
        bool HeadlightWithoutLights = false;
        // Shadow maps (Shadows.Enabled switches all shadows off, whatever the lights say).
        ShadowSettings Shadows;
        // Resolutions and sample counts of image-based lighting.
        IblSettings Ibl;
        // Ambient occlusion: off here switches it off whatever the Environment says. Slices per pixel and steps
        // per side of a slice (2 x 4: 16 depth samples per pixel, turned over 4x4 pixels to 32 directions).
        bool AmbientOcclusion = true;
        uint32_t SsaoSlices = 2;
        uint32_t SsaoSteps = 4;
        // What an editor adds to the frame (overlay.h); none of it is drawn unless asked for here.
        // The picking buffer: the target "entityid" says which entity shows at every pixel.
        bool EntityIds = false;
        // The outline of the highlighted entities (SetHighlighted) and overlay shapes; needs EntityIds.
        bool Outline = false;
        glm::vec4 OutlineColor = glm::vec4(1.0f, 0.62f, 0.12f, 1.0f);
        // An intermediate result of the frame in place of the picture. ENTITY_IDS needs EntityIds; a view whose
        // data the frame does not have (the occlusion of a frame without it) leaves the picture.
        SceneDebugView DebugView = SceneDebugView::NONE;
        // Skip collecting MeshComponent draws on entities belonging to a BodyComponent (including non-body children
        // under a body) so Simplified and Wireframe modes replace body meshes without hiding standalone scene props
        // or changing camera framing bounds.
        bool SuppressBodyMeshes = false;
    };

    struct SceneRenderStats
    {
        uint32_t Draws = 0;
        uint32_t Triangles = 0;
        uint32_t Lights = 0;
        // Lights beyond MaxLights and meshes whose asset or submesh does not exist: not drawn.
        uint32_t SkippedLights = 0;
        uint32_t SkippedMeshes = 0;
        // Generated draws drawn, and those beyond MaxGeneratedDraws (or MaxDraws in all) that were not.
        uint32_t GeneratedDraws = 0;
        uint32_t DroppedGenerated = 0;
        // Shadow map layers drawn (cascades and spot lights) and the draw calls into them.
        uint32_t ShadowLayers = 0;
        uint32_t ShadowDraws = 0;
        // The frame was lit by a panorama (not the uniform environment), had a sky, had ambient occlusion.
        bool Panorama = false;
        bool Sky = false;
        bool AmbientOcclusion = false;
        // Samples per pixel the frame was shaded with (SceneRenderSettings::Samples).
        uint32_t Samples = 1;
    };

    class SceneRenderer
    {
        public:
        // Most draw calls of a frame; meshes beyond it are not drawn (and counted as skipped).
        static constexpr uint32_t MaxDraws = SceneFrameMaxDraws;
        // Most generated draws of a frame (SetGeneratedDraws), inside MaxDraws; the rest is dropped and counted.
        static constexpr uint32_t MaxGeneratedDraws = 16384;

        // Returns nullptr (and logs the reason) if the device resources cannot be created.
        static std::unique_ptr<SceneRenderer> Create(nvrhi::IDevice* device, ShaderLibrary& shaders, AssetRegistry& assets);
        ~SceneRenderer();
        SceneRenderer(const SceneRenderer&) = delete;
        SceneRenderer& operator=(const SceneRenderer&) = delete;

        // Draws the scene as seen through `view` into `output` (its whole first color attachment, an 8-bit UNORM
        // format; the result is sRGB-encoded) with the caller's open command list. Returns false (and logs the
        // reason) if the frame cannot be drawn.
        bool Render(nvrhi::ICommandList* commandList, const Scene& scene, const RenderView& view, nvrhi::IFramebuffer* output);

        SceneRenderSettings& GetSettings();
        // The entities whose meshes the picking buffer marks as highlighted from the next frame on (the outline
        // is drawn around them).
        void SetHighlighted(std::span<const Entity> entities);
        // What the next frames draw over the scene (grid, glyphs); nullptr: nothing. The batch is read during
        // Render and must stay valid and unchanged until then; it is not kept beyond the caller's next call.
        void SetOverlay(const OverlayBatch* batch);
        // The shapes the next frames draw with the scene's meshes, after them (they go through every pass a solid
        // mesh goes through). Read during Render; the draws must stay valid and unchanged until then, and are not
        // kept beyond the caller's next call (pass an empty span after the frame).
        void SetGeneratedDraws(std::span<const GeneratedDraw> draws);
        // Of the last frame.
        const SceneRenderStats& GetStats() const;
        // The lights that shaded the last frame, as the CPU reference takes them.
        const std::vector<ShadingLight>& GetLights() const;
        // The factor on the environment's radiance in the last frame: the Environment's intensity, times
        // DefaultEnvironment for a scene without a panorama (then it is the radiance of the uniform environment).
        glm::dvec3 GetAmbient() const;
        // The shadow maps of the last frame: which light has which, and what they cover.
        const ShadowFrame& GetShadows() const;
        // The maps of image-based lighting.
        EnvironmentCache& GetEnvironments();

        // The frame: its passes and targets (renderpasses.h names them). Passes can be added to it.
        FrameGraph& GetFrameGraph();
        // What the geometry passes of the frame draw.
        const SceneFrame& GetSceneFrame() const;
        GpuCache& GetGpuCache();

        private:
        struct Impl;

        SceneRenderer();

        std::unique_ptr<Impl> mImpl;
    };
}
