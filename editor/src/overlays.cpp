#include "panels.h"

#include <algorithm>
#include <cmath>

#include "viewmath.h"

#include "mse/render/mechanismoverlay.h"

// What the viewport draws over a scene: the editor's grid, the mechanism of the model (the engine's
// buildMechanismOverlay, which the exported program draws too), the collision world and the trails.
namespace mse::editor
{
    namespace
    {
        constexpr OverlayColor GridMinor = {96, 100, 108, 90};
        constexpr OverlayColor GridMajor = {124, 128, 138, 150};
        constexpr OverlayColor ColliderColor = {88, 232, 150, 255};
        constexpr OverlayColor ContactPointColor = {255, 64, 64, 255};
        constexpr OverlayColor ContactNormalColor = {255, 236, 96, 255};

        // Lines of the grid on each side of its center, and every which one is drawn stronger.
        constexpr int32_t GridHalfLines = 20;
        constexpr int32_t GridMajorEvery = 10;
        // Sizes in pixels.
        constexpr double ColliderLineWidth = 1.5;
        constexpr double ContactLineWidth = 2.0;
        constexpr double ContactDotPixels = 4.0;

        void drawGrid(OverlayBuilder& builder, const Scene& scene, const EditorCamera& camera, double aspect)
        {
            //The plane of a planar mechanism is XY; everything else stands on XZ (Y is up).
            const bool planar = isPlanarMechanism(scene);
            const Vec3 u(1.0, 0.0, 0.0);
            const Vec3 v = planar ? Vec3(0.0, 1.0, 0.0) : Vec3(0.0, 0.0, 1.0);
            //about eight cells over the height of the picture, in steps of ten
            const double height = getCameraViewHeight(camera);
            if(!(height > 0.0) || !std::isfinite(height))
            {
                return;
            }
            const double spacing = std::pow(10.0, std::floor(std::log10(height / 8.0)));
            const double centerU = std::round(glm::dot(camera.Target, u) / spacing);
            const double centerV = std::round(glm::dot(camera.Target, v) / spacing);
            //An orthographic picture is wider than high: the grid reaches as far to the sides (u is the
            //picture's horizontal in the views along Z and Y).
            const int32_t halfU = camera.Orthographic ? static_cast<int32_t>(std::ceil(GridHalfLines * std::clamp(aspect, 1.0, 4.0))) : GridHalfLines;
            const int32_t halfV = GridHalfLines;
            const double extentU = halfU * spacing;
            const double extentV = halfV * spacing;
            builder.SetEntity(NullEntity);
            builder.SetOnTop(false);
            //the lines through the origin carry the colors of their axes
            for(int32_t i = -halfU; i <= halfU; ++i)
            {
                const double lineU = (centerU + i) * spacing;
                const bool major = std::llround(centerU + i) % GridMajorEvery == 0;
                const OverlayColor& color = lineU == 0.0 ? (planar ? MechanismAxisY : MechanismAxisZ) : (major ? GridMajor : GridMinor);
                builder.Line(u * lineU + v * (centerV * spacing - extentV), u * lineU + v * (centerV * spacing + extentV), color, lineU == 0.0 ? 1.5 : 1.0);
            }
            for(int32_t i = -halfV; i <= halfV; ++i)
            {
                const double lineV = (centerV + i) * spacing;
                const bool major = std::llround(centerV + i) % GridMajorEvery == 0;
                const OverlayColor& color = lineV == 0.0 ? MechanismAxisX : (major ? GridMajor : GridMinor);
                builder.Line(v * lineV + u * (centerU * spacing - extentU), v * lineV + u * (centerU * spacing + extentU), color, lineV == 0.0 ? 1.5 : 1.0);
            }
        }
    }

    void buildSceneOverlay(const Scene& scene, const ViewportOverlays& overlays, const EditorCamera& camera, const RenderView& view, uint32_t width, uint32_t height, const std::vector<Entity>& selected, OverlayBatch& batch, double pixelScale)
    {
        batch.Clear();
        if(overlays.Grid)
        {
            OverlayBuilder builder(batch, view.Projection * view.View, width, height, pixelScale);
            drawGrid(builder, scene, camera, static_cast<double>(width) / static_cast<double>(std::max<uint32_t>(height, 1)));
        }
        MechanismOverlayOptions mechanism;
        mechanism.PixelScale = pixelScale;
        mechanism.Axes = overlays.Axes;
        mechanism.Glyphs = overlays.Glyphs;
        mechanism.SceneGlyphs = overlays.SceneGlyphs;
        mechanism.Links = overlays.Links;
        mechanism.Wires = drawsMechanismWires(overlays.Mechanism);
        mechanism.IgnoreMeshes = suppressesBodyMeshes(overlays.Mechanism);
        buildMechanismOverlay(scene, mechanism, view, width, height, selected, batch);
    }

    void buildSceneShapes(const Scene& shown, double extent, const ViewportOverlays& overlays, std::vector<GeneratedDraw>& draws)
    {
        static_assert(DefaultMeshShapesOpacity == DefaultMeshedElementOpacity, "editor and engine Meshes-view element opacity defaults must match");
        draws.clear();
        if(!drawsMechanismShapes(overlays.Mechanism))
        {
            return;
        }
        MechanismShapeOptions options;
        options.Extent = extent;
        options.Bodies = overlays.Links;
        options.Elements = overlays.Glyphs;
        options.Pickable = true;
        options.IgnoreMeshes = suppressesBodyMeshes(overlays.Mechanism);
        options.MeshedElementOpacity = overlays.MeshShapesOpacity;
        buildMechanismShapes(shown, options, draws);
    }

    void buildColliderOverlay(const ColliderOverlayData& collision, const Scene& scene, const RenderView& view, uint32_t width, uint32_t height, const std::vector<Entity>& selected, OverlayBatch& batch, double pixelScale)
    {
        if(collision.ColliderLines.empty() && collision.ContactLines.empty())
        {
            return;
        }
        OverlayBuilder builder(batch, view.Projection * view.View, width, height, pixelScale);
        builder.SetOnTop(true);
        //consecutive lines belong to one collider: its entity is looked up once
        Uuid current;
        bool first = true;
        bool highlighted = false;
        for(const DebugLine& line : collision.ColliderLines)
        {
            if(first || !(line.Entity == current))
            {
                current = line.Entity;
                first = false;
                const Entity entity = scene.FindEntity(current);
                highlighted = entity != NullEntity && std::binary_search(selected.begin(), selected.end(), entity);
                builder.SetEntity(entity, false);
            }
            builder.Line(line.From, line.To, highlighted ? MechanismSelectedColor : ColliderColor, ColliderLineWidth);
        }
        //contacts are no entity's: a click on a marker picks what lies under it
        builder.SetEntity(NullEntity);
        for(uint32_t i = 0; i < collision.ContactLines.size(); ++i)
        {
            const DebugLine& line = collision.ContactLines[i];
            const bool normal = line.Kind == DebugLineKind::CONTACT_NORMAL;
            if(normal)
            {
                builder.Arrow(line.From, line.To, ContactNormalColor, ContactLineWidth, 8.0);
                //the normal starts at the contact point
                builder.Disc(line.From, ContactDotPixels, ContactPointColor);
            }
            else
            {
                builder.Line(line.From, line.To, ContactPointColor, ContactLineWidth);
            }
        }
    }

    void buildTrailOverlay(EditorSession& session, const ViewportOverlays& overlays, const RenderView& view, uint32_t width, uint32_t height, uint32_t last, OverlayBatch& batch, double pixelScale)
    {
        const std::shared_ptr<SimRecording>& results = session.GetResults();
        if(!overlays.Trails || results == nullptr || results->GetSampleCount() == 0)
        {
            return;
        }
        ResultsCache& cache = session.GetResultsCache();
        OverlayBuilder builder(batch, view.Projection * view.View, width, height, pixelScale);
        builder.SetOnTop(true);
        const OverlayColor color = {255, 208, 64, 230};
        const uint32_t points = static_cast<uint32_t>(results->GetInfo().Points.size());
        std::vector<Vec3> trail;
        std::vector<uint32_t> gaps;
        for(uint32_t point = 0; point < points; ++point)
        {
            collectTrail(cache, point, last, std::min(overlays.TrailSamples, MaxTrailSamples), trail, gaps);
            //one polyline per stretch between two gaps
            uint32_t begin = 0;
            gaps.push_back(static_cast<uint32_t>(trail.size()));
            for(uint32_t gap : gaps)
            {
                if(gap >= begin + 2)
                {
                    builder.Polyline(std::span<const glm::dvec3>(trail.data() + begin, gap - begin), false, color, 2.0);
                }
                begin = gap;
            }
        }
    }
}
