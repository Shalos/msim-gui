#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>
#include <nvrhi/nvrhi.h>

#include "mse/render/framegraph.h"
#include "mse/render/renderpasses.h"
#include "mse/render/shaderlibrary.h"
#include "mse/scene/scene.h"

// What an editor draws with and over a scene, and the passes for it (all disabled unless the scene renderer's
// settings ask for them):
//
//   entityid     scene geometry -> "entityid" (RG32_UINT: the entity + 1, 0 where nothing is; flags), tested
//                against "depth": which entity shows at every pixel
//   debug...     one intermediate result of the frame instead of the picture -> output
//   overlay      an OverlayBatch (lines and shapes as triangles in clip space: grid, axes, glyphs) -> output, one
//                part tested against "depth", one part on top of everything
//   overlayid    the batch's triangles that belong to an entity -> "entityid", so that glyphs are picked like
//                meshes
//   outline      the edge between highlighted and other pixels of "entityid" -> output
namespace mse
{
    inline constexpr std::string_view EntityIdTargetName = "entityid";

    inline constexpr std::string_view EntityIdPassName = "entityid";
    inline constexpr std::string_view DebugNormalPassName = "debugnormal";
    inline constexpr std::string_view DebugOcclusionPassName = "debugocclusion";
    inline constexpr std::string_view DebugCascadePassName = "debugcascades";
    inline constexpr std::string_view DebugIdPassName = "debugids";
    inline constexpr std::string_view OverlayPassName = "overlay";
    inline constexpr std::string_view OverlayIdPassName = "overlayid";
    inline constexpr std::string_view OutlinePassName = "outline";

    // The second value of an "entityid" pixel.
    inline constexpr uint32_t EntityIdHighlighted = 1;

    // What the "entityid" target holds for an entity (0 is "nothing").
    uint32_t encodeEntityId(Entity entity);
    // NullEntity for 0.
    Entity decodeEntityId(uint32_t value);

    // What the viewport shows instead of the finished picture.
    enum class SceneDebugView : uint8_t
    {
        NONE,
        AMBIENT_OCCLUSION,
        NORMALS,
        SHADOW_CASCADES,
        ENTITY_IDS
    };

    // One corner of an overlay triangle: a position in clip space, a color (sRGB-encoded, as the output is), and
    // what a pick finds there.
    struct OverlayVertex
    {
        float Position[4] = {};
        uint8_t Color[4] = {};
        // encodeEntityId of the entity the triangle belongs to; 0: it cannot be picked.
        uint32_t Id = 0;
        // EntityIdHighlighted or 0.
        uint32_t Flags = 0;
    };

    // Most vertices of one batch (a million: 64 MiB with both lists full); what is added beyond is dropped and
    // counted.
    inline constexpr uint32_t MaxOverlayVertices = 1u << 20;

    // The overlay of one frame: triangle lists, three vertices each.
    struct OverlayBatch
    {
        // Hidden where scene geometry is nearer.
        std::vector<OverlayVertex> Tested;
        // Drawn over everything, after Tested.
        std::vector<OverlayVertex> OnTop;
        uint32_t Dropped = 0;

        void Clear();
    };

    using OverlayColor = std::array<uint8_t, 4>;

    // Fills a batch for one view and one picture size: world-space lines, markers and triangles become triangles
    // in clip space. Lines and markers have their size in pixels, whatever their distance: pixels of the screen, of
    // which one is `pixelScale` pixels of the picture (the resolution scale of a picture drawn at another size than
    // it is shown at, so that a glyph keeps its size on screen at every scale; 1: the picture's own pixels, which
    // the sizes are then multiplied by exactly). A line or a ring's stroke is never drawn thinner than one picture
    // pixel (or its width, if that is less): below scale 1 the thin lines would cover no pixel centre at some places,
    // so there they are wider on screen than asked. A line that passes behind the eye is cut at the near plane.
    class OverlayBuilder
    {
        public:
        OverlayBuilder(OverlayBatch& batch, const glm::dmat4& viewProjection, uint32_t width, uint32_t height, double pixelScale = 1.0);

        // What the shapes added from now on belong to (NullEntity: nothing; they cannot be picked), and whether
        // they count as highlighted for the outline.
        void SetEntity(Entity entity, bool highlighted = false);
        // Shapes added from now on go on top of everything, or are tested against the scene's depth.
        void SetOnTop(bool onTop);

        void Line(const glm::dvec3& a, const glm::dvec3& b, const OverlayColor& color, double widthPixels = 1.5);
        // A closed or open chain of lines.
        void Polyline(std::span<const glm::dvec3> points, bool closed, const OverlayColor& color, double widthPixels = 1.5);
        // A filled circle facing the viewer.
        void Disc(const glm::dvec3& center, double radiusPixels, const OverlayColor& color);
        // A circle line facing the viewer.
        void Ring(const glm::dvec3& center, double radiusPixels, const OverlayColor& color, double widthPixels = 1.5);
        // A filled square facing the viewer, standing on a corner if `diamond`.
        void Square(const glm::dvec3& center, double halfSizePixels, const OverlayColor& color, bool diamond = false);
        // A 2D mechanical ground symbol (stem, horizontal bar, four diagonal hatches) facing the viewer, anchored below
        // `center` at a constant screen size (`sizePixels` is half the bar's width).
        void GroundSymbol(const glm::dvec3& center, double sizePixels, const OverlayColor& color, double widthPixels = 1.5);
        // A line with a head at b.
        void Arrow(const glm::dvec3& a, const glm::dvec3& b, const OverlayColor& color, double widthPixels = 1.5, double headPixels = 9.0);
        // A circle in the world: around `center`, in the plane perpendicular to `normal`.
        void Circle(const glm::dvec3& center, const glm::dvec3& normal, double radius, const OverlayColor& color, double widthPixels = 1.5, uint32_t segments = 48);
        // A coil from a to b (a spring): `turns` windings of the given world radius.
        void Coil(const glm::dvec3& a, const glm::dvec3& b, double radius, uint32_t turns, const OverlayColor& color, double widthPixels = 1.5);
        // A filled triangle in the world.
        void Triangle(const glm::dvec3& a, const glm::dvec3& b, const glm::dvec3& c, const OverlayColor& color);

        // World length of one pixel of the screen at a point (pixelScale pixels of the picture; for shapes that should
        // have a size on screen); 0 behind the eye.
        double GetPixelSize(const glm::dvec3& at) const;

        private:
        bool Project(const glm::dvec3& world, glm::dvec4& clip) const;
        // A quad around a line between two points in clip space (both in front of the eye).
        void ClipLine(const glm::dvec4& a, const glm::dvec4& b, const OverlayColor& color, double widthPixels);
        // A triangle with corners at pixel offsets from a center in clip space.
        void Corner(const glm::dvec4& center, double dxPixels, double dyPixels, const OverlayColor& color);
        void Push(const glm::dvec4& clip, const OverlayColor& color);
        bool HasRoom(uint32_t vertices);

        OverlayBatch& mBatch;
        glm::dmat4 mViewProjection;
        double mWidth;
        double mHeight;
        double mPixelScale;  // picture pixels per pixel of the sizes given
        uint32_t mId = 0;
        uint32_t mFlags = 0;
        bool mOnTop = false;
    };

    // Which entity shows at every pixel: the scene's geometry into "entityid".
    class EntityIdPass : public GeometryPass
    {
        public:
        EntityIdPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;
    };

    // Shows a floating-point target of the frame instead of the picture.
    class DebugViewPass : public FullscreenPass
    {
        public:
        enum class Mode : uint32_t
        {
            // the view-space normal as a color: n * 0.5 + 0.5
            NORMALS = 0,
            // the red channel as grey
            OCCLUSION = 1,
            // the cascade a pixel's distance falls into, as one of four colors; grey beyond the last
            CASCADES = 2
        };

        DebugViewPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, Mode mode);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // CASCADES: the view's projection and the distances along the view direction at which the cascades end.
        glm::mat4 Projection = glm::mat4(1.0f);
        glm::vec4 Splits = glm::vec4(0.0f);
        uint32_t CascadeCount = 0;
        bool Orthographic = false;

        private:
        Mode mMode;
    };

    // Shows "entityid" as colors: one per entity, black where nothing is.
    class DebugIdPass : public FullscreenPass
    {
        public:
        DebugIdPass(nvrhi::IDevice* device, ShaderLibrary& shaders);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;
    };

    // Draws an OverlayBatch into the output (color) or into "entityid" (what a pick finds). The two passes share
    // one vertex buffer, which the color pass fills; it runs first.
    class OverlayPass : public RenderPass
    {
        public:
        // `ids` false: the color pass (name "overlay"); true: the pass into "entityid" (name "overlayid"), which
        // draws the buffer of `source`.
        OverlayPass(nvrhi::IDevice* device, ShaderLibrary& shaders, bool ids, OverlayPass* source);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // The batch of the frame; nullptr or empty: nothing is drawn. Must stay valid until the frame was drawn.
        void SetBatch(const OverlayBatch* batch);

        private:
        bool Upload(nvrhi::ICommandList* commandList);
        nvrhi::IGraphicsPipeline* GetPipeline(nvrhi::IFramebuffer* framebuffer, bool depthTest);

        nvrhi::IDevice* mDevice;
        bool mIds;
        OverlayPass* mSource;
        const OverlayBatch* mBatch = nullptr;
        nvrhi::ShaderHandle mVertexShader;
        nvrhi::ShaderHandle mFragmentShader;
        nvrhi::InputLayoutHandle mInputLayout;
        nvrhi::BufferHandle mBuffer;
        // Vertices the buffer has room for; it grows by doubling up to 2 * MaxOverlayVertices.
        uint32_t mCapacity = 0;
        // What the buffer holds for this frame.
        uint32_t mTestedCount = 0;
        uint32_t mOnTopCount = 0;
        nvrhi::FramebufferInfo mPipelineInfo;
        nvrhi::GraphicsPipelineHandle mTestedPipeline;
        nvrhi::GraphicsPipelineHandle mOnTopPipeline;
    };

    // The outline of what is highlighted: a line of the given color where highlighted pixels of "entityid" meet
    // others.
    class OutlinePass : public FullscreenPass
    {
        public:
        OutlinePass(nvrhi::IDevice* device, ShaderLibrary& shaders);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // sRGB-encoded, as the output is.
        glm::vec4 Color = glm::vec4(1.0f, 0.62f, 0.12f, 1.0f);
        // Half width of the line in pixels (1 to 3).
        int32_t Radius = 2;
    };
}
