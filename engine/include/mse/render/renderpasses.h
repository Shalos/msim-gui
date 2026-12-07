#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>
#include <nvrhi/nvrhi.h>

#include "mse/asset/meshdata.h"
#include "mse/render/framegraph.h"
#include "mse/render/shaderlibrary.h"
#include "mse/render/shadowmap.h"
#include "mse/scene/scene.h"

// The passes of the scene renderer's frame, and what the scene renderer prepares for them.
//
//   pre-pass   scene geometry -> "depth" (D32), "normal" (view-space normal, RGBA16_FLOAT)
//   shadows    scene geometry as the shadow-casting lights see it -> the shadow map array (its own texture)
//   ssao       "depth", "normal" -> "aoraw" (visible part and distance, RG32_FLOAT, half the resolution)
//   ssaoblur   "aoraw", "depth" -> "ao" (ambient occlusion, RGBA8_UNORM)
//   sky        the environment where "depth" is far -> "hdr"
//   forward    scene geometry, shaded -> "hdr" (linear radiance, RGBA16_FLOAT), tested against "depth"; reads
//              "ao" if the frame has it, the shadow maps and the environment's maps
//   tonemap    "hdr" -> "ldr" (sRGB-encoded, RGBA8_UNORM)
//   fxaa       "ldr" -> output, anti-aliased (or copied when anti-aliasing is off)
//
// A multisampled frame (SceneRenderSettings::Samples above 1) has four passes more, and "sky" and "forward" are
// disabled in it:
//   prepass_ms  scene geometry -> "depth_ms" (D32, N samples), depth only
//   sky_ms      the environment at the far plane, tested against "depth_ms" -> "hdr_ms" (RGBA16_FLOAT, N samples)
//   forward_ms  as forward, into "hdr_ms" tested against "depth_ms"
//   resolve     "hdr_ms" -> "hdr", the samples of every pixel averaged (before tonemapping)
// The single-sampled pre-pass stays: ambient occlusion, the picking buffer and the overlays need one depth per
// pixel at its centre.
//
// A pass that draws scene geometry (the picking buffer) derives from GeometryPass and draws the SceneFrame's items
// with the shared vertex shader and its own fragment shader; a pass over the whole image derives from
// FullscreenPass.
namespace mse
{
    inline constexpr std::string_view DepthTargetName = "depth";
    inline constexpr std::string_view NormalTargetName = "normal";
    inline constexpr std::string_view AoRawTargetName = "aoraw";
    inline constexpr std::string_view AoTargetName = "ao";
    inline constexpr std::string_view HdrTargetName = "hdr";
    inline constexpr std::string_view LdrTargetName = "ldr";
    inline constexpr std::string_view DepthMsTargetName = "depth_ms";
    inline constexpr std::string_view HdrMsTargetName = "hdr_ms";

    inline constexpr std::string_view PrePassName = "prepass";
    inline constexpr std::string_view ShadowPassName = "shadows";
    inline constexpr std::string_view SsaoPassName = "ssao";
    inline constexpr std::string_view SsaoBlurPassName = "ssaoblur";
    inline constexpr std::string_view SkyPassName = "sky";
    inline constexpr std::string_view ForwardPassName = "forward";
    inline constexpr std::string_view TonemapPassName = "tonemap";
    inline constexpr std::string_view FxaaPassName = "fxaa";
    inline constexpr std::string_view PrePassMsName = "prepass_ms";
    inline constexpr std::string_view SkyMsPassName = "sky_ms";
    inline constexpr std::string_view ForwardMsPassName = "forward_ms";
    inline constexpr std::string_view ResolvePassName = "resolve";

    // Most draw calls of a frame (SceneRenderer::MaxDraws): a draw's index must leave room for the shadow pass's
    // layer bits in the instance index.
    inline constexpr uint32_t SceneFrameMaxDraws = 65536;

    // One draw call of scene geometry.
    struct DrawItem
    {
        nvrhi::IBuffer* VertexBuffer = nullptr;
        nvrhi::IBuffer* IndexBuffer = nullptr;
        uint32_t FirstIndex = 0;
        uint32_t IndexCount = 0;
        uint32_t FirstVertex = 0;
        // The material's textures and samplers (set 1).
        nvrhi::IBindingSet* Material = nullptr;
        // Index of the draw's data (transform, material values, flags, entity) in the frame's draw buffer.
        uint32_t DrawIndex = 0;
        AlphaMode Alpha = AlphaMode::SOLID;
        bool DoubleSided = false;
        // The transform mirrors (negative determinant): front faces are clockwise on screen.
        bool Mirrored = false;
        // Distance of the item's center along the view direction, for sorting.
        float ViewDepth = 0.0f;
        Entity Owner = NullEntity;
        Bounds WorldBounds;
    };

    // What the scene renderer hands the geometry passes of a frame.
    struct SceneFrame
    {
        // Solid and masked items, nearest first.
        std::vector<DrawItem> Opaque;
        // Blended items, farthest first.
        std::vector<DrawItem> Blended;
        // Set 0 of the scene shaders: the frame constants and the draw buffer (engine/shaders/scene.glsl), and
        // what the forward pass reads of the frame: the environment's maps, the shadow maps
        // (engine/shaders/lighting.glsl).
        nvrhi::BindingLayoutHandle FrameLayout;
        nvrhi::BindingSetHandle FrameBindings;
        // Set 1: a material's textures.
        nvrhi::BindingLayoutHandle MaterialLayout;
    };

    // A pass that draws the scene's geometry with scene.vert and one fragment shader. It keeps a pipeline per
    // combination of culling (single or double sided, mirrored or not) and blending.
    class GeometryPass : public RenderPass
    {
        public:
        GeometryPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view fragmentShader, const SceneFrame* frame);

        protected:
        struct PipelineOptions
        {
            bool DepthWrite = true;
            nvrhi::ComparisonFunc DepthFunc = nvrhi::ComparisonFunc::LessOrEqual;
            bool Blend = false;
        };

        // Draws the items into the pass's framebuffer. Returns false (and logs) if a pipeline cannot be created.
        // `extra`: the binding set of the pass's own layout (SetExtraLayout), if it has one.
        bool Draw(FrameGraph& graph, nvrhi::ICommandList* commandList, const std::vector<DrawItem>& items, const PipelineOptions& options, nvrhi::IBindingSet* extra = nullptr);
        const SceneFrame& GetFrame() const;
        // A third binding layout (descriptor set 2) for what only this pass's fragment shader reads. Set in the
        // constructor, before the first Draw.
        void SetExtraLayout(nvrhi::BindingLayoutHandle layout);
        nvrhi::IDevice* GetDevice() const;

        private:
        struct Pipeline
        {
            nvrhi::FramebufferInfo Info;
            PipelineOptions Options;
            bool DoubleSided = false;
            bool Mirrored = false;
            nvrhi::GraphicsPipelineHandle Handle;
        };

        nvrhi::IGraphicsPipeline* GetPipeline(nvrhi::IFramebuffer* framebuffer, const PipelineOptions& options, bool doubleSided, bool mirrored);

        nvrhi::IDevice* mDevice;
        const SceneFrame* mFrame;
        nvrhi::ShaderHandle mVertexShader;
        nvrhi::ShaderHandle mFragmentShader;
        nvrhi::InputLayoutHandle mInputLayout;
        nvrhi::BindingLayoutHandle mExtraLayout;
        // At most 2 * 2 * (option sets a pass uses) entries per framebuffer format.
        std::vector<Pipeline> mPipelines;
    };

    // Depth and view-space normals of the solid and masked geometry; `multisampled`: the depth alone into
    // "depth_ms" (prepass_ms).
    class DepthPrePass : public GeometryPass
    {
        public:
        DepthPrePass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, bool multisampled = false);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;
    };

    // The shadow maps of the frame's lights: the scene's solid and masked geometry drawn into the layers of one
    // depth texture array, as the directional light's cascades and the spot lights see it (ShadowFrame). The pass
    // owns the array; the forward pass reads it through the frame's bindings.
    class ShadowPass : public RenderPass
    {
        public:
        ShadowPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, const ShadowFrame* shadows);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // The array with layers of `mapSize` texels (D32, ShadowLayerCount layers), created or replaced when the
        // size differs. Returns nullptr (and logs) if it cannot be created.
        nvrhi::ITexture* GetShadowMaps(uint32_t mapSize);
        // Layers drawn and draw calls made by the last Execute.
        uint32_t GetDrawnLayers() const;
        uint32_t GetDrawCalls() const;

        private:
        bool DrawLayer(nvrhi::ICommandList* commandList, uint32_t layer, const glm::dmat4* cullMatrix);

        nvrhi::IDevice* mDevice;
        const SceneFrame* mFrame;
        const ShadowFrame* mShadows;
        nvrhi::ShaderHandle mVertexShader;
        nvrhi::ShaderHandle mFragmentShader;
        nvrhi::InputLayoutHandle mInputLayout;
        nvrhi::TextureHandle mMaps;
        std::array<nvrhi::FramebufferHandle, ShadowLayerCount> mFramebuffers;
        nvrhi::GraphicsPipelineHandle mPipeline;
        uint32_t mMapSize = 0;
        uint32_t mDrawnLayers = 0;
        uint32_t mDrawCalls = 0;
    };

    // The shaded scene: solid and masked geometry against the pre-pass depth, then blended geometry back to front.
    // It reads the target "ao" when a pass of the frame wrote it (the frame constants say whether to use it).
    // `multisampled`: into "hdr_ms" against "depth_ms" (forward_ms).
    class ForwardPass : public GeometryPass
    {
        public:
        ForwardPass(nvrhi::IDevice* device, ShaderLibrary& shaders, const SceneFrame* frame, bool multisampled = false);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        private:
        nvrhi::BindingLayoutHandle mOcclusionLayout;
        // Bound in place of "ao" in a frame without ambient occlusion (never read then).
        nvrhi::TextureHandle mNoOcclusion;
        bool mNoOcclusionWritten = false;
        nvrhi::ITexture* mBoundOcclusion = nullptr;
        nvrhi::BindingSetHandle mOcclusionBindings;
    };

    // A pass that draws one triangle over the whole target with fullscreen.vert and a fragment shader that reads
    // its inputs as textures (bindings 0, 1, ... in the order of the inputs, then one sampler if asked for, then
    // `externalTextures` textures that are not targets of the frame) and takes its parameters as push constants.
    class FullscreenPass : public RenderPass
    {
        public:
        FullscreenPass(std::string name, nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view fragmentShader, const std::vector<std::string>& inputs, std::string_view output, uint32_t pushConstantBytes, bool withSampler, uint32_t externalTextures = 0);

        protected:
        // Draws the triangle. `constants` holds the push constants (the size given to the constructor).
        bool Draw(FrameGraph& graph, nvrhi::ICommandList* commandList, const void* constants);
        // The texture of an external binding; every one must be set before Draw.
        void SetExternalTexture(uint32_t index, nvrhi::ITexture* texture);
        // Draws the triangle at the far plane (fullscreenfar.vert), tested "less or equal" against the read-only
        // depth target `depth`: only where nothing nearer was drawn. Set in the constructor.
        void UseFarDepthTest(ShaderLibrary& shaders, std::string_view depth);

        private:
        nvrhi::IDevice* mDevice;
        bool mDepthTest = false;
        nvrhi::ShaderHandle mVertexShader;
        nvrhi::ShaderHandle mFragmentShader;
        nvrhi::BindingLayoutHandle mLayout;
        nvrhi::SamplerHandle mSampler;
        uint32_t mPushConstantBytes;
        // The pipeline for the framebuffer format seen last, and the binding set for the textures seen last.
        nvrhi::FramebufferInfo mPipelineInfo;
        nvrhi::GraphicsPipelineHandle mPipeline;
        std::vector<nvrhi::ITexture*> mBoundTextures;
        nvrhi::BindingSetHandle mBindings;
        std::vector<nvrhi::TextureHandle> mExternalTextures;
    };

    // The target "aoraw" has the output's size divided by this: the occlusion is computed for one pixel of every
    // 2x2 and brought back to full resolution by the blur. A quarter of the samples: on a CPU rasterizer the
    // occlusion at full resolution cost twice the rest of the frame.
    inline constexpr uint32_t SsaoDivisor = 2;

    // Ambient occlusion from the pre-pass: the visible part of the hemisphere above one pixel of every
    // SsaoDivisor x SsaoDivisor, by horizons (engine/shaders/ssao.frag).
    class SsaoPass : public FullscreenPass
    {
        public:
        SsaoPass(nvrhi::IDevice* device, ShaderLibrary& shaders);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // The view's projection, and the world radius within which occluders count.
        glm::mat4 Projection = glm::mat4(1.0f);
        float Radius = 0.5f;
        // Slices per pixel (at most 8) and steps per side of a slice (at most 16).
        uint32_t Slices = 2;
        uint32_t Steps = 4;
        // The part of the radius, at its end, over which an occluder's weight falls to 0.
        float Falloff = 0.4f;
        // Samples are read between pixels; where the four pixels around a sample differ in distance by more than
        // this many pixel widths they are taken for two things, one before the other, and the sample for none
        // (20: a surface seen under less than 3 degrees).
        float SteepestSurface = 20.0f;
    };

    // The occlusion at full resolution: for every pixel the mean of the 4x4 raw samples around it whose distance
    // from the eye is close to the pixel's, and its strength (engine/shaders/ssaoblur.frag).
    class SsaoBlurPass : public FullscreenPass
    {
        public:
        SsaoBlurPass(nvrhi::IDevice* device, ShaderLibrary& shaders);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        glm::mat4 Projection = glm::mat4(1.0f);
        float Radius = 0.5f;
        // The exponent on the visible part: 0 none, 1 as computed, more is darker.
        float Intensity = 1.0f;
        // The difference of distance, as a part of the radius, at which a neighbour no longer counts.
        float DepthFraction = 0.25f;
    };

    // The environment as the background: its cube map where the pre-pass left the depth at its far value.
    // `multisampled`: into "hdr_ms" where "depth_ms" is far (sky_ms, skyms.frag).
    class SkyPass : public FullscreenPass
    {
        public:
        SkyPass(nvrhi::IDevice* device, ShaderLibrary& shaders, bool multisampled = false);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        // What the renderer sets for a frame in which the pass is enabled.
        nvrhi::TextureHandle Environment;
        glm::mat4 View = glm::mat4(1.0f);
        glm::mat4 Projection = glm::mat4(1.0f);
        glm::vec3 ViewDirection = glm::vec3(0.0f, 0.0f, -1.0f);
        bool Orthographic = false;
        // Factor on the environment's radiance, and its rotation about +Y in radians.
        glm::vec3 Factor = glm::vec3(1.0f);
        float Rotation = 0.0f;
    };

    // "hdr_ms" resolved into "hdr": every pixel the mean of its samples (the device's resolve of a float target).
    class ResolvePass : public RenderPass
    {
        public:
        ResolvePass();
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;
    };

    struct TonemapSettings
    {
        // In stops: the radiance is multiplied by 2^Exposure.
        float Exposure = 0.0f;
        Tonemapper Curve = Tonemapper::ACES;
    };

    // Linear radiance to sRGB-encoded display values (mse::tonemapToDisplay is the same computation on the CPU).
    class TonemapPass : public FullscreenPass
    {
        public:
        TonemapPass(nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, std::string_view output);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        TonemapSettings Settings;
    };

    // The last step of the frame: the tonemapped image to the output, with anti-aliasing (FXAA) or, with Smooth
    // off, as it is.
    class FxaaPass : public FullscreenPass
    {
        public:
        FxaaPass(nvrhi::IDevice* device, ShaderLibrary& shaders, std::string_view input, std::string_view output);
        bool Execute(FrameGraph& graph, nvrhi::ICommandList* commandList) override;

        bool Smooth = true;
    };

    // Registers the engine's shaders with a library, once (the scene renderer and the application both call it).
    void addEngineShaders(ShaderLibrary& shaders);
}
