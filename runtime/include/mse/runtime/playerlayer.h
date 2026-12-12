#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mse/app/application.h"
#include "mse/core/layer.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/mechanismshapes.h"
#include "mse/render/orbitcamera.h"
#include "mse/render/renderquality.h"
#include "mse/render/rendertarget.h"
#include "mse/render/scenerenderer.h"
#include "mse/runtime/player.h"

// What the exported program shows: the scene of the player's run drawn into the application's framebuffer - with
// its mechanism (bodies without a mesh, joints, spring-dampers and points of interest as lit shapes, as wires - the
// links of the bodies and the glyphs - or both, with the bodies' axes and the drivers' glyphs: the picture the
// editor's viewport shows of it in that mode) where the pack or the user asks for it -, a small status window over
// it, and the keys and the mouse that steer the run and the camera.
//
// Keys: Space play/pause, R restart, + and - double and halve the speed, H the status window, M the mechanism
// (shapes, wires, both, off, shapes ...),
// C the scene's camera or the free camera, F frame the scene with the free camera, Esc quit. Mouse (free camera):
// left drag turns, right or middle drag moves, the wheel zooms. Scripts see the same input (input.*), these keys
// included.
namespace mse::runtime
{
    // Radians of orbit per pixel of a drag, and the zoom factor of one notch of the wheel: the editor's viewport.
    inline constexpr double OrbitPerPixel = 0.008;
    inline constexpr double ZoomPerNotch = 0.85;

    // The free camera a scene is first looked at with, in a picture of the given width over height: a planar
    // mechanism in its plane and a scene that shows no mesh as the editor's viewport shows them after the file was
    // opened (makeModelCamera: the mechanism is what there is to look at); any other scene from the front right
    // above, framed on the boxes of its meshes (frameCamera).
    OrbitCamera makeStartCamera(const Scene& scene, AssetRegistry& assets, double aspect);

    // Fills `batch` (cleared first) with the mechanism's overlay as the exported program draws it in `mode`: the
    // engine's buildMechanismOverlay without the glyphs of lights and cameras, nothing selected, nothing to pick,
    // with the wires where the mode has them (WIRES, BOTH); nothing for OFF (and AUTO, which the layer resolves).
    // `pixelScale`: the picture's pixels per pixel of the window (the resolution scale), as the editor's viewport.
    void buildPlayerOverlay(const Scene& scene, MechanismMode mode, const RenderView& view, uint32_t width, uint32_t height, OverlayBatch& batch, double pixelScale = 1.0);
    // Fills `draws` (cleared first) with the mechanism's shapes as the exported program draws them in `mode`: every
    // shape, none pickable, where the mode has shapes (MESHES, SHAPES, BOTH). `extent`: computeMechanismExtent of
    // the pack's scene. `meshedElementOpacity`: opacity multiplier for elements on meshed bodies in MESHES mode.
    void buildPlayerShapes(const Scene& scene, MechanismMode mode, double extent, std::vector<GeneratedDraw>& draws, double meshedElementOpacity = DefaultMeshedElementOpacity);

    struct PlayerLayerOptions
    {
        // The status window is shown (H toggles it; a failed run shows it whatever this says).
        bool Hud = true;
        // Interactive bottom playback controls bar (Play/Pause, Step, Restart, Loop, Speed, Timeline Scrubber).
        bool Controls = false;
        // Allows interactive mouse orbit/pan/zoom and F framing in the 3D view.
        bool AllowCameraControl = true;
        // Look through `Camera` from the start, also when the scene has a camera of its own (--camera). Without
        // it the free camera starts where the pack's scene - the document, as the editor shows it after the file
        // was opened - is first looked at from (makeStartCamera); the key F frames the scene as it stands then.
        bool UseCamera = false;
        OrbitCamera Camera;
        // How the mechanism is drawn at start (M steps through the modes): what the pack's description says unless
        // the command line says otherwise. AUTO: shapes if the scene has a body without a mesh, else nothing.
        MechanismMode Mechanism = MechanismMode::AUTO;
        // The graphics quality (mse/render/renderquality.h): the renderer's settings and the resolution scale. The
        // frame cap and vsync are the application's (the caller sets them).
        RenderQuality Quality;
    };

    // Where the status window was drawn in the last frame, in framebuffer pixels; Visible false: it was not drawn.
    struct HudRect
    {
        bool Visible = false;
        float X = 0.0f;
        float Y = 0.0f;
        float Width = 0.0f;
        float Height = 0.0f;
    };

    class PlayerLayer : public Layer
    {
        public:
        // The player must outlive the layer; its run is started by the caller (with the application's input).
        PlayerLayer(Application& application, RuntimePlayer& player, const PlayerLayerOptions& options);
        ~PlayerLayer() override;

        void OnDetach() override;
        void OnUpdate(const FrameTime& frameTime) override;
        void OnImGui() override;
        void OnRender() override;

        // The scene could not be drawn in some frame (the log says why).
        bool HasRenderFailed() const;
        bool IsHudShown() const;
        void SetHud(bool shown);
        const HudRect& GetHudRect() const;
        bool AreControlsShown() const;
        void SetControls(bool shown);
        const HudRect& GetControlsRect() const;
        // The text of the status window's lines in the last frame it was drawn, separated by '\n'.
        const std::string& GetHudText() const;
        // True while the scene is seen through its own camera, false through the free camera.
        bool UsesSceneCamera() const;
        const OrbitCamera& GetCamera() const;
        // True while the mechanism is drawn (its mode is not OFF).
        bool IsMechanismShown() const;
        // How it is drawn now: OFF, SHAPES, WIRES or BOTH (never AUTO).
        MechanismMode GetMechanismMode() const;
        // The overlay of the last frame that was drawn: the mechanism's axes, drivers' glyphs and (with wires) its
        // links and glyphs, or empty while it is not shown.
        const OverlayBatch& GetOverlay() const;
        // The mechanism's shapes of the last frame that was drawn; empty without shapes.
        const std::vector<GeneratedDraw>& GetShapes() const;
        // computeMechanismExtent of the pack's scene: the size of the shapes.
        double GetMechanismExtent() const;
        // Failures of a run that were written into the log (one line per failed run).
        uint32_t GetLoggedFailures() const;
        // nullptr before the first frame was drawn.
        SceneRenderer* GetRenderer();
        const RenderQuality& GetQuality() const;
        // With a resolution scale other than 1: the picture of the scene as the last frame drew it, round(scale *
        // the framebuffer's size), before it was scaled into the framebuffer (by the user interface's pass, bilinear,
        // as the editor shows its viewport). nullptr at scale 1: the scene is drawn into the framebuffer itself.
        nvrhi::ITexture* GetSceneTexture() const;

        private:
        void HandleInput();
        // The free camera where `scene` is first looked at from (makeStartCamera).
        void FrameScene(const Scene& scene);
        // The scaled picture's target for the framebuffer's size (made or resized), or none at scale 1. False if it
        // cannot be made.
        bool EnsureSceneTarget();

        Application& mApplication;
        RuntimePlayer& mPlayer;
        std::unique_ptr<SceneRenderer> mRenderer;
        OrbitCamera mCamera;
        bool mSceneCamera = false;
        MechanismMode mMechanism = MechanismMode::OFF;
        double mExtent = 1.0;
        // One batch and one list of shapes, refilled every frame the mechanism is drawn (bounded by
        // MaxOverlayVertices, and by the scene).
        OverlayBatch mOverlay;
        std::vector<GeneratedDraw> mShapes;
        bool mHud = true;
        bool mControls = false;
        bool mAllowCameraControl = true;
        bool mRenderFailed = false;
        // The run (RuntimePlayer::GetRunCount) whose failure was logged; 0: none.
        uint32_t mLoggedRun = 0;
        uint32_t mLoggedFailures = 0;
        double mFrameSeconds = 0.0;
        HudRect mHudRect;
        HudRect mControlsRect;
        std::string mHudText;
        RenderQuality mQuality;
        std::unique_ptr<RenderTarget> mSceneTarget;
    };
}
