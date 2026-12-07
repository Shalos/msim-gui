#include "playerlayer.h"

#include <algorithm>
#include <cmath>
#include <format>

#include <imgui.h>

#include "mse/app/theme.h"
#include "mse/core/log.h"
#include "mse/render/imguirenderer.h"

namespace mse::runtime
{
    namespace
    {
        // The scaled picture's bounds (as the editor's viewport has them).
        constexpr uint32_t MinPictureSize = 16;
        constexpr uint32_t MaxPictureSize = 8192;
        // Where the status window stands, from the top left corner of the picture (pixels), and how wide a
        // failure line may be before it wraps.
        constexpr float HudMargin = 10.0f;
        constexpr float HudWrapWidth = 520.0f;

        bool hasAnyBody(const Scene& scene)
        {
            return !scene.GetRegistry().view<const BodyComponent>().empty();
        }
    }

    OrbitCamera makeStartCamera(const Scene& scene, AssetRegistry& assets, double aspect)
    {
        const Bounds bounds = computeSceneBounds(scene, assets);
        if(hasAnyBody(scene) || !bounds.Valid)
        {
            return makeModelCamera(scene, assets);
        }
        OrbitCamera camera;
        frameCamera(camera, bounds, aspect);
        return camera;
    }

    void buildPlayerOverlay(const Scene& scene, MechanismMode mode, const RenderView& view, uint32_t width, uint32_t height, OverlayBatch& batch, double pixelScale)
    {
        batch.Clear();
        if(mode == MechanismMode::OFF || mode == MechanismMode::AUTO)
        {
            return;
        }
        MechanismOverlayOptions options;
        options.SceneGlyphs = false;
        options.Pickable = false;
        options.Wires = drawsMechanismWires(mode);
        options.IgnoreMeshes = suppressesBodyMeshes(mode);
        options.PixelScale = pixelScale;
        buildMechanismOverlay(scene, options, view, width, height, {}, batch);
    }

    void buildPlayerShapes(const Scene& scene, MechanismMode mode, double extent, std::vector<GeneratedDraw>& draws, double meshedElementOpacity)
    {
        draws.clear();
        if(!drawsMechanismShapes(mode))
        {
            return;
        }
        MechanismShapeOptions options;
        options.Extent = extent;
        options.Pickable = false;
        options.IgnoreMeshes = suppressesBodyMeshes(mode);
        options.MeshedElementOpacity = meshedElementOpacity;
        buildMechanismShapes(scene, options, draws);
    }

    PlayerLayer::PlayerLayer(Application& application, RuntimePlayer& player, const PlayerLayerOptions& options)
        : Layer("player"), mApplication(application), mPlayer(player), mCamera(options.Camera), mHud(options.Hud), mQuality(options.Quality)
    {
        mMechanism = resolveMechanismMode(options.Mechanism, mPlayer.GetPackScene());
        mExtent = computeMechanismExtent(mPlayer.GetPackScene());
        mSceneCamera = !options.UseCamera && findViewCamera(mPlayer.GetScene()) != NullEntity;
        if(!options.UseCamera)
        {
            // the document, not the run's copy of it: the view is the one the editor opens the file with, to the
            // last bit (a run may store a pose it was given in another rounding)
            FrameScene(mPlayer.GetPackScene());
        }
    }

    PlayerLayer::~PlayerLayer() = default;

    void PlayerLayer::OnDetach()
    {
        // The last frame may still use the renderer's resources.
        mApplication.GetDeviceManager().WaitIdle();
        mRenderer.reset();
        mSceneTarget.reset();
    }

    bool PlayerLayer::EnsureSceneTarget()
    {
        if(mQuality.ResolutionScale == 1.0)
        {
            mSceneTarget.reset();
            return true;
        }
        const uint32_t width = std::clamp(static_cast<uint32_t>(std::lround(mQuality.ResolutionScale * static_cast<double>(mApplication.GetWidth()))), MinPictureSize, MaxPictureSize);
        const uint32_t height = std::clamp(static_cast<uint32_t>(std::lround(mQuality.ResolutionScale * static_cast<double>(mApplication.GetHeight()))), MinPictureSize, MaxPictureSize);
        if(mSceneTarget != nullptr && mSceneTarget->GetWidth() == width && mSceneTarget->GetHeight() == height)
        {
            return true;
        }
        // the frame before may still draw into the old one
        mApplication.GetDeviceManager().WaitIdle();
        RenderTargetDesc desc;
        desc.Width = width;
        desc.Height = height;
        desc.DebugName = "scaled scene";
        mSceneTarget = RenderTarget::Create(mApplication.GetDevice(), desc);
        if(mSceneTarget == nullptr)
        {
            logError("runtime", "the scene's picture of {}x{} cannot be created", width, height);
            return false;
        }
        return true;
    }

    void PlayerLayer::FrameScene(const Scene& scene)
    {
        const double aspect = static_cast<double>(mApplication.GetWidth()) / static_cast<double>(mApplication.GetHeight());
        mCamera = makeStartCamera(scene, mPlayer.GetAssets(), aspect);
    }

    void PlayerLayer::HandleInput()
    {
        const Input& input = mApplication.GetInput();
        if(input.WasKeyPressed(KeyCode::ESCAPE))
        {
            mApplication.RequestClose();
        }
        if(input.WasKeyPressed(KeyCode::SPACE))
        {
            mPlayer.TogglePause();
        }
        if(input.WasKeyPressed(KeyCode::R))
        {
            mPlayer.Restart();
        }
        if(input.WasKeyPressed(KeyCode::EQUAL) || input.WasKeyPressed(KeyCode::KP_ADD))
        {
            mPlayer.SetSpeed(mPlayer.GetSpeed() * 2.0);
        }
        if(input.WasKeyPressed(KeyCode::MINUS) || input.WasKeyPressed(KeyCode::KP_SUBTRACT))
        {
            mPlayer.SetSpeed(mPlayer.GetSpeed() * 0.5);
        }
        if(input.WasKeyPressed(KeyCode::H))
        {
            mHud = !mHud;
        }
        if(input.WasKeyPressed(KeyCode::M))
        {
            mMechanism = getNextMechanismMode(mMechanism);
        }
        if(input.WasKeyPressed(KeyCode::C))
        {
            // a scene without a camera has only the free one
            mSceneCamera = !mSceneCamera && findViewCamera(mPlayer.GetScene()) != NullEntity;
        }
        if(input.WasKeyPressed(KeyCode::F))
        {
            FrameScene(mPlayer.GetScene());
            mSceneCamera = false;
        }
        if(mSceneCamera)
        {
            return;
        }
        const double dx = static_cast<double>(input.GetMouseDeltaX());
        const double dy = static_cast<double>(input.GetMouseDeltaY());
        if(input.IsMouseButtonDown(MouseButton::LEFT))
        {
            orbitCamera(mCamera, -OrbitPerPixel * dx, OrbitPerPixel * dy);
        }
        else if(input.IsMouseButtonDown(MouseButton::RIGHT) || input.IsMouseButtonDown(MouseButton::MIDDLE))
        {
            //the point under the pointer follows it
            const double worldPerPixel = getOrbitViewHeight(mCamera) / static_cast<double>(mApplication.GetHeight());
            panCamera(mCamera, -worldPerPixel * dx, worldPerPixel * dy);
        }
        const double scroll = static_cast<double>(input.GetScrollY());
        if(scroll != 0.0)
        {
            zoomCamera(mCamera, std::pow(ZoomPerNotch, scroll));
        }
    }

    void PlayerLayer::OnUpdate(const FrameTime& frameTime)
    {
        mFrameSeconds = frameTime.DeltaSeconds;
        if(!mRenderFailed && !EnsureSceneTarget())
        {
            mRenderFailed = true;
        }
        HandleInput();
        mPlayer.Advance(frameTime.DeltaSeconds);
        // A run that failed - at its start, in a step or in a frame - is reported once.
        if(mPlayer.GetState() == SimState::FAILED && mLoggedRun != mPlayer.GetRunCount())
        {
            mLoggedRun = mPlayer.GetRunCount();
            ++mLoggedFailures;
            logError("runtime", "{}", mPlayer.GetFailure());
        }
    }

    void PlayerLayer::OnImGui()
    {
        // the scaled picture, drawn by OnRender before the user interface, shown over the whole framebuffer (behind
        // every window, bilinear: as the editor shows its viewport's picture)
        if(mSceneTarget != nullptr && !mRenderFailed)
        {
            ImGui::GetBackgroundDrawList()->AddImage(ImTextureRef(static_cast<ImTextureID>(ImGuiRenderer::ToTextureId(mSceneTarget->GetColorTexture()))), ImVec2(0.0f, 0.0f), ImVec2(static_cast<float>(mApplication.GetWidth()), static_cast<float>(mApplication.GetHeight())));
        }
        const bool failed = mPlayer.GetState() == SimState::FAILED;
        mHudRect = HudRect();
        if(!mHud && !failed)
        {
            return;
        }
        ImGui::SetNextWindowPos(ImVec2(HudMargin, HudMargin), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.6f);
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
        if(ImGui::Begin("##hud", nullptr, flags))
        {
            mHudText = mPlayer.GetInfo().Name;
            mHudText += std::format("\n{}", getSimStateName(mPlayer.GetState()));
            mHudText += std::format("\ntime {:.3f} / {:.3f} s", mPlayer.GetTime(), mPlayer.GetEndTime());
            mHudText += std::format("\nstep {} / {}", mPlayer.GetStepCount(), mPlayer.GetTotalSteps());
            mHudText += std::format("\nspeed x{:g}", mPlayer.GetSpeed());
            mHudText += std::format("\nframe {:.1f} ms", mFrameSeconds * 1000.0);
            ImGui::TextUnformatted(mHudText.c_str());
            if(failed)
            {
                mHudText += "\n" + mPlayer.GetFailure();
                ImGui::PushTextWrapPos(HudWrapWidth);
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().StatusError);
                ImGui::TextUnformatted(mPlayer.GetFailure().c_str());
                ImGui::PopStyleColor();
                ImGui::PopTextWrapPos();
            }
            const ImVec2 position = ImGui::GetWindowPos();
            const ImVec2 size = ImGui::GetWindowSize();
            mHudRect.Visible = true;
            mHudRect.X = position.x;
            mHudRect.Y = position.y;
            mHudRect.Width = size.x;
            mHudRect.Height = size.y;
        }
        ImGui::End();
    }

    void PlayerLayer::OnRender()
    {
        if(mRenderFailed)
        {
            return;
        }
        if(mRenderer == nullptr)
        {
            mRenderer = SceneRenderer::Create(mApplication.GetDevice(), mApplication.GetShaderLibrary(), mPlayer.GetAssets());
            if(mRenderer == nullptr)
            {
                mRenderFailed = true;
                logError("runtime", "the scene cannot be drawn: the renderer could not be created");
                return;
            }
            // As the editor's viewport draws a scene: a model without lights is still shown with shape. Of what
            // an editor adds to the frame only the mechanism's overlay is drawn: no picking buffer, no outline.
            mRenderer->GetSettings().HeadlightWithoutLights = true;
        }
        applyQuality(mQuality, mRenderer->GetSettings(), mApplication.GetDeviceManager().GetSampleCounts());
        mRenderer->GetSettings().SuppressBodyMeshes = suppressesBodyMeshes(mMechanism);
        // the scaled picture's target, or the framebuffer itself
        nvrhi::IFramebuffer* framebuffer = mSceneTarget != nullptr ? mSceneTarget->GetFramebuffer() : mApplication.GetFramebuffer();
        const uint32_t width = mSceneTarget != nullptr ? mSceneTarget->GetWidth() : mApplication.GetWidth();
        const uint32_t height = mSceneTarget != nullptr ? mSceneTarget->GetHeight() : mApplication.GetHeight();
        const Scene& scene = mPlayer.GetScene();
        // the framebuffer's shape: the picture is shown at its size
        const double aspect = static_cast<double>(mApplication.GetWidth()) / static_cast<double>(mApplication.GetHeight());
        const Entity camera = mSceneCamera ? findViewCamera(scene) : NullEntity;
        // a script may have destroyed the scene's camera: the free camera takes over for the frame
        const RenderView view = camera != NullEntity ? makeCameraView(scene.GetWorldMatrix(camera), *scene.TryGet<CameraComponent>(camera), aspect) : makeOrbitView(mCamera, aspect);
        buildPlayerOverlay(scene, mMechanism, view, width, height, mOverlay, static_cast<double>(height) / static_cast<double>(mApplication.GetHeight()));
        buildPlayerShapes(scene, mMechanism, mExtent, mShapes);
        mRenderer->SetOverlay(mMechanism != MechanismMode::OFF ? &mOverlay : nullptr);
        mRenderer->SetGeneratedDraws(mShapes);
        const bool drawn = mRenderer->Render(mApplication.GetCommandList(), scene, view, framebuffer);
        mRenderer->SetOverlay(nullptr);
        mRenderer->SetGeneratedDraws({});
        if(!drawn)
        {
            mRenderFailed = true;
            logError("runtime", "the scene could not be drawn");
        }
    }

    bool PlayerLayer::HasRenderFailed() const
    {
        return mRenderFailed;
    }

    bool PlayerLayer::IsHudShown() const
    {
        return mHud;
    }

    void PlayerLayer::SetHud(bool shown)
    {
        mHud = shown;
    }

    const HudRect& PlayerLayer::GetHudRect() const
    {
        return mHudRect;
    }

    const std::string& PlayerLayer::GetHudText() const
    {
        return mHudText;
    }

    bool PlayerLayer::UsesSceneCamera() const
    {
        return mSceneCamera;
    }

    const OrbitCamera& PlayerLayer::GetCamera() const
    {
        return mCamera;
    }

    bool PlayerLayer::IsMechanismShown() const
    {
        return mMechanism != MechanismMode::OFF;
    }

    MechanismMode PlayerLayer::GetMechanismMode() const
    {
        return mMechanism;
    }

    const OverlayBatch& PlayerLayer::GetOverlay() const
    {
        return mOverlay;
    }

    const std::vector<GeneratedDraw>& PlayerLayer::GetShapes() const
    {
        return mShapes;
    }

    double PlayerLayer::GetMechanismExtent() const
    {
        return mExtent;
    }

    uint32_t PlayerLayer::GetLoggedFailures() const
    {
        return mLoggedFailures;
    }

    SceneRenderer* PlayerLayer::GetRenderer()
    {
        return mRenderer.get();
    }

    const RenderQuality& PlayerLayer::GetQuality() const
    {
        return mQuality;
    }

    nvrhi::ITexture* PlayerLayer::GetSceneTexture() const
    {
        return mSceneTarget != nullptr ? mSceneTarget->GetColorTexture() : nullptr;
    }
}
