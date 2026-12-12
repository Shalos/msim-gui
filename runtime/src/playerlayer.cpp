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
        constexpr float ControlsBottomMargin = 12.0f;
        constexpr double SpeedPresets[] = {0.25, 0.5, 1.0, 2.0, 4.0};

        bool hasAnyBody(const Scene& scene)
        {
            return !scene.GetRegistry().view<const BodyComponent>().empty();
        }

        enum class ControlGlyph : uint8_t
        {
            PLAY,
            PAUSE,
            STEP,
            RESTART,
            LOOP,
            INFINITE_PLAY,
            RECORD
        };

        bool iconButton(const char* id, ControlGlyph glyph, float size, bool active, const char* tooltip, bool useRecordRed = false)
        {
            const ThemeColors& theme = getThemeColors();
            const bool accentBg = active && !useRecordRed;
            if(accentBg)
            {
                ImGui::PushStyleColor(ImGuiCol_Button, theme.Accent);
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, theme.AccentHover);
                ImGui::PushStyleColor(ImGuiCol_ButtonActive, theme.AccentPressed);
            }
            const bool clicked = ImGui::Button(id, ImVec2(size, size));
            const ImVec2 pMin = ImGui::GetItemRectMin();
            const ImVec2 pMax = ImGui::GetItemRectMax();
            const ImVec2 c((pMin.x + pMax.x) * 0.5f, (pMin.y + pMax.y) * 0.5f);
            const float r = size * 0.26f;
            const ImU32 fg = accentBg ? theme.TextOnAccent : theme.TextPrimary;
            ImDrawList* dl = ImGui::GetWindowDrawList();
            switch(glyph)
            {
            case ControlGlyph::PLAY:
                dl->AddTriangleFilled(ImVec2(c.x - r * 0.65f, c.y - r), ImVec2(c.x - r * 0.65f, c.y + r), ImVec2(c.x + r * 0.95f, c.y), fg);
                break;
            case ControlGlyph::PAUSE:
            {
                const float bw = std::max(2.0f, r * 0.45f);
                const float gap = r * 0.35f;
                dl->AddRectFilled(ImVec2(c.x - gap - bw, c.y - r), ImVec2(c.x - gap, c.y + r), fg, 1.0f);
                dl->AddRectFilled(ImVec2(c.x + gap, c.y - r), ImVec2(c.x + gap + bw, c.y + r), fg, 1.0f);
                break;
            }
            case ControlGlyph::STEP:
            {
                dl->AddTriangleFilled(ImVec2(c.x - r * 0.95f, c.y - r * 0.85f), ImVec2(c.x - r * 0.95f, c.y + r * 0.85f), ImVec2(c.x + r * 0.35f, c.y), fg);
                const float bw = std::max(2.0f, r * 0.36f);
                dl->AddRectFilled(ImVec2(c.x + r * 0.55f, c.y - r * 0.85f), ImVec2(c.x + r * 0.55f + bw, c.y + r * 0.85f), fg, 1.0f);
                break;
            }
            case ControlGlyph::RESTART:
            {
                const float bw = std::max(2.0f, r * 0.36f);
                dl->AddRectFilled(ImVec2(c.x - r * 0.9f, c.y - r * 0.85f), ImVec2(c.x - r * 0.9f + bw, c.y + r * 0.85f), fg, 1.0f);
                dl->AddTriangleFilled(ImVec2(c.x + r * 0.9f, c.y - r * 0.85f), ImVec2(c.x + r * 0.9f, c.y + r * 0.85f), ImVec2(c.x - r * 0.35f, c.y), fg);
                break;
            }
            case ControlGlyph::LOOP:
            {
                const float thickness = std::max(1.5f, size * 0.065f);
                dl->PathArcTo(c, r * 0.92f, 0.35f, 5.55f, 16);
                dl->PathStroke(fg, thickness, ImDrawFlags_None);
                const ImVec2 tip(c.x + r * 0.92f * std::cos(5.55f), c.y + r * 0.92f * std::sin(5.55f));
                dl->AddTriangleFilled(ImVec2(tip.x + r * 0.25f, tip.y + r * 0.25f), ImVec2(tip.x - r * 0.55f, tip.y - r * 0.05f), ImVec2(tip.x + r * 0.05f, tip.y - r * 0.55f), fg);
                break;
            }
            case ControlGlyph::INFINITE_PLAY:
            {
                const float thickness = std::max(1.5f, size * 0.065f);
                const float a = r * 1.15f;
                constexpr int Segments = 24;
                constexpr float TwoPi = 6.283185307179586f;
                for(int i = 0; i < Segments; ++i)
                {
                    const float u = TwoPi * static_cast<float>(i) / static_cast<float>(Segments);
                    const float su = std::sin(u);
                    const float cu = std::cos(u);
                    const float denom = 1.0f + su * su;
                    dl->PathLineTo(ImVec2(c.x + (a * cu) / denom, c.y + (a * su * cu * 1.15f) / denom));
                }
                dl->PathStroke(fg, thickness, ImDrawFlags_Closed);
                break;
            }
            case ControlGlyph::RECORD:
            {
                const float dotR = r * 0.82f;
                if(active)
                {
                    dl->AddCircleFilled(c, dotR, theme.StatusError, 20);
                }
                else
                {
                    const float thickness = std::max(1.5f, size * 0.065f);
                    dl->AddCircle(c, dotR, theme.TextSecondary, 20, thickness);
                }
                break;
            }
            }
            if(accentBg)
            {
                ImGui::PopStyleColor(3);
            }
            if(tooltip != nullptr && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("%s", tooltip);
            }
            return clicked;
        }

        const char* shortMechanismLabel(MechanismMode mode)
        {
            switch(mode)
            {
            case MechanismMode::MESHES:
                return "Mesh";
            case MechanismMode::SHAPES:
                return "Shape";
            case MechanismMode::WIRES:
                return "Wire";
            case MechanismMode::BOTH:
                return "Both";
            case MechanismMode::OFF:
                return "Off";
            case MechanismMode::AUTO:
                return "Auto";
            }
            return "Auto";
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
        : Layer("player"), mApplication(application), mPlayer(player), mCamera(options.Camera), mHud(options.Hud), mControls(options.Controls), mAllowCameraControl(options.AllowCameraControl), mQuality(options.Quality)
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
        if(mAllowCameraControl && input.WasKeyPressed(KeyCode::F))
        {
            FrameScene(mPlayer.GetScene());
            mSceneCamera = false;
        }
        if(mSceneCamera || !mAllowCameraControl || ImGui::GetIO().WantCaptureMouse)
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
        mControlsRect = HudRect();
        if(mHud || failed)
        {
            ImGui::SetNextWindowPos(ImVec2(HudMargin, HudMargin), ImGuiCond_Always);
            ImGui::SetNextWindowBgAlpha(0.6f);
            const ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoMove;
            if(ImGui::Begin("##hud", nullptr, flags))
            {
                mHudText = mPlayer.GetInfo().Name;
                mHudText += std::format("\n{}", mPlayer.IsScrubbing() ? "scrub" : getSimStateName(mPlayer.GetState()));
                if(mPlayer.IsInfinite())
                {
                    mHudText += std::format("\ntime {:.3f} s (inf)", mPlayer.GetDisplayTime());
                    mHudText += std::format("\nstep {}", mPlayer.GetDisplayStep());
                }
                else
                {
                    mHudText += std::format("\ntime {:.3f} / {:.3f} s", mPlayer.GetDisplayTime(), mPlayer.GetEndTime());
                    mHudText += std::format("\nstep {} / {}", mPlayer.GetDisplayStep(), mPlayer.GetTotalSteps());
                }
                mHudText += std::format("\nspeed x{:g}", mPlayer.GetSpeed());
                mHudText += std::format("\nframe {:.1f} ms", mFrameSeconds * 1000.0);
                if(!mPlayer.IsRecording())
                {
                    mHudText += mPlayer.IsRecordingFull() ? "\nrecording: full" : "\nrecording: off";
                }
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

        if(!mControls)
        {
            return;
        }
        const float scale = std::max(1.0f, mApplication.GetContentScale());
        const float fbWidth = static_cast<float>(mApplication.GetWidth());
        const float fbHeight = static_cast<float>(mApplication.GetHeight());
        const float maxBarW = std::max(320.0f, fbWidth - 24.0f);
        const float barW = std::clamp(680.0f * scale, std::min(400.0f, maxBarW), maxBarW);
        ImGui::SetNextWindowPos(ImVec2(fbWidth * 0.5f, fbHeight - ControlsBottomMargin * scale), ImGuiCond_Always, ImVec2(0.5f, 1.0f));
        ImGui::SetNextWindowSize(ImVec2(barW, 0.0f), ImGuiCond_Always);
        ImGui::SetNextWindowBgAlpha(0.86f);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, 8.0f * scale);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(10.0f * scale, 7.0f * scale));
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(6.0f * scale, 4.0f * scale));
        const ImGuiWindowFlags ctlFlags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing;
        if(ImGui::Begin("##controls", nullptr, ctlFlags))
        {
            const float btnSize = 24.0f * scale;
            const SimState state = mPlayer.GetState();
            const bool running = state == SimState::RUNNING && !mPlayer.IsScrubbing();
            if(iconButton("##ctl_play", running ? ControlGlyph::PAUSE : ControlGlyph::PLAY, btnSize, running, running ? "Pause (Space)" : "Play (Space)"))
            {
                if(running)
                {
                    mPlayer.Pause();
                }
                else
                {
                    mPlayer.Play();
                }
            }
            ImGui::SameLine();
            if(iconButton("##ctl_step", ControlGlyph::STEP, btnSize, false, "Step forward one step"))
            {
                if(state == SimState::RUNNING)
                {
                    mPlayer.Pause();
                }
                mPlayer.Step(1);
            }
            ImGui::SameLine();
            if(iconButton("##ctl_restart", ControlGlyph::RESTART, btnSize, false, "Restart simulation (R)"))
            {
                mPlayer.Restart();
            }
            ImGui::SameLine();
            const bool isInfinite = mPlayer.IsInfinite();
            ImGui::BeginDisabled(isInfinite);
            if(iconButton("##ctl_loop", ControlGlyph::LOOP, btnSize, !isInfinite && mPlayer.IsLoop(), isInfinite ? "Loop disabled while Infinite play is active" : "Toggle automatic looping"))
            {
                mPlayer.SetLoop(!mPlayer.IsLoop());
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if(iconButton("##ctl_inf", ControlGlyph::INFINITE_PLAY, btnSize, isInfinite, isInfinite ? "Infinite play on - click to stop at end_time" : "Toggle infinite play (run continuously past end_time)"))
            {
                mPlayer.SetInfinite(!isInfinite);
            }
            ImGui::SameLine();
            const bool isRec = mPlayer.IsRecording();
            const char* recTip = isRec ? "Recording on - click to pause recording" : (mPlayer.IsRecordingFull() ? "Recording full - click to retry" : "Recording off - click to record");
            if(iconButton("##ctl_rec", ControlGlyph::RECORD, btnSize, isRec, recTip, true))
            {
                mPlayer.SetRecording(!isRec);
            }
            ImGui::SameLine();

            // Speed cycle button
            const double curSpeed = mPlayer.GetSpeed();
            const std::string speedLabel = std::format("{:g}x##ctl_speed", curSpeed);
            if(ImGui::Button(speedLabel.c_str(), ImVec2(44.0f * scale, btnSize)))
            {
                double nextSpeed = SpeedPresets[0];
                for(const double preset : SpeedPresets)
                {
                    if(preset > curSpeed + 1e-6)
                    {
                        nextSpeed = preset;
                        break;
                    }
                }
                mPlayer.SetSpeed(nextSpeed);
            }
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("Playback speed (click to cycle 0.25x .. 4x; +/- keys)");
            }
            ImGui::SameLine();

            // Right-side utility buttons width calculation so scrubber fills remaining bar cleanly
            const float mechW = 48.0f * scale;
            const float camW = mAllowCameraControl ? (42.0f * scale + 6.0f * scale) : 0.0f;
            const std::string timeText = mPlayer.IsInfinite()
                                             ? std::format("{:.2f}s (inf)", mPlayer.GetDisplayTime())
                                             : std::format("{:.2f}/{:.2f}s", mPlayer.GetDisplayTime(), mPlayer.GetEndTime());
            const float timeW = ImGui::CalcTextSize(timeText.c_str()).x + 8.0f * scale;
            const float avail = ImGui::GetContentRegionAvail().x;
            const float sliderW = std::max(60.0f * scale, avail - timeW - mechW - camW - 14.0f * scale);

            const std::shared_ptr<SimRecording> rec = mPlayer.GetRecording();
            const uint32_t sampleCount = rec != nullptr ? rec->GetSampleCount() : 0u;
            const int maxSample = sampleCount > 0u ? static_cast<int>(sampleCount - 1u) : 0;
            int currentSample = mPlayer.IsScrubbing() ? static_cast<int>(mPlayer.GetScrubSample()) : maxSample;
            ImGui::SetNextItemWidth(sliderW);
            ImGui::BeginDisabled(maxSample <= 0);
            if(ImGui::SliderInt("##ctl_scrub", &currentSample, 0, std::max(1, maxSample), ""))
            {
                mPlayer.SeekSample(static_cast<uint64_t>(std::max(0, currentSample)));
            }
            ImGui::EndDisabled();
            ImGui::SameLine();

            const ThemeColors& theme = getThemeColors();
            const ImU32 timeColor = failed ? theme.StatusError : (mPlayer.IsScrubbing() ? theme.TextAccent : theme.TextSecondary);
            ImGui::PushStyleColor(ImGuiCol_Text, timeColor);
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(timeText.c_str());
            ImGui::PopStyleColor();
            ImGui::SameLine();

            const std::string mechLabel = std::string(shortMechanismLabel(mMechanism)) + "##ctl_mech";
            if(ImGui::Button(mechLabel.c_str(), ImVec2(mechW, btnSize)))
            {
                mMechanism = getNextMechanismMode(mMechanism);
            }
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("Cycle mechanism display mode (M)");
            }
            if(mAllowCameraControl)
            {
                ImGui::SameLine();
                if(ImGui::Button("Fit##ctl_cam", ImVec2(42.0f * scale, btnSize)))
                {
                    FrameScene(mPlayer.GetScene());
                    mSceneCamera = false;
                }
                if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("Reset & frame camera (F)");
                }
            }

            const ImVec2 pos = ImGui::GetWindowPos();
            const ImVec2 sz = ImGui::GetWindowSize();
            mControlsRect.Visible = true;
            mControlsRect.X = pos.x;
            mControlsRect.Y = pos.y;
            mControlsRect.Width = sz.x;
            mControlsRect.Height = sz.y;
        }
        ImGui::End();
        ImGui::PopStyleVar(3);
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

    bool PlayerLayer::AreControlsShown() const
    {
        return mControls;
    }

    void PlayerLayer::SetControls(bool shown)
    {
        mControls = shown;
    }

    const HudRect& PlayerLayer::GetControlsRect() const
    {
        return mControlsRect;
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
