#include "panels.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <numbers>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/gtc/quaternion.hpp>
#include <imgui_internal.h>

#include "ui/icons.h"
#include "ui/layout.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"
#include "mse/core/json.h"
#include "mse/core/log.h"
#include "mse/editor/sceneoverlay.h"
#include "mse/render/imguirenderer.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/orbitcamera.h"
#include "mse/scene/state.h"
#include "mse/sim/stateops.h"

namespace mse::editor
{
    namespace
    {
        constexpr uint32_t ThumbWidth = 256;
        constexpr uint32_t ThumbHeight = 144;
        constexpr uint32_t MaxStateThumbnails = 16;
        constexpr uint32_t MaxRecordedStateBodyItems = 256;
        constexpr double RadToDeg = 180.0 / std::numbers::pi;
        constexpr double DegToRad = std::numbers::pi / 180.0;
        constexpr double DiffPosEpsilon = 1e-6;
        constexpr double DiffAngleEpsilon = 1e-6;
        constexpr double DiffVelEpsilon = 1e-6;

        ImU32 toU32(ImU32 color, float alphaScale = 1.0f)
        {
            if(alphaScale >= 0.999f)
            {
                return color;
            }
            ImVec4 v = ImGui::ColorConvertU32ToFloat4(color);
            v.w *= alphaScale;
            return ImGui::ColorConvertFloat4ToU32(v);
        }

        ImU32 whiteTint()
        {
            return ImGui::ColorConvertFloat4ToU32(ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
        }

        void hashBytes(uint64_t& hash, const void* data, uint64_t size)
        {
            const uint8_t* bytes = static_cast<const uint8_t*>(data);
            for(uint64_t i = 0; i < size; ++i)
            {
                hash = (hash ^ bytes[i]) * 1099511628211ull;
            }
        }

        template <typename T>
        void hashValue(uint64_t& hash, const T& value)
        {
            hashBytes(hash, &value, sizeof(T));
        }

        uint64_t hashSnapshot(const SimStateSnapshot& state, uint64_t sceneChange, uint64_t assetGen)
        {
            uint64_t h = 14695981039346656037ull;
            hashValue(h, sceneChange);
            hashValue(h, assetGen);
            hashValue(h, state.Id);
            hashValue(h, static_cast<uint8_t>(state.Dimension));
            hashValue(h, static_cast<uint8_t>(state.Analysis));
            hashValue(h, state.Time);
            hashValue(h, state.HasVelocities);
            for(const BodyStateEntry& body : state.Bodies)
            {
                hashValue(h, body.EntityId);
                hashValue(h, body.Position);
                hashValue(h, body.Rotation);
                hashValue(h, body.Angle);
                hashValue(h, body.LinearVelocity);
                hashValue(h, body.AngularVelocity);
            }
            return h;
        }

        char asciiLower(char c)
        {
            if(c >= 'A' && c <= 'Z')
            {
                return static_cast<char>(c - 'A' + 'a');
            }
            return c;
        }

        bool containsCaseInsensitive(std::string_view haystack, std::string_view needle)
        {
            if(needle.empty())
            {
                return true;
            }
            if(needle.size() > haystack.size())
            {
                return false;
            }
            for(uint64_t i = 0; i + needle.size() <= haystack.size(); ++i)
            {
                bool match = true;
                for(uint64_t j = 0; j < needle.size(); ++j)
                {
                    if(asciiLower(haystack[i + j]) != asciiLower(needle[j]))
                    {
                        match = false;
                        break;
                    }
                }
                if(match)
                {
                    return true;
                }
            }
            return false;
        }

        std::string formatCompactNumber(double value)
        {
            if(!std::isfinite(value))
            {
                return "NaN";
            }
            if(std::fabs(value) < 1e-12)
            {
                value = 0.0;
            }
            char buf[48];
            std::snprintf(buf, sizeof(buf), "%.4g", value);
            return buf;
        }

        bool parseFiniteDouble(const std::string& text, double& out)
        {
            if(text.empty())
            {
                return false;
            }
            char* end = nullptr;
            const double val = std::strtod(text.c_str(), &end);
            if(end == text.c_str())
            {
                return false;
            }
            while(*end == ' ' || *end == '\t')
            {
                ++end;
            }
            if(*end != '\0' || !std::isfinite(val))
            {
                return false;
            }
            out = val;
            return true;
        }

        Vec3 quatToEulerXyz(const Quat& q)
        {
            return glm::eulerAngles(glm::normalize(q));
        }

        Quat eulerXyzToQuat(const Vec3& euler)
        {
            return glm::normalize(Quat(euler));
        }

        bool bodyDiffersFrom(const BodyStateEntry& a, const BodyStateEntry& b, ModelDimension dim, bool checkVel)
        {
            if(glm::length(a.Position - b.Position) > DiffPosEpsilon)
            {
                return true;
            }
            if(dim == ModelDimension::PLANAR)
            {
                if(std::fabs(a.Angle - b.Angle) > DiffAngleEpsilon)
                {
                    return true;
                }
            }
            else
            {
                const Quat qa = glm::normalize(a.Rotation);
                const Quat qb = glm::normalize(b.Rotation);
                const double dot = std::fabs(qa.w * qb.w + qa.x * qb.x + qa.y * qb.y + qa.z * qb.z);
                if(1.0 - std::min(dot, 1.0) > DiffAngleEpsilon)
                {
                    return true;
                }
            }
            if(checkVel)
            {
                if(glm::length(a.LinearVelocity - b.LinearVelocity) > DiffVelEpsilon || glm::length(a.AngularVelocity - b.AngularVelocity) > DiffVelEpsilon)
                {
                    return true;
                }
            }
            return false;
        }

        void drawThumbPlaceholder(ImDrawList* draw, const ImVec2& min, const ImVec2& max, const ThemeColors& colors, float rounding)
        {
            draw->AddRectFilled(min, max, toU32(colors.BgCanvas), rounding);
            draw->AddRect(min, max, toU32(colors.BorderSubtle), rounding, 1.0f);
            const float cx = 0.5f * (min.x + max.x);
            const float cy = 0.5f * (min.y + max.y);
            const float iconSide = std::min(max.x - min.x, max.y - min.y) * 0.35f;
            ui::drawIcon(draw, ui::Icon::LAYERS, ImVec2(cx - iconSide * 0.5f, cy - iconSide * 0.5f), ImVec2(cx + iconSide * 0.5f, cy + iconSide * 0.5f), iconSide, toU32(colors.TextDisabled));
        }
    }

    struct StatesPanel::Impl
    {
        struct ThumbSlot
        {
            bool Valid = false;
            bool BuiltIn = false;
            Uuid StateId;
            uint64_t ContentHash = 0;
            uint64_t LastUsedFrame = 0;
            nvrhi::TextureHandle Texture;
            bool Ready = false;
        };

        struct ThumbRequest
        {
            bool BuiltIn = false;
            Uuid StateId;
            uint64_t ContentHash = 0;
        };

        std::string Filter;
        std::string ImportPath = "state.msimstate";
        std::string ExportPath = "state.msimstate";
        bool OpenImportPopup = false;
        bool OpenExportPopup = false;

        // Capture sample slider tracking.
        uint32_t CaptureSample = 0;
        bool CaptureSampleTouched = false;
        const SimRecording* LastRecording = nullptr;
        uint32_t LastRecordingSamples = 0;

        // Cached assembly evaluation for the currently inspected state.
        StateAssemblyReport CachedAssembly;
        const Scene* AssemblyScene = nullptr;
        uint64_t AssemblySceneChange = ~0ull;
        Uuid AssemblyStateId;
        uint64_t AssemblyStateHash = 0;
        bool HasAssembly = false;

        // Lazy bounded GPU thumbnail cache (zero GPU allocations until StatesPanel actually draws).
        const Scene* LastThumbnailScene = nullptr;
        std::array<ThumbSlot, MaxStateThumbnails> Slots;
        std::vector<ThumbRequest> Requests;
        std::unique_ptr<SceneRenderer> ThumbRenderer;
        std::unique_ptr<RenderTarget> ThumbTarget;
        OverlayBatch ThumbOverlay;
        std::vector<GeneratedDraw> ThumbShapes;
        uint64_t CurrentFrame = 0;
        bool GpuFailed = false;

        nvrhi::ITexture* RequestThumbnail(bool builtIn, const Uuid& stateId, uint64_t contentHash)
        {
            // First scan all slots for an exact fresh match so a newly rendered slot is never shadowed
            // by an older stale slot waiting for its 2-frame Vulkan reuse guard to expire.
            for(ThumbSlot& slot : Slots)
            {
                if(slot.Valid && slot.Ready && slot.BuiltIn == builtIn && slot.StateId == stateId && slot.ContentHash == contentHash)
                {
                    slot.LastUsedFrame = CurrentFrame;
                    return slot.Texture.Get();
                }
            }

            // No fresh match exists: display an optional stale fallback texture while queuing a re-render.
            nvrhi::ITexture* fallbackTex = nullptr;
            for(ThumbSlot& slot : Slots)
            {
                if(slot.Valid && slot.Ready && slot.BuiltIn == builtIn && slot.StateId == stateId)
                {
                    slot.LastUsedFrame = CurrentFrame;
                    fallbackTex = slot.Texture.Get();
                    break;
                }
            }

            bool updated = false;
            for(ThumbRequest& req : Requests)
            {
                if(req.BuiltIn == builtIn && req.StateId == stateId)
                {
                    req.ContentHash = contentHash;
                    updated = true;
                    break;
                }
            }
            if(!updated && Requests.size() < MaxStateThumbnails)
            {
                Requests.push_back({builtIn, stateId, contentHash});
            }
            return fallbackTex;
        }
    };

    StatesPanel::StatesPanel()
        : mImpl(std::make_unique<Impl>())
    {
    }

    StatesPanel::~StatesPanel() = default;

    void StatesPanel::ReleaseGpuResources(DeviceManager& deviceManager)
    {
        if(mImpl == nullptr)
        {
            return;
        }
        bool anyGpu = (mImpl->ThumbRenderer != nullptr) || (mImpl->ThumbTarget != nullptr);
        for(const Impl::ThumbSlot& slot : mImpl->Slots)
        {
            if(slot.Texture != nullptr)
            {
                anyGpu = true;
                break;
            }
        }
        if(!anyGpu)
        {
            return;
        }
        deviceManager.WaitIdle();
        for(Impl::ThumbSlot& slot : mImpl->Slots)
        {
            slot.Texture = nullptr;
            slot.Ready = false;
            slot.Valid = false;
        }
        mImpl->ThumbTarget.reset();
        mImpl->ThumbRenderer.reset();
        mImpl->Requests.clear();
        if(deviceManager.GetDevice() != nullptr)
        {
            deviceManager.GetDevice()->runGarbageCollection();
        }
    }

    void StatesPanel::RenderThumbnails(UiContext& context, Application& application, uint64_t frame)
    {
        Impl& impl = *mImpl;
        impl.CurrentFrame = frame;
        if(impl.Requests.empty() || impl.GpuFailed)
        {
            return;
        }
        nvrhi::IDevice* device = application.GetDevice();
        if(device == nullptr)
        {
            return;
        }

        // Pick the first dirty request that is still valid and not already fresh (render at most 1 thumbnail per frame).
        const Scene& baseScene = context.GetScene();
        Impl::ThumbRequest req;
        bool haveReq = false;
        while(!impl.Requests.empty())
        {
            req = impl.Requests.front();
            impl.Requests.erase(impl.Requests.begin());

            if(!req.BuiltIn && baseScene.FindState(req.StateId) == nullptr)
            {
                continue;
            }
            bool alreadyFresh = false;
            for(const Impl::ThumbSlot& slot : impl.Slots)
            {
                if(slot.Valid && slot.Ready && slot.BuiltIn == req.BuiltIn && slot.StateId == req.StateId && slot.ContentHash == req.ContentHash)
                {
                    alreadyFresh = true;
                    break;
                }
            }
            if(!alreadyFresh)
            {
                haveReq = true;
                break;
            }
        }
        if(!haveReq)
        {
            return;
        }

        // Find a safe slot to write into (never overwriting a texture sampled within the last 2 frames):
        // 1) An existing matching slot that is safe to overwrite.
        // 2) An invalid/unused slot whose GPU texture (if any) is outside the 2-frame reuse guard.
        // 3) The least-recently-used slot outside the 2-frame reuse guard.
        Impl::ThumbSlot* chosen = nullptr;
        for(Impl::ThumbSlot& slot : impl.Slots)
        {
            if(slot.Valid && slot.BuiltIn == req.BuiltIn && slot.StateId == req.StateId &&
               (!slot.Ready || slot.Texture == nullptr || slot.LastUsedFrame + 2 < frame))
            {
                chosen = &slot;
                break;
            }
        }
        if(chosen == nullptr)
        {
            for(Impl::ThumbSlot& slot : impl.Slots)
            {
                if(!slot.Valid && (slot.Texture == nullptr || slot.LastUsedFrame + 2 < frame))
                {
                    chosen = &slot;
                    break;
                }
            }
        }
        if(chosen == nullptr)
        {
            for(Impl::ThumbSlot& slot : impl.Slots)
            {
                if((slot.Texture == nullptr || slot.LastUsedFrame + 2 < frame) && (chosen == nullptr || slot.LastUsedFrame < chosen->LastUsedFrame))
                {
                    chosen = &slot;
                }
            }
        }
        if(chosen == nullptr)
        {
            // All slots were sampled within the last 2 frames; try again next frame.
            return;
        }

        // Lazy creation of lightweight thumbnail SceneRenderer and shared 256 x 144 RenderTarget.
        EditorSession& session = const_cast<EditorSession&>(context.GetSession());
        if(impl.ThumbRenderer == nullptr)
        {
            impl.ThumbRenderer = SceneRenderer::Create(device, application.GetShaderLibrary(), session.GetAssets());
            if(impl.ThumbRenderer == nullptr)
            {
                impl.GpuFailed = true;
                logError("editor", "states thumbnail renderer could not be created");
                return;
            }
            SceneRenderSettings& settings = impl.ThumbRenderer->GetSettings();
            settings.Shadows.Enabled = false;
            settings.AmbientOcclusion = false;
            settings.EntityIds = false;
            settings.Outline = false;
            settings.Samples = 1;
            settings.HeadlightWithoutLights = true;
            settings.SuppressBodyMeshes = false;
        }
        if(impl.ThumbTarget == nullptr)
        {
            RenderTargetDesc desc;
            desc.Width = ThumbWidth;
            desc.Height = ThumbHeight;
            desc.ColorFormat = nvrhi::Format::RGBA8_UNORM;
            desc.WithDepth = false;
            desc.DebugName = "state thumbnail scratch";
            impl.ThumbTarget = RenderTarget::Create(device, desc);
            if(impl.ThumbTarget == nullptr)
            {
                impl.GpuFailed = true;
                logError("editor", "states thumbnail render target could not be created");
                return;
            }
        }
        if(chosen->Texture == nullptr)
        {
            nvrhi::TextureDesc texDesc;
            texDesc.width = ThumbWidth;
            texDesc.height = ThumbHeight;
            texDesc.format = nvrhi::Format::RGBA8_UNORM;
            texDesc.debugName = "state thumbnail slot";
            texDesc.isShaderResource = true;
            texDesc.initialState = nvrhi::ResourceStates::ShaderResource;
            texDesc.keepInitialState = true;
            chosen->Texture = device->createTexture(texDesc);
            if(chosen->Texture == nullptr)
            {
                impl.GpuFailed = true;
                logError("editor", "states thumbnail slot texture could not be created");
                return;
            }
        }

        // Pose a scratch cloned scene at the requested state.
        std::unique_ptr<Scene> posed = baseScene.Clone();
        if(!req.BuiltIn)
        {
            const SimStateSnapshot* snap = baseScene.FindState(req.StateId);
            if(snap != nullptr && snap->Dimension == baseScene.GetSettings().Dimension)
            {
                std::string err;
                applyStateToScene(*posed, *snap, false, nullptr, err);
            }
        }

        const OrbitCamera cam = makeModelCamera(*posed, session.GetAssets());
        const RenderView view = makeOrbitView(cam, static_cast<double>(ThumbWidth) / static_cast<double>(ThumbHeight));
        ViewportOverlays overlays;
        overlays.Grid = true;
        overlays.Axes = false;
        overlays.Glyphs = true;
        overlays.SceneGlyphs = false;
        overlays.Links = true;
        overlays.Mechanism = MechanismMode::MESHES;
        overlays.MeshShapesOpacity = DefaultMeshShapesOpacity;
        overlays.Outline = false;
        overlays.Gizmo = false;
        overlays.Colliders = false;
        overlays.Contacts = false;
        overlays.Trails = false;

        buildSceneOverlay(*posed, overlays, cam, view, ThumbWidth, ThumbHeight, {}, impl.ThumbOverlay, 1.0);
        buildSceneShapes(*posed, computeMechanismExtent(baseScene), overlays, impl.ThumbShapes);

        impl.ThumbRenderer->SetOverlay(&impl.ThumbOverlay);
        impl.ThumbRenderer->SetGeneratedDraws(impl.ThumbShapes);
        const bool drawn = impl.ThumbRenderer->Render(application.GetCommandList(), *posed, view, impl.ThumbTarget->GetFramebuffer());
        impl.ThumbRenderer->SetOverlay(nullptr);
        impl.ThumbRenderer->SetGeneratedDraws({});

        if(drawn)
        {
            nvrhi::TextureSlice slice;
            slice.x = 0;
            slice.y = 0;
            slice.width = ThumbWidth;
            slice.height = ThumbHeight;
            application.GetCommandList()->copyTexture(chosen->Texture, slice, impl.ThumbTarget->GetColorTexture(), slice);
            chosen->Valid = true;
            chosen->BuiltIn = req.BuiltIn;
            chosen->StateId = req.StateId;
            chosen->ContentHash = req.ContentHash;
            chosen->LastUsedFrame = frame;
            chosen->Ready = true;

            // Invalidate any older stale slots for the same state (preserving LastUsedFrame for Vulkan 2-frame safety).
            for(Impl::ThumbSlot& other : impl.Slots)
            {
                if(&other != chosen && other.Valid && other.BuiltIn == req.BuiltIn && other.StateId == req.StateId)
                {
                    other.Valid = false;
                    other.Ready = false;
                }
            }
        }
    }

    void StatesPanel::Draw(UiContext& context, bool& open, ImGuiID centerDock)
    {
        Impl& impl = *mImpl;
        impl.Requests.clear();

        if(centerDock != 0)
        {
            ImGui::SetNextWindowDockID(centerDock, ImGuiCond_FirstUseEver);
        }
        const PanelInfo& panel = getPanels()[static_cast<uint32_t>(PanelId::STATES)];
        const bool shown = ImGui::Begin(panel.Window, &open);
        const ImVec2 winPos = ImGui::GetWindowPos();
        const ImVec2 winSize = ImGui::GetWindowSize();
        if(!shown)
        {
            ImGui::End();
            return;
        }
        context.ItemRect("states", winPos, ImVec2(winPos.x + winSize.x, winPos.y + winSize.y), true, true);

        const EditorSession& session = context.GetSession();
        const Scene& scene = session.GetScene();
        if(impl.LastThumbnailScene != &scene)
        {
            impl.LastThumbnailScene = &scene;
            for(Impl::ThumbSlot& slot : impl.Slots)
            {
                // Preserve LastUsedFrame so Vulkan's 2-frame reuse guard remains intact across scene switches.
                slot.Valid = false;
                slot.Ready = false;
            }
        }
        const SimSettings& settings = scene.GetSettings();
        const UiState& uiState = context.GetUi();
        const StatePanelView& view = uiState.States;
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        const ThemeSizes sizes = getScaledThemeSizes(scale);

        const std::shared_ptr<SimRecording>& recording = session.GetResults();
        const bool hasRecording = recording != nullptr && recording->GetSampleCount() > 0;
        const uint32_t sampleCount = hasRecording ? recording->GetSampleCount() : 0;

        // Sync capture sample slider to active playback or latest recorded sample unless user scrubbed manually.
        if(!hasRecording)
        {
            impl.CaptureSample = 0;
            impl.CaptureSampleTouched = false;
            impl.LastRecording = nullptr;
            impl.LastRecordingSamples = 0;
        }
        else
        {
            if(impl.LastRecording != recording.get() || impl.LastRecordingSamples != sampleCount)
            {
                impl.LastRecording = recording.get();
                impl.LastRecordingSamples = sampleCount;
                impl.CaptureSampleTouched = false;
            }
            if(!impl.CaptureSampleTouched)
            {
                const PlaybackState& playback = session.GetPlayback();
                impl.CaptureSample = playback.Active ? std::min(playback.Sample, sampleCount - 1) : (sampleCount - 1);
            }
            else if(impl.CaptureSample >= sampleCount)
            {
                impl.CaptureSample = sampleCount - 1;
            }
        }

        // Resolve selected state (falling back cleanly to built-in "Model definition" if missing).
        const SimStateSnapshot* selectedSaved = view.SelectedState.IsNil() ? nullptr : scene.FindState(view.SelectedState);
        const bool selectedBuiltIn = (selectedSaved == nullptr);
        const SimStateSnapshot modelDefSnap = captureStateFromScene(scene, Uuid(), ModelDefinitionStateName);
        const SimStateSnapshot& activeSnap = selectedBuiltIn ? modelDefSnap : *selectedSaved;
        const Uuid& startStateId = scene.GetStartState();
        const bool selectedIsStart = selectedBuiltIn ? startStateId.IsNil() : (startStateId == activeSnap.Id);
        const bool selectedCompatible = (activeSnap.Dimension == settings.Dimension);
        const bool atLimit = scene.GetStates().size() >= MaxStateSnapshots;
        const uint64_t sceneChange = session.GetChangeCount();
        const uint64_t modelSerial = session.GetUndoStack().GetModelSerial();
        const uint64_t assetGen = session.GetAssets().GetGeneration();

        // --- Top Wrapping Toolbar ---
        ui::beginToolbar(context, "states/toolbar", ui::ToolbarStyle::PANEL);
        {
            if(ui::button(context, "states/capture_sim", "Capture run", ui::Icon::CAMERA, hasRecording && !atLimit, hasRecording && !atLimit,
                          hasRecording ? "Capture the active simulation sample as a new named state" : "Run a simulation first to capture a state from results"))
            {
                Json params = Json::object();
                params["source"] = "recording";
                params["sample"] = impl.CaptureSample;
                params["select"] = true;
                context.Run("state.capture", std::move(params));
            }
            ui::sameRow(context);
            if(ui::button(context, "states/capture_model", "Capture model", ui::Icon::DUPLICATE, !atLimit, false,
                          "Capture the current Model definition poses and initial velocities as a new editable snapshot"))
            {
                Json params = Json::object();
                params["source"] = "model";
                params["select"] = true;
                context.Run("state.capture", std::move(params));
            }

            ui::separator(context);

            if(ui::button(context, "states/import", "Import", ui::Icon::IMPORT, !atLimit, false, "Import a standalone .msimstate file"))
            {
                impl.OpenImportPopup = true;
            }
            ui::sameRow(context);
            if(ui::button(context, "states/export", "Export", ui::Icon::EXPORT, true, false, "Export the selected state to a standalone .msimstate file"))
            {
                impl.ExportPath = (selectedBuiltIn ? std::string("model_definition") : activeSnap.Name) + ".msimstate";
                impl.OpenExportPopup = true;
            }

            ui::separator(context);

            if(ui::button(context, "states/run_from_state", "Start here", ui::Icon::PLAY, selectedCompatible, false,
                          selectedCompatible ? "Start a simulation run from this state (at t = 0)" : "Snapshot dimension does not match the model"))
            {
                Json params = Json::object();
                params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                context.Run("sim.start", std::move(params));
            }
            ui::sameRow(context);
            if(ui::button(context, "states/set_start", "Set as start", ui::Icon::PIN, selectedCompatible && !selectedIsStart, false,
                          selectedIsStart ? "This state is already the active start state" : "Make this state the default starting state for runs"))
            {
                Json params = Json::object();
                params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                context.Run("state.set_start", std::move(params));
            }
        }
        ui::endToolbar(context);

        // Import / Export popups.
        if(impl.OpenImportPopup)
        {
            ImGui::OpenPopup("##states_import_popup");
            impl.OpenImportPopup = false;
        }
        if(ImGui::BeginPopup("##states_import_popup"))
        {
            ui::closePopupOnEscape();
            ImGui::TextUnformatted("Import .msimstate file");
            std::string committed;
            const bool enter = context.TextField("states/import_path", "##import_path", impl.ImportPath, committed, 240.0f * scale, true);
            if(enter)
            {
                impl.ImportPath = committed;
            }
            if(const char* live = context.GetLiveText("states/import_path"))
            {
                impl.ImportPath = live;
            }
            if(ui::button(context, "states/import_confirm", "Import", ui::Icon::IMPORT, !impl.ImportPath.empty(), true) || context.WasSubmitted("states/import_path"))
            {
                Json params = Json::object();
                params["path"] = impl.ImportPath;
                context.Run("state.import", std::move(params));
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        if(impl.OpenExportPopup)
        {
            ImGui::OpenPopup("##states_export_popup");
            impl.OpenExportPopup = false;
        }
        if(ImGui::BeginPopup("##states_export_popup"))
        {
            ui::closePopupOnEscape();
            ImGui::TextUnformatted("Export .msimstate file");
            std::string committed;
            const bool enter = context.TextField("states/export_path", "##export_path", impl.ExportPath, committed, 240.0f * scale, true);
            if(enter)
            {
                impl.ExportPath = committed;
            }
            if(const char* live = context.GetLiveText("states/export_path"))
            {
                impl.ExportPath = live;
            }
            if(ui::button(context, "states/export_confirm", "Export", ui::Icon::EXPORT, !impl.ExportPath.empty(), true) || context.WasSubmitted("states/export_path"))
            {
                Json params = Json::object();
                params["path"] = impl.ExportPath;
                params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                context.Run("state.export", std::move(params));
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        // --- Capture Sample Strip (when results exist; wraps cleanly at narrow widths) ---
        if(hasRecording)
        {
            const float availW = ImGui::GetContentRegionAvail().x;
            const float sliderW = std::clamp(availW * 0.35f, 96.0f * scale, 220.0f * scale);
            uint32_t sampleVal = impl.CaptureSample;
            const uint32_t minSample = 0;
            const uint32_t maxSample = sampleCount > 0 ? (sampleCount - 1) : 0;
            ImGui::SetNextItemWidth(sliderW);
            if(ImGui::SliderScalar("##states_capture_slider", ImGuiDataType_U32, &sampleVal, &minSample, &maxSample, "Sample %u"))
            {
                impl.CaptureSample = sampleVal;
                impl.CaptureSampleTouched = true;
            }
            context.Item("states/capture_slider", std::to_string(impl.CaptureSample), true);

            char timeBuf[64];
            std::snprintf(timeBuf, sizeof(timeBuf), "t = %.3f s", recording->GetTime(impl.CaptureSample));
            context.NextOnRow();
            context.Row(context.TextWidth(timeBuf));
            ImGui::TextUnformatted(timeBuf);

            ui::sameRow(context);
            if(ui::button(context, "states/capture_at_sample", "Capture", ui::Icon::ADD, !atLimit, false, "Capture this sample as a new snapshot"))
            {
                Json params = Json::object();
                params["source"] = "recording";
                params["sample"] = impl.CaptureSample;
                params["select"] = true;
                context.Run("state.capture", std::move(params));
            }
            ui::sameRow(context);
            if(ui::button(context, "states/update_from_sample", "Update selected", ui::Icon::REFRESH, !selectedBuiltIn, false,
                          selectedBuiltIn ? "Select a saved snapshot to update it from this sample" : "Overwrite the selected snapshot with this sample"))
            {
                Json params = Json::object();
                params["state"] = activeSnap.Id.ToString();
                params["from_sample"] = impl.CaptureSample;
                context.Run("state.update", std::move(params));
            }
            ImGui::Separator();
        }

        // --- Responsive Master-Detail Layout ---
        const ImVec2 contentAvail = ImGui::GetContentRegionAvail();
        const bool stacked = contentAvail.x < 500.0f * scale;
        const float leftW = stacked ? contentAvail.x : std::clamp(contentAvail.x * 0.28f, 165.0f * scale, 260.0f * scale);
        const float leftH = stacked ? std::clamp(contentAvail.y * 0.34f, 110.0f * scale, 200.0f * scale) : std::max(contentAvail.y, 100.0f);

        // --- Left Pane: Filter + Built-in Model Definition + Saved Snapshot Cards ---
        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgPanel);
        if(ImGui::BeginChild("##states_list", ImVec2(leftW, leftH), ImGuiChildFlags_Borders))
        {
            const ImVec2 listMin = ImGui::GetWindowPos();
            const ImVec2 listSize = ImGui::GetWindowSize();
            context.ItemRect("states/list", listMin, ImVec2(listMin.x + listSize.x, listMin.y + listSize.y), true, true);

            ui::searchField(context, "states/filter", impl.Filter, "Filter states...", -1.0f);
            ImGui::Spacing();

            const auto drawCard = [&](const std::string& itemName, const SimStateSnapshot& snap, bool builtIn, bool isSelected, bool isStart)
            {
                const float cardW = std::max(ImGui::GetContentRegionAvail().x, 60.0f);
                const float thumbH = std::round(40.0f * scale);
                const float thumbW = std::round(thumbH * 16.0f / 9.0f);
                const float pad = sizes.Space1;
                const float cardH = std::max(thumbH + 2.0f * pad, 2.0f * ImGui::GetTextLineHeight() + 3.0f * pad);

                const ImVec2 pMin = ImGui::GetCursorScreenPos();
                const ImVec2 pMax(pMin.x + cardW, pMin.y + cardH);
                ImGui::PushID(itemName.c_str());
                const bool clicked = ImGui::InvisibleButton("##card", ImVec2(cardW, cardH));
                const bool hovered = ImGui::IsItemHovered();
                const bool rightClicked = ImGui::IsItemClicked(ImGuiMouseButton_Right);
                context.Item(itemName, snap.Name, true);

                ImDrawList* draw = ImGui::GetWindowDrawList();
                const float rounding = sizes.RadiusSmall;
                const ImU32 bg = isSelected ? colors.AccentSubtle : (hovered ? colors.BgHover : colors.BgField);
                draw->AddRectFilled(pMin, pMax, toU32(bg), rounding);
                draw->AddRect(pMin, pMax, toU32(isSelected ? colors.Accent : colors.BorderSubtle), rounding, isSelected ? 1.5f : 1.0f);

                // Miniature thumbnail on left when card is wide enough.
                float textX = pMin.x + pad;
                if(cardW >= thumbW + 76.0f * scale)
                {
                    const ImVec2 tMin(pMin.x + pad, pMin.y + (cardH - thumbH) * 0.5f);
                    const ImVec2 tMax(tMin.x + thumbW, tMin.y + thumbH);
                    const uint64_t thumbHash = hashSnapshot(snap, modelSerial, assetGen);
                    nvrhi::ITexture* tex = impl.RequestThumbnail(builtIn, snap.Id, thumbHash);
                    if(tex != nullptr)
                    {
                        draw->AddImageRounded(ImTextureRef(static_cast<ImTextureID>(ImGuiRenderer::ToTextureId(tex))), tMin, tMax, ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f), whiteTint(), 2.0f);
                        draw->AddRect(tMin, tMax, toU32(colors.BorderSubtle), 2.0f, 1.0f);
                    }
                    else
                    {
                        drawThumbPlaceholder(draw, tMin, tMax, colors, 2.0f);
                    }
                    textX = tMax.x + sizes.Space2;
                }

                // Active start badge at top-right.
                float titleRight = pMax.x - pad;
                if(isStart)
                {
                    const char* badge = "Start";
                    const ImVec2 badgeSize = ImGui::CalcTextSize(badge);
                    const float bPadX = 5.0f * scale;
                    const float bW = badgeSize.x + 2.0f * bPadX;
                    const float bH = badgeSize.y + 2.0f * scale;
                    const ImVec2 bMin(pMax.x - pad - bW, pMin.y + pad);
                    const ImVec2 bMax(pMax.x - pad, bMin.y + bH);
                    draw->AddRectFilled(bMin, bMax, colors.ChipOkBg, sizes.RadiusSmall);
                    draw->AddText(ImVec2(bMin.x + bPadX, bMin.y + scale), colors.ChipOkText, badge);
                    titleRight = bMin.x - pad;
                }

                const ImVec2 titlePos(textX, pMin.y + pad);
                if(titleRight > titlePos.x + 8.0f)
                {
                    ImGui::RenderTextEllipsis(draw, titlePos, ImVec2(titleRight, titlePos.y + ImGui::GetTextLineHeight()), titleRight, snap.Name.c_str(), snap.Name.c_str() + snap.Name.size(), nullptr);
                }

                char subBuf[96];
                if(builtIn)
                {
                    std::snprintf(subBuf, sizeof(subBuf), "Built-in · %u bodies", static_cast<uint32_t>(snap.Bodies.size()));
                }
                else
                {
                    std::snprintf(subBuf, sizeof(subBuf), "t = %.3fs · %u bodies", snap.Time, static_cast<uint32_t>(snap.Bodies.size()));
                }
                const ImVec2 subPos(textX, pMin.y + pad + ImGui::GetTextLineHeight() + 2.0f * scale);
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::RenderTextEllipsis(draw, subPos, ImVec2(pMax.x - pad, subPos.y + ImGui::GetTextLineHeight()), pMax.x - pad, subBuf, subBuf + std::strlen(subBuf), nullptr);
                ImGui::PopStyleColor();

                if(clicked)
                {
                    Json params = Json::object();
                    params["selected"] = builtIn ? Json(nullptr) : Json(snap.Id.ToString());
                    if(builtIn)
                    {
                        params["preview_in_viewport"] = false;
                    }
                    context.Run("state.set_view", std::move(params));
                }

                if(rightClicked)
                {
                    ImGui::OpenPopup("##card_menu");
                }
                if(ImGui::BeginPopup("##card_menu"))
                {
                    ui::closePopupOnEscape();
                    const bool compatible = (snap.Dimension == settings.Dimension);
                    if(context.MenuItem(itemName + "/menu/run", "Start simulation from here", nullptr, false, compatible, ui::getIconGlyphText(ui::Icon::PLAY)))
                    {
                        Json params = Json::object();
                        params["state"] = builtIn ? Json(nullptr) : Json(snap.Id.ToString());
                        context.Run("sim.start", std::move(params));
                    }
                    if(context.MenuItem(itemName + "/menu/set_start", "Set as start state", nullptr, isStart, compatible, ui::getIconGlyphText(ui::Icon::PIN)))
                    {
                        Json params = Json::object();
                        params["state"] = builtIn ? Json(nullptr) : Json(snap.Id.ToString());
                        context.Run("state.set_start", std::move(params));
                    }
                    if(context.MenuItem(itemName + "/menu/duplicate", "Duplicate", nullptr, false, !atLimit, ui::getIconGlyphText(ui::Icon::DUPLICATE)))
                    {
                        Json params = Json::object();
                        params["state"] = builtIn ? Json(nullptr) : Json(snap.Id.ToString());
                        context.Run("state.duplicate", std::move(params));
                    }
                    if(!builtIn && context.MenuItem(itemName + "/menu/apply", "Apply to model", nullptr, false, compatible, ui::getIconGlyphText(ui::Icon::OK)))
                    {
                        Json params = Json::object();
                        params["state"] = snap.Id.ToString();
                        context.Run("state.apply_to_model", std::move(params));
                    }
                    if(context.MenuItem(itemName + "/menu/export", "Export...", nullptr, false, true, ui::getIconGlyphText(ui::Icon::EXPORT)))
                    {
                        impl.ExportPath = (builtIn ? std::string("model_definition") : snap.Name) + ".msimstate";
                        impl.OpenExportPopup = true;
                    }
                    ImGui::Separator();
                    if(context.MenuItem(itemName + "/menu/delete", "Delete", nullptr, false, !builtIn, ui::getIconGlyphText(ui::Icon::DELETE)))
                    {
                        Json params = Json::object();
                        params["state"] = snap.Id.ToString();
                        context.Run("state.delete", std::move(params));
                    }
                    ImGui::EndPopup();
                }

                ImGui::PopID();
                ImGui::Spacing();
            };

            // Built-in "Model definition" card is ALWAYS pinned at top (never hidden or deletable).
            drawCard("states/card/model", modelDefSnap, true, selectedBuiltIn, startStateId.IsNil());

            const std::vector<SimStateSnapshot>& savedStates = scene.GetStates();
            for(uint32_t idx = 0; idx < savedStates.size(); ++idx)
            {
                const SimStateSnapshot& snap = savedStates[idx];
                if(!impl.Filter.empty() && !containsCaseInsensitive(snap.Name, impl.Filter) && !containsCaseInsensitive(snap.Notes, impl.Filter))
                {
                    continue;
                }
                const bool isSelected = (!selectedBuiltIn && snap.Id == activeSnap.Id);
                const bool isStart = (snap.Id == startStateId);
                drawCard("states/card/" + std::to_string(idx), snap, false, isSelected, isStart);
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();

        if(!stacked)
        {
            ImGui::SameLine();
        }

        // --- Right Pane: Detail Header, Metadata/Assembly Chips, Actions, Editable Body Table ---
        const ImVec2 rightAvail = ImGui::GetContentRegionAvail();
        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgPanel);
        if(ImGui::BeginChild("##states_detail", ImVec2(std::max(rightAvail.x, 80.0f), std::max(rightAvail.y, 100.0f)), ImGuiChildFlags_Borders))
        {
            const ImVec2 detailMin = ImGui::GetWindowPos();
            const ImVec2 detailSize = ImGui::GetWindowSize();
            context.ItemRect("states/detail", detailMin, ImVec2(detailMin.x + detailSize.x, detailMin.y + detailSize.y), true, true);

            const uint64_t activeHash = hashSnapshot(activeSnap, modelSerial, assetGen);

            // Recompute cached assembly check only when scene or selected state content changes.
            const bool assemblyFresh = impl.HasAssembly &&
                impl.AssemblyScene == &scene &&
                impl.AssemblySceneChange == sceneChange &&
                impl.AssemblyStateId == activeSnap.Id &&
                impl.AssemblyStateHash == activeHash;
            if(!assemblyFresh)
            {
                impl.CachedAssembly = evaluateStateAssembly(scene, activeSnap);
                impl.AssemblyScene = &scene;
                impl.AssemblySceneChange = sceneChange;
                impl.AssemblyStateId = activeSnap.Id;
                impl.AssemblyStateHash = activeHash;
                impl.HasAssembly = true;
            }
            const StateAssemblyReport& assembly = impl.CachedAssembly;

            // Header: large thumbnail + Name & Notes.
            const float availRightW = ImGui::GetContentRegionAvail().x;
            const bool narrowDetail = availRightW < 420.0f * scale;
            const float bigThumbW = narrowDetail ? std::min(availRightW, 200.0f * scale) : std::min(224.0f * scale, availRightW * 0.36f);
            const float bigThumbH = std::round(bigThumbW * 9.0f / 16.0f);

            const ImVec2 thumbMin = ImGui::GetCursorScreenPos();
            const ImVec2 thumbMax(thumbMin.x + bigThumbW, thumbMin.y + bigThumbH);
            ImGui::Dummy(ImVec2(bigThumbW, bigThumbH));
            context.ItemRect("states/detail/thumbnail", thumbMin, thumbMax, true, true);
            {
                ImDrawList* draw = ImGui::GetWindowDrawList();
                nvrhi::ITexture* tex = impl.RequestThumbnail(selectedBuiltIn, activeSnap.Id, activeHash);
                if(tex != nullptr)
                {
                    draw->AddImageRounded(ImTextureRef(static_cast<ImTextureID>(ImGuiRenderer::ToTextureId(tex))), thumbMin, thumbMax, ImVec2(0.0f, 0.0f), ImVec2(1.0f, 1.0f), whiteTint(), sizes.RadiusSmall);
                    draw->AddRect(thumbMin, thumbMax, toU32(colors.BorderSubtle), sizes.RadiusSmall, 1.0f);
                }
                else
                {
                    drawThumbPlaceholder(draw, thumbMin, thumbMax, colors, sizes.RadiusSmall);
                }
            }

            if(!narrowDetail)
            {
                ImGui::SameLine();
            }

            ImGui::BeginGroup();
            {
                const float fieldW = std::max(ImGui::GetContentRegionAvail().x, 80.0f);
                if(selectedBuiltIn)
                {
                    ImGui::PushFont(ui::getHeadingFont(), 0.0f);
                    ImGui::TextUnformatted(ModelDefinitionStateName);
                    ImGui::PopFont();
                    context.Item("states/detail/name", ModelDefinitionStateName, false);
                    ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                    ImGui::TextWrapped("Built-in starting configuration authored on the model's Body and Transform components.");
                    ImGui::PopStyleColor();
                }
                else
                {
                    std::string committedName;
                    if(context.TextField("states/detail/name", "##state_name", activeSnap.Name, committedName, fieldW, true))
                    {
                        Json params = Json::object();
                        params["state"] = activeSnap.Id.ToString();
                        params["name"] = committedName;
                        context.Run("state.update", std::move(params));
                    }
                    std::string committedNotes;
                    if(context.TextField("states/detail/notes", "##state_notes", activeSnap.Notes, committedNotes, fieldW, true,
                                         activeSnap.Notes.empty() ? std::string_view("Add notes...") : std::string_view()))
                    {
                        Json params = Json::object();
                        params["state"] = activeSnap.Id.ToString();
                        params["notes"] = committedNotes;
                        context.Run("state.update", std::move(params));
                    }
                }
            }
            ImGui::EndGroup();

            ImGui::Spacing();

            // Wrapping Metadata & Assembly Diagnostic Chips.
            {
                const std::string modeLabel = std::string(activeSnap.Dimension == ModelDimension::PLANAR ? "Planar" : "Spatial") + " · " + (activeSnap.Analysis == AnalysisType::DYNAMIC ? "Dynamic" : "Kinematic");
                ui::statusChip(context, "states/detail/mode", ui::ChipKind::NEUTRAL, ui::Icon::SETTINGS, modeLabel, modeLabel);

                char timeLabel[64];
                std::snprintf(timeLabel, sizeof(timeLabel), "Captured t = %.3f s", activeSnap.Time);
                ui::sameRow(context);
                ui::statusChip(context, "states/detail/time", ui::ChipKind::NEUTRAL, ui::Icon::TIME, timeLabel, timeLabel,
                               "Recorded timestamp of capture. Starting a simulation from this state begins at t = 0.0 s.");

                ui::sameRow(context);
                if(assembly.Match.DimensionMismatch)
                {
                    ui::statusChip(context, "states/detail/assembly", ui::ChipKind::ERROR, ui::Icon::ERROR, "Dimension mismatch", "Dimension mismatch",
                                   "Snapshot dimension differs from the current model's dimension.");
                }
                else if(!assembly.Checked || !assembly.Valid)
                {
                    const std::string msg = assembly.Message.empty() ? std::string("Model invalid") : assembly.Message;
                    ui::statusChip(context, "states/detail/assembly", ui::ChipKind::ERROR, ui::Icon::ERROR, "Not valid", msg, msg);
                }
                else if(assembly.MaxConstraintError <= 1e-6 && (activeSnap.Analysis != AnalysisType::DYNAMIC || assembly.MaxVelocityError <= 1e-6))
                {
                    char tip[128];
                    std::snprintf(tip, sizeof(tip), "||C|| = %.3g, ||Cq*qd + Ct|| = %.3g", assembly.MaxConstraintError, assembly.MaxVelocityError);
                    ui::statusChip(context, "states/detail/assembly", ui::ChipKind::OK, ui::Icon::OK, "Assembled", "Assembled", tip);
                }
                else
                {
                    char labelBuf[96];
                    std::snprintf(labelBuf, sizeof(labelBuf), "Displaced (||C|| = %.2g)", assembly.MaxConstraintError);
                    char tip[160];
                    std::snprintf(tip, sizeof(tip), "Max constraint error %.4g (%s), velocity error %.4g",
                                  assembly.MaxConstraintError, assembly.WorstConstraint.empty() ? "constraint" : assembly.WorstConstraint.c_str(), assembly.MaxVelocityError);
                    ui::statusChip(context, "states/detail/assembly", ui::ChipKind::WARNING, ui::Icon::WARNING, labelBuf, labelBuf, tip);
                }

                if(!assembly.Match.MissingInSnapshot.empty() || !assembly.Match.ExtraInSnapshot.empty())
                {
                    char matchBuf[96];
                    std::snprintf(matchBuf, sizeof(matchBuf), "%u/%u bodies matched",
                                  assembly.Match.MatchedById + assembly.Match.MatchedByName, assembly.Match.ModelBodyCount);
                    ui::sameRow(context);
                    ui::statusChip(context, "states/detail/match", ui::ChipKind::WARNING, ui::Icon::WARNING, matchBuf, matchBuf,
                                   "Some bodies in the model or snapshot did not match.");
                }
            }

            ImGui::Spacing();

            // Wrapping Action Strip.
            {
                if(ui::button(context, "states/detail/run", "Start here", ui::Icon::PLAY, selectedCompatible, false,
                              selectedCompatible ? "Start a simulation from this state" : "Dimension mismatch"))
                {
                    Json params = Json::object();
                    params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                    context.Run("sim.start", std::move(params));
                }
                ui::sameRow(context);
                if(ui::button(context, "states/detail/set_start", selectedIsStart ? "Active start" : "Set as start", ui::Icon::PIN,
                              selectedCompatible && !selectedIsStart, false,
                              selectedIsStart ? "Already selected as the start state" : "Use this state as the default starting state"))
                {
                    Json params = Json::object();
                    params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                    context.Run("state.set_start", std::move(params));
                }
                ui::sameRow(context);
                bool previewOn = !selectedBuiltIn && view.PreviewInViewport;
                if(ui::toggleChip(context, "states/detail/preview", "Preview in Viewport", previewOn, !selectedBuiltIn && selectedCompatible))
                {
                    Json params = Json::object();
                    params["selected"] = activeSnap.Id.ToString();
                    params["preview_in_viewport"] = previewOn;
                    context.Run("state.set_view", std::move(params));
                }
                ui::sameRow(context);
                if(ui::button(context, "states/detail/zero_vel", "Zero velocities", ui::Icon::CLEAR,
                              !selectedBuiltIn && activeSnap.Analysis == AnalysisType::DYNAMIC, false,
                              "Set all body linear and angular velocities in this snapshot to zero"))
                {
                    Json params = Json::object();
                    params["state"] = activeSnap.Id.ToString();
                    params["zero_velocities"] = true;
                    context.Run("state.update", std::move(params));
                }
                ui::sameRow(context);
                if(ui::button(context, "states/detail/apply_model", "Apply to Model", ui::Icon::OK,
                              !selectedBuiltIn && selectedCompatible, false,
                              "Overwrite the Model definition transforms and initial velocities with this snapshot (undoable)"))
                {
                    Json params = Json::object();
                    params["state"] = activeSnap.Id.ToString();
                    context.Run("state.apply_to_model", std::move(params));
                }
                ui::sameRow(context);
                if(ui::button(context, "states/detail/duplicate", "Duplicate", ui::Icon::DUPLICATE, !atLimit, false,
                              "Create an editable copy of this state"))
                {
                    Json params = Json::object();
                    params["state"] = selectedBuiltIn ? Json(nullptr) : Json(activeSnap.Id.ToString());
                    context.Run("state.duplicate", std::move(params));
                }
                ui::sameRow(context);
                if(ui::button(context, "states/detail/delete", "Delete", ui::Icon::DELETE, !selectedBuiltIn, false,
                              selectedBuiltIn ? "Model definition cannot be deleted" : "Delete this saved state snapshot"))
                {
                    Json params = Json::object();
                    params["state"] = activeSnap.Id.ToString();
                    context.Run("state.delete", std::move(params));
                }
            }

            if(selectedBuiltIn)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::TextWrapped("Edit bodies in Properties, or click Duplicate to create an editable snapshot.");
                ImGui::PopStyleColor();
            }

            ImGui::Separator();

            // --- Editable Body States Table ---
            const bool planar = (activeSnap.Dimension == ModelDimension::PLANAR);
            const bool dynamic = (activeSnap.Analysis == AnalysisType::DYNAMIC);
            const bool degDisplay = (settings.AngleDisplay == AngleUnit::DEGREES);
            const bool quatDisplay = (!planar && uiState.Rotation == RotationDisplay::QUATERNION);
            const std::string lenUnit = settings.LengthUnit.empty() ? "m" : settings.LengthUnit;
            const std::string timeUnit = settings.TimeUnit.empty() ? "s" : settings.TimeUnit;
            const std::string angUnit = degDisplay ? "deg" : "rad";
            const std::string velUnit = lenUnit + "/" + timeUnit;
            const std::string omegaUnit = "rad/" + timeUnit;

            // Build lookup from modelDefSnap for subtle diff markers and unmatched body detection.
            std::unordered_map<Uuid, const BodyStateEntry*> modelById;
            std::unordered_map<std::string, const BodyStateEntry*> modelByName;
            for(const BodyStateEntry& mb : modelDefSnap.Bodies)
            {
                modelById.emplace(mb.EntityId, &mb);
                modelByName.emplace(mb.Name, &mb);
            }

            int32_t colCount = 1;  // Body
            if(planar)
            {
                colCount += 3;  // x, y, phi
                if(dynamic)
                {
                    colCount += 3;  // vx, vy, omega
                }
            }
            else
            {
                colCount += 3;  // x, y, z
                colCount += quatDisplay ? 4 : 3;  // qw,qx,qy,qz or rx,ry,rz
                if(dynamic)
                {
                    colCount += 6;  // vx, vy, vz, wx', wy', wz'
                }
            }

            const float tableH = std::max(ImGui::GetContentRegionAvail().y, 72.0f * scale);
            const ImGuiTableFlags tableFlags = ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollX | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
            if(ImGui::BeginTable("##states_body_table", colCount, tableFlags, ImVec2(-1.0f, tableH)))
            {
                const ImVec2 tblMin = ImGui::GetWindowPos();
                const ImVec2 tblSize = ImGui::GetWindowSize();
                context.ItemRect("states/table", tblMin, ImVec2(tblMin.x + tblSize.x, tblMin.y + tblSize.y), true, true);

                const float bodyColW = planar ? 90.0f * scale : 120.0f * scale;
                const float numColW = planar ? 62.0f * scale : 78.0f * scale;
                const float omegaColW = 78.0f * scale;
                ImGui::TableSetupScrollFreeze(1, 1);
                ImGui::TableSetupColumn("Body", ImGuiTableColumnFlags_WidthFixed, bodyColW);
                if(planar)
                {
                    ImGui::TableSetupColumn(("x (" + lenUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    ImGui::TableSetupColumn(("y (" + lenUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    ImGui::TableSetupColumn(("phi (" + angUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    if(dynamic)
                    {
                        ImGui::TableSetupColumn(("vx (" + velUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("vy (" + velUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("omega (" + omegaUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, omegaColW);
                    }
                }
                else
                {
                    ImGui::TableSetupColumn(("x (" + lenUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    ImGui::TableSetupColumn(("y (" + lenUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    ImGui::TableSetupColumn(("z (" + lenUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    if(quatDisplay)
                    {
                        ImGui::TableSetupColumn("qw", ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn("qx", ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn("qy", ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn("qz", ImGuiTableColumnFlags_WidthFixed, numColW);
                    }
                    else
                    {
                        ImGui::TableSetupColumn(("rx (" + angUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("ry (" + angUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("rz (" + angUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    }
                    if(dynamic)
                    {
                        ImGui::TableSetupColumn(("vx (" + velUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("vy (" + velUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("vz (" + velUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("wx' (" + omegaUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("wy' (" + omegaUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                        ImGui::TableSetupColumn(("wz' (" + omegaUnit + ")").c_str(), ImGuiTableColumnFlags_WidthFixed, numColW);
                    }
                }
                ImGui::TableHeadersRow();

                uint32_t recordedBodyItems = 0;
                const auto emitBodyPatch = [&](const BodyStateEntry& body, Json patchObj)
                {
                    patchObj["entity"] = body.EntityId.IsNil() ? body.Name : body.EntityId.ToString();
                    Json params = Json::object();
                    params["state"] = activeSnap.Id.ToString();
                    params["bodies"] = Json::array({std::move(patchObj)});
                    context.Run("state.update", std::move(params));
                };

                const auto drawNumCell = [&](const std::string& itemName, const char* idSuffix, double displayVal, bool editable, bool recordItem, double& newValOut) -> bool
                {
                    ImGui::TableNextColumn();
                    const std::string text = formatCompactNumber(displayVal);
                    if(!editable)
                    {
                        ImGui::PushFont(mse::getMonospaceFont(), 0.0f);
                        ImGui::TextUnformatted(text.c_str());
                        ImGui::PopFont();
                        if(recordItem && recordedBodyItems < MaxRecordedStateBodyItems)
                        {
                            context.Item(itemName, text, false);
                            ++recordedBodyItems;
                        }
                        return false;
                    }
                    std::string committed;
                    ImGui::PushFont(mse::getMonospaceFont(), 0.0f);
                    const std::string effName = (recordItem && recordedBodyItems < MaxRecordedStateBodyItems) ? itemName : std::string();
                    if(!effName.empty())
                    {
                        ++recordedBodyItems;
                    }
                    const bool changed = context.TextField(effName, idSuffix, text, committed, -1.0f, true);
                    ImGui::PopFont();
                    if(changed && parseFiniteDouble(committed, newValOut))
                    {
                        return true;
                    }
                    return false;
                };

                for(uint32_t rowIdx = 0; rowIdx < activeSnap.Bodies.size(); ++rowIdx)
                {
                    const BodyStateEntry& body = activeSnap.Bodies[rowIdx];
                    ImGui::TableNextRow();
                    ImGui::PushID(static_cast<int32_t>(rowIdx));

                    const BodyStateEntry* refBody = nullptr;
                    if(const auto it = modelById.find(body.EntityId); it != modelById.end())
                    {
                        refBody = it->second;
                    }
                    else if(const auto itN = modelByName.find(body.Name); itN != modelByName.end())
                    {
                        refBody = itN->second;
                    }
                    const bool unmatched = (!selectedBuiltIn && refBody == nullptr);
                    const bool differs = (!selectedBuiltIn && refBody != nullptr && bodyDiffersFrom(body, *refBody, activeSnap.Dimension, dynamic));

                    ImGui::TableNextColumn();
                    const std::string rowPrefix = "states/body/" + std::to_string(rowIdx);
                    const Entity sceneEntity = body.EntityId.IsNil() ? NullEntity : scene.FindEntity(body.EntityId);
                    std::string label = body.Name;
                    if(differs)
                    {
                        label = "* " + label;
                    }
                    if(unmatched)
                    {
                        label += " (unmatched)";
                    }
                    if(ImGui::Selectable(label.c_str(), false, ImGuiSelectableFlags_None))
                    {
                        if(sceneEntity != NullEntity)
                        {
                            Json params = Json::object();
                            params["entities"] = Json::array({body.EntityId.ToString()});
                            context.Run("selection.set", std::move(params));
                        }
                    }
                    if(recordedBodyItems < MaxRecordedStateBodyItems)
                    {
                        context.Item(rowPrefix + "/name", body.Name, sceneEntity != NullEntity);
                        ++recordedBodyItems;
                    }

                    const bool editable = !selectedBuiltIn;
                    double edited = 0.0;
                    if(planar)
                    {
                        if(drawNumCell(rowPrefix + "/x", "##x", body.Position.x, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["position"] = Json::array({edited, body.Position.y, body.Position.z});
                            emitBodyPatch(body, std::move(patch));
                        }
                        if(drawNumCell(rowPrefix + "/y", "##y", body.Position.y, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["position"] = Json::array({body.Position.x, edited, body.Position.z});
                            emitBodyPatch(body, std::move(patch));
                        }
                        const double phiShown = degDisplay ? (body.Angle * RadToDeg) : body.Angle;
                        if(drawNumCell(rowPrefix + "/phi", "##phi", phiShown, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["angle"] = degDisplay ? (edited * DegToRad) : edited;
                            emitBodyPatch(body, std::move(patch));
                        }
                        if(dynamic)
                        {
                            if(drawNumCell(rowPrefix + "/vx", "##vx", body.LinearVelocity.x, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["linear_velocity"] = Json::array({edited, body.LinearVelocity.y, 0.0});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/vy", "##vy", body.LinearVelocity.y, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["linear_velocity"] = Json::array({body.LinearVelocity.x, edited, 0.0});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/omega", "##wz", body.AngularVelocity.z, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["angular_velocity"] = Json::array({0.0, 0.0, edited});
                                emitBodyPatch(body, std::move(patch));
                            }
                        }
                    }
                    else
                    {
                        if(drawNumCell(rowPrefix + "/x", "##x", body.Position.x, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["position"] = Json::array({edited, body.Position.y, body.Position.z});
                            emitBodyPatch(body, std::move(patch));
                        }
                        if(drawNumCell(rowPrefix + "/y", "##y", body.Position.y, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["position"] = Json::array({body.Position.x, edited, body.Position.z});
                            emitBodyPatch(body, std::move(patch));
                        }
                        if(drawNumCell(rowPrefix + "/z", "##z", body.Position.z, editable, true, edited))
                        {
                            Json patch = Json::object();
                            patch["position"] = Json::array({body.Position.x, body.Position.y, edited});
                            emitBodyPatch(body, std::move(patch));
                        }
                        if(quatDisplay)
                        {
                            const Quat& q = body.Rotation;
                            if(drawNumCell(rowPrefix + "/qw", "##qw", q.w, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({edited, q.x, q.y, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/qx", "##qx", q.x, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, edited, q.y, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/qy", "##qy", q.y, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, q.x, edited, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/qz", "##qz", q.z, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, q.x, q.y, edited});
                                emitBodyPatch(body, std::move(patch));
                            }
                        }
                        else
                        {
                            const Vec3 euler = quatToEulerXyz(body.Rotation);
                            const double mul = degDisplay ? RadToDeg : 1.0;
                            const double inv = degDisplay ? DegToRad : 1.0;
                            if(drawNumCell(rowPrefix + "/rx", "##rx", euler.x * mul, editable, true, edited))
                            {
                                const Quat q = eulerXyzToQuat(Vec3(edited * inv, euler.y, euler.z));
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, q.x, q.y, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/ry", "##ry", euler.y * mul, editable, true, edited))
                            {
                                const Quat q = eulerXyzToQuat(Vec3(euler.x, edited * inv, euler.z));
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, q.x, q.y, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/rz", "##rz", euler.z * mul, editable, true, edited))
                            {
                                const Quat q = eulerXyzToQuat(Vec3(euler.x, euler.y, edited * inv));
                                Json patch = Json::object();
                                patch["rotation"] = Json::array({q.w, q.x, q.y, q.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                        }
                        if(dynamic)
                        {
                            if(drawNumCell(rowPrefix + "/vx", "##vx", body.LinearVelocity.x, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["linear_velocity"] = Json::array({edited, body.LinearVelocity.y, body.LinearVelocity.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/vy", "##vy", body.LinearVelocity.y, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["linear_velocity"] = Json::array({body.LinearVelocity.x, edited, body.LinearVelocity.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/vz", "##vz", body.LinearVelocity.z, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["linear_velocity"] = Json::array({body.LinearVelocity.x, body.LinearVelocity.y, edited});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/wx", "##wx", body.AngularVelocity.x, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["angular_velocity"] = Json::array({edited, body.AngularVelocity.y, body.AngularVelocity.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/wy", "##wy", body.AngularVelocity.y, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["angular_velocity"] = Json::array({body.AngularVelocity.x, edited, body.AngularVelocity.z});
                                emitBodyPatch(body, std::move(patch));
                            }
                            if(drawNumCell(rowPrefix + "/wz", "##wz", body.AngularVelocity.z, editable, true, edited))
                            {
                                Json patch = Json::object();
                                patch["angular_velocity"] = Json::array({body.AngularVelocity.x, body.AngularVelocity.y, edited});
                                emitBodyPatch(body, std::move(patch));
                            }
                        }
                    }

                    ImGui::PopID();
                }

                ImGui::EndTable();
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleColor();

        ImGui::End();
    }
}
