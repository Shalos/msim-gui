#include "panels.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "ui/layout.h"
#include "ui/widgets.h"
#include "viewmath.h"

#include "mse/app/theme.h"
#include "mse/scene/gravity.h"
#include "mse/scene/reflection.h"

#include "mse/render/imguirenderer.h"
#include "mse/render/readback.h"

namespace mse::editor
{
    namespace
    {
        // The picture is at least this large (a collapsed panel still has a valid target) and at most the largest
        // texture the renderer's images are bounded to.
        constexpr uint32_t MinPictureSize = 16;
        constexpr uint32_t MaxPictureSize = 8192;
        // Radians of orbit per pixel of a drag, and the zoom factor of one notch of the wheel.
        constexpr double OrbitPerPixel = 0.008;
        constexpr double ZoomPerNotch = 0.85;
        // A press and release within this many pixels is a click (a pick), not a drag.
        constexpr float ClickSlop = 4.0f;
        // Length of the gizmo's handles and how near the pointer must be to grab one, in pixels.
        constexpr double HandlePixels = 90.0;
        constexpr double RingPixels = 80.0;
        constexpr float GrabPixels = 9.0f;
        constexpr uint32_t RingSegments = 48;
        constexpr double Pi = 3.141592653589793;

        constexpr ImU32 HandleColors[3] = {IM_COL32(232, 76, 76, 255), IM_COL32(100, 208, 92, 255), IM_COL32(88, 136, 240, 255)};
        constexpr ImU32 ActiveColor = IM_COL32(255, 220, 80, 255);
        constexpr ImU32 UniformColor = IM_COL32(220, 220, 220, 255);
        constexpr const char* HandleNames[3] = {"viewport/gizmo/x", "viewport/gizmo/y", "viewport/gizmo/z"};

        void hashBytes(uint64_t& hash, const void* data, uint64_t size)
        {
            //FNV-1a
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

        float distanceToSegment(const ImVec2& p, const ImVec2& a, const ImVec2& b)
        {
            const float abx = b.x - a.x;
            const float aby = b.y - a.y;
            const float lengthSquared = abx * abx + aby * aby;
            float t = lengthSquared > 0.0f ? ((p.x - a.x) * abx + (p.y - a.y) * aby) / lengthSquared : 0.0f;
            t = std::clamp(t, 0.0f, 1.0f);
            const float dx = p.x - (a.x + t * abx);
            const float dy = p.y - (a.y + t * aby);
            return std::sqrt(dx * dx + dy * dy);
        }

        Json vec3Json(const Vec3& v)
        {
            return Json::array({v.x, v.y, v.z});
        }

        // What the gizmo of an entity looks like in the frame.
        struct GizmoShape
        {
            bool Valid = false;
            Entity Target = NullEntity;
            Vec3 Origin = Vec3(0.0);
            Vec3 Axes[3] = {Vec3(1.0, 0.0, 0.0), Vec3(0.0, 1.0, 0.0), Vec3(0.0, 0.0, 1.0)};
            // World length of the handles.
            double Length = 1.0;
            ViewportTransform Transform;
        };

        Vec3 unitOr(const Vec3& v, const Vec3& fallback)
        {
            const double length = glm::length(v);
            return length > 1e-12 && std::isfinite(length) ? v / length : fallback;
        }

        // The first selected entity that exists: what the gizmo acts on.
        Entity findGizmoTarget(const EditorSession& session)
        {
            for(const Uuid& id : session.GetSelection())
            {
                const Entity entity = session.GetScene().FindEntity(id);
                if(entity != NullEntity)
                {
                    return entity;
                }
            }
            return NullEntity;
        }
    }

    ViewportPanel::ViewportPanel(Application& application, EditorSession& session)
        : mApplication(application), mSession(session)
    {
    }

    ViewportPanel::~ViewportPanel()
    {
        // Frames on the device may still use the target and the renderer's resources.
        if(mTarget != nullptr || mRenderer != nullptr)
        {
            mApplication.GetDeviceManager().WaitIdle();
        }
    }

    bool ViewportPanel::EnsureTarget(uint32_t panelWidth, uint32_t panelHeight, double scale)
    {
        mPanelWidth = std::max<uint32_t>(panelWidth, 1);
        mPanelHeight = std::max<uint32_t>(panelHeight, 1);
        //the resolution scale: the picture is drawn at round(scale * size) and shown at the panel's size
        const uint32_t width = std::clamp(static_cast<uint32_t>(std::lround(scale * static_cast<double>(panelWidth))), MinPictureSize, MaxPictureSize);
        const uint32_t height = std::clamp(static_cast<uint32_t>(std::lround(scale * static_cast<double>(panelHeight))), MinPictureSize, MaxPictureSize);
        if(mTarget != nullptr && mWidth == width && mHeight == height)
        {
            return true;
        }
        if(mFailed)
        {
            return false;
        }
        // The frame before this one may still be drawing into the old target.
        mApplication.GetDeviceManager().WaitIdle();
        if(mTarget == nullptr)
        {
            RenderTargetDesc desc;
            desc.Width = width;
            desc.Height = height;
            desc.DebugName = "viewport";
            mTarget = RenderTarget::Create(mApplication.GetDevice(), desc);
        }
        else if(!mTarget->Resize(width, height))
        {
            mTarget.reset();
        }
        if(mTarget == nullptr)
        {
            mFailed = true;
            logError("editor", "the viewport's picture of {}x{} cannot be created", width, height);
            return false;
        }
        mApplication.GetDevice()->runGarbageCollection();
        mWidth = width;
        mHeight = height;
        mHasPicture = false;
        return true;
    }

    void ViewportPanel::DrawToolbar(UiContext& context, const ImVec2& origin, const ImVec2& size)
    {
        const UiState& ui = context.GetUi();
        const float margin = 8.0f * getThemeScale();
        // the floating toolbar at the picture's top left corner: the view, the mechanism, the overlays, the debug views
        ImGui::SetCursorScreenPos(ImVec2(origin.x + margin, origin.y + margin));
        //the menus are opened and drawn after the toolbar: in this window, with the window's style, not the toolbar's
        const char* openPopup = nullptr;
        ui::beginToolbar(context, "viewport/toolbar", ui::ToolbarStyle::FLOATING);
        if(ui::iconButton(context, "viewport/tool/view", ui::Icon::CAMERA_VIEW, "View", "Views of the scene: from the front, the side, above; orthographic; focus", {}, true, false, ui::ButtonSize::PANEL))
        {
            openPopup = "viewport-view";
        }
        // How the mechanism is drawn: Meshes, Simplified (shapes), Wireframe (wires), or Both.
        const ui::Segment mechanismModes[4] = {{"viewport/view/mechanism_meshes", "", ui::Icon::BODY, "Meshes — full CAD mesh models (simplified shapes where a body has no mesh)"},
                                               {"viewport/view/mechanism_shapes", "", ui::Icon::SHAPES, "Simplified — blocky mechanism shapes (hides body meshes)"},
                                               {"viewport/view/mechanism_wires", "", ui::Icon::WIRES, "Wireframe — stick-and-glyph mechanism overlay (hides body meshes)"},
                                               {"viewport/view/mechanism_both", "Both", ui::Icon::NONE, "Both — simplified shapes and wireframe overlay"}};
        const MechanismMode modes[4] = {MechanismMode::MESHES, MechanismMode::SHAPES, MechanismMode::WIRES, MechanismMode::BOTH};
        uint32_t mode = 4;
        for(uint32_t i = 0; i < 4; ++i)
        {
            mode = ui.Overlays.Mechanism == modes[i] ? i : mode;
        }
        if(ui::segmentedControl(context, "viewport/view/mechanism", mechanismModes, mode))
        {
            Json params = Json::object();
            params["mechanism"] = std::string(getMechanismModeName(modes[mode]));
            context.Run("view.set_overlays", std::move(params));
        }
        if(ui::iconButton(context, "viewport/view/overlays", ui::Icon::LAYERS, "Overlays", "Overlays: grid, axes, glyphs, links, outline, gizmo, colliders, contacts, trails", {}, true, false, ui::ButtonSize::PANEL))
        {
            openPopup = "viewport-overlays";
        }
        if(ui::iconButton(context, "viewport/view/debug", ui::Icon::DEBUG_VIEW, "Debug views", "What the picture shows: the final picture, ambient occlusion, normals, shadow cascades, entity identifiers", {}, true, ui.Debug != DebugView::FINAL, ui::ButtonSize::PANEL))
        {
            openPopup = "viewport-debug";
        }
        ui::endToolbar(context);
        //the toolbar's rectangle (its child window is the last item): the chips keep clear of it
        const ImVec2 toolbarMax = ImGui::GetItemRectMax();
        if(openPopup != nullptr)
        {
            ImGui::OpenPopup(openPopup);
        }
        if(ImGui::BeginPopup("viewport-view"))
        {
            const struct
            {
                const char* Item;
                const char* Label;
                const char* View;
                const char* Keys;
            } views[6] = {{"viewport/view/xy", "XY (front)", "xy", "1"}, {"viewport/view/xy_back", "XY from behind", "xy_back", "Ctrl+1"}, {"viewport/view/yz", "YZ (right)", "yz", "3"}, {"viewport/view/yz_back", "YZ from the left", "yz_back", "Ctrl+3"}, {"viewport/view/xz", "XZ (top)", "xz", "7"}, {"viewport/view/xz_back", "XZ from below", "xz_back", "Ctrl+7"}};
            for(const auto& view : views)
            {
                if(context.MenuItem(view.Item, view.Label, view.Keys))
                {
                    Json params = Json::object();
                    params["view"] = view.View;
                    context.Run("view.snap", std::move(params));
                }
            }
            ImGui::Separator();
            if(context.MenuItem("viewport/view/orthographic", "Orthographic", "5", ui.Camera.Orthographic, true, ui::getIconGlyphText(ui::Icon::ORTHOGRAPHIC)))
            {
                Json params = Json::object();
                params["projection"] = ui.Camera.Orthographic ? "perspective" : "orthographic";
                context.Run("view.set_camera", std::move(params));
            }
            if(context.MenuItem("viewport/view/focus", "Focus on the selection", "F", false, true, ui::getIconGlyphText(ui::Icon::FOCUS)))
            {
                context.Run("view.focus");
            }
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("viewport-overlays"))
        {
            const struct
            {
                const char* Item;
                const char* Label;
                const char* Key;
                bool Value;
            } overlays[10] = {{"viewport/view/grid", "Grid", "grid", ui.Overlays.Grid},
                              {"viewport/view/axes", "Body axes", "axes", ui.Overlays.Axes},
                              {"viewport/view/glyphs", "Glyphs", "glyphs", ui.Overlays.Glyphs},
                              {"viewport/view/scene_glyphs", "Lights and cameras", "scene_glyphs", ui.Overlays.SceneGlyphs},
                              {"viewport/view/links", "Bodies as links", "links", ui.Overlays.Links},
                              {"viewport/view/outline", "Selection outline", "outline", ui.Overlays.Outline},
                              {"viewport/view/gizmo", "Gizmo", "gizmo", ui.Overlays.Gizmo},
                              {"viewport/view/colliders", "Colliders", "colliders", ui.Overlays.Colliders},
                              {"viewport/view/contacts", "Contacts", "contacts", ui.Overlays.Contacts},
                              {"viewport/view/trails", "Trails of the sensors", "trails", ui.Overlays.Trails}};
            for(const auto& overlay : overlays)
            {
                if(context.MenuItem(overlay.Item, overlay.Label, nullptr, overlay.Value))
                {
                    Json params = Json::object();
                    params[overlay.Key] = !overlay.Value;
                    context.Run("view.set_overlays", std::move(params));
                }
            }
            ImGui::Separator();
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
            ImGui::TextUnformatted("Mesh view shapes");
            ImGui::PopStyleColor();
            const ui::Segment meshPresets[3] = {
                {"viewport/overlays/mesh_shapes_hidden", "Hidden", ui::Icon::NONE, "Hide simplified joint and marker shapes on meshed bodies (0%)"},
                {"viewport/overlays/mesh_shapes_ghost", "Ghost", ui::Icon::NONE, "Show translucent simplified joint and marker shapes on meshed bodies (30%)"},
                {"viewport/overlays/mesh_shapes_opaque", "Opaque", ui::Icon::NONE, "Show opaque simplified joint and marker shapes on meshed bodies (100%)"},
            };
            const double currentOpacity = std::clamp(ui.Overlays.MeshShapesOpacity, 0.0, 1.0);
            uint32_t selectedPreset = 3u;
            if(currentOpacity <= 1e-4)
            {
                selectedPreset = 0u;
            }
            else if(std::fabs(currentOpacity - 0.3) <= 0.02)
            {
                selectedPreset = 1u;
            }
            else if(currentOpacity >= 1.0 - 1e-4)
            {
                selectedPreset = 2u;
            }
            if(ui::segmentedControl(context, "viewport/overlays/mesh_shapes_preset", meshPresets, selectedPreset))
            {
                constexpr double PresetValues[3] = {0.0, 0.3, 1.0};
                Json params = Json::object();
                params["mesh_shapes_opacity"] = PresetValues[selectedPreset];
                context.Run("view.set_overlays", std::move(params));
            }
            float pct = static_cast<float>(std::lround(currentOpacity * 100.0));
            ImGui::SetNextItemWidth(std::max(ui::getSegmentedWidth(meshPresets), 160.0f * getThemeScale()));
            if(ImGui::SliderFloat("##viewport_mesh_shapes_opacity", &pct, 0.0f, 100.0f, "%.0f%%", ImGuiSliderFlags_AlwaysClamp))
            {
                Json params = Json::object();
                params["mesh_shapes_opacity"] = std::clamp(static_cast<double>(pct) / 100.0, 0.0, 1.0);
                context.Run("view.set_overlays", std::move(params));
            }
            context.Item("viewport/overlays/mesh_shapes_opacity", std::to_string(static_cast<int32_t>(std::lround(currentOpacity * 100.0))) + "%", true);
            ui::closePopupOnEscape();
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("viewport-debug"))
        {
            const struct
            {
                const char* Item;
                const char* Label;
                DebugView View;
            } debugViews[5] = {{"viewport/view/final", "Final picture", DebugView::FINAL},
                               {"viewport/view/ambient_occlusion", "Ambient occlusion", DebugView::AMBIENT_OCCLUSION},
                               {"viewport/view/normals", "Normals", DebugView::NORMALS},
                               {"viewport/view/shadow_cascades", "Shadow cascades", DebugView::SHADOW_CASCADES},
                               {"viewport/view/entity_ids", "Entity identifiers", DebugView::ENTITY_IDS}};
            for(const auto& debug : debugViews)
            {
                if(context.MenuItem(debug.Item, debug.Label, nullptr, ui.Debug == debug.View))
                {
                    Json params = Json::object();
                    params["debug_view"] = std::string(getDebugViewName(debug.View));
                    context.Run("view.set_overlays", std::move(params));
                }
            }
            ImGui::EndPopup();
        }

        // what the picture shows and why colliders are missing from it (the picture's own data: nothing is computed
        // here), as chips at its top right corner
        const bool shownRun = context.IsRunShown();
        const bool shownPreview = !shownRun && context.IsStatePreviewShown();
        const bool colliders = (ui.Overlays.Colliders || ui.Overlays.Contacts) && !mColliderMessage.empty();
        if(!shownRun && !shownPreview && !colliders)
        {
            return;
        }
        const char* shownLabel = context.IsPlaybackShown() ? "Recording" : "Simulation";
        const char* shownText = context.IsPlaybackShown() ? "showing the recording" : "showing the simulation run";
        std::string previewLabel;
        if(shownPreview)
        {
            const SimStateSnapshot* snap = context.GetScene().FindState(ui.States.SelectedState);
            previewLabel = "Preview: " + (snap != nullptr ? snap->Name : std::string("State"));
        }
        const char* colliderLabel = "Colliders not drawn";
        const float padding = getScaledThemeSizes(getThemeScale()).Space1;
        float width = 2.0f * padding;
        if(shownRun)
        {
            width += ui::getChipWidth(ui::Icon::NONE, shownLabel);
        }
        if(shownPreview)
        {
            width += ui::getChipWidth(ui::Icon::VISIBLE, previewLabel);
        }
        if(colliders)
        {
            width += ui::getChipWidth(ui::Icon::WARNING, colliderLabel) + ((shownRun || shownPreview) ? 0.5f * padding : 0.0f);
        }
        //at the top right corner; in a picture too narrow for both side by side, under the toolbar at the left
        ImVec2 chipsAt(origin.x + size.x - margin - width - 2.0f, origin.y + margin);
        if(chipsAt.x < toolbarMax.x + padding)
        {
            chipsAt = ImVec2(origin.x + margin, toolbarMax.y + padding);
        }
        ImGui::SetCursorScreenPos(chipsAt);
        ui::beginToolbar(context, "viewport/chips", ui::ToolbarStyle::FLOATING);
        if(shownRun)
        {
            ui::statusChip(context, "viewport/shown", ui::ChipKind::RUN, ui::Icon::NONE, shownLabel, shownText, context.IsPlaybackShown() ? "The picture shows the recording at the timeline's sample" : "The picture shows the simulation run, not the model");
        }
        if(shownPreview)
        {
            if(ui::statusChip(context, "viewport/chips/state_preview", ui::ChipKind::RUN, ui::Icon::VISIBLE, previewLabel, previewLabel, "Non-destructive preview of the selected simulation state. Click to return to the model."))
            {
                Json params = Json::object();
                params["preview_in_viewport"] = false;
                context.Run("state.set_view", std::move(params));
            }
        }
        if(colliders)
        {
            ui::statusChip(context, "viewport/colliders", ui::ChipKind::WARNING, ui::Icon::WARNING, colliderLabel, mColliderMessage, mColliderMessage);
        }
        ui::endToolbar(context);
    }

    void ViewportPanel::DrawGravityHud(UiContext& context, const ImVec2& origin, const ImVec2& size)
    {
        const float scale = getThemeScale();
        if(size.x < 160.0f * scale || size.y < 140.0f * scale)
        {
            return;
        }
        const ThemeColors& colors = getThemeColors();
        const ThemeSizes sizes = getScaledThemeSizes(scale);
        const Scene& scene = context.GetScene();
        const GravitySummary summary = resolveSceneGravity(scene);
        const double mag = glm::length(summary.Effective);
        const bool active = mag > 1e-9 && std::isfinite(mag);
        const std::string unit = ui::formatUnit(getUnitLabel(UnitKind::ACCELERATION, scene.GetSettings()));

        char valueBuf[64] = {};
        if(active)
        {
            std::snprintf(valueBuf, sizeof(valueBuf), "%.3g%s%s", mag, unit.empty() ? "" : " ", unit.c_str());
        }
        else
        {
            std::snprintf(valueBuf, sizeof(valueBuf), "g = 0");
        }
        const std::string valueText(valueBuf);
        const char* topLabel = active ? "g" : "Gravity";

        const float dial = 36.0f * scale;
        const float padX = sizes.Space2;
        const float padY = sizes.Space1 * 1.25f;
        const float gap = sizes.Space2;
        const ImVec2 topSize = ImGui::CalcTextSize(topLabel);
        const ImVec2 valSize = ImGui::CalcTextSize(valueText.c_str());
        const float textW = std::max(topSize.x, valSize.x);
        const float boxW = std::ceil(padX * 2.0f + dial + gap + textW);
        const float boxH = std::ceil(padY * 2.0f + std::max(dial, topSize.y + valSize.y));
        const float margin = 10.0f * scale;
        if(boxW + 2.0f * margin > size.x || boxH + 2.0f * margin > size.y)
        {
            return;
        }
        const ImVec2 pos(std::floor(origin.x + size.x - margin - boxW), std::floor(origin.y + size.y - margin - boxH));
        const ImVec2 maxPos(pos.x + boxW, pos.y + boxH);

        constexpr uint32_t FloatingAlpha = 235;
        ImGui::SetCursorScreenPos(pos);
        ImGui::PushStyleColor(ImGuiCol_ChildBg, (colors.BgPopup & ~IM_COL32_A_MASK) | (FloatingAlpha << IM_COL32_A_SHIFT));
        ImGui::PushStyleColor(ImGuiCol_Border, colors.BorderStrong);
        ImGui::PushStyleVar(ImGuiStyleVar_ChildRounding, sizes.RadiusMedium);
        ImGui::PushStyleVar(ImGuiStyleVar_ChildBorderSize, sizes.BorderWidth);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        const bool childOpen = ImGui::BeginChild("##viewport/gravity", ImVec2(boxW, boxH), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        if(childOpen)
        {
            ImGui::SetCursorScreenPos(pos);
            ImGui::InvisibleButton("##viewport-gravity-btn", ImVec2(boxW, boxH));
            const bool hovered = ImGui::IsItemHovered();
            const bool clicked = ImGui::IsItemClicked(ImGuiMouseButton_Left);
            if(hovered)
            {
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            }

            ImDrawList* drawList = ImGui::GetWindowDrawList();
            if(hovered)
            {
                drawList->AddRect(pos, maxPos, colors.Accent, sizes.RadiusMedium, sizes.BorderWidth);
            }
            const float r = 0.5f * dial;
            const ImVec2 center(pos.x + padX + r, pos.y + 0.5f * boxH);
            drawList->AddCircleFilled(center, r, colors.BgField, 32);
            drawList->AddCircle(center, r, hovered ? colors.Accent : (active ? colors.BorderStrong : colors.BorderSubtle), 32, sizes.BorderWidth);

            const ImU32 arrowColor = hovered ? colors.Accent : (active ? colors.KindForce : colors.TextDisabled);
            if(active)
            {
                const Vec3 dWorld = summary.Effective / mag;
                const Vec3 dView = glm::inverse(getOrbitRotation(context.GetUi().Camera)) * dWorld;
                if(std::fabs(dView.z) > 0.92)
                {
                    const float innerR = 0.48f * r;
                    drawList->AddCircle(center, innerR, arrowColor, 24, 1.5f * scale);
                    if(dView.z > 0.0)
                    {
                        // Pointing toward viewer (out of screen): filled center dot
                        drawList->AddCircleFilled(center, 0.22f * r, arrowColor, 16);
                    }
                    else
                    {
                        // Pointing into screen: crisp X inside ring
                        const float d = 0.30f * r;
                        drawList->AddLine(ImVec2(center.x - d, center.y - d), ImVec2(center.x + d, center.y + d), arrowColor, 1.8f * scale);
                        drawList->AddLine(ImVec2(center.x - d, center.y + d), ImVec2(center.x + d, center.y - d), arrowColor, 1.8f * scale);
                    }
                }
                else
                {
                    const float sx = static_cast<float>(dView.x);
                    const float sy = static_cast<float>(-dView.y);
                    const float len2 = std::hypot(sx, sy);
                    const float ux = len2 > 1e-6f ? sx / len2 : 0.0f;
                    const float uy = len2 > 1e-6f ? sy / len2 : 1.0f;
                    const float px = -uy;
                    const float py = ux;
                    const float foreshorten = std::clamp(len2, 0.55f, 1.0f);
                    const float tailLen = 0.56f * r * foreshorten;
                    const float tipLen = 0.68f * r * foreshorten;
                    const float headLen = 6.5f * scale;
                    const float headHalfW = 4.0f * scale;
                    const ImVec2 tail(center.x - ux * tailLen, center.y - uy * tailLen);
                    const ImVec2 tip(center.x + ux * tipLen, center.y + uy * tipLen);
                    const ImVec2 shaftEnd(tip.x - ux * headLen * 0.7f, tip.y - uy * headLen * 0.7f);
                    drawList->AddLine(tail, shaftEnd, arrowColor, 2.0f * scale);
                    const ImVec2 left(tip.x - ux * headLen + px * headHalfW, tip.y - uy * headLen + py * headHalfW);
                    const ImVec2 right(tip.x - ux * headLen - px * headHalfW, tip.y - uy * headLen - py * headHalfW);
                    drawList->AddTriangleFilled(tip, left, right, arrowColor);
                }
            }
            else
            {
                const float d = 0.38f * r;
                drawList->AddLine(ImVec2(center.x - d, center.y), ImVec2(center.x + d, center.y), colors.TextDisabled, 1.8f * scale);
            }

            const float textX = pos.x + padX + dial + gap;
            const float textBlockH = topSize.y + valSize.y;
            const float textY = pos.y + 0.5f * (boxH - textBlockH);
            drawList->AddText(ImVec2(textX, textY), active ? colors.TextSecondary : colors.TextDisabled, topLabel);
            drawList->AddText(ImVec2(textX, textY + topSize.y), active ? colors.TextPrimary : colors.TextDisabled, valueText.c_str());

            if(hovered && ImGui::BeginTooltip())
            {
                char vecBuf[128] = {};
                std::snprintf(vecBuf, sizeof(vecBuf), "Gravity: (%.4g, %.4g, %.4g)%s%s", summary.Effective.x, summary.Effective.y, summary.Effective.z, unit.empty() ? "" : " ", unit.c_str());
                ImGui::TextUnformatted(vecBuf);
                char magBuf[96] = {};
                std::snprintf(magBuf, sizeof(magBuf), "Magnitude: %.4g%s%s", mag, unit.empty() ? "" : " ", unit.c_str());
                ImGui::TextUnformatted(magBuf);
                if(summary.FromEntities)
                {
                    if(summary.EnabledCount == 0)
                    {
                        ImGui::TextUnformatted("Source: Disabled Gravity force entity");
                    }
                    else if(summary.EnabledCount == 1)
                    {
                        const Entity primary = scene.FindEntity(summary.PrimaryEntity);
                        const std::string name = primary != NullEntity ? scene.GetName(primary) : "Gravity";
                        ImGui::Text("Source: Gravity force entity (%s)", name.c_str());
                    }
                    else
                    {
                        ImGui::Text("Source: %u Gravity force entities", summary.EnabledCount);
                    }
                    ImGui::TextDisabled("Click to select");
                }
                else
                {
                    ImGui::TextUnformatted("Source: Model Settings (legacy)");
                    ImGui::TextDisabled("Click to open Settings");
                }
                ImGui::EndTooltip();
            }

            if(clicked)
            {
                if(summary.FromEntities && !summary.PrimaryEntity.IsNil())
                {
                    Json params = Json::object();
                    params["entities"] = Json::array({summary.PrimaryEntity.ToString()});
                    context.Run("selection.set", std::move(params));
                }
                else
                {
                    Json params = Json::object();
                    params["item"] = "settings";
                    context.Run("ui.inspect", std::move(params));
                }
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleVar(3);
        ImGui::PopStyleColor(2);
        context.ItemRect("viewport/gravity", pos, maxPos, true, true, valueText);
    }

    void ViewportPanel::Draw(UiContext& context, bool& open)
    {
        mVisible = false;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(2.0f, 2.0f));
        const bool shown = ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::VIEWPORT)].Window, &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        if(shown)
        {
            context.ItemRect("viewport/window", ImGui::GetWindowPos(), ImVec2(ImGui::GetWindowPos().x + ImGui::GetWindowSize().x, ImGui::GetWindowPos().y + ImGui::GetWindowSize().y), true, true);
            const ImVec2 available = ImGui::GetContentRegionAvail();
            if(available.x >= 1.0f && available.y >= 1.0f && EnsureTarget(static_cast<uint32_t>(available.x), static_cast<uint32_t>(available.y), context.GetUi().Quality.ResolutionScale))
            {
                // A new document: look at it, a planar model in its plane.
                if(context.GetUi().FrameDocument)
                {
                    context.ClearFrameRequest();
                    // A planar mechanism is looked at in its plane; a scene without bodies (an imported model) is not.
                    if(isPlanarMechanism(context.GetScene()))
                    {
                        Json snap = Json::object();
                        snap["view"] = "xy";
                        snap["projection"] = "orthographic";
                        context.Run("view.snap", std::move(snap));
                    }
                    Json focus = Json::object();
                    focus["entities"] = Json::array();
                    context.Run("view.focus", std::move(focus));
                }
                // A simulation run starts to show: a view that shows the model small or not at all is brought to
                // it (view.focus with if_needed has the rule) - never while a mouse button is held, because the
                // user is then dragging something, and never a change of the document.
                const bool runShown = context.IsRunShown();
                if(runShown && !mRunWasShown && !ImGui::IsAnyMouseDown())
                {
                    Json focus = Json::object();
                    focus["entities"] = Json::array();
                    focus["if_needed"] = true;
                    context.Run("view.focus", std::move(focus));
                }
                mRunWasShown = runShown;
                const ImVec2 origin = ImGui::GetCursorScreenPos();
                const ImVec2 size(static_cast<float>(mPanelWidth), static_cast<float>(mPanelHeight));
                ImGui::Image(ImTextureRef(static_cast<ImTextureID>(ImGuiRenderer::ToTextureId(mTarget->GetColorTexture()))), size);
                const ImVec2 corner(origin.x + size.x, origin.y + size.y);
                context.ItemRect("viewport", origin, corner, true, true);
                const uint32_t samples = raiseSampleCount(getRequestedSamples(context.GetUi().Quality.Aa), mApplication.GetDeviceManager().GetSampleCounts());
                context.SetViewport(true, {origin.x, origin.y, corner.x, corner.y}, mWidth, mHeight, samples);
                mVisible = true;
                HandleInput(context, origin, size);
                DrawGizmo(context, origin, size);
                DrawToolbar(context, origin, size);
                DrawGravityHud(context, origin, size);
            }
        }
        ImGui::End();
    }

    void ViewportPanel::HandleInput(UiContext& context, const ImVec2& origin, const ImVec2& size)
    {
        ImGui::SetCursorScreenPos(origin);
        ImGui::InvisibleButton("##viewport-input", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        const bool hovered = ImGui::IsItemHovered();
        const bool active = ImGui::IsItemActive();
        // A file dragged here from the asset browser is imported: a model as entities, a panorama as the
        // environment.
        if(ImGui::BeginDragDropTarget())
        {
            if(const ImGuiPayload* payload = ImGui::AcceptDragDropPayload("mse-asset"))
            {
                Json params = Json::object();
                params["asset"] = std::string(static_cast<const char*>(payload->Data), static_cast<uint64_t>(payload->DataSize));
                context.Run("asset.import", std::move(params));
            }
            ImGui::EndDragDropTarget();
        }
        const ImGuiIO& io = ImGui::GetIO();
        const UiState& ui = context.GetUi();

        if(hovered && io.MouseWheel != 0.0f)
        {
            Json params = Json::object();
            params["factor"] = std::pow(ZoomPerNotch, static_cast<double>(io.MouseWheel));
            context.Run("view.zoom", std::move(params));
        }
        if(active && (io.MouseDelta.x != 0.0f || io.MouseDelta.y != 0.0f))
        {
            const bool orbit = ImGui::IsMouseDown(ImGuiMouseButton_Right) || (ImGui::IsMouseDown(ImGuiMouseButton_Left) && io.KeyAlt);
            if(orbit)
            {
                Json params = Json::object();
                params["yaw"] = -OrbitPerPixel * static_cast<double>(io.MouseDelta.x);
                params["pitch"] = OrbitPerPixel * static_cast<double>(io.MouseDelta.y);
                context.Run("view.orbit", std::move(params));
            }
            else if(ImGui::IsMouseDown(ImGuiMouseButton_Middle))
            {
                //the point under the pointer follows it
                const double worldPerPixel = getCameraViewHeight(ui.Camera) / static_cast<double>(size.y);
                Json params = Json::object();
                params["right"] = -worldPerPixel * static_cast<double>(io.MouseDelta.x);
                params["up"] = worldPerPixel * static_cast<double>(io.MouseDelta.y);
                context.Run("view.pan", std::move(params));
            }
        }
        if(hovered && !io.WantTextInput)
        {
            if(ImGui::IsKeyPressed(ImGuiKey_F, false))
            {
                context.Run("view.focus");
            }
            const struct
            {
                ImGuiKey Key;
                GizmoOperation Operation;
            } keys[4] = {{ImGuiKey_Q, GizmoOperation::NONE}, {ImGuiKey_W, GizmoOperation::TRANSLATE}, {ImGuiKey_E, GizmoOperation::ROTATE}, {ImGuiKey_R, GizmoOperation::SCALE}};
            for(const auto& key : keys)
            {
                if(ImGui::IsKeyPressed(key.Key, false) && !io.KeyCtrl)
                {
                    Json params = Json::object();
                    params["operation"] = std::string(getGizmoOperationName(key.Operation));
                    context.Run("view.set_gizmo", std::move(params));
                }
            }
            // the view keys of the floating toolbar's view menu: 1, 3, 7 from the front, the right, above (with Ctrl
            // from the other side), 5 orthographic or perspective
            const struct
            {
                ImGuiKey Key;
                const char* View;
                const char* Back;
            } views[3] = {{ImGuiKey_1, "xy", "xy_back"}, {ImGuiKey_3, "yz", "yz_back"}, {ImGuiKey_7, "xz", "xz_back"}};
            for(const auto& view : views)
            {
                if(ImGui::IsKeyPressed(view.Key, false))
                {
                    Json params = Json::object();
                    params["view"] = io.KeyCtrl ? view.Back : view.View;
                    context.Run("view.snap", std::move(params));
                }
            }
            if(ImGui::IsKeyPressed(ImGuiKey_5, false) && !io.KeyCtrl)
            {
                Json params = Json::object();
                params["projection"] = ui.Camera.Orthographic ? "perspective" : "orthographic";
                context.Run("view.set_camera", std::move(params));
            }
            // L: the world's or the entity's own axes; Shift+S: snap to steps (the toolbar's space and snap)
            if(ImGui::IsKeyPressed(ImGuiKey_L, false) && !io.KeyCtrl)
            {
                Json params = Json::object();
                params["space"] = ui.Gizmo.Space == GizmoSpace::WORLD ? "local" : "world";
                context.Run("view.set_gizmo", std::move(params));
            }
            if(ImGui::IsKeyPressed(ImGuiKey_S, false) && io.KeyShift && !io.KeyCtrl)
            {
                Json params = Json::object();
                params["snap"] = !ui.Gizmo.Snap;
                context.Run("view.set_gizmo", std::move(params));
            }
        }
        // A left press that is not on a handle may become a click: a pick.
        if(ImGui::IsItemActivated() && ImGui::IsMouseDown(ImGuiMouseButton_Left) && !io.KeyAlt)
        {
            mPressPending = true;
            mPressPosition = io.MousePos;
        }
        if(mPressPending && (std::fabs(io.MousePos.x - mPressPosition.x) > ClickSlop || std::fabs(io.MousePos.y - mPressPosition.y) > ClickSlop))
        {
            mPressPending = false;
        }
        if(ImGui::IsItemDeactivated() && mPressPending)
        {
            mPressPending = false;
            if(!mDrag.Active)
            {
                PickResult pick;
                std::string error;
                const float x = std::clamp(mPressPosition.x - origin.x, 0.0f, size.x - 1.0f);
                const float y = std::clamp(mPressPosition.y - origin.y, 0.0f, size.y - 1.0f);
                if(Pick(static_cast<uint32_t>(x), static_cast<uint32_t>(y), pick, error, &context.GetShownScene()))
                {
                    Json params = Json::object();
                    Json list = Json::array();
                    if(pick.Hit)
                    {
                        list.push_back(pick.Entity.ToString());
                    }
                    params["entities"] = std::move(list);
                    const std::vector<Uuid>& selection = context.GetSession().GetSelection();
                    if(io.KeyCtrl && pick.Hit)
                    {
                        const bool selected = std::find(selection.begin(), selection.end(), pick.Entity) != selection.end();
                        context.Run(selected ? "selection.remove" : "selection.add", std::move(params));
                    }
                    else if(!io.KeyCtrl && !(pick.Hit && selection.size() == 1 && selection.front() == pick.Entity) && !(!pick.Hit && selection.empty()))
                    {
                        context.Run("selection.set", std::move(params));
                    }
                }
            }
        }
    }

    void ViewportPanel::DrawGizmo(UiContext& context, const ImVec2& origin, const ImVec2& size)
    {
        const UiState& ui = context.GetUi();
        const EditorSession& session = context.GetSession();
        const ImGuiIO& io = ImGui::GetIO();
        const bool leftDown = ImGui::IsMouseDown(ImGuiMouseButton_Left);
        if(mDrag.Active && !leftDown)
        {
            mDrag.Active = false;
        }
        // No gizmo while a run or state preview is shown: the picture is not the editable document.
        const Entity target = findGizmoTarget(session);
        if(!ui.Overlays.Gizmo || ui.Gizmo.Operation == GizmoOperation::NONE || context.IsRunShown() || context.IsStatePreviewShown() || target == NullEntity)
        {
            mDrag.Active = false;
            return;
        }
        const Scene& scene = session.GetScene();
        const double width = static_cast<double>(size.x);
        const double height = static_cast<double>(size.y);
        GizmoShape shape;
        shape.Transform = makeViewportTransform(makeEditorView(ui.Camera, width / height), width, height);
        const Mat4 world = scene.GetWorldMatrix(target);
        shape.Origin = Vec3(world[3]);
        // Scaling goes along the entity's own axes whatever the space; a drag keeps the axes it started with.
        const bool local = ui.Gizmo.Space == GizmoSpace::LOCAL || ui.Gizmo.Operation == GizmoOperation::SCALE;
        for(int32_t i = 0; i < 3; ++i)
        {
            Vec3 unit(0.0);
            unit[i] = 1.0;
            shape.Axes[i] = local ? unitOr(Vec3(world[i]), unit) : unit;
        }
        const double worldPerPixel = getWorldPerPixel(shape.Transform, shape.Origin);
        if(!(worldPerPixel > 0.0))
        {
            return;
        }
        const bool rotate = ui.Gizmo.Operation == GizmoOperation::ROTATE;
        shape.Length = (rotate ? RingPixels : HandlePixels) * worldPerPixel;

        const auto toScreen = [&shape, &origin](const Vec3& point, ImVec2& screen)
        {
            double x = 0.0;
            double y = 0.0;
            double depth = 0.0;
            if(!projectToViewport(shape.Transform, point, x, y, depth))
            {
                return false;
            }
            screen = ImVec2(origin.x + static_cast<float>(x), origin.y + static_cast<float>(y));
            return true;
        };
        ImVec2 center;
        if(!toScreen(shape.Origin, center))
        {
            return;
        }

        // The handles' lines on screen, for drawing and for grabbing.
        std::vector<ImVec2> lines[3];
        ImVec2 grabPoints[3] = {center, center, center};
        for(uint32_t axis = 0; axis < 3; ++axis)
        {
            if(rotate)
            {
                const Vec3 u = shape.Axes[(axis + 1) % 3];
                const Vec3 v = shape.Axes[(axis + 2) % 3];
                for(uint32_t i = 0; i <= RingSegments; ++i)
                {
                    const double angle = 2.0 * Pi * static_cast<double>(i) / RingSegments;
                    ImVec2 point;
                    if(toScreen(shape.Origin + shape.Length * (std::cos(angle) * u + std::sin(angle) * v), point))
                    {
                        lines[axis].push_back(point);
                    }
                }
                //where an injected drag takes the ring: at 45 degrees between the two other axes
                toScreen(shape.Origin + shape.Length * 0.7071067811865476 * (u + v), grabPoints[axis]);
            }
            else
            {
                ImVec2 end;
                if(toScreen(shape.Origin + shape.Axes[axis] * shape.Length, end))
                {
                    lines[axis].push_back(center);
                    lines[axis].push_back(end);
                    grabPoints[axis] = end;
                }
            }
        }

        // Which handle is under the pointer.
        GizmoHandle hover = GizmoHandle::NONE;
        float nearest = GrabPixels;
        const bool inside = io.MousePos.x >= origin.x && io.MousePos.y >= origin.y && io.MousePos.x < origin.x + size.x && io.MousePos.y < origin.y + size.y;
        if(inside && !mDrag.Active)
        {
            if(ui.Gizmo.Operation == GizmoOperation::SCALE && std::fabs(io.MousePos.x - center.x) <= GrabPixels && std::fabs(io.MousePos.y - center.y) <= GrabPixels)
            {
                hover = GizmoHandle::UNIFORM;
                nearest = 0.0f;
            }
            for(uint32_t axis = 0; axis < 3 && hover != GizmoHandle::UNIFORM; ++axis)
            {
                for(uint64_t i = 0; i + 1 < lines[axis].size(); ++i)
                {
                    //the part of a straight handle next to the center belongs to no axis
                    const float distance = distanceToSegment(io.MousePos, lines[axis][i], lines[axis][i + 1]);
                    const bool nearCenter = !rotate && std::fabs(io.MousePos.x - center.x) <= GrabPixels && std::fabs(io.MousePos.y - center.y) <= GrabPixels;
                    if(distance < nearest && !nearCenter)
                    {
                        nearest = distance;
                        hover = static_cast<GizmoHandle>(static_cast<uint8_t>(GizmoHandle::X) + axis);
                    }
                }
            }
        }

        const double mouseX = static_cast<double>(io.MousePos.x - origin.x);
        const double mouseY = static_cast<double>(io.MousePos.y - origin.y);
        Ray pointer;
        unprojectFromViewport(shape.Transform, mouseX, mouseY, pointer.Origin, pointer.Direction);

        // Grab.
        if(!mDrag.Active && hover != GizmoHandle::NONE && ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.KeyAlt)
        {
            const TransformComponent* transform = scene.TryGet<TransformComponent>(target);
            const BodyComponent* body = scene.TryGet<BodyComponent>(target);
            const Entity parent = scene.GetParent(target);
            mDrag = GizmoDrag();
            mDrag.Active = true;
            mDrag.Handle = hover;
            mDrag.Operation = ui.Gizmo.Operation;
            mDrag.Entity = scene.GetId(target);
            mDrag.Grab = pointer;
            mDrag.Origin = shape.Origin;
            mDrag.AxisIndex = hover == GizmoHandle::UNIFORM ? 0u : static_cast<uint32_t>(hover) - static_cast<uint32_t>(GizmoHandle::X);
            mDrag.Axis = shape.Axes[mDrag.AxisIndex];
            mDrag.Length = shape.Length;
            mDrag.ParentWorld = parent != NullEntity ? scene.GetWorldMatrix(parent) : Mat4(1.0);
            mDrag.StartPosition = transform->Position;
            mDrag.StartRotation = transform->Rotation;
            mDrag.StartScale = transform->Scale;
            mDrag.StartX = static_cast<double>(io.MousePos.x);
            mDrag.StartY = static_cast<double>(io.MousePos.y);
            // A planar body turned about Z keeps its angle as a number (Body.angle): whole turns survive.
            if(body != nullptr && scene.GetSettings().Dimension == ModelDimension::PLANAR && mDrag.Operation == GizmoOperation::ROTATE && std::fabs(mDrag.Axis.z) > 0.999)
            {
                mDrag.PlanarAngle = true;
                const Quat q = glm::normalize(transform->Rotation);
                mDrag.StartAngle = body->UseAngle ? body->Angle : 2.0 * std::atan2(q.z, q.w);
            }
            mDragToken = context.NewMergeToken();
            mPressPending = false;
        }

        // Drag: one command per frame in which the pointer moved, all with the drag's merge token.
        if(mDrag.Active && (io.MouseDelta.x != 0.0f || io.MouseDelta.y != 0.0f))
        {
            const GizmoSettings& gizmo = ui.Gizmo;
            Json params = Json::object();
            params["entity"] = mDrag.Entity.ToString();
            params["merge"] = mDragToken;
            if(mDrag.Operation == GizmoOperation::TRANSLATE)
            {
                double distance = 0.0;
                if(gizmoTranslation(mDrag.Origin, mDrag.Axis, mDrag.Grab, pointer, gizmo.Snap, gizmo.TranslateSnap, distance))
                {
                    //the step in the parent's coordinates, added to the position the drag started from
                    const Vec3 step = Vec3(glm::inverse(mDrag.ParentWorld) * glm::dvec4(mDrag.Axis * distance, 0.0));
                    params["component"] = "Transform";
                    params["field"] = "position";
                    params["value"] = vec3Json(mDrag.StartPosition + step);
                    context.Run("field.set", std::move(params));
                }
            }
            else if(mDrag.Operation == GizmoOperation::ROTATE)
            {
                double angle = 0.0;
                if(gizmoRotation(mDrag.Origin, mDrag.Axis, mDrag.Grab, pointer, mDrag.Length, gizmo.Snap, gizmo.RotateSnap, angle))
                {
                    if(mDrag.PlanarAngle)
                    {
                        params["angle"] = mDrag.StartAngle + (mDrag.Axis.z > 0.0 ? angle : -angle);
                        context.Run("body.set_angle", std::move(params));
                    }
                    else
                    {
                        //the turn about the world axis, expressed in the parent's coordinates
                        Mat4 parentRotation = mDrag.ParentWorld;
                        parentRotation[3] = glm::dvec4(0.0, 0.0, 0.0, 1.0);
                        for(int32_t c = 0; c < 3; ++c)
                        {
                            Vec3 unit(0.0);
                            unit[c] = 1.0;
                            parentRotation[c] = glm::dvec4(unitOr(Vec3(parentRotation[c]), unit), 0.0);
                        }
                        const Quat parent = glm::normalize(glm::quat_cast(parentRotation));
                        const Quat turned = glm::normalize(glm::inverse(parent) * glm::angleAxis(angle, mDrag.Axis) * parent * glm::normalize(mDrag.StartRotation));
                        params["component"] = "Transform";
                        params["field"] = "rotation";
                        params["value"] = Json::array({turned.w, turned.x, turned.y, turned.z});
                        context.Run("field.set", std::move(params));
                    }
                }
            }
            else if(mDrag.Operation == GizmoOperation::SCALE)
            {
                Vec3 scale = mDrag.StartScale;
                bool valid = false;
                if(mDrag.Handle == GizmoHandle::UNIFORM)
                {
                    //to the right and upwards grows, a hundred pixels double
                    const double travel = (static_cast<double>(io.MousePos.x) - mDrag.StartX) - (static_cast<double>(io.MousePos.y) - mDrag.StartY);
                    double factor = std::exp2(travel / 100.0);
                    if(gizmo.Snap && gizmo.ScaleSnap > 0.0)
                    {
                        factor = std::max(snapValue(factor, gizmo.ScaleSnap, true), gizmo.ScaleSnap);
                    }
                    scale *= factor;
                    valid = true;
                }
                else
                {
                    double factor = 1.0;
                    if(gizmoScale(mDrag.Origin, mDrag.Axis, mDrag.Grab, pointer, gizmo.Snap, gizmo.ScaleSnap, factor) && factor > 0.0)
                    {
                        scale[static_cast<int32_t>(mDrag.AxisIndex)] *= factor;
                        valid = true;
                    }
                }
                if(valid)
                {
                    params["component"] = "Transform";
                    params["field"] = "scale";
                    params["value"] = vec3Json(scale);
                    context.Run("field.set", std::move(params));
                }
            }
        }

        // Draw, clipped to the picture, and record the handles.
        ImDrawList* drawList = ImGui::GetWindowDrawList();
        drawList->PushClipRect(origin, ImVec2(origin.x + size.x, origin.y + size.y), true);
        for(uint32_t axis = 0; axis < 3; ++axis)
        {
            const GizmoHandle handle = static_cast<GizmoHandle>(static_cast<uint8_t>(GizmoHandle::X) + axis);
            const bool lit = (mDrag.Active && mDrag.Handle == handle) || (!mDrag.Active && hover == handle);
            const ImU32 color = lit ? ActiveColor : HandleColors[axis];
            if(lines[axis].size() >= 2)
            {
                drawList->AddPolyline(lines[axis].data(), static_cast<int32_t>(lines[axis].size()), color, lit ? 3.5f : 2.5f);
                const ImVec2 end = grabPoints[axis];
                if(ui.Gizmo.Operation == GizmoOperation::TRANSLATE)
                {
                    drawList->AddCircleFilled(end, 5.5f, color);
                }
                else if(ui.Gizmo.Operation == GizmoOperation::SCALE)
                {
                    drawList->AddRectFilled(ImVec2(end.x - 5.0f, end.y - 5.0f), ImVec2(end.x + 5.0f, end.y + 5.0f), color);
                }
                else
                {
                    drawList->AddCircleFilled(end, 4.0f, color);
                }
                //a handle that ends outside the picture cannot be taken there
                const bool reachable = end.x >= origin.x && end.y >= origin.y && end.x < origin.x + size.x && end.y < origin.y + size.y;
                context.ItemRect(HandleNames[axis], ImVec2(end.x - 6.0f, end.y - 6.0f), ImVec2(end.x + 6.0f, end.y + 6.0f), reachable, true);
            }
        }
        if(ui.Gizmo.Operation == GizmoOperation::SCALE)
        {
            const bool lit = (mDrag.Active && mDrag.Handle == GizmoHandle::UNIFORM) || (!mDrag.Active && hover == GizmoHandle::UNIFORM);
            drawList->AddRectFilled(ImVec2(center.x - 6.0f, center.y - 6.0f), ImVec2(center.x + 6.0f, center.y + 6.0f), lit ? ActiveColor : UniformColor);
            context.ItemRect("viewport/gizmo/uniform", ImVec2(center.x - 6.0f, center.y - 6.0f), ImVec2(center.x + 6.0f, center.y + 6.0f), true, true);
        }
        else
        {
            drawList->AddCircleFilled(center, 3.5f, UniformColor);
        }
        drawList->PopClipRect();
    }

    uint64_t ViewportPanel::ComputeStateKey(const UiContext& context) const
    {
        const EditorSession& session = context.GetSession();
        const UiState& ui = context.GetUi();
        SimRunner& runner = mSession.GetSimRunner();
        uint64_t hash = 14695981039346656037ull;
        hashValue(hash, &session.GetScene());
        hashValue(hash, session.GetChangeCount());
        hashValue(hash, runner.GetScene());
        hashValue(hash, runner.GetStepCount());
        hashValue(hash, static_cast<uint32_t>(runner.GetState()));
        //a playback: its copy of the scene and the sample it shows; trails also follow the recording's length
        hashValue(hash, session.GetPlaybackScene());
        hashValue(hash, session.GetPlayback().Active);
        hashValue(hash, session.GetPlayback().Sample);
        hashValue(hash, session.GetResults().get());
        hashValue(hash, ui.States.PreviewInViewport);
        hashValue(hash, ui.States.SelectedState);
        hashValue(hash, context.GetStatePreviewSerial());
        hashValue(hash, ui.Overlays.Trails);
        hashValue(hash, ui.Overlays.TrailSamples);
        //the collider wireframes and contact markers follow the scene shown (the keys above: the document's
        //changes, the run's step, the playback's sample, the assets) and these two switches
        hashValue(hash, ui.Overlays.Colliders);
        hashValue(hash, ui.Overlays.Contacts);
        hashValue(hash, ui.Overlays.MeshShapesOpacity);
        hashValue(hash, ui.Camera.Target);
        hashValue(hash, ui.Camera.Yaw);
        hashValue(hash, ui.Camera.Pitch);
        hashValue(hash, ui.Camera.Distance);
        hashValue(hash, ui.Camera.FieldOfView);
        const uint32_t flags = (ui.Camera.Orthographic ? 1u : 0u) | (ui.Overlays.Grid ? 2u : 0u) | (ui.Overlays.Axes ? 4u : 0u) | (ui.Overlays.Glyphs ? 8u : 0u) | (ui.Overlays.Links ? 16u : 0u) | (ui.Overlays.Outline ? 32u : 0u) | (ui.Overlays.SceneGlyphs ? 64u : 0u) | (static_cast<uint32_t>(ui.Debug) << 8) | (static_cast<uint32_t>(ui.Overlays.Mechanism) << 16);
        hashValue(hash, flags);
        hashValue(hash, mWidth);
        hashValue(hash, mHeight);
        hashValue(hash, mPanelWidth);
        hashValue(hash, mPanelHeight);
        //the graphics quality: a change of any setting draws the picture again
        const RenderQuality& quality = ui.Quality;
        hashValue(hash, quality.Shadows);
        hashValue(hash, quality.ShadowMapSize);
        hashValue(hash, quality.ShadowCascades);
        hashValue(hash, quality.Filter);
        hashValue(hash, quality.ShadowBlockerTaps);
        hashValue(hash, quality.ShadowFilterTaps);
        hashValue(hash, quality.AmbientOcclusion);
        hashValue(hash, quality.Ao);
        hashValue(hash, quality.Aa);
        hashValue(hash, quality.ResolutionScale);
        hashValue(hash, session.GetAssets().GetGeneration());
        return hash;
    }

    void ViewportPanel::Render(const UiContext& context)
    {
        if(!mVisible || mFailed || mTarget == nullptr)
        {
            return;
        }
        if(mRenderer == nullptr)
        {
            mRenderer = SceneRenderer::Create(mApplication.GetDevice(), mApplication.GetShaderLibrary(), mSession.GetAssets());
            if(mRenderer == nullptr)
            {
                mFailed = true;
                logError("editor", "the scene cannot be drawn: the renderer could not be created");
                return;
            }
            // A model without lights is still shown with shape; the picking buffer is always there.
            mRenderer->GetSettings().HeadlightWithoutLights = true;
            mRenderer->GetSettings().EntityIds = true;
        }
        // The picture stays as it is while nothing it shows has changed.
        const uint64_t key = ComputeStateKey(context);
        if(mHasPicture && key == mDrawnKey && !mContinuous)
        {
            return;
        }
        const Scene& scene = context.GetShownScene();
        const UiState& ui = context.GetUi();
        // the panel's shape, which view.project and the gizmo use: the picture is shown at the panel's size
        const RenderView view = makeEditorView(ui.Camera, static_cast<double>(mPanelWidth) / static_cast<double>(mPanelHeight));

        // The selection with its descendants, in the scene that is shown.
        std::vector<Entity> selected;
        for(const Uuid& id : context.GetSession().GetSelection())
        {
            const Entity entity = scene.FindEntity(id);
            if(entity != NullEntity)
            {
                const std::vector<Entity> subtree = scene.GetSubtree(entity);
                selected.insert(selected.end(), subtree.begin(), subtree.end());
            }
        }
        std::sort(selected.begin(), selected.end());
        selected.erase(std::unique(selected.begin(), selected.end()), selected.end());

        SceneRenderSettings& settings = mRenderer->GetSettings();
        applyQuality(ui.Quality, settings, mApplication.GetDeviceManager().GetSampleCounts());
        settings.Outline = ui.Overlays.Outline && !selected.empty();
        settings.SuppressBodyMeshes = suppressesBodyMeshes(ui.Overlays.Mechanism);
        switch(ui.Debug)
        {
        case DebugView::FINAL:
            settings.DebugView = SceneDebugView::NONE;
            break;
        case DebugView::AMBIENT_OCCLUSION:
            settings.DebugView = SceneDebugView::AMBIENT_OCCLUSION;
            break;
        case DebugView::NORMALS:
            settings.DebugView = SceneDebugView::NORMALS;
            break;
        case DebugView::SHADOW_CASCADES:
            settings.DebugView = SceneDebugView::SHADOW_CASCADES;
            break;
        case DebugView::ENTITY_IDS:
            settings.DebugView = SceneDebugView::ENTITY_IDS;
            break;
        }
        mRenderer->SetHighlighted(selected);
        // glyphs and lines keep their size on screen at every resolution scale: the picture's pixels per panel pixel
        const double pixelScale = static_cast<double>(mHeight) / static_cast<double>(mPanelHeight);
        buildSceneOverlay(scene, ui.Overlays, ui.Camera, view, mWidth, mHeight, selected, mOverlay, pixelScale);
        // The trails of the points of interest, up to the sample shown: the playback's, or the newest of a run.
        if(context.IsRunShown() && mSession.GetResults() != nullptr && mSession.GetResults()->GetSampleCount() > 0)
        {
            const uint32_t last = context.IsPlaybackShown() ? mSession.GetPlayback().Sample : mSession.GetResults()->GetSampleCount() - 1;
            buildTrailOverlay(mSession, ui.Overlays, view, mWidth, mHeight, last, mOverlay, pixelScale);
        }
        // The colliders and contacts of the collision world that belongs to what is shown.
        mColliderMessage.clear();
        if(ui.Overlays.Colliders || ui.Overlays.Contacts)
        {
            const ColliderOverlayData& collision = mSession.GetColliderOverlay().Get(mSession, ui.Overlays.Colliders, ui.Overlays.Contacts, context.IsStatePreviewShown() ? &scene : nullptr, context.GetStatePreviewSerial());
            buildColliderOverlay(collision, scene, view, mWidth, mHeight, selected, mOverlay, pixelScale);
            mColliderMessage = collision.Message;
        }
        // The mechanism's shapes, sized by the document's extent (as the exported program sizes them by its pack's).
        buildSceneShapes(scene, computeMechanismExtent(context.GetScene()), ui.Overlays, mShapes);
        mRenderer->SetOverlay(&mOverlay);
        mRenderer->SetGeneratedDraws(mShapes);
        const bool drawn = mRenderer->Render(mApplication.GetCommandList(), scene, view, mTarget->GetFramebuffer());
        mRenderer->SetOverlay(nullptr);
        mRenderer->SetGeneratedDraws({});
        if(drawn)
        {
            ++mRenderedFrames;
            mDrawnKey = key;
            mHasPicture = true;
        }
    }

    bool ViewportPanel::Capture(Image& image, std::string& error)
    {
        if(mTarget == nullptr || !mHasPicture)
        {
            error = "the viewport has drawn no picture yet: open the panel 'viewport' and execute ui.frames";
            return false;
        }
        std::optional<Image> read = readTexture(mApplication.GetDevice(), mTarget->GetColorTexture());
        if(!read.has_value())
        {
            error = "the viewport's picture could not be read back";
            return false;
        }
        image = std::move(*read);
        return true;
    }

    bool ViewportPanel::Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error, const Scene* shownScene)
    {
        result = PickResult();
        nvrhi::ITexture* ids = mRenderer != nullptr && mHasPicture ? mRenderer->GetFrameGraph().GetTexture(EntityIdTargetName) : nullptr;
        if(ids == nullptr)
        {
            error = "the viewport has drawn no picture yet: open the panel 'viewport' and execute ui.frames";
            return false;
        }
        if(x >= mPanelWidth || y >= mPanelHeight)
        {
            error = "the pixel is outside the viewport's picture";
            return false;
        }
        // the pixel of the drawn picture under the centre of the shown one (they differ by the resolution scale; the
        // same pixel when they do not)
        const uint32_t pictureX = std::min(static_cast<uint32_t>((2 * static_cast<uint64_t>(x) + 1) * mWidth / (2 * static_cast<uint64_t>(mPanelWidth))), mWidth - 1);
        const uint32_t pictureY = std::min(static_cast<uint32_t>((2 * static_cast<uint64_t>(y) + 1) * mHeight / (2 * static_cast<uint64_t>(mPanelHeight))), mHeight - 1);
        const std::optional<std::array<uint32_t, 2>> pixel = readTexturePixelUint(mApplication.GetDevice(), ids, pictureX, pictureY);
        if(!pixel.has_value())
        {
            error = "the viewport's picking buffer could not be read back";
            return false;
        }
        // The picture shows playback, the run's copy, state preview, or the document; all share the same UUIDs.
        SimRunner& runner = mSession.GetSimRunner();
        const Scene& scene = shownScene != nullptr ? *shownScene : (runner.GetScene() != nullptr ? *runner.GetScene() : mSession.GetScene());
        const Entity entity = decodeEntityId((*pixel)[0]);
        if(entity != NullEntity && scene.IsValid(entity))
        {
            result.Hit = true;
            result.Entity = scene.GetId(entity);
        }
        return true;
    }

    uint64_t ViewportPanel::GetRenderedFrames() const
    {
        return mRenderedFrames;
    }

    void ViewportPanel::SetContinuous(bool continuous)
    {
        mContinuous = continuous;
    }

    SceneRenderer* ViewportPanel::GetRenderer()
    {
        return mRenderer.get();
    }
}
