#include "panels.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include <imgui.h>

#include "mse/app/theme.h"
#include "mse/core/json.h"
#include "mse/editor/exporter.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/components.h"
#include "ui/icons.h"
#include "ui/widgets.h"

namespace mse::editor
{
    namespace
    {
        constexpr float SwitchWidth = 30.0f;
        constexpr float SwitchHeight = 16.0f;

        bool parseInt64(const std::string& text, int64_t& value)
        {
            if(text.empty())
            {
                return false;
            }
            const char* begin = text.data();
            const char* end = begin + text.size();
            const auto [ptr, ec] = std::from_chars(begin, end, value);
            return ec == std::errc() && ptr == end;
        }

        bool parseDouble(const std::string& text, double& value)
        {
            if(text.empty())
            {
                return false;
            }
            char* end = nullptr;
            value = std::strtod(text.c_str(), &end);
            return end != text.c_str() && *end == '\0' && std::isfinite(value);
        }

        std::string trimCopy(std::string_view sv)
        {
            size_t b = 0;
            while(b < sv.size() && (sv[b] == ' ' || sv[b] == '\t' || sv[b] == '\r' || sv[b] == '\n'))
            {
                ++b;
            }
            size_t e = sv.size();
            while(e > b && (sv[e - 1] == ' ' || sv[e - 1] == '\t' || sv[e - 1] == '\r' || sv[e - 1] == '\n'))
            {
                --e;
            }
            return std::string(sv.substr(b, e - b));
        }

        std::vector<std::string> splitIncludeList(std::string_view text)
        {
            std::vector<std::string> items;
            size_t start = 0;
            while(start <= text.size())
            {
                size_t sep = text.find_first_of(",;\n", start);
                if(sep == std::string_view::npos)
                {
                    sep = text.size();
                }
                const std::string token = trimCopy(text.substr(start, sep - start));
                if(!token.empty())
                {
                    items.push_back(token);
                }
                if(sep == text.size())
                {
                    break;
                }
                start = sep + 1;
            }
            return items;
        }

        // Clipped muted label above a field so narrow left docks never overflow horizontally.
        void drawFieldLabel(const char* label, float width = -1.0f)
        {
            const float avail = width > 0.0f ? width : std::max(ImGui::GetContentRegionAvail().x, 1.0f);
            const ImVec2 pos = ImGui::GetCursorScreenPos();
            const float h = ImGui::GetTextLineHeight();
            ImGui::Dummy(ImVec2(avail, h));
            ImDrawList* draw = ImGui::GetWindowDrawList();
            draw->PushClipRect(pos, ImVec2(pos.x + avail, pos.y + h + 2.0f), true);
            draw->AddText(pos, getThemeColors().TextSecondary, label);
            draw->PopClipRect();
        }

        // Full-width single-line text field with label above. Returns true when committed or edited live.
        bool drawStackedTextField(UiContext& context, const char* itemName, const char* imguiId, const char* label, std::string& text, const char* hint = nullptr)
        {
            drawFieldLabel(label);
            std::string committed;
            bool changed = false;
            const bool didCommit = context.TextField(itemName, imguiId, text, committed, -1.0f);
            if(didCommit)
            {
                text = committed;
                changed = true;
            }
            if(const char* live = context.GetLiveText(itemName))
            {
                if(text != live)
                {
                    text = live;
                    changed = true;
                }
            }
            if(hint != nullptr && text.empty())
            {
                const ImVec2 min = ImGui::GetItemRectMin();
                const ImVec2 max = ImGui::GetItemRectMax();
                const ImGuiStyle& style = ImGui::GetStyle();
                ImDrawList* draw = ImGui::GetWindowDrawList();
                draw->PushClipRect(min, max, true);
                draw->AddText(ImVec2(min.x + style.FramePadding.x, min.y + style.FramePadding.y), getThemeColors().TextDisabled, hint);
                draw->PopClipRect();
            }
            return changed;
        }

        // Narrow-width-safe pill toggle row: strictly bounded to GetContentRegionAvail().x so cut == 0 at any scale.
        bool drawToggleRow(UiContext& context, std::string_view itemName, const char* label, bool& value, const char* tooltip = nullptr, bool enabled = true)
        {
            const ThemeColors& colors = getThemeColors();
            const float scale = getThemeScale();
            const ImGuiStyle& style = ImGui::GetStyle();
            const float avail = std::max(ImGui::GetContentRegionAvail().x, 1.0f);
            const float h = ImGui::GetFrameHeight();
            const std::string id = "##" + std::string(itemName);

            ImGui::BeginDisabled(!enabled);
            const bool pressed = ImGui::InvisibleButton(id.c_str(), ImVec2(avail, h));
            ImGui::EndDisabled();
            if(pressed)
            {
                value = !value;
            }
            const bool hovered = enabled && ImGui::IsItemHovered();
            const ImVec2 min = ImGui::GetItemRectMin();
            const ImVec2 max = ImGui::GetItemRectMax();
            context.Item(itemName, value ? "true" : "false", enabled);

            ImDrawList* draw = ImGui::GetWindowDrawList();
            const float middle = 0.5f * (min.y + max.y);
            const float sw = SwitchWidth * scale;
            const float sh = SwitchHeight * scale;
            const ImVec2 trackMin(min.x, middle - 0.5f * sh);
            const ImVec2 trackMax(min.x + sw, middle + 0.5f * sh);
            const ImU32 trackCol = !enabled ? colors.BgButton : (value ? colors.Accent : (hovered ? colors.BgButtonHover : colors.BgButtonActive));
            draw->AddRectFilled(trackMin, trackMax, trackCol, 0.5f * sh);
            const float radius = 0.5f * sh - 2.0f * scale;
            const float knobX = value ? trackMax.x - radius - 2.0f * scale : trackMin.x + radius + 2.0f * scale;
            draw->AddCircleFilled(ImVec2(knobX, middle), radius, enabled ? colors.TextOnAccent : colors.TextDisabled);

            const float textX = trackMax.x + style.ItemInnerSpacing.x + 2.0f * scale;
            if(textX < max.x)
            {
                const float textY = middle - 0.5f * ImGui::GetTextLineHeight();
                draw->PushClipRect(ImVec2(textX, min.y), max, true);
                draw->AddText(ImVec2(textX, textY), enabled ? colors.TextPrimary : colors.TextDisabled, label);
                draw->PopClipRect();
            }

            if(tooltip != nullptr && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::BeginTooltip();
                ImGui::PushTextWrapPos(280.0f * scale);
                ImGui::TextUnformatted(tooltip);
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
            return pressed;
        }

        // Full-width N-way equal-width segmented control strictly inside GetContentRegionAvail().x.
        template <size_t N>
        bool drawEqualSegments(UiContext& context, std::string_view groupName, const std::array<const char*, N>& itemNames, const std::array<const char*, N>& labels, const std::array<const char*, N>& values, const std::array<const char*, N>& tooltips, uint32_t& selected)
        {
            const ThemeColors& colors = getThemeColors();
            const float scale = getThemeScale();
            const float avail = std::max(ImGui::GetContentRegionAvail().x, static_cast<float>(N) * 16.0f);
            const float h = ImGui::GetFrameHeight();
            const ImVec2 origin = ImGui::GetCursorScreenPos();
            const float segW = avail / static_cast<float>(N);
            const float rounding = 4.0f * scale;
            ImDrawList* draw = ImGui::GetWindowDrawList();

            draw->AddRectFilled(origin, ImVec2(origin.x + avail, origin.y + h), colors.BgButton, rounding);
            bool changed = false;
            for(size_t i = 0; i < N; ++i)
            {
                const float x0 = origin.x + segW * static_cast<float>(i);
                const float x1 = (i + 1u == N) ? (origin.x + avail) : (origin.x + segW * static_cast<float>(i + 1u));
                ImGui::SetCursorScreenPos(ImVec2(x0, origin.y));
                const std::string id = "##" + std::string(itemNames[i]);
                if(ImGui::InvisibleButton(id.c_str(), ImVec2(std::max(x1 - x0, 1.0f), h)))
                {
                    if(selected != static_cast<uint32_t>(i))
                    {
                        selected = static_cast<uint32_t>(i);
                        changed = true;
                    }
                }
                const bool active = selected == static_cast<uint32_t>(i);
                const bool hovered = ImGui::IsItemHovered();
                context.Item(itemNames[i], labels[i], true);

                const float segRound = std::max(rounding - 1.0f, 1.0f);
                if(active)
                {
                    draw->AddRectFilled(ImVec2(x0 + 1.0f, origin.y + 1.0f), ImVec2(x1 - 1.0f, origin.y + h - 1.0f), colors.Accent, segRound);
                }
                else if(hovered)
                {
                    draw->AddRectFilled(ImVec2(x0 + 1.0f, origin.y + 1.0f), ImVec2(x1 - 1.0f, origin.y + h - 1.0f), colors.BgButtonHover, segRound);
                }
                if(i > 0)
                {
                    draw->AddLine(ImVec2(x0, origin.y + 3.0f * scale), ImVec2(x0, origin.y + h - 3.0f * scale), colors.BorderSubtle);
                }

                const ImVec2 textSize = ImGui::CalcTextSize(labels[i]);
                const float tx = std::max(x0 + 3.0f * scale, 0.5f * (x0 + x1 - textSize.x));
                const float ty = origin.y + 0.5f * (h - textSize.y);
                draw->PushClipRect(ImVec2(x0 + 2.0f * scale, origin.y), ImVec2(x1 - 2.0f * scale, origin.y + h), true);
                draw->AddText(ImVec2(tx, ty), active ? colors.TextOnAccent : colors.TextPrimary, labels[i]);
                draw->PopClipRect();

                if(tooltips[i] != nullptr && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::BeginTooltip();
                    ImGui::PushTextWrapPos(280.0f * scale);
                    ImGui::TextUnformatted(tooltips[i]);
                    ImGui::PopTextWrapPos();
                    ImGui::EndTooltip();
                }
            }
            draw->AddRect(origin, ImVec2(origin.x + avail, origin.y + h), colors.BorderSubtle, rounding);
            ImGui::SetCursorScreenPos(ImVec2(origin.x, origin.y + h + ImGui::GetStyle().ItemSpacing.y));
            const std::string_view chosenValue = selected < N ? std::string_view(values[selected]) : std::string_view();
            context.ItemRect(groupName, origin, ImVec2(origin.x + avail, origin.y + h), true, true, chosenValue);
            return changed;
        }
    }

    std::string ExportPanel::DefaultPathForMode(const std::filesystem::path& docPath, const std::string& baseName, TargetMode mode) const
    {
        std::filesystem::path base = docPath;
        if(!base.empty())
        {
            base = base.parent_path() / (baseName.empty() ? std::string("scene") : baseName);
        }
        else
        {
            base = baseName.empty() ? std::string("scene") : baseName;
        }
        switch(mode)
        {
        case TargetMode::RUNTIME:
#ifdef _WIN32
            return base.string() + ".exe";
#else
            return base.string();
#endif
        case TargetMode::LIBRARY:
            return base.string() + "_sdk";
        case TargetMode::PACK:
            return base.string() + ".msimpak";
        }
        return base.string();
    }

    void ExportPanel::UpdateAutoPath(const std::filesystem::path& docPath)
    {
        if(!mPathEdited)
        {
            mPath = DefaultPathForMode(docPath, mName, mTarget);
        }
    }

    void ExportPanel::SyncFromSession(const EditorSession& session, bool forceReset)
    {
        const std::filesystem::path& docPath = session.GetPath();
        const Scene* scenePtr = &session.GetScene();
        if(!forceReset && mInitialized && docPath == mLastDocPath && scenePtr == mLastScene)
        {
            return;
        }
        mInitialized = true;
        mLastDocPath = docPath;
        mLastScene = scenePtr;

        const std::string stem = docPath.stem().string();
        mName = stem.empty() ? std::string("scene") : stem;
        if(forceReset || !mTitleEdited)
        {
            mTitle = mName;
            mTitleEdited = false;
        }
        if(forceReset || !mIdentifierEdited)
        {
            mIdentifier = sanitizeCIdentifier(mName);
            mIdentifierEdited = false;
        }
        if(forceReset || !mPathEdited)
        {
            mPath = DefaultPathForMode(docPath, mName, mTarget);
            mPathEdited = false;
        }
        if(forceReset)
        {
            mResultText.clear();
            mResultFailed = false;
            mOverwrite = false;
        }
    }

    void ExportPanel::SetOutputPath(const std::string& path)
    {
        if(!path.empty())
        {
            mPath = path;
            mPathEdited = true;
        }
    }

    void ExportPanel::Draw(UiContext& context, bool& open, ImGuiID leftDock, bool& browseRequested)
    {
        browseRequested = false;
        SyncFromSession(context.GetSession(), false);

        // Consume watched export outcome even if the user switched tabs while the command ran.
        CommandOutcome outcome;
        if(mAwaitingExport && context.TakeOutcome(outcome))
        {
            mAwaitingExport = false;
            mResultFailed = outcome.Status != CommandStatus::OK;
            if(mResultFailed)
            {
                mResultText = outcome.Error;
            }
            else
            {
                const auto intMember = [](const Json& obj, const char* key) -> int64_t
                {
                    int64_t v = 0;
                    if(const Json* m = jsonFind(obj, key))
                    {
                        jsonToInt(*m, v);
                    }
                    return v;
                };
                const auto arraySize = [](const Json& obj, const char* key) -> uint64_t
                {
                    const Json* m = jsonFind(obj, key);
                    return (m != nullptr && m->is_array()) ? static_cast<uint64_t>(m->size()) : 0u;
                };
                std::string written;
                if(const Json* p = jsonFind(outcome.Result, "path"))
                {
                    jsonToString(*p, written);
                }

                if(const Json* files = jsonFind(outcome.Result, "files"); files != nullptr && files->is_array())
                {
                    bool sdkBundled = false;
                    if(const Json* sb = jsonFind(outcome.Result, "sdk_bundled"))
                    {
                        jsonToBool(*sb, sdkBundled);
                    }
                    mResultText = "Exported " + written + ": " + std::to_string(files->size()) + " files, " + std::to_string(intMember(outcome.Result, "total_bytes")) + " bytes" + (sdkBundled ? " (SDK bundled)" : "");
                    if(const Json* rep = jsonFind(outcome.Result, "report"))
                    {
                        if(const Json* warns = jsonFind(*rep, "warnings"); warns != nullptr && warns->is_array() && !warns->empty())
                        {
                            std::string first;
                            jsonToString(warns->front(), first);
                            mResultText += "; warnings: " + std::to_string(warns->size()) + " (" + first + ")";
                        }
                    }
                }
                else
                {
                    const bool program = jsonFind(outcome.Result, "total_bytes") != nullptr;
                    mResultText = "Wrote " + written + ": " + std::to_string(program ? intMember(outcome.Result, "total_bytes") : intMember(outcome.Result, "bytes")) + " bytes"
                                  + (program ? " (the pack: " + std::to_string(intMember(outcome.Result, "bytes")) + " bytes)" : std::string())
                                  + ", " + std::to_string(arraySize(outcome.Result, "entries")) + " entries";
                    if(const Json* warns = jsonFind(outcome.Result, "warnings"); warns != nullptr && warns->is_array() && !warns->empty())
                    {
                        std::string first;
                        jsonToString(warns->front(), first);
                        mResultText += "; warnings: " + std::to_string(warns->size()) + " (" + first + ")";
                    }
                }
                mOverwrite = false;
            }
        }

        if(leftDock != 0)
        {
            ImGui::SetNextWindowDockID(leftDock, ImGuiCond_FirstUseEver);
        }
        const PanelInfo& panel = getPanels()[static_cast<uint32_t>(PanelId::EXPORT)];
        const bool shown = ImGui::Begin(panel.Window, &open);
        if(!shown)
        {
            ImGui::End();
            return;
        }
        const ImVec2 winPos = ImGui::GetWindowPos();
        const ImVec2 winSize = ImGui::GetWindowSize();
        context.ItemRect("export", winPos, ImVec2(winPos.x + winSize.x, winPos.y + winSize.y), true, true);

        const float scale = getThemeScale();
        const ImGuiStyle& style = ImGui::GetStyle();
        const ThemeColors& colors = getThemeColors();

        // Top target selector bar (always visible)
        {
            uint32_t modeIndex = static_cast<uint32_t>(mTarget);
            const std::array<const char*, 3> items = {"export/target/runtime", "export/target/library", "export/target/pack"};
            const std::array<const char*, 3> labels = {"Program", "C/C++", "Pack"};
            const std::array<const char*, 3> values = {"runtime", "library", "pack"};
            const std::array<const char*, 3> tips = {
                "Standalone executable (msim-runtime + embedded scene pack)",
                "C/C++ library + headers + CMake SDK project",
                "Self-contained .msimpak scene pack"
            };
            if(drawEqualSegments(context, "export/target", items, labels, values, tips, modeIndex))
            {
                mTarget = static_cast<TargetMode>(modeIndex);
                UpdateAutoPath(context.GetSession().GetPath());
            }
        }

        // Compute footer height dynamically so the primary Export action stays anchored cleanly at the bottom.
        const float footerAvailW = std::max(ImGui::GetContentRegionAvail().x, 40.0f);
        float resultHeight = 0.0f;
        if(!mResultText.empty())
        {
            const ImVec2 wrapped = ImGui::CalcTextSize(mResultText.c_str(), mResultText.c_str() + mResultText.size(), false, footerAvailW - 12.0f * scale);
            resultHeight = std::min(wrapped.y + 12.0f * scale, 96.0f * scale) + style.ItemSpacing.y;
        }
        const float footerHeight = ImGui::GetTextLineHeight() + ImGui::GetFrameHeight() + resultHeight + style.ItemSpacing.y * 3.0f + 8.0f * scale;

        ImGui::BeginChild("##export-body", ImVec2(0.0f, -footerHeight), ImGuiChildFlags_None);

        // --- 1. Target & Output ---
        if(ui::sectionHeader(context, "export/sec/target", ui::Icon::EXPORT, "Target & Output", true, false) != ui::SectionState::CLOSED)
        {
            if(drawStackedTextField(context, "export/name", "##exp_name", "Name", mName, "scene"))
            {
                if(!mTitleEdited)
                {
                    mTitle = mName.empty() ? std::string("scene") : mName;
                }
                if(!mIdentifierEdited)
                {
                    mIdentifier = sanitizeCIdentifier(mName);
                }
                UpdateAutoPath(context.GetSession().GetPath());
            }

            // Output path + compact browse button strictly fitting within avail width
            drawFieldLabel(mTarget == TargetMode::LIBRARY ? "Output directory" : "Output path");
            {
                const float avail = std::max(ImGui::GetContentRegionAvail().x, 40.0f);
                const float btnW = ImGui::GetFrameHeight();
                const float inputW = std::max(avail - btnW - style.ItemSpacing.x, 32.0f);
                std::string committed;
                if(context.TextField("export/path", "##exp_path", mPath, committed, inputW))
                {
                    mPath = committed;
                    mPathEdited = true;
                }
                if(const char* live = context.GetLiveText("export/path"))
                {
                    if(mPath != live)
                    {
                        mPath = live;
                        mPathEdited = true;
                    }
                }
                ImGui::SameLine();
                if(ImGui::Button("...##exp_browse", ImVec2(btnW, btnW)))
                {
                    browseRequested = true;
                }
                context.Item("export/browse", "Browse");
                if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("Choose output path");
                }
            }

            drawToggleRow(context, "export/overwrite", "Overwrite existing", mOverwrite, "Replace existing output files or non-empty library folder.");

            if(mTarget == TargetMode::RUNTIME)
            {
                drawStackedTextField(context, "export/runtime_binary", "##exp_rtbin", "Runtime binary (optional)", mRuntimeBinary, "Default (current OS msim-runtime)");
            }
        }

        // --- 2. Execution & Real-Time ---
        if(ui::sectionHeader(context, "export/sec/execution", ui::Icon::PLAY, "Execution & Real-Time", true, false) != ui::SectionState::CLOSED)
        {
            drawStackedTextField(context, "export/speed", "##exp_speed", "Speed multiplier", mSpeed, "1.0");
            drawToggleRow(context, "export/start_paused", "Start paused", mStartPaused, "Start windowed runtime paused at t = 0 (ignored in headless mode).");
            drawToggleRow(context, "export/infinite", "Infinite play", mInfinite, "Run continuously without stopping at end_time.");
            drawToggleRow(context, "export/loop", "Loop on finish", mLoop, mInfinite ? "Disabled while Infinite play is active." : "Automatically restart simulation when it reaches end_time.", !mInfinite);
            drawToggleRow(context, "export/record", "Record samples", mRecord, "Record frames and contact events in memory (turn off for O(1) memory while external outputs and SDK signals keep running).");
            if(mInfinite && mRecord)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextUnformatted("Recording pauses automatically if memory fills while the run continues.");
                ImGui::PopTextWrapPos();
                ImGui::PopStyleColor();
            }
            drawToggleRow(context, "export/allow_external_outputs", "External I/O outputs", mAllowExternalOutputs, "Enable File / TCP-UDP / MQTT / ROS 2 output blocks by default in exported runs.");
        }

        // --- 3. Visualization & Controls ---
        if(ui::sectionHeader(context, "export/sec/visualization", ui::Icon::PANEL_VIEWPORT, "Visualization", true, false) != ui::SectionState::CLOSED)
        {
            drawToggleRow(context, "export/visualization", "3D visualization", mVisualization, "When off, exported runtime runs headless in real time without creating a GPU device or window.");
            if(!mVisualization)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextUnformatted("Runs headless in real time without a GPU or window.");
                ImGui::PopTextWrapPos();
                ImGui::PopStyleColor();
            }
            else
            {
                if(drawStackedTextField(context, "export/title", "##exp_title", "Window title", mTitle, "scene"))
                {
                    mTitleEdited = true;
                }

                // 2-column Width | Height strictly within avail width
                {
                    const float avail = std::max(ImGui::GetContentRegionAvail().x, 60.0f);
                    const float halfW = std::max(0.5f * (avail - style.ItemSpacing.x), 24.0f);
                    ImGui::BeginGroup();
                    drawFieldLabel("Width", halfW);
                    std::string committedW;
                    if(context.TextField("export/width", "##exp_w", mWidth, committedW, halfW))
                    {
                        mWidth = committedW;
                    }
                    if(const char* live = context.GetLiveText("export/width"))
                    {
                        mWidth = live;
                    }
                    ImGui::EndGroup();
                    ImGui::SameLine();
                    ImGui::BeginGroup();
                    drawFieldLabel("Height", halfW);
                    std::string committedH;
                    if(context.TextField("export/height", "##exp_h", mHeight, committedH, halfW))
                    {
                        mHeight = committedH;
                    }
                    if(const char* live = context.GetLiveText("export/height"))
                    {
                        mHeight = live;
                    }
                    ImGui::EndGroup();
                }

                drawToggleRow(context, "export/controls", "Playback controls", mControls, "Show bottom playback bar (Play/Pause, Step, Restart, Loop, Speed, Timeline scrubber).");
                drawToggleRow(context, "export/hud", "Status HUD", mHud, "Show top-left simulation status overlay (toggle with H).");
                drawToggleRow(context, "export/allow_camera_control", "Camera control", mAllowCameraControl, "Allow interactive orbit/pan/zoom/frame camera controls.");
                drawToggleRow(context, "export/fullscreen", "Fullscreen", mFullscreen, "Launch borderless fullscreen on the primary monitor.");
                drawToggleRow(context, "export/vsync", "VSync", mVSync, "Synchronize frames with display refresh rate.");

                drawFieldLabel("Graphics quality");
                {
                    const std::array<const char*, 4> items = {"export/quality/low", "export/quality/medium", "export/quality/high", "export/quality/ultra"};
                    const std::array<const char*, 4> labels = {"Low", "Med", "High", "Ultra"};
                    const std::array<const char*, 4> values = {"low", "medium", "high", "ultra"};
                    const std::array<const char*, 4> tips = {"Low preset", "Medium preset", "High preset", "Ultra preset"};
                    uint32_t qIdx = 2;
                    for(uint32_t i = 0; i < 4; ++i)
                    {
                        if(mQuality == values[i])
                        {
                            qIdx = i;
                        }
                    }
                    if(drawEqualSegments(context, "export/quality", items, labels, values, tips, qIdx))
                    {
                        mQuality = values[qIdx];
                    }
                }

                drawFieldLabel("Mechanism display");
                {
                    constexpr std::array<const char*, 6> mechNames = {"auto", "meshes", "shapes", "wires", "both", "off"};
                    constexpr std::array<const char*, 6> mechLabels = {"Auto", "Meshes", "Simplified", "Wireframe", "Both", "Off"};
                    uint32_t mIdx = 0;
                    for(uint32_t i = 0; i < mechNames.size(); ++i)
                    {
                        if(mMechanism == mechNames[i])
                        {
                            mIdx = i;
                        }
                    }
                    ImGui::SetNextItemWidth(-FLT_MIN);
                    if(ImGui::BeginCombo("##exp_mech", mechLabels[mIdx]))
                    {
                        for(uint32_t i = 0; i < mechNames.size(); ++i)
                        {
                            const bool sel = (i == mIdx);
                            if(ImGui::Selectable(mechLabels[i], sel))
                            {
                                mMechanism = mechNames[i];
                            }
                            context.Item(std::string("export/mechanism/") + mechNames[i], mechNames[i]);
                            if(sel)
                            {
                                ImGui::SetItemDefaultFocus();
                            }
                        }
                        ImGui::EndCombo();
                    }
                    context.Item("export/mechanism", mMechanism);
                }
            }
        }

        // --- 4. C/C++ Library & CMake (only when C/C++ target is active) ---
        if(mTarget == TargetMode::LIBRARY)
        {
            if(ui::sectionHeader(context, "export/sec/library", ui::Icon::SCRIPT, "C/C++ & CMake", true, false) != ui::SectionState::CLOSED)
            {
                if(drawStackedTextField(context, "export/identifier", "##exp_ident", "C/C++ identifier", mIdentifier, "model"))
                {
                    mIdentifierEdited = true;
                }

                drawFieldLabel("Linkage");
                {
                    const std::array<const char*, 2> items = {"export/linkage/static", "export/linkage/shared"};
                    const std::array<const char*, 2> labels = {"Static", "Shared"};
                    const std::array<const char*, 2> values = {"static", "shared"};
                    const std::array<const char*, 2> tips = {"Build static wrapper library (.lib / .a)", "Build shared wrapper library (.dll / .so)"};
                    uint32_t idx = (mLinkage == "shared") ? 1u : 0u;
                    if(drawEqualSegments(context, "export/linkage", items, labels, values, tips, idx))
                    {
                        mLinkage = values[idx];
                    }
                }

                drawFieldLabel("C++ standard");
                {
                    const std::array<const char*, 2> items = {"export/cxx_standard/17", "export/cxx_standard/20"};
                    const std::array<const char*, 2> labels = {"C++17", "C++20"};
                    const std::array<const char*, 2> values = {"17", "20"};
                    const std::array<const char*, 2> tips = {"Target C++17", "Target C++20"};
                    uint32_t idx = (mCxxStandard == "17") ? 0u : 1u;
                    if(drawEqualSegments(context, "export/cxx_standard", items, labels, values, tips, idx))
                    {
                        mCxxStandard = values[idx];
                    }
                }

                drawToggleRow(context, "export/embed_pack", "Embed pack in C", mEmbedPack, "Embed .msimpak bytes in src/<id>_pack_data.c instead of external data/<id>.msimpak.");
                drawToggleRow(context, "export/generate_cmake", "CMakeLists.txt", mGenerateCmake, "Generate portable Windows/Linux CMakeLists.txt.");
                drawToggleRow(context, "export/generate_cpp_wrapper", "C++ wrapper", mGenerateCppWrapper, "Generate header-only C++ RAII model wrapper (<id>_model.hpp).");
                drawToggleRow(context, "export/generate_example", "Sample apps", mGenerateExample, "Generate ready-to-build examples/main.c and examples/main.cpp.");
                drawToggleRow(context, "export/bundle_sdk", "Bundle msim_sdk", mBundleSdk, "Copy msim_sdk headers and shared/import libraries into include/ and lib/.");
            }
        }

        // --- 5. Advanced (collapsed by default) ---
        if(ui::sectionHeader(context, "export/sec/advanced", ui::Icon::SETTINGS, "Advanced", false, false) != ui::SectionState::CLOSED)
        {
            drawStackedTextField(context, "export/script_instructions", "##exp_instr", "Script instructions", mScriptInstructions, "10000000");
            drawStackedTextField(context, "export/script_memory_mb", "##exp_mem", "Script memory (MB)", mScriptMemoryMb, "64");
            drawStackedTextField(context, "export/include", "##exp_inc", "Extra files (comma-sep.)", mInclude, "scripts/helper.lua");
            drawToggleRow(context, "export/allow_missing", "Allow missing assets", mAllowMissing, "List unresolved references in report instead of failing export.");
            if(mTarget == TargetMode::RUNTIME)
            {
                drawToggleRow(context, "export/manifest", "Write manifest", mManifest, "Write <path>.manifest.json beside the exported executable.");
                drawToggleRow(context, "export/notices", "Write notices", mNotices, "Write <path>.NOTICES.txt beside the exported executable.");
            }
        }

        ImGui::EndChild();

        // --- Sticky Footer: pre-flight summary, Export button, and result banner ---
        ImGui::Separator();

        uint32_t bodyCount = 0;
        uint32_t blockCount = 0;
        uint32_t outputCount = 0;
        const Scene& scene = context.GetScene();
        for(const Entity e : scene.GetEntitiesInOrder())
        {
            if(scene.TryGet<BodyComponent>(e) != nullptr)
            {
                ++bodyCount;
            }
            if(const BlockComponent* b = scene.TryGet<BlockComponent>(e))
            {
                if(isExternalOutputBlock(b->Kind))
                {
                    ++outputCount;
                }
                else
                {
                    ++blockCount;
                }
            }
        }
        const std::string summary = std::to_string(bodyCount) + " bodies · " + std::to_string(blockCount) + " blocks · " + std::to_string(outputCount) + " outputs";
        {
            const float avail = std::max(ImGui::GetContentRegionAvail().x, 1.0f);
            const ImVec2 pos = ImGui::GetCursorScreenPos();
            const float h = ImGui::GetTextLineHeight();
            ImGui::Dummy(ImVec2(avail, h));
            ImDrawList* draw = ImGui::GetWindowDrawList();
            draw->PushClipRect(pos, ImVec2(pos.x + avail, pos.y + h + 2.0f), true);
            draw->AddText(pos, colors.TextSecondary, summary.c_str());
            draw->PopClipRect();
            context.ItemRect("export/summary", pos, ImVec2(pos.x + avail, pos.y + h), true, true, summary);
        }

        const char* actionLabel = mTarget == TargetMode::RUNTIME ? "Export Program" : (mTarget == TargetMode::LIBRARY ? "Export C/C++ Lib" : "Export Pack");
        const bool canExport = !mPath.empty() && !mAwaitingExport;
        ImGui::BeginDisabled(!canExport);
        ImGui::PushStyleColor(ImGuiCol_Button, colors.Accent);
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, colors.AccentHover);
        ImGui::PushStyleColor(ImGuiCol_ButtonActive, colors.AccentPressed);
        ImGui::PushStyleColor(ImGuiCol_Text, colors.TextOnAccent);
        const bool exportClicked = ImGui::Button(actionLabel, ImVec2(-FLT_MIN, ImGui::GetFrameHeight()));
        ImGui::PopStyleColor(4);
        ImGui::EndDisabled();
        context.Item("export/export", actionLabel, canExport);

        if(exportClicked)
        {
            double speedVal = 1.0;
            int64_t widthVal = 1280;
            int64_t heightVal = 720;
            int64_t instrVal = 10000000;
            double memVal = 64.0;

            if(!parseDouble(mSpeed, speedVal))
            {
                mResultFailed = true;
                mResultText = "Speed multiplier must be a valid number.";
            }
            else if(mVisualization && (!parseInt64(mWidth, widthVal) || !parseInt64(mHeight, heightVal)))
            {
                mResultFailed = true;
                mResultText = "Window width and height must be whole numbers.";
            }
            else if(!mScriptInstructions.empty() && !parseInt64(mScriptInstructions, instrVal))
            {
                mResultFailed = true;
                mResultText = "Script instructions must be a whole number.";
            }
            else if(!mScriptMemoryMb.empty() && !parseDouble(mScriptMemoryMb, memVal))
            {
                mResultFailed = true;
                mResultText = "Script memory (MB) must be a valid number.";
            }
            else
            {
                Json params = Json::object();
                params["path"] = mPath;
                if(!mName.empty())
                {
                    params["name"] = mName;
                }
                params["overwrite"] = mOverwrite;
                params["visualization"] = mVisualization;
                params["speed"] = speedVal;
                params["start_paused"] = mStartPaused;
                params["loop"] = mLoop;
                params["infinite"] = mInfinite;
                params["record"] = mRecord;
                params["allow_external_outputs"] = mAllowExternalOutputs;
                params["allow_missing"] = mAllowMissing;
                if(!mScriptInstructions.empty())
                {
                    params["script_instructions"] = instrVal;
                }
                if(!mScriptMemoryMb.empty())
                {
                    params["script_memory_mb"] = memVal;
                }
                const std::vector<std::string> includes = splitIncludeList(mInclude);
                if(!includes.empty())
                {
                    Json arr = Json::array();
                    for(const std::string& f : includes)
                    {
                        arr.push_back(f);
                    }
                    params["include"] = std::move(arr);
                }

                if(mVisualization)
                {
                    if(!mTitle.empty())
                    {
                        params["title"] = mTitle;
                    }
                    params["width"] = widthVal;
                    params["height"] = heightVal;
                    params["controls"] = mControls;
                    params["hud"] = mHud;
                    params["allow_camera_control"] = mAllowCameraControl;
                    params["fullscreen"] = mFullscreen;
                    params["vsync"] = mVSync;
                    params["quality"] = mQuality;
                    params["mechanism"] = mMechanism;
                }

                std::string cmd;
                if(mTarget == TargetMode::RUNTIME)
                {
                    cmd = "export.runtime";
                    if(!mRuntimeBinary.empty())
                    {
                        params["runtime"] = mRuntimeBinary;
                    }
                    params["manifest"] = mManifest;
                    params["notices"] = mNotices;
                }
                else if(mTarget == TargetMode::LIBRARY)
                {
                    cmd = "export.library";
                    if(!mIdentifier.empty())
                    {
                        params["identifier"] = mIdentifier;
                    }
                    params["linkage"] = mLinkage;
                    params["cxx_standard"] = mCxxStandard;
                    params["embed_pack"] = mEmbedPack;
                    params["generate_cmake"] = mGenerateCmake;
                    params["generate_cpp_wrapper"] = mGenerateCppWrapper;
                    params["generate_example"] = mGenerateExample;
                    params["bundle_sdk"] = mBundleSdk;
                }
                else
                {
                    cmd = "export.pack";
                }

                mResultText.clear();
                mResultFailed = false;
                mAwaitingExport = true;
                context.RunWatched(cmd, std::move(params));
            }
        }

        if(!mResultText.empty())
        {
            ImGui::BeginChild("##exp_result", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None);
            ImGui::PushStyleColor(ImGuiCol_Text, mResultFailed ? colors.StatusError : colors.TextPrimary);
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextUnformatted(mResultText.c_str(), mResultText.c_str() + mResultText.size());
            ImGui::PopTextWrapPos();
            ImGui::PopStyleColor();
            context.Item("export/result", mResultText);
            ImGui::EndChild();
        }

        ImGui::End();
    }
}
