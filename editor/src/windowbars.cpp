#include "panels.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include <imgui_internal.h>

#include "ui/layout.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/sim/bindings.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/stateops.h"

// The window's bars: the main toolbar under the menu bar (document, history, the viewport's tools, the run controls,
// the status chip, the command palette) and the status bar at the bottom (the document, the selection, the model's
// degrees of freedom and first issue, the run's time and steps, the last error, the frame time). They carry the items
// of the run strip they replaced under its names (run/play, run/state, run/time, ...).
namespace mse::editor
{
    namespace
    {
        std::string formatSeconds(double value)
        {
            char buffer[48];
            std::snprintf(buffer, sizeof(buffer), "%.4f", value);
            return buffer;
        }

        // The main toolbar's groups that leave the row for the overflow menu when the window is too narrow for them
        // (docs/architecture.md, "The window's bars"), in the order they leave: the command palette (the overflow button
        // takes its place at the row's end), the viewport's tools (they have their keys over the viewport), the
        // history, the document, then the run's Reset and speed. Play (Pause), Step, Stop and the status chips never
        // leave the row.
        enum class ToolbarGroup : uint8_t
        {
            DOCUMENT,
            HISTORY,
            TOOLS,
            RUN_EXTRA,
            PALETTE
        };
        constexpr uint32_t ToolbarGroupCount = 5;
        constexpr ToolbarGroup OverflowOrder[ToolbarGroupCount] = {ToolbarGroup::PALETTE, ToolbarGroup::TOOLS, ToolbarGroup::HISTORY, ToolbarGroup::DOCUMENT, ToolbarGroup::RUN_EXTRA};
        // The speed field's width at UI scale 1, in pixels.
        constexpr float SpeedFieldWidth = 64.0f;
        constexpr const char* SpeedTooltip = "Simulation speed: simulated seconds per second";
        constexpr const char* StaleChipLabel = "Results out of date";
        // The status chip's labels, one per state of the run (and the model), with their icons: the layout reserves
        // the widest of them, so that a change of state never moves a group.
        constexpr const char* ChipReady = "Ready";
        constexpr const char* ChipErrors = "Model has errors";
        constexpr const char* ChipRunning = "Running";
        constexpr const char* ChipPaused = "Paused";
        constexpr const char* ChipPlayback = "Playback";
        constexpr const char* ChipFinished = "Finished";
        constexpr const char* ChipFailed = "Failed";
        struct ChipLabel
        {
            ui::Icon Glyph;
            const char* Text;
        };
        constexpr ChipLabel ChipLabels[] = {{ui::Icon::NONE, ChipReady}, {ui::Icon::NONE, ChipErrors}, {ui::Icon::RUNNING, ChipRunning}, {ui::Icon::NONE, ChipPaused}, {ui::Icon::NONE, ChipPlayback}, {ui::Icon::NONE, ChipFinished}, {ui::Icon::NONE, ChipFailed}};

        // Which groups are in the overflow menu, by ToolbarGroup.
        struct ToolbarLayout
        {
            bool Moved[ToolbarGroupCount] = {};
        };

        // The width of the row's widgets before its end (the palette or the overflow button) with `layout`, as the
        // toolbar places them: buttons `side` wide, `gap` between two widgets, a separator `separator` wide between
        // groups, the speed field `speed` wide, the chips together `chips` wide.
        float getToolbarRowWidth(const ToolbarLayout& layout, float side, float gap, float separator, float speed, float chips)
        {
            float width = 0.0f;
            uint32_t widgets = 0;
            const auto add = [&width, &widgets](float one)
            {
                width += one;
                ++widgets;
            };
            const auto group = [&](uint32_t buttons)
            {
                if(widgets != 0)
                {
                    add(separator);
                }
                for(uint32_t b = 0; b < buttons; ++b)
                {
                    add(side);
                }
            };
            if(!layout.Moved[static_cast<uint32_t>(ToolbarGroup::DOCUMENT)])
            {
                group(3);
            }
            if(!layout.Moved[static_cast<uint32_t>(ToolbarGroup::HISTORY)])
            {
                group(2);
            }
            if(!layout.Moved[static_cast<uint32_t>(ToolbarGroup::TOOLS)])
            {
                group(6);
            }
            group(3);
            if(!layout.Moved[static_cast<uint32_t>(ToolbarGroup::RUN_EXTRA)])
            {
                add(side);
                add(side);
                add(side);
                add(speed);
            }
            add(separator);
            //the chips: one widget, or two with the gap between them counted in `chips`
            add(chips);
            return width + gap * static_cast<float>(widgets - 1);
        }

        // A word for what an entity is, by the component that makes it so.
        std::string kindWord(const Scene& scene, Entity entity)
        {
            if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
            {
                return body->Ground ? "ground" : "body";
            }
            if(scene.TryGet<JointComponent>(entity) != nullptr)
            {
                return "joint";
            }
            if(scene.TryGet<DriverComponent>(entity) != nullptr)
            {
                return "driver";
            }
            if(scene.TryGet<SpringDamperComponent>(entity) != nullptr)
            {
                return "spring-damper";
            }
            if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity))
            {
                return force->Type == ForceType::GRAVITY ? "gravity" : "force";
            }
            if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
            {
                return "sensor";
            }
            if(scene.TryGet<BlockComponent>(entity) != nullptr)
            {
                return "block";
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                return "attachment point";
            }
            return "entity";
        }
    }

    void ModelStatus::Refresh(const UiContext& context)
    {
        const EditorSession& session = context.GetSession();
        if(DocumentScene == &session.GetScene() && Serial == session.GetChangeCount())
        {
            return;
        }
        // the model a run would build: the bindings and active start state written into a copy first, as sim.start does
        ModelReport report;
        if(!session.GetScene().GetRegistry().view<const BindingsComponent>().empty() || !session.GetScene().GetStartState().IsNil())
        {
            const std::unique_ptr<Scene> bound = session.GetScene().Clone();
            std::string startError;
            const bool prepared = prepareStartScene(*bound, std::nullopt, nullptr, startError);
            report = checkModel(*bound);
            if(!prepared)
            {
                report.Valid = false;
                if(report.Issues.size() < MaxSceneIssues)
                {
                    report.Issues.push_back({IssueSeverity::ERROR, Uuid(), "SimSettings", "start_state", std::move(startError)});
                }
            }
        }
        else
        {
            report = checkModel(session.GetScene());
        }
        DocumentScene = &session.GetScene();
        Serial = session.GetChangeCount();
        Valid = report.Valid;
        DegreesOfFreedom = report.DegreesOfFreedom;
        Explanation = report.Explanation;
        Errors = 0;
        Warnings = 0;
        FirstIssue.clear();
        Issues.clear();
        for(const SceneIssue& issue : report.Issues)
        {
            if(issue.Severity == IssueSeverity::ERROR)
            {
                if(Errors == 0)
                {
                    FirstIssue = issue.Message;
                }
                ++Errors;
            }
            else
            {
                ++Warnings;
            }
            if(Issues.size() < MaxStatusIssues)
            {
                Issues.push_back(issue);
            }
        }
    }

    ToolbarRequest WindowBars::DrawToolbar(UiContext& context, float height)
    {
        ToolbarRequest request = ToolbarRequest::NONE;
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        const ThemeColors& colors = getThemeColors();
        const EditorSession& session = context.GetSession();
        mStatus.Refresh(context);
        ImGuiViewport* viewport = ImGui::GetMainViewport();
        const float padding = std::max(0.0f, std::floor(0.5f * (height - ui::getBarContentHeight(sizes.ToolbarButton))));
        ImGui::PushStyleColor(ImGuiCol_WindowBg, colors.BgRaised);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(sizes.Space2, padding));
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoNavFocus;
        const bool shown = ImGui::BeginViewportSideBar("##toolbar", viewport, ImGuiDir_Up, height, flags);
        ImGui::PopStyleVar(2);
        ImGui::PopStyleColor();
        if(shown)
        {
            const ImVec2 position = ImGui::GetWindowPos();
            const ImVec2 size = ImGui::GetWindowSize();
            context.ItemRect("toolbar", position, ImVec2(position.x + size.x, position.y + size.y), true, true);
            ImGui::GetWindowDrawList()->AddLine(ImVec2(position.x, position.y + size.y - 1.0f), ImVec2(position.x + size.x, position.y + size.y - 1.0f), colors.BorderSubtle);

            // what the buttons say and whether they can be used: the same on the row and in the overflow menu
            const UndoStack& stack = session.GetUndoStack();
            const std::vector<std::string> undoNames = stack.GetUndoNames();
            const std::vector<std::string> redoNames = stack.GetRedoNames();
            const std::string undoTip = undoNames.empty() ? std::string("Undo") : "Undo " + undoNames.front();
            const std::string redoTip = redoNames.empty() ? std::string("Redo") : "Redo " + redoNames.front();
            const UiState& state = context.GetUi();
            const struct
            {
                const char* Item;
                const char* Entry;
                ui::Icon Glyph;
                const char* Label;
                const char* Shortcut;
                GizmoOperation Operation;
            } tools[4] = {{"viewport/tool/select", "toolbar/overflow/select", ui::Icon::SELECT, "Select", "Q", GizmoOperation::NONE},
                          {"viewport/tool/translate", "toolbar/overflow/translate", ui::Icon::MOVE, "Move", "W", GizmoOperation::TRANSLATE},
                          {"viewport/tool/rotate", "toolbar/overflow/rotate", ui::Icon::ROTATE, "Rotate", "E", GizmoOperation::ROTATE},
                          {"viewport/tool/scale", "toolbar/overflow/scale", ui::Icon::SCALE, "Scale", "R", GizmoOperation::SCALE}};
            const bool world = state.Gizmo.Space == GizmoSpace::WORLD;
            const SimRunner& runner = session.GetSimRunner();
            const SimState run = runner.GetState();
            const bool hasRun = run != SimState::IDLE;
            const bool playback = session.GetPlayback().Active;

            // the status chip: what the run (or the model) is
            ui::ChipKind kind = ui::ChipKind::OK;
            ui::Icon icon = ui::Icon::NONE;
            std::string label;
            std::string tip;
            if(playback)
            {
                kind = ui::ChipKind::RUN;
                label = ChipPlayback;
            }
            else
            {
                switch(run)
                {
                case SimState::IDLE:
                    kind = mStatus.Valid ? ui::ChipKind::OK : ui::ChipKind::ERROR;
                    label = mStatus.Valid ? ChipReady : ChipErrors;
                    tip = mStatus.Valid ? std::to_string(mStatus.DegreesOfFreedom) + (mStatus.DegreesOfFreedom == 1 ? " degree of freedom" : " degrees of freedom") : mStatus.FirstIssue;
                    break;
                case SimState::RUNNING:
                    kind = ui::ChipKind::RUN;
                    icon = ui::Icon::RUNNING;
                    label = ChipRunning;
                    break;
                case SimState::PAUSED:
                    kind = ui::ChipKind::RUN;
                    label = ChipPaused;
                    break;
                case SimState::FINISHED:
                    label = ChipFinished;
                    break;
                case SimState::FAILED:
                    kind = ui::ChipKind::ERROR;
                    label = ChipFailed;
                    tip = runner.GetError();
                    break;
                }
            }
            if(!tip.empty() && mStatus.Warnings != 0 && run == SimState::IDLE)
            {
                tip += "; " + std::to_string(mStatus.Warnings) + (mStatus.Warnings == 1 ? " warning" : " warnings");
            }
            const bool stale = session.AreResultsStale();

            // which groups the row holds (docs/architecture.md, "The window's bars"): all of them if they fit with the
            // palette at the end; else the groups of OverflowOrder leave the row, one after the other, until the rest
            // fits with the overflow button at the end. The chips are reserved at their widest state label and the stale
            // chip's icon (shown or not), so the row depends on the window, the scale and the font alone: a run's start,
            // its end or an edit after it never moves a button. The stale chip shows its text where that fits too, else
            // its icon only.
            const float side = ui::getButtonSide(ui::ButtonSize::TOOLBAR);
            const float gap = sizes.Space1;
            const float room = size.x - 2.0f * sizes.Space2;
            const float separatorWidth = sizes.Space2 + 1.0f;
            const float speedWidth = SpeedFieldWidth * getThemeScale();
            // measured without adding glyphs to the font atlas: Dear ImGui adds a glyph when a text is first measured
            // or drawn, and where glyphs lie in the atlas decides anti-aliased pixels everywhere in the window
            // (docs/testing.md); in its advance-only mode a measurement loads the advances alone, so the atlas fills
            // in the order the frame draws, as it did before the toolbar measured labels it does not draw
            ImFontBaked* baked = ImGui::GetFontBaked();
            const bool advancesOnly = baked->LoadNoRenderOnLayout != 0;
            baked->LoadNoRenderOnLayout = 1;
            float widestChip = 0.0f;
            for(const ChipLabel& one : ChipLabels)
            {
                widestChip = std::max(widestChip, ui::getChipWidth(one.Glyph, one.Text));
            }
            const float chipsCompact = widestChip + gap + ui::getChipWidth(ui::Icon::WARNING, {});
            const float chipsFull = widestChip + gap + ui::getChipWidth(ui::Icon::WARNING, StaleChipLabel);
            baked->LoadNoRenderOnLayout = advancesOnly ? 1u : 0u;
            ToolbarLayout layout;
            for(uint32_t moved = 0; moved <= ToolbarGroupCount; ++moved)
            {
                layout = ToolbarLayout();
                for(uint32_t g = 0; g < moved; ++g)
                {
                    layout.Moved[static_cast<uint32_t>(OverflowOrder[g])] = true;
                }
                if(getToolbarRowWidth(layout, side, gap, separatorWidth, speedWidth, chipsCompact) + gap + side <= room)
                {
                    break;
                }
            }
            const bool compactStale = getToolbarRowWidth(layout, side, gap, separatorWidth, speedWidth, chipsFull) + gap + side > room;
            const auto onRow = [&layout](ToolbarGroup group)
            {
                return !layout.Moved[static_cast<uint32_t>(group)];
            };
            bool overflow = false;
            for(const bool moved : layout.Moved)
            {
                overflow = overflow || moved;
            }

            // what the buttons and the overflow menu's entries do
            const auto undo = [&context]()
            {
                context.Run("edit.undo");
            };
            const auto redo = [&context]()
            {
                context.Run("edit.redo");
            };
            const auto setTool = [&context](GizmoOperation operation)
            {
                Json params = Json::object();
                params["operation"] = std::string(getGizmoOperationName(operation));
                context.Run("view.set_gizmo", std::move(params));
            };
            const auto toggleSpace = [&context, world]()
            {
                Json params = Json::object();
                params["space"] = world ? "local" : "world";
                context.Run("view.set_gizmo", std::move(params));
            };
            const auto setSnap = [&context](bool snap)
            {
                Json params = Json::object();
                params["snap"] = snap;
                context.Run("view.set_gizmo", std::move(params));
            };
            const auto reset = [&context]()
            {
                context.Run("sim.reset");
            };
            const auto setSpeed = [&context](const std::string& committed)
            {
                char* end = nullptr;
                const double factor = std::strtod(committed.c_str(), &end);
                if(end != committed.c_str() && factor > 0.0)
                {
                    Json params = Json::object();
                    params["factor"] = factor;
                    context.Run("sim.set_speed", std::move(params));
                }
            };
            const auto togglePalette = [&context, &state]()
            {
                Json params = Json::object();
                params["palette_open"] = !state.PaletteOpen;
                context.Run("ui.set_options", std::move(params));
            };
            char speedText[32];
            std::snprintf(speedText, sizeof(speedText), "%g", runner.GetSpeed());

            ui::beginToolbar(context, "toolbar", ui::ToolbarStyle::MAIN);
            bool first = true;
            const auto separate = [&context, &first]()
            {
                if(!first)
                {
                    ui::toolbarSeparator(context);
                }
                first = false;
            };

            // the document
            if(onRow(ToolbarGroup::DOCUMENT))
            {
                separate();
                if(ui::iconButton(context, "toolbar/new", ui::Icon::NEW, "New model", {}, "Ctrl+N"))
                {
                    request = ToolbarRequest::NEW;
                }
                if(ui::iconButton(context, "toolbar/open", ui::Icon::OPEN, "Open...", "Open a model", "Ctrl+O"))
                {
                    request = ToolbarRequest::OPEN;
                }
                if(ui::iconButton(context, "toolbar/save", ui::Icon::SAVE, "Save", "Save the model", "Ctrl+S"))
                {
                    request = ToolbarRequest::SAVE;
                }
            }

            // the history
            if(onRow(ToolbarGroup::HISTORY))
            {
                separate();
                if(ui::iconButton(context, "toolbar/undo", ui::Icon::UNDO, "Undo", undoTip, "Ctrl+Z", !undoNames.empty(), false, ui::ButtonSize::TOOLBAR, "Nothing to undo"))
                {
                    undo();
                }
                if(ui::iconButton(context, "toolbar/redo", ui::Icon::REDO, "Redo", redoTip, "Ctrl+Y", !redoNames.empty(), false, ui::ButtonSize::TOOLBAR, "Nothing to redo"))
                {
                    redo();
                }
            }

            // the viewport's tools (view.set_gizmo)
            if(onRow(ToolbarGroup::TOOLS))
            {
                separate();
                for(const auto& tool : tools)
                {
                    if(ui::iconButton(context, tool.Item, tool.Glyph, tool.Label, {}, tool.Shortcut, true, state.Gizmo.Operation == tool.Operation))
                    {
                        setTool(tool.Operation);
                    }
                }
                if(ui::iconButton(context, "viewport/tool/space", world ? ui::Icon::WORLD : ui::Icon::LOCAL, world ? "World" : "Local", world ? "World axes (click: the entity's own axes)" : "Own axes (click: the world's axes)", "L"))
                {
                    toggleSpace();
                }
                bool snap = state.Gizmo.Snap;
                if(ui::toggle(context, "viewport/tool/snap", "Snap to steps", snap, ui::Icon::SNAP, true, "Shift+S", ui::ButtonSize::TOOLBAR))
                {
                    setSnap(snap);
                }
            }

            // the run (sim.*): play and pause share their place; Play, Step and Stop never leave the row
            separate();
            if(run == SimState::RUNNING)
            {
                if(ui::primaryButton(context, "run/pause", ui::Icon::PAUSE, "Pause", "Pause the run", "F5"))
                {
                    context.Run("sim.pause");
                }
            }
            else if(ui::primaryButton(context, "run/play", ui::Icon::PLAY, "Play", run == SimState::PAUSED ? "Go on with the run" : "Run the simulation", "F5", hasRun || mStatus.Valid, mStatus.FirstIssue.empty() ? std::string("The model is not valid") : "The model is not valid: " + mStatus.FirstIssue))
            {
                //a run that ended (or none) starts anew; a paused one goes on
                if(run != SimState::PAUSED)
                {
                    context.Run("sim.start");
                }
                context.Run("sim.play");
            }
            // why a step is not possible, by the run's state
            const char* stepReason = "The model is not valid";
            if(run == SimState::RUNNING)
            {
                stepReason = "Pause the run first";
            }
            else if(run == SimState::FINISHED)
            {
                stepReason = "The run has reached its end time: reset it first";
            }
            else if(run == SimState::FAILED)
            {
                stepReason = "The run has failed: reset it first";
            }
            if(ui::iconButton(context, "run/step", ui::Icon::STEP, "Step", "One step", "F10", run == SimState::PAUSED || (run == SimState::IDLE && mStatus.Valid), false, ui::ButtonSize::TOOLBAR, stepReason))
            {
                if(run == SimState::IDLE)
                {
                    context.Run("sim.start");
                }
                Json params = Json::object();
                params["steps"] = 1;
                context.Run("sim.step", std::move(params));
            }
            // Stop always leads back to the document: it ends the run, and a playback that is shown.
            if(ui::iconButton(context, "run/stop", ui::Icon::STOP, "Stop", "Stop: back to the model", "Shift+F5", hasRun || playback, false, ui::ButtonSize::TOOLBAR, "No run and no playback"))
            {
                if(playback)
                {
                    context.Run("playback.stop");
                }
                if(hasRun)
                {
                    context.Run("sim.stop");
                }
            }
            const bool infinite = hasRun ? runner.IsInfinite() : session.GetSimInfinite();
            const bool recording = hasRun ? runner.IsRecording() : session.GetSimRecord();
            const bool recordingFull = hasRun && runner.IsRecordingFull();
            const auto setInfinite = [&context](bool value)
            {
                Json params = Json::object();
                params["infinite"] = value;
                context.Run("sim.set_options", std::move(params));
            };
            const auto setRecord = [&context](bool value)
            {
                Json params = Json::object();
                params["record"] = value;
                context.Run("sim.set_options", std::move(params));
            };
            const char* infiniteTip = infinite ? "Infinite play is on: run continues past end time (click to stop at end time)" : "Infinite play: run continuously past end time without stopping";
            const char* recordTip = recording ? "Record samples is on: click to pause recording and save memory" : (recordingFull ? "Recording auto-paused (buffer full): click to resume recording" : "Record samples is off: click to record time-history samples");
            if(onRow(ToolbarGroup::RUN_EXTRA))
            {
                if(ui::iconButton(context, "run/reset", ui::Icon::RESET_RUN, "Reset", "Reset to the start", "Ctrl+Shift+F5", hasRun, false, ui::ButtonSize::TOOLBAR, "No run"))
                {
                    reset();
                }
                bool infiniteValue = infinite;
                if(ui::toggle(context, "run/infinite", infiniteTip, infiniteValue, ui::Icon::INFINITE_PLAY, true, {}, ui::ButtonSize::TOOLBAR))
                {
                    setInfinite(infiniteValue);
                }
                bool recordValue = recording;
                if(ui::coloredIconToggle(context,
                                         "run/record",
                                         ui::Icon::RECORD,
                                         recordTip,
                                         recordValue,
                                         colors.ChipErrorBg,
                                         colors.ChipErrorText,
                                         recordingFull ? colors.ChipWarnBg : 0,
                                         recordingFull ? colors.ChipWarnText : colors.TextSecondary,
                                         true,
                                         {},
                                         ui::ButtonSize::TOOLBAR))
                {
                    setRecord(recordValue);
                }
                std::string committed;
                if(ui::numberField(context, "run/speed", speedText, committed, "\xC3\x97", SpeedFieldWidth))
                {
                    setSpeed(committed);
                }
                if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("%s", SpeedTooltip);
                }
            }

            // the status chips never leave the row
            ui::toolbarSeparator(context);
            // the glyphs of the labels drawn now, loaded where measuring them in statusChip loaded them before the
            // layout measured them advance-only (before the chip's icon)
            const auto loadGlyphs = [baked](std::string_view text)
            {
                for(const char c : text)
                {
                    baked->FindGlyph(static_cast<ImWchar>(static_cast<unsigned char>(c)));
                }
            };
            loadGlyphs(label);
            if(ui::statusChip(context, "run/state", kind, icon, label, getSimStateName(run), tip) && run == SimState::IDLE && (!mStatus.Valid || mStatus.Warnings != 0))
            {
                mOpenIssues = true;
            }
            if(stale)
            {
                loadGlyphs(compactStale ? std::string_view() : std::string_view(StaleChipLabel));
                ui::statusChip(context, "statusbar/stale", ui::ChipKind::WARNING, ui::Icon::WARNING, compactStale ? std::string_view() : std::string_view(StaleChipLabel), StaleChipLabel, compactStale ? "Results out of date: the model changed since the run that made these results" : "The model changed since the run that made these results");
            }

            // the right end: the command palette, or the overflow button with what the row has no room for
            ui::toolbarSpacer(context, side);
            bool openOverflow = false;
            if(!overflow)
            {
                if(ui::iconButton(context, "toolbar/palette", ui::Icon::PALETTE, "Command palette", {}, "Ctrl+Shift+P"))
                {
                    togglePalette();
                }
            }
            else
            {
                openOverflow = ui::iconButton(context, "toolbar/overflow", ui::Icon::MORE, "More", "More: the tools the toolbar has no room for");
            }
            const ImVec2 corner = ImGui::GetItemRectMax();
            ui::endToolbar(context);

            // the overflow menu: the moved groups' actions in the row's order, as their buttons are
            if(openOverflow)
            {
                ImGui::OpenPopup("##toolbar_overflow");
            }
            if(overflow)
            {
                //below the button, its right edge at the button's in every frame (the button moves with the window and
                //the scale); never wider than the room left of that edge nor taller than the room below the toolbar:
                //a menu larger than that scrolls
                ImGui::SetNextWindowPos(corner, ImGuiCond_Always, ImVec2(1.0f, 0.0f));
                ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(std::max(corner.x - viewport->Pos.x, 1.0f), std::max(viewport->Pos.y + viewport->Size.y - corner.y, 1.0f)));
            }
            if(overflow && ImGui::BeginPopup("##toolbar_overflow"))
            {
                bool firstGroup = true;
                const auto group = [&firstGroup]()
                {
                    if(!firstGroup)
                    {
                        ImGui::Separator();
                    }
                    firstGroup = false;
                };
                if(!onRow(ToolbarGroup::DOCUMENT))
                {
                    group();
                    if(ui::menuAction(context, "toolbar/overflow/new", ui::Icon::NEW, "New model", {}, "Ctrl+N"))
                    {
                        request = ToolbarRequest::NEW;
                    }
                    if(ui::menuAction(context, "toolbar/overflow/open", ui::Icon::OPEN, "Open...", "Open a model", "Ctrl+O"))
                    {
                        request = ToolbarRequest::OPEN;
                    }
                    if(ui::menuAction(context, "toolbar/overflow/save", ui::Icon::SAVE, "Save", "Save the model", "Ctrl+S"))
                    {
                        request = ToolbarRequest::SAVE;
                    }
                }
                if(!onRow(ToolbarGroup::HISTORY))
                {
                    group();
                    if(ui::menuAction(context, "toolbar/overflow/undo", ui::Icon::UNDO, "Undo", undoTip, "Ctrl+Z", !undoNames.empty(), false, "Nothing to undo"))
                    {
                        undo();
                    }
                    if(ui::menuAction(context, "toolbar/overflow/redo", ui::Icon::REDO, "Redo", redoTip, "Ctrl+Y", !redoNames.empty(), false, "Nothing to redo"))
                    {
                        redo();
                    }
                }
                if(!onRow(ToolbarGroup::TOOLS))
                {
                    group();
                    for(const auto& tool : tools)
                    {
                        if(ui::menuAction(context, tool.Entry, tool.Glyph, tool.Label, {}, tool.Shortcut, true, state.Gizmo.Operation == tool.Operation))
                        {
                            setTool(tool.Operation);
                        }
                    }
                    if(ui::menuAction(context, "toolbar/overflow/space", world ? ui::Icon::WORLD : ui::Icon::LOCAL, world ? "World" : "Local", world ? "World axes (click: the entity's own axes)" : "Own axes (click: the world's axes)", "L"))
                    {
                        toggleSpace();
                    }
                    if(ui::menuAction(context, "toolbar/overflow/snap", ui::Icon::SNAP, "Snap to steps", {}, "Shift+S", true, state.Gizmo.Snap))
                    {
                        setSnap(!state.Gizmo.Snap);
                    }
                }
                if(!onRow(ToolbarGroup::RUN_EXTRA))
                {
                    group();
                    if(ui::menuAction(context, "toolbar/overflow/reset", ui::Icon::RESET_RUN, "Reset", "Reset to the start", "Ctrl+Shift+F5", hasRun, false, "No run"))
                    {
                        reset();
                    }
                    if(ui::menuAction(context, "toolbar/overflow/infinite", ui::Icon::INFINITE_PLAY, "Infinite play", infiniteTip, {}, true, infinite))
                    {
                        setInfinite(!infinite);
                    }
                    if(ui::menuAction(context, "toolbar/overflow/record", ui::Icon::RECORD, "Record samples", recordTip, {}, true, recording))
                    {
                        setRecord(!recording);
                    }
                    ImGui::AlignTextToFramePadding();
                    ImGui::TextUnformatted("Speed");
                    ImGui::SameLine();
                    std::string committed;
                    if(ui::numberField(context, "toolbar/overflow/speed", speedText, committed, "\xC3\x97", SpeedFieldWidth))
                    {
                        setSpeed(committed);
                    }
                    if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                    {
                        ImGui::SetTooltip("%s", SpeedTooltip);
                    }
                }
                if(!onRow(ToolbarGroup::PALETTE))
                {
                    group();
                    if(ui::menuAction(context, "toolbar/overflow/palette", ui::Icon::PALETTE, "Command palette", {}, "Ctrl+Shift+P", true, state.PaletteOpen))
                    {
                        togglePalette();
                    }
                }
                ui::closePopupOnEscape();
                const ImVec2 menuPosition = ImGui::GetWindowPos();
                const ImVec2 menuSize = ImGui::GetWindowSize();
                context.ItemRect("toolbar/overflow/menu", menuPosition, ImVec2(menuPosition.x + menuSize.x, menuPosition.y + menuSize.y), true, true);
                ImGui::EndPopup();
            }
        }
        ImGui::End();
        return request;
    }

    void WindowBars::DrawStatusBar(UiContext& context, float height, double frameSeconds)
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        const ThemeColors& colors = getThemeColors();
        const EditorSession& session = context.GetSession();
        const Scene& scene = session.GetScene();
        mStatus.Refresh(context);
        ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::PushStyleColor(ImGuiCol_WindowBg, colors.BgRaised);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        //the text is small: centred in the bar's height
        const float textSize = ImGui::GetStyle().FontSizeBase * sizes.FontSmall / sizes.FontBody;
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(sizes.Space2, std::max(0.0f, std::floor(0.5f * (height - textSize * getThemeScale() * 1.2f)))));
        const ImGuiWindowFlags flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoNavFocus;
        const bool shown = ImGui::BeginViewportSideBar("##statusbar", viewport, ImGuiDir_Down, height, flags);
        ImGui::PopStyleVar(2);
        ImGui::PopStyleColor();
        if(shown)
        {
            ImGui::PushFont(nullptr, textSize);
            const ImVec2 position = ImGui::GetWindowPos();
            const ImVec2 size = ImGui::GetWindowSize();
            context.ItemRect("statusbar", position, ImVec2(position.x + size.x, position.y + size.y), true, true);
            ImGui::GetWindowDrawList()->AddLine(position, ImVec2(position.x + size.x, position.y), colors.BorderSubtle);
            const float gap = sizes.Space4;
            // the right end: the frame's time
            char frame[32];
            std::snprintf(frame, sizeof(frame), "%.1f ms", frameSeconds * 1000.0);
            const float frameWidth = ImGui::CalcTextSize(frame).x;
            const float right = position.x + size.x - sizes.Space2 - frameWidth;
            // what is left for the long texts (an issue, a failure, an error): the room before the frame's time
            const auto room = [&]()
            {
                return std::max(right - gap - ImGui::GetCursorScreenPos().x, 0.0f);
            };
            const auto next = [gap]()
            {
                ImGui::SameLine(0.0f, gap);
            };

            // the document: its file, a dot while it has unsaved changes
            const std::string document = (session.GetPath().empty() ? std::string("(no file)") : session.GetPath().filename().string()) + (session.IsModified() ? " *" : "");
            const std::string documentLabel = (session.GetPath().empty() ? std::string("Untitled") : session.GetPath().filename().string()) + (session.IsModified() ? "  \xE2\x97\x8F" : "");
            ui::statusText(context, "status/document", ui::ChipKind::NEUTRAL, documentLabel, document, std::min(ImGui::CalcTextSize(documentLabel.c_str()).x, 0.25f * size.x), session.GetPath().empty() ? std::string_view() : std::string_view(session.GetPath().string()));
            // the selection
            const std::vector<Uuid>& selection = session.GetSelection();
            std::string selected = "Nothing selected";
            if(selection.size() == 1)
            {
                const Entity entity = scene.FindEntity(selection.front());
                if(entity != NullEntity)
                {
                    selected = scene.GetName(entity) + " \xE2\x80\x93 " + kindWord(scene, entity);
                }
            }
            else if(selection.size() > 1)
            {
                selected = std::to_string(selection.size()) + " selected";
            }
            next();
            ui::statusText(context, "statusbar/selection", ui::ChipKind::NEUTRAL, selected, {}, std::min(ImGui::CalcTextSize(selected.c_str()).x, std::max(room() * 0.4f, 40.0f)));

            const SimRunner& runner = session.GetSimRunner();
            const SimState run = runner.GetState();
            if(run == SimState::IDLE)
            {
                const std::string freedom = std::to_string(mStatus.DegreesOfFreedom) + (mStatus.DegreesOfFreedom == 1 ? " degree of freedom" : " degrees of freedom");
                next();
                ui::statusText(context, "run/dof", mStatus.Valid ? ui::ChipKind::OK : ui::ChipKind::ERROR, freedom, std::to_string(mStatus.DegreesOfFreedom), 0.0f, mStatus.Explanation);
                if(!mStatus.Valid)
                {
                    const std::string issue = std::to_string(mStatus.Errors) + (mStatus.Errors == 1 ? " error: " : " errors: ") + mStatus.FirstIssue;
                    next();
                    ui::statusText(context, "run/issue", ui::ChipKind::ERROR, issue, mStatus.FirstIssue, std::max(room(), 1.0f), issue);
                }
                else if(mStatus.Warnings != 0)
                {
                    const std::string warnings = std::to_string(mStatus.Warnings) + (mStatus.Warnings == 1 ? " warning" : " warnings");
                    next();
                    ui::statusText(context, "run/warnings", ui::ChipKind::WARNING, warnings, std::to_string(mStatus.Warnings));
                }
            }
            else
            {
                const std::string time = "t = " + formatSeconds(runner.GetTime()) + " s";
                next();
                ui::statusText(context, "run/time", ui::ChipKind::NEUTRAL, time, formatSeconds(runner.GetTime()));
                const std::string steps = runner.IsInfinite() ? ("step " + std::to_string(runner.GetStepCount()) + " (inf)") : ("step " + std::to_string(runner.GetStepCount()) + " / " + std::to_string(runner.GetTotalSteps()));
                next();
                ui::statusText(context, "run/steps", ui::ChipKind::NEUTRAL, steps, std::to_string(runner.GetStepCount()));
                if(!runner.IsRecording())
                {
                    next();
                    if(runner.IsRecordingFull())
                    {
                        ui::statusText(context, "run/record_state", ui::ChipKind::WARNING, "Rec full", "full", 0.0f, "Recording auto-paused because the recording buffer or contact log reached its limit");
                    }
                    else
                    {
                        ui::statusText(context, "run/record_state", ui::ChipKind::NEUTRAL, "No rec", "off", 0.0f, "Sample recording is off (running with O(1) memory)");
                    }
                }
                if(run == SimState::FAILED)
                {
                    const std::string failure = "Run failed: " + runner.GetError();
                    next();
                    ui::statusText(context, "run/failure", ui::ChipKind::ERROR, failure, runner.GetError(), std::max(room(), 1.0f), failure);
                }
            }
            // what the last command of the user interface could not do
            if(!context.GetLastError().empty())
            {
                next();
                ui::statusText(context, "status/error", ui::ChipKind::ERROR, context.GetLastError(), {}, std::max(room(), 1.0f));
            }
            ImGui::SetCursorScreenPos(ImVec2(right, ImGui::GetCursorScreenPos().y));
            ImGui::SameLine(right - position.x, 0.0f);
            ui::statusText(context, "statusbar/frame", ui::ChipKind::NEUTRAL, frame);
            ImGui::PopFont();
        }
        ImGui::End();
    }

    void WindowBars::OpenIssues()
    {
        mOpenIssues = true;
    }

    void WindowBars::Validate(UiContext& context)
    {
        context.RunWatched("sim.validate");
        mAwaitingValidation = true;
        mHasValidation = false;
        mOpenIssues = true;
    }

    void WindowBars::RefreshStatus(const UiContext& context)
    {
        mStatus.Refresh(context);
    }

    namespace
    {
        // The issues list of sim.validate's answer as the status holds them.
        void readValidation(const UiContext& context, const CommandOutcome& outcome, ModelStatus& status)
        {
            const EditorSession& session = context.GetSession();
            status = ModelStatus();
            status.DocumentScene = &session.GetScene();
            status.Serial = session.GetChangeCount();
            if(outcome.Status != CommandStatus::OK)
            {
                status.Valid = false;
                status.Errors = 1;
                status.FirstIssue = outcome.Error;
                status.Issues.push_back({IssueSeverity::ERROR, Uuid(), "", "", outcome.Error});
                return;
            }
            const Json& result = outcome.Result;
            status.Valid = result.contains("valid") && result["valid"].is_boolean() && result["valid"].get<bool>();
            if(!result.contains("issues") || !result["issues"].is_array())
            {
                return;
            }
            for(const Json& item : result["issues"])
            {
                if(!item.is_object())
                {
                    continue;
                }
                SceneIssue issue;
                issue.Severity = item.contains("severity") && item["severity"] == "warning" ? IssueSeverity::WARNING : IssueSeverity::ERROR;
                if(item.contains("entity") && item["entity"].is_string())
                {
                    issue.Entity = Uuid::Parse(item["entity"].get<std::string>()).value_or(Uuid());
                }
                if(item.contains("message") && item["message"].is_string())
                {
                    issue.Message = item["message"].get<std::string>();
                }
                if(issue.Severity == IssueSeverity::ERROR)
                {
                    if(status.Errors == 0)
                    {
                        status.FirstIssue = issue.Message;
                    }
                    ++status.Errors;
                }
                else
                {
                    ++status.Warnings;
                }
                if(status.Issues.size() < ModelStatus::MaxStatusIssues)
                {
                    status.Issues.push_back(std::move(issue));
                }
            }
        }
    }

    void WindowBars::DrawIssues(UiContext& context)
    {
        if(mOpenIssues)
        {
            ImGui::OpenPopup("##issues");
            mOpenIssues = false;
        }
        const ThemeColors& colors = getThemeColors();
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + 8.0f), ImGuiCond_Appearing, ImVec2(0.5f, 0.0f));
        ImGui::SetNextWindowSizeConstraints(ImVec2(360.0f, 0.0f), ImVec2(720.0f, 480.0f));
        if(!ImGui::BeginPopup("##issues"))
        {
            return;
        }
        mStatus.Refresh(context);
        CommandOutcome outcome;
        if(mAwaitingValidation && context.TakeOutcome(outcome))
        {
            readValidation(context, outcome, mValidation);
            mAwaitingValidation = false;
            mHasValidation = true;
        }
        // sim.validate's answer while the document is the one it checked; the quick check otherwise
        const EditorSession& session = context.GetSession();
        const bool validated = mHasValidation && mValidation.DocumentScene == &session.GetScene() && mValidation.Serial == session.GetChangeCount();
        const ModelStatus& status = validated ? mValidation : mStatus;
        const ImVec2 position = ImGui::GetWindowPos();
        context.ItemRect("statusbar/issues", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
        const std::string title = status.Valid ? (status.Warnings == 0 ? std::string("The model is valid") : "The model is valid, with warnings") : "The model has errors";
        ImGui::TextUnformatted(title.c_str());
        context.Item("statusbar/issues/title", title);
        if(mAwaitingValidation)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
            ImGui::TextUnformatted("Validating...");
            ImGui::PopStyleColor();
        }
        ImGui::Separator();
        if(status.Issues.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
            ImGui::TextUnformatted("No issues.");
            ImGui::PopStyleColor();
        }
        const Scene& scene = context.GetScene();
        for(uint32_t i = 0; i < status.Issues.size(); ++i)
        {
            const SceneIssue& issue = status.Issues[i];
            const bool error = issue.Severity == IssueSeverity::ERROR;
            ImGui::PushID(static_cast<int32_t>(i));
            ImGui::PushStyleColor(ImGuiCol_Text, error ? colors.StatusError : colors.StatusWarning);
            std::string line = issue.Message;
            const Entity entity = issue.Entity.IsNil() ? NullEntity : scene.FindEntity(issue.Entity);
            if(entity != NullEntity)
            {
                line = scene.GetName(entity) + ": " + line;
            }
            const bool chosen = ImGui::Selectable(line.c_str());
            ImGui::PopStyleColor();
            context.Item("statusbar/issues/" + std::to_string(i), issue.Message);
            if(chosen && entity != NullEntity)
            {
                Json params = Json::object();
                params["entities"] = Json::array({issue.Entity.ToString()});
                context.Run("selection.set", std::move(params));
            }
            ImGui::PopID();
        }
        ImGui::EndPopup();
    }

    const ModelStatus& WindowBars::GetStatus() const
    {
        return mStatus;
    }
}
