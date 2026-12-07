#include "editorlayer.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <filesystem>

#include <imgui.h>
#include <imgui_internal.h>
#include <implot.h>

#include "filedialog.h"
#include "panels.h"
#include "ui/layout.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"
#include "mse/core/version.h"
#include "mse/editor/editorapp.h"
#include "mse/editor/exporter.h"

namespace mse::editor
{
    namespace
    {
        // Most commands the palette shows.
        constexpr uint32_t MaxPaletteRows = 14;
        // Frames after a layout was built during which the default tabs are selected.
        constexpr uint32_t DefaultTabFrames = 3;

        // A keyboard shortcut and what it does, for Help > Keyboard shortcuts (the list docs/architecture.md, "The look: theme, fonts, icons, kit" gives; the
        // keys are handled by HandleShortcuts and by the viewport while it has the pointer).
        struct ShortcutInfo
        {
            const char* Keys;
            const char* Action;
        };
        constexpr ShortcutInfo Shortcuts[] = {
            {"Ctrl+N", "New model"},
            {"Ctrl+O", "Open a model"},
            {"Ctrl+S", "Save"},
            {"Ctrl+Shift+S", "Save as"},
            {"Ctrl+Q", "Quit"},
            {"Ctrl+Z", "Undo"},
            {"Ctrl+Y, Ctrl+Shift+Z", "Redo"},
            {"F2", "Rename the selection"},
            {"Ctrl+D", "Duplicate the selection"},
            {"Del", "Delete the selection"},
            {"Ctrl+Shift+P", "Command palette"},
            {"F5", "Run the simulation / pause"},
            {"F10", "One step"},
            {"Shift+F5", "Stop: back to the model"},
            {"Ctrl+Shift+F5", "Reset the run to the start"},
            {"Q", "Select (viewport)"},
            {"W", "Move (viewport)"},
            {"E", "Rotate (viewport)"},
            {"R", "Scale (viewport)"},
            {"L", "World or own axes (viewport)"},
            {"Shift+S", "Snap to steps (viewport)"},
            {"F", "Focus on the selection (viewport)"},
            {"1, 3, 7", "View from the front, the right, above (viewport; with Ctrl: from the other side)"},
            {"5", "Orthographic or perspective (viewport)"},
        };

        // The UTF-8 of an icon for a menu entry (nullptr for none).
        const char* menuIcon(ui::Icon icon)
        {
            return ui::getIconGlyphText(icon);
        }
    }

    struct EditorLayer::Impl
    {
        Impl(Application& application, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log)
            : App(application), Session(session), Registry(registry), Context(session, registry), Viewport(application, session), Console(std::move(log))
        {
        }

        void BuildDefaultLayout(ImGuiID dockSpaceId);
        void DrawMenuBar();
        void DrawShortcuts(const ImVec2& center);
        // The toolbar's height and the status bar's, in pixels at the theme's scale.
        float GetToolbarHeight() const;
        float GetStatusBarHeight() const;
        void DrawPanels();
        void DrawDialogs();
        void DrawPalette();
        void HandleShortcuts();
        void HandleDocumentRequest();
        void OpenPathDialog(FileDialogPurpose purpose, bool examplesTab = false);
        void OpenExportDialog();
        void DrawExportDialog(const ImVec2& center);
        void SaveDocument();

        Application& App;
        EditorSession& Session;
        const CommandRegistry& Registry;
        UiContext Context;
        HierarchyPanel Hierarchy;
        InspectorPanel Inspector;
        ViewportPanel Viewport;
        ConsolePanel Console;
        WindowBars Bars;
        AssetPanel Assets;
        NodeEditorPanel Nodes;
        TimelinePanel Timeline;
        std::array<PlotPanel, MaxPlots> Plots;
        std::array<ScopePanel, MaxScopeTabs> Scopes;
        std::vector<ScopeDefinition> ScopeList;  // the document's scopes of this frame; bounded by MaxBlocks
        SpectrumPanel Spectrum;
        PointsPanel Points;
        JacobianPanel Jacobian;
        JacobianPlotPanel JacobianPlot;
        StatesPanel States;
        LibraryPanel Library;
        uint64_t FrameNumber = 0;

        // The cross-platform file dialog (Browse + Examples tabs).
        FileDialog Files;
        // The action that waits for the answer about unsaved changes (file.new, file.open, template.new, app.quit).
        std::string GuardAction;
        Json GuardParams = Json::object();
        bool OpenGuard = false;
        // The guarded action goes on after "save as" wrote the document.
        bool GuardAfterSave = false;
        bool OpenAbout = false;
        bool OpenShortcuts = false;
        // The export dialog: what its fields hold (the sizes as the text that was typed), whether the files it
        // would write exist - looked up when the path or the kind of export changes and after an export, not per
        // frame -, and what the last export answered.
        bool OpenExport = false;
        std::string ExportPath;
        std::string ExportTitle;
        std::string ExportWidth;
        std::string ExportHeight;
        bool ExportHud = true;
        bool ExportMechanism = true;
        // the graphics quality's preset the program draws with ("low" ... "ultra")
        std::string ExportQuality = "high";
        bool ExportPackOnly = false;
        bool ExportOverwrite = false;
        bool ExportExists = false;
        std::string ExportCheckedPath;
        bool ExportCheckedPackOnly = false;
        std::string ExportResult;
        bool ExportFailed = false;
        // Frames until the default tabs are selected after a layout was built.
        uint32_t SelectDefaultTabs = 0;
        std::string PaletteFilter;
        bool PaletteWasOpen = false;
    };

    float EditorLayer::Impl::GetToolbarHeight() const
    {
        return ui::getToolbarBarHeight();
    }

    float EditorLayer::Impl::GetStatusBarHeight() const
    {
        return ui::getStatusBarHeight();
    }

    void EditorLayer::Impl::BuildDefaultLayout(ImGuiID dockSpaceId)
    {
        // The dock builder is ImGui's interface for creating a layout from code (imgui_internal.h).
        ImGui::DockBuilderRemoveNode(dockSpaceId);
        ImGui::DockBuilderAddNode(dockSpaceId, ImGuiDockNodeFlags_DockSpace);
        //The area between the menu bar with the toolbar and the status bar. In the very first frame Dear ImGui does not
        //know the bars yet (the work area follows a frame late): the layout is built for the size the dock space will
        //have, so that the first layout and one built by "reset the layout" are the same to the pixel.
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        const float scale = getThemeScale();
        const ImVec2 work(viewport->Size.x, std::max(viewport->Size.y - ImGui::GetFrameHeight() - GetToolbarHeight() - GetStatusBarHeight(), 1.0f));
        ImGui::DockBuilderSetNodeSize(dockSpaceId, work);
        // The side columns in pixels (docs/architecture.md, "The look: theme, fonts, icons, kit"): a part of the width within a minimum and a maximum, both
        // times the UI scale, and together never more than MaxSideShare of the window's width.
        float leftWidth = std::clamp(LeftFraction * work.x, MinLeftWidth * scale, MaxLeftWidth * scale);
        float rightWidth = std::clamp(RightFraction * work.x, MinRightWidth * scale, MaxRightWidth * scale);
        if(leftWidth + rightWidth > MaxSideShare * work.x)
        {
            const float shrink = MaxSideShare * work.x / (leftWidth + rightWidth);
            leftWidth *= shrink;
            rightWidth *= shrink;
        }
        ImGuiID center = dockSpaceId;
        ImGuiID left = ImGui::DockBuilderSplitNode(center, ImGuiDir_Left, leftWidth / work.x, nullptr, &center);
        const ImGuiID right = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, rightWidth / std::max(work.x - leftWidth, 1.0f), nullptr, &center);
        // The column between them, from the bottom: the dock of the results and the session (BottomFraction of the
        // height, at least MinBottomHeight: a plot keeps readable axes), the timeline strip (the theme's transport
        // height), and the viewport with the diagram as a tab behind it.
        const float bottomHeight = std::min(std::max(BottomFraction * work.y, MinBottomHeight * scale), 0.5f * work.y);
        const float upper = std::max(work.y - bottomHeight, 1.0f);
        const float timelineHeight = ui::getTransportHeight();
        const ImGuiID bottom = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, bottomHeight / work.y, nullptr, &center);
        const ImGuiID timeline = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, std::min(timelineHeight / upper, 0.4f), nullptr, &center);
        const std::span<const PanelInfo> panels = getPanels();
        const auto dock = [&panels](PanelId panel, ImGuiID node)
        {
            ImGui::DockBuilderDockWindow(panels[static_cast<uint32_t>(panel)].Window, node);
        };
        dock(PanelId::HIERARCHY, left);
        dock(PanelId::LIBRARY, left);
        dock(PanelId::INSPECTOR, right);
        // The diagram and the Jacobian visualizer are tabs next to the viewport: they need the room, and show the same model.
        dock(PanelId::VIEWPORT, center);
        dock(PanelId::NODES, center);
        dock(PanelId::JACOBIAN, center);
        dock(PanelId::STATES, center);
        dock(PanelId::TIMELINE, timeline);
        // The bottom dock's tabs in order: the console, the plots (the scope tabs dock after them when they appear),
        // the spectrum, the sensors, the history, the assets.
        dock(PanelId::CONSOLE, bottom);
        for(uint32_t plot = 0; plot < MaxPlots; ++plot)
        {
            dock(static_cast<PanelId>(static_cast<uint32_t>(PanelId::PLOT_1) + plot), bottom);
        }
        dock(PanelId::SPECTRUM, bottom);
        dock(PanelId::POINTS, bottom);
        dock(PanelId::HISTORY, bottom);
        dock(PanelId::ASSETS, bottom);
        // The timeline is a strip without a tab.
        if(ImGuiDockNode* node = ImGui::DockBuilderGetNode(timeline))
        {
            node->LocalFlags |= ImGuiDockNodeFlags_NoTabBar;
        }
        ImGui::DockBuilderFinish(dockSpaceId);
        SelectDefaultTabs = DefaultTabFrames;
    }

    void EditorLayer::Impl::OpenPathDialog(FileDialogPurpose purpose, bool examplesTab)
    {
        Files.Open(purpose, Session.GetPath(), Session.GetUi().RecentFiles, examplesTab);
    }

    void EditorLayer::Impl::SaveDocument()
    {
        if(Session.GetPath().empty())
        {
            OpenPathDialog(FileDialogPurpose::SAVE_AS);
        }
        else
        {
            Context.Run("file.save");
        }
    }

    void EditorLayer::Impl::OpenExportDialog()
    {
        OpenExport = true;
        // beside the model, under its name; the working directory and "scene" for a document without a file
        std::filesystem::path path = Session.GetPath();
        path.replace_extension();
        ExportPath = path.empty() ? std::string("scene") : path.string();
        ExportTitle = std::filesystem::path(ExportPath).filename().string();
        const ExportOptions defaults;
        ExportWidth = std::to_string(defaults.Width);
        ExportHeight = std::to_string(defaults.Height);
        ExportHud = defaults.Hud;
        ExportMechanism = defaults.Mechanism != MechanismMode::OFF;
        ExportQuality = std::string(getQualityPresetName(defaults.Quality));
        ExportPackOnly = false;
        ExportOverwrite = false;
        ExportCheckedPath.clear();
        ExportExists = false;
        ExportResult.clear();
        ExportFailed = false;
        // what an export answered after the dialog was closed is not this dialog's
        CommandOutcome stale;
        Context.TakeOutcome(stale);
    }

    void EditorLayer::Impl::DrawExportDialog(const ImVec2& center)
    {
        if(OpenExport)
        {
            ImGui::OpenPopup("Export");
            OpenExport = false;
        }
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        // a fixed width, and the height of what is shown: rows come and go (the overwrite box, the result)
        ImGui::SetNextWindowSize(ImVec2(560.0f, 0.0f), ImGuiCond_Always);
        if(!ImGui::BeginPopupModal("Export", nullptr, ImGuiWindowFlags_NoResize))
        {
            return;
        }
        const ImVec2 position = ImGui::GetWindowPos();
        Context.ItemRect("export/window", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
        ImGui::TextUnformatted("Export the scene");
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextDisabled("%s", ExportPackOnly ? "A pack: one file with the scene and every file it needs, played by msim-runtime." : "A program: one file that plays the scene, with its manifest and the third-party notices beside it.");
        ImGui::PopTextWrapPos();

        // a field's text: what was committed, or what is being typed
        const auto field = [this](const char* name, const char* id, std::string& text, float width)
        {
            std::string typed;
            if(Context.TextField(name, id, text, typed, width))
            {
                text = typed;
            }
            if(const char* live = Context.GetLiveText(name))
            {
                text = live;
            }
        };
        const float labelWidth = Context.TextWidth("Window height") + ImGui::GetStyle().ItemSpacing.x;
        const auto label = [labelWidth](const char* text)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(text);
            ImGui::SameLine(labelWidth);
        };
        label("File");
        if(ImGui::IsWindowAppearing())
        {
            ImGui::SetKeyboardFocusHere();
        }
        field("export/path", "##exportpath", ExportPath, -1.0f);
        label("Window title");
        field("export/title", "##exporttitle", ExportTitle, -1.0f);
        label("Window width");
        field("export/width", "##exportwidth", ExportWidth, 120.0f);
        label("Window height");
        field("export/height", "##exportheight", ExportHeight, 120.0f);
        bool hud = ExportHud;
        if(ui::toggle(Context, "export/hud", "Show the status window at the start", hud))
        {
            ExportHud = hud;
        }
        // checked: "auto" - the mechanism where a body has no mesh; unchecked: "off" (the command takes "on" too)
        bool mechanism = ExportMechanism;
        if(ui::toggle(Context, "export/mechanism", "Draw the mechanism", mechanism))
        {
            ExportMechanism = mechanism;
        }
        // the graphics quality: a button per preset, the chosen one marked (export.runtime's "quality")
        label("Quality");
        {
            const ui::Segment presets[4] = {{"export/quality/low", "low", ui::Icon::NONE, {}}, {"export/quality/medium", "medium", ui::Icon::NONE, {}}, {"export/quality/high", "high", ui::Icon::NONE, {}}, {"export/quality/ultra", "ultra", ui::Icon::NONE, {}}};
            uint32_t chosen = 4;
            for(uint32_t i = 0; i < 4; ++i)
            {
                chosen = presets[i].Label == ExportQuality ? i : chosen;
            }
            if(ui::segmentedControl(Context, "export/quality", presets, chosen))
            {
                ExportQuality = std::string(presets[chosen].Label);
            }
        }
        bool packOnly = ExportPackOnly;
        if(ui::toggle(Context, "export/pack_only", "Pack only (.msimpak), without the program", packOnly))
        {
            ExportPackOnly = packOnly;
        }

        // the files the export would write: asked again when what names them changes
        if(ExportCheckedPath != ExportPath || ExportCheckedPackOnly != ExportPackOnly)
        {
            ExportCheckedPath = ExportPath;
            ExportCheckedPackOnly = ExportPackOnly;
            std::error_code code;
            ExportExists = !ExportPath.empty() && std::filesystem::exists(std::filesystem::symlink_status(ExportPath, code));
            if(!ExportPackOnly && !ExportPath.empty())
            {
                ExportExists = ExportExists || std::filesystem::exists(std::filesystem::symlink_status(ExportPath + ".manifest.json", code)) || std::filesystem::exists(std::filesystem::symlink_status(ExportPath + ".NOTICES.txt", code));
            }
            if(!ExportExists)
            {
                ExportOverwrite = false;
            }
        }
        if(ExportExists)
        {
            bool overwrite = ExportOverwrite;
            if(ui::toggle(Context, "export/overwrite", "The file exists: replace it", overwrite))
            {
                ExportOverwrite = overwrite;
            }
        }

        // what the last export answered arrives after the frame that asked for it
        CommandOutcome outcome;
        if(Context.TakeOutcome(outcome))
        {
            ExportFailed = outcome.Status != CommandStatus::OK;
            if(ExportFailed)
            {
                ExportResult = outcome.Error;
            }
            else
            {
                const auto number = [&outcome](const char* key)
                {
                    int64_t value = 0;
                    if(const Json* member = jsonFind(outcome.Result, key))
                    {
                        jsonToInt(*member, value);
                    }
                    return value;
                };
                const auto count = [&outcome](const char* key)
                {
                    const Json* list = jsonFind(outcome.Result, key);
                    return list != nullptr && list->is_array() ? static_cast<uint64_t>(list->size()) : 0;
                };
                std::string written;
                if(const Json* path = jsonFind(outcome.Result, "path"))
                {
                    jsonToString(*path, written);
                }
                const bool program = jsonFind(outcome.Result, "total_bytes") != nullptr;
                ExportResult = "Wrote " + written + ": " + std::to_string(program ? number("total_bytes") : number("bytes")) + " bytes" + (program ? " (the pack: " + std::to_string(number("bytes")) + " bytes)" : std::string()) + ", "
                               + std::to_string(count("entries")) + " entries";
                if(count("left_out") > 0)
                {
                    ExportResult += "; left out: " + std::to_string(count("left_out"));
                }
                if(count("dynamic_requires") > 0)
                {
                    ExportResult += "; requires that could not be followed: " + std::to_string(count("dynamic_requires"));
                }
                // the first warning in full: the one about a scene that has nothing to draw must not be missed
                if(const Json* warnings = jsonFind(outcome.Result, "warnings"); warnings != nullptr && warnings->is_array() && !warnings->empty())
                {
                    std::string first;
                    jsonToString(warnings->front(), first);
                    ExportResult += "; warnings: " + std::to_string(warnings->size()) + " (" + first + ")";
                }
            }
            // the files exist now, or not: looked up again
            ExportCheckedPath.clear();
            ExportOverwrite = false;
        }
        if(!ExportResult.empty())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, ExportFailed ? getThemeColors().StatusError : getThemeColors().TextPrimary);
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextUnformatted(ExportResult.c_str(), ExportResult.c_str() + ExportResult.size());
            ImGui::PopTextWrapPos();
            ImGui::PopStyleColor();
            Context.Item("export/result", ExportResult);
        }

        ImGui::Separator();
        if(ui::button(Context, "export/export", "Export", ui::Icon::EXPORT, !ExportPath.empty(), true))
        {
            // a size that is no whole number is not sent: the dialog says so itself
            const auto size = [](const std::string& text, int64_t& value)
            {
                const std::from_chars_result parsed = std::from_chars(text.data(), text.data() + text.size(), value);
                return !text.empty() && parsed.ec == std::errc() && parsed.ptr == text.data() + text.size();
            };
            int64_t width = 0;
            int64_t height = 0;
            if(!size(ExportWidth, width) || !size(ExportHeight, height))
            {
                ExportResult = "The window's width and height must be whole numbers.";
                ExportFailed = true;
            }
            else
            {
                Json params = Json::object();
                params["path"] = ExportPath;
                if(!ExportTitle.empty())
                {
                    params["title"] = ExportTitle;
                }
                params["width"] = width;
                params["height"] = height;
                params["hud"] = ExportHud;
                params["mechanism"] = ExportMechanism ? "auto" : "off";
                params["quality"] = ExportQuality;
                if(ExportExists && ExportOverwrite)
                {
                    params["overwrite"] = true;
                }
                Context.RunWatched(ExportPackOnly ? "export.pack" : "export.runtime", std::move(params));
            }
        }
        ImGui::SameLine();
        if(ui::button(Context, "export/cancel", "Close") || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    void EditorLayer::Impl::DrawMenuBar()
    {
        if(!ImGui::BeginMainMenuBar())
        {
            return;
        }
        const UiState& ui = Context.GetUi();
        const UndoStack& stack = Session.GetUndoStack();
        const SimState run = Session.GetSimRunner().GetState();
        const bool inProgress = run == SimState::RUNNING || run == SimState::PAUSED;
        const bool hasResults = Session.GetResults() != nullptr && Session.GetResults()->GetSampleCount() > 0;
        if(ImGui::BeginMenu("File"))
        {
            if(Context.MenuItem("menu/File/New", "New", "Ctrl+N", false, true, menuIcon(ui::Icon::NEW)))
            {
                Context.RequestDocument("file.new");
            }
            if(ImGui::BeginMenu("New from template"))
            {
                const struct
                {
                    const char* Item;
                    const char* Label;
                    const char* Dimension;
                    const char* Analysis;
                } templates[4] = {{"menu/File/Template/planar_dynamic", "Planar, dynamic", "planar", "dynamic"},
                                  {"menu/File/Template/planar_kinematic", "Planar, kinematic", "planar", "kinematic"},
                                  {"menu/File/Template/spatial_dynamic", "Spatial, dynamic", "spatial", "dynamic"},
                                  {"menu/File/Template/spatial_kinematic", "Spatial, kinematic", "spatial", "kinematic"}};
                for(const auto& entry : templates)
                {
                    if(Context.MenuItem(entry.Item, entry.Label))
                    {
                        Json params = Json::object();
                        params["dimension"] = entry.Dimension;
                        params["analysis"] = entry.Analysis;
                        Context.RequestDocument("template.new", std::move(params));
                    }
                }
                ImGui::EndMenu();
            }
            Context.Item("menu/File/Template", "New from template");
            if(Context.MenuItem("menu/File/Open", "Open...", "Ctrl+O", false, true, menuIcon(ui::Icon::OPEN)))
            {
                OpenPathDialog(FileDialogPurpose::OPEN);
            }
            if(Context.MenuItem("menu/File/Examples", "Open example...", nullptr, false, true, menuIcon(ui::Icon::LAYERS)))
            {
                OpenPathDialog(FileDialogPurpose::OPEN, true);
            }
            if(ImGui::BeginMenu("Open recent", !ui.RecentFiles.empty()))
            {
                for(uint64_t i = 0; i < ui.RecentFiles.size(); ++i)
                {
                    if(Context.MenuItem("menu/File/Recent/" + std::to_string(i), ui.RecentFiles[i].c_str()))
                    {
                        Json params = Json::object();
                        params["path"] = ui.RecentFiles[i];
                        Context.RequestDocument("file.open", std::move(params));
                    }
                }
                ImGui::EndMenu();
            }
            Context.Item("menu/File/Recent", "Open recent", !ui.RecentFiles.empty());
            ImGui::Separator();
            if(Context.MenuItem("menu/File/Save", "Save", "Ctrl+S", false, true, menuIcon(ui::Icon::SAVE)))
            {
                SaveDocument();
            }
            if(Context.MenuItem("menu/File/SaveAs", "Save as...", "Ctrl+Shift+S"))
            {
                OpenPathDialog(FileDialogPurpose::SAVE_AS);
            }
            if(Context.MenuItem("menu/File/Compile", "Compile model..."))
            {
                OpenPathDialog(FileDialogPurpose::COMPILE);
            }
            if(Context.MenuItem("menu/File/Export", "Export program...", nullptr, false, true, menuIcon(ui::Icon::EXPORT)))
            {
                OpenExportDialog();
            }
            ImGui::SeparatorText("Results");
            // the recording of the last run, or a loaded one (results.save, results.load)
            if(Context.MenuItem("menu/File/SaveResults", "Save results...", nullptr, false, hasResults))
            {
                OpenPathDialog(FileDialogPurpose::SAVE_RESULTS);
            }
            if(Context.MenuItem("menu/File/LoadResults", "Load results...", nullptr, false, !inProgress))
            {
                OpenPathDialog(FileDialogPurpose::LOAD_RESULTS);
            }
            ImGui::Separator();
            if(Context.MenuItem("menu/File/Quit", "Quit", "Ctrl+Q"))
            {
                Context.RequestDocument("app.quit");
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/File", "File");
        if(ImGui::BeginMenu("Edit"))
        {
            const std::vector<std::string> undoNames = stack.GetUndoNames();
            const std::vector<std::string> redoNames = stack.GetRedoNames();
            const std::string undoLabel = undoNames.empty() ? std::string("Undo") : "Undo " + undoNames.front();
            const std::string redoLabel = redoNames.empty() ? std::string("Redo") : "Redo " + redoNames.front();
            if(Context.MenuItem("menu/Edit/Undo", undoLabel.c_str(), "Ctrl+Z", false, !undoNames.empty(), menuIcon(ui::Icon::UNDO)))
            {
                Context.Run("edit.undo");
            }
            if(Context.MenuItem("menu/Edit/Redo", redoLabel.c_str(), "Ctrl+Y", false, !redoNames.empty(), menuIcon(ui::Icon::REDO)))
            {
                Context.Run("edit.redo");
            }
            ImGui::Separator();
            const bool selection = !Session.GetSelection().empty();
            // the entries say which entities they act on (also while Properties shows a page that is no entity's)
            std::string which;
            if(Session.GetSelection().size() == 1)
            {
                const Entity first = Session.GetScene().FindEntity(Session.GetSelection().front());
                which = first != NullEntity ? " " + Session.GetScene().GetName(first) : std::string();
            }
            else if(Session.GetSelection().size() > 1)
            {
                which = " " + std::to_string(Session.GetSelection().size()) + " entities";
            }
            const std::string renameLabel = "Rename" + (Session.GetSelection().size() == 1 ? which : std::string());
            const std::string duplicateLabel = "Duplicate" + (Session.GetSelection().size() == 1 ? which : std::string());
            const std::string deleteLabel = "Delete" + which;
            if(Context.MenuItem("menu/Edit/Rename", renameLabel.c_str(), "F2", false, selection, menuIcon(ui::Icon::RENAME)))
            {
                Hierarchy.StartRename(Session.GetSelection().front());
            }
            if(Context.MenuItem("menu/Edit/Duplicate", duplicateLabel.c_str(), "Ctrl+D", false, selection, menuIcon(ui::Icon::DUPLICATE)))
            {
                Json params = Json::object();
                params["entity"] = Session.GetSelection().front().ToString();
                params["select"] = true;
                Context.Run("entity.duplicate", std::move(params));
            }
            if(Context.MenuItem("menu/Edit/Delete", deleteLabel.c_str(), "Del", false, selection, menuIcon(ui::Icon::DELETE)))
            {
                //one step for the selection; a selected descendant goes with its ancestor
                runDestroy(Context, getSelectionRoots(Session.GetScene(), Session.GetSelection()));
            }
            if(Context.MenuItem("menu/Edit/SelectNone", "Select nothing", nullptr, false, selection))
            {
                Context.Run("selection.clear");
            }
            ImGui::Separator();
            if(ImGui::BeginMenuEx("Preferences", menuIcon(ui::Icon::SETTINGS)))
            {
                if(Context.MenuItem("menu/Edit/Preferences/Graphics", "Graphics...", nullptr, ui.PanelOpen[static_cast<uint32_t>(PanelId::GRAPHICS)], true, menuIcon(ui::Icon::PANEL_GRAPHICS)))
                {
                    Json params = Json::object();
                    params["panel"] = "graphics";
                    Context.Run("ui.focus", std::move(params));
                }
                // the UI scale (ui.set_options ui_scale)
                if(ImGui::BeginMenu("Interface size"))
                {
                    for(const uint32_t percent : {75u, 100u, 125u, 150u, 175u, 200u})
                    {
                        const double value = static_cast<double>(percent) / 100.0;
                        const std::string label = std::to_string(percent) + " %";
                        if(Context.MenuItem("menu/Edit/Preferences/Scale/" + std::to_string(percent), label.c_str(), nullptr, ui.UiScale == value))
                        {
                            Json params = Json::object();
                            params["ui_scale"] = value;
                            Context.Run("ui.set_options", std::move(params));
                        }
                    }
                    ImGui::EndMenu();
                }
                Context.Item("menu/Edit/Preferences/Scale", "Interface size");
                ImGui::EndMenu();
            }
            Context.Item("menu/Edit/Preferences", "Preferences");
            if(Context.MenuItem("menu/Edit/Palette", "Command palette...", "Ctrl+Shift+P", false, true, menuIcon(ui::Icon::PALETTE)))
            {
                Json params = Json::object();
                params["palette_open"] = true;
                Context.Run("ui.set_options", std::move(params));
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/Edit", "Edit");
        if(ImGui::BeginMenu("View"))
        {
            // A panel's entry shows the panel: it opens it if it is closed and brings it to the front of its tabs.
            const std::span<const PanelInfo> panels = getPanels();
            //one per panel, in the order of PanelId
            constexpr auto panelIcons = std::to_array<ui::Icon>({ui::Icon::PANEL_TREE, ui::Icon::PANEL_PROPERTIES, ui::Icon::PANEL_VIEWPORT, ui::Icon::PANEL_ASSETS, ui::Icon::PANEL_CONSOLE, ui::Icon::PANEL_HISTORY, ui::Icon::PANEL_DIAGRAM, ui::Icon::TIME, ui::Icon::PANEL_PLOT, ui::Icon::PANEL_PLOT, ui::Icon::PANEL_PLOT, ui::Icon::PANEL_PLOT, ui::Icon::PANEL_SPECTRUM, ui::Icon::SENSOR, ui::Icon::PANEL_GRAPHICS, ui::Icon::GRID, ui::Icon::LAYERS, ui::Icon::BLOCK});
            static_assert(panelIcons.size() == PanelCount);
            for(uint32_t i = 0; i < PanelCount; ++i)
            {
                if(Context.MenuItem(std::string("menu/View/") + panels[i].Name, panels[i].Title, nullptr, ui.PanelOpen[i], true, menuIcon(panelIcons[i])))
                {
                    Json params = Json::object();
                    params["panel"] = panels[i].Name;
                    Context.Run("ui.focus", std::move(params));
                }
            }
            if(ImGui::BeginMenu("Close panel"))
            {
                for(uint32_t i = 0; i < PanelCount; ++i)
                {
                    if(Context.MenuItem(std::string("menu/View/Close/") + panels[i].Name, panels[i].Title, nullptr, false, ui.PanelOpen[i]))
                    {
                        Json params = Json::object();
                        params["panel"] = panels[i].Name;
                        params["open"] = false;
                        Context.Run("ui.set_panel", std::move(params));
                    }
                }
                ImGui::EndMenu();
            }
            Context.Item("menu/View/Close", "Close panel");
            ImGui::SeparatorText("Mechanism");
            const struct
            {
                const char* Item;
                const char* Label;
                MechanismMode Mode;
                ui::Icon Glyph;
            } mechanismItems[4] = {{"menu/View/mechanism_meshes", "Meshes", MechanismMode::MESHES, ui::Icon::BODY},
                                   {"menu/View/mechanism_shapes", "Simplified", MechanismMode::SHAPES, ui::Icon::SHAPES},
                                   {"menu/View/mechanism_wires", "Wireframe", MechanismMode::WIRES, ui::Icon::WIRES},
                                   {"menu/View/mechanism_both", "Both", MechanismMode::BOTH, ui::Icon::NONE}};
            for(const auto& item : mechanismItems)
            {
                if(Context.MenuItem(item.Item, item.Label, nullptr, ui.Overlays.Mechanism == item.Mode, true, menuIcon(item.Glyph)))
                {
                    Json params = Json::object();
                    params["mechanism"] = std::string(getMechanismModeName(item.Mode));
                    Context.Run("view.set_overlays", std::move(params));
                }
            }
            ImGui::Separator();
            if(Context.MenuItem("menu/View/ResetLayout", "Reset layout", nullptr, false, true, menuIcon(ui::Icon::LAYERS)))
            {
                Context.Run("ui.reset_layout");
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/View", "View");
        if(ImGui::BeginMenu("Model"))
        {
            // the tree's create menu: the same entries and commands (hierarchy/create/<kind>)
            if(ImGui::BeginMenuEx("Add", menuIcon(ui::Icon::ADD)))
            {
                Hierarchy.DrawCreateEntries(Context, "menu/Model/Add/");
                ImGui::EndMenu();
            }
            Context.Item("menu/Model/Add", "Add");
            ImGui::Separator();
            // the pages of Properties that are no entity's (the model tree's rows Settings, Solver, Parameters)
            const InspectedItem inspected = getInspected(Session);
            const struct
            {
                const char* Item;
                const char* Label;
                const char* Page;
                ui::Icon Glyph;
                InspectedKind Kind;
            } pages[] = {{"menu/Model/Settings", "Settings", "settings", ui::Icon::SETTINGS, InspectedKind::SETTINGS}, {"menu/Model/Solver", "Solver", "solver", ui::Icon::SOLVER, InspectedKind::SOLVER}, {"menu/Model/Parameters", "Parameters", "parameters", ui::Icon::PARAMETERS, InspectedKind::PARAMETERS}};
            for(const auto& page : pages)
            {
                if(Context.MenuItem(page.Item, page.Label, nullptr, inspected.Kind == page.Kind, true, menuIcon(page.Glyph)))
                {
                    Json params = Json::object();
                    params["item"] = page.Page;
                    Context.Run("ui.inspect", std::move(params));
                    params = Json::object();
                    params["panel"] = "inspector";
                    Context.Run("ui.focus", std::move(params));
                }
            }
            ImGui::Separator();
            if(Context.MenuItem("menu/Model/Validate", "Validate", nullptr, false, true, menuIcon(ui::Icon::OK)))
            {
                Bars.Validate(Context);
            }
            if(Context.MenuItem("menu/Model/AutoLayout", "Arrange diagram", nullptr, false, true, menuIcon(ui::Icon::AUTO_LAYOUT)))
            {
                Context.Run("node.auto_layout");
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/Model", "Model");
        if(ImGui::BeginMenu("Simulate"))
        {
            const bool hasRun = run != SimState::IDLE;
            if(Context.MenuItem("menu/Simulation/Start", "Start", nullptr, false, !hasRun))
            {
                Context.Run("sim.start");
            }
            if(Context.MenuItem("menu/Simulation/Play", "Run", "F5", false, run == SimState::PAUSED, menuIcon(ui::Icon::PLAY)))
            {
                Context.Run("sim.play");
            }
            if(Context.MenuItem("menu/Simulation/Pause", "Pause", "F5", false, run == SimState::RUNNING, menuIcon(ui::Icon::PAUSE)))
            {
                Context.Run("sim.pause");
            }
            if(Context.MenuItem("menu/Simulation/Step", "Step", "F10", false, run == SimState::PAUSED, menuIcon(ui::Icon::STEP)))
            {
                Json params = Json::object();
                params["steps"] = 1;
                Context.Run("sim.step", std::move(params));
            }
            if(Context.MenuItem("menu/Simulation/Reset", "Reset", "Ctrl+Shift+F5", false, hasRun, menuIcon(ui::Icon::RESET_RUN)))
            {
                Context.Run("sim.reset");
            }
            if(Context.MenuItem("menu/Simulation/Stop", "Stop", "Shift+F5", false, hasRun, menuIcon(ui::Icon::STOP)))
            {
                Context.Run("sim.stop");
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/Simulation", "Simulate");
        if(ImGui::BeginMenu("Results"))
        {
            if(Context.MenuItem("menu/Results/NewPlot", "New plot", nullptr, false, true, menuIcon(ui::Icon::PANEL_PLOT)))
            {
                Context.Run("plot.create");
            }
            if(Context.MenuItem("menu/Results/Play", "Play recording", nullptr, false, hasResults && !inProgress, menuIcon(ui::Icon::PLAY)))
            {
                Context.Run("playback.start");
                Context.Run("playback.play");
            }
            if(Context.MenuItem("menu/Results/Spectrum", "Spectrum", nullptr, false, true, menuIcon(ui::Icon::PANEL_SPECTRUM)))
            {
                Json params = Json::object();
                params["panel"] = "spectrum";
                Context.Run("ui.focus", std::move(params));
            }
            if(Context.MenuItem("menu/Results/Sensors", "Sensors table", nullptr, false, true, menuIcon(ui::Icon::TABLE)))
            {
                Json params = Json::object();
                params["panel"] = "points";
                Context.Run("ui.focus", std::move(params));
            }
            if(Context.MenuItem("menu/Results/Jacobian", "Jacobian", nullptr, false, true, menuIcon(ui::Icon::GRID)))
            {
                Json params = Json::object();
                params["panel"] = "jacobian";
                Context.Run("ui.focus", std::move(params));
            }
            if(Context.MenuItem("menu/Results/States", "States", nullptr, false, true, menuIcon(ui::Icon::LAYERS)))
            {
                Json params = Json::object();
                params["panel"] = "states";
                Context.Run("ui.focus", std::move(params));
            }
            ImGui::Separator();
            if(Context.MenuItem("menu/Results/Clear", "Clear results", nullptr, false, Session.GetResults() != nullptr && !inProgress, menuIcon(ui::Icon::CLEAR)))
            {
                Context.Run("results.clear");
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/Results", "Results");
        if(ImGui::BeginMenu("Help"))
        {
            if(Context.MenuItem("menu/Help/Shortcuts", "Keyboard shortcuts", nullptr, false, true, menuIcon(ui::Icon::KEYBOARD)))
            {
                OpenShortcuts = true;
            }
            if(Context.MenuItem("menu/Help/About", "About", nullptr, false, true, menuIcon(ui::Icon::INFO)))
            {
                OpenAbout = true;
            }
            ImGui::EndMenu();
        }
        Context.Item("menu/Help", "Help");
        ImGui::EndMainMenuBar();
    }

    void EditorLayer::Impl::DrawShortcuts(const ImVec2& center)
    {
        if(OpenShortcuts)
        {
            ImGui::OpenPopup("Keyboard shortcuts");
            OpenShortcuts = false;
        }
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        if(!ImGui::BeginPopupModal("Keyboard shortcuts", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        {
            return;
        }
        const ImVec2 position = ImGui::GetWindowPos();
        Context.ItemRect("dialog/shortcuts", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
        if(ImGui::BeginTable("shortcuts", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
        {
            for(uint32_t i = 0; i < std::size(Shortcuts); ++i)
            {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextAccent);
                ImGui::TextUnformatted(Shortcuts[i].Keys);
                ImGui::PopStyleColor();
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(Shortcuts[i].Action);
                Context.Item("dialog/shortcuts/" + std::to_string(i), std::string(Shortcuts[i].Keys) + "  " + Shortcuts[i].Action);
            }
            ImGui::EndTable();
        }
        ImGui::Separator();
        if(ui::button(Context, "dialog/close", "Close", ui::Icon::NONE, true, true) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    void EditorLayer::Impl::DrawPanels()
    {
        const UiState& ui = Context.GetUi();
        const std::span<const PanelInfo> panels = getPanels();
        // The order the panels are drawn in is the order of their tabs in a dock when a layout is built: the bottom
        // dock's tabs as the design has them (console, plots, spectrum, sensors, history, assets).
        constexpr auto DrawOrder = std::to_array<PanelId>({PanelId::HIERARCHY, PanelId::LIBRARY, PanelId::INSPECTOR, PanelId::VIEWPORT, PanelId::NODES, PanelId::JACOBIAN, PanelId::STATES, PanelId::TIMELINE, PanelId::CONSOLE, PanelId::PLOT_1, PanelId::PLOT_2, PanelId::PLOT_3, PanelId::PLOT_4, PanelId::SPECTRUM, PanelId::POINTS, PanelId::HISTORY, PanelId::ASSETS, PanelId::GRAPHICS});
        //every panel once
        static_assert(DrawOrder.size() == PanelCount);
        static_assert([](const auto& order)
                      {
                          for(uint32_t a = 0; a < order.size(); ++a)
                          {
                              for(uint32_t b = a + 1; b < order.size(); ++b)
                              {
                                  if(order[a] == order[b])
                                  {
                                      return false;
                                  }
                              }
                          }
                          return true;
                      }(DrawOrder));
        for(const PanelId drawn : DrawOrder)
        {
            const uint32_t i = static_cast<uint32_t>(drawn);
            if(!ui.PanelOpen[i])
            {
                continue;
            }
            bool open = true;
            switch(static_cast<PanelId>(i))
            {
            case PanelId::HIERARCHY:
                Hierarchy.Draw(Context, open);
                break;
            case PanelId::LIBRARY:
            {
                ImGuiID leftDock = 0;
                if(const ImGuiWindow* hierarchyWindow = ImGui::FindWindowByName(panels[static_cast<uint32_t>(PanelId::HIERARCHY)].Window); hierarchyWindow != nullptr)
                {
                    leftDock = hierarchyWindow->DockId;
                }
                Library.Draw(Context, open, leftDock);
                break;
            }
            case PanelId::INSPECTOR:
                Inspector.Draw(Context, open);
                break;
            case PanelId::VIEWPORT:
                Viewport.Draw(Context, open);
                break;
            case PanelId::ASSETS:
                Assets.Draw(Context, open);
                break;
            case PanelId::CONSOLE:
                Console.Draw(Context, open);
                break;
            case PanelId::HISTORY:
                drawHistoryPanel(Context, open);
                break;
            case PanelId::NODES:
                Nodes.Draw(Context, open);
                break;
            case PanelId::JACOBIAN:
            {
                ImGuiID centerDock = 0;
                if(const ImGuiWindow* viewportWindow = ImGui::FindWindowByName(panels[static_cast<uint32_t>(PanelId::VIEWPORT)].Window); viewportWindow != nullptr)
                {
                    centerDock = viewportWindow->DockId;
                }
                Jacobian.Draw(Context, open, centerDock);
                break;
            }
            case PanelId::STATES:
            {
                ImGuiID centerDock = 0;
                if(const ImGuiWindow* viewportWindow = ImGui::FindWindowByName(panels[static_cast<uint32_t>(PanelId::VIEWPORT)].Window); viewportWindow != nullptr)
                {
                    centerDock = viewportWindow->DockId;
                }
                States.Draw(Context, open, centerDock);
                break;
            }
            case PanelId::TIMELINE:
                Timeline.Draw(Context, open);
                break;
            case PanelId::PLOT_1:
            case PanelId::PLOT_2:
            case PanelId::PLOT_3:
            case PanelId::PLOT_4:
                Plots[i - static_cast<uint32_t>(PanelId::PLOT_1)].Draw(Context, open, i - static_cast<uint32_t>(PanelId::PLOT_1));
                break;
            case PanelId::SPECTRUM:
                Spectrum.Draw(Context, open);
                break;
            case PanelId::POINTS:
                Points.Draw(Context, open);
                break;
            case PanelId::GRAPHICS:
                drawGraphicsPanel(Context, open);
                break;
            }
            // The window's close button: the panel is closed by the command, as from anywhere else.
            if(!open)
            {
                Json params = Json::object();
                params["panel"] = panels[i].Name;
                params["open"] = false;
                Context.Run("ui.set_panel", std::move(params));
            }
        }
        // The scope blocks' live plot windows (closed by default), docked with the plots when opened (they do not take
        // the focus unless scope.focus asked for it).
        collectScopes(Session.GetScene(), Session.GetBlockWidths(), ScopeList);
        ImGuiID plotDock = 0;
        if(const ImGuiWindow* plotWindow = ImGui::FindWindowByName(panels[static_cast<uint32_t>(PanelId::PLOT_1)].Window); plotWindow != nullptr)
        {
            plotDock = plotWindow->DockId;
        }
        const uint64_t scopeCount = std::min<uint64_t>(ScopeList.size(), MaxScopeTabs);
        for(uint32_t i = 0; i < scopeCount; ++i)
        {
            if(!isScopeOpen(Context.GetUi(), ScopeList[i].Entity))
            {
                continue;
            }
            bool open = true;
            Scopes[i].Draw(Context, open, i, ScopeList[i], plotDock);
            if(!open)
            {
                Json params = Json::object();
                params["tab"] = i + 1;
                params["open"] = false;
                Context.Run("scope.set_open", std::move(params));
            }
        }
        // a request to bring forward a tab that no longer exists (its scope was destroyed) or is closed goes: it must
        // not bring forward a later scope that gets that tab
        const uint32_t focusScope = Context.GetUi().FocusScope;
        if(focusScope > scopeCount || (focusScope > 0 && !isScopeOpen(Context.GetUi(), ScopeList[static_cast<uint64_t>(focusScope - 1)].Entity)))
        {
            Context.ClearScopeFocusRequest();
        }
        // Lower-docked live signal graph for selected Jacobian entries.
        const bool showJacobianPlot = Context.GetUi().Jacobian.ShowPlot && !Context.GetUi().Jacobian.SelectedCells.empty();
        if(showJacobianPlot)
        {
            bool plotOpen = true;
            JacobianPlot.Draw(Context, plotOpen, plotDock);
            if(!plotOpen)
            {
                Json params = Json::object();
                params["show_plot"] = false;
                Context.Run("jacobian.set_view", std::move(params));
            }
        }
        if(Context.GetUi().FocusJacobianPlot && !showJacobianPlot)
        {
            Context.ClearJacobianPlotFocusRequest();
        }
        // In the frames after a layout was built, while its windows get their tabs: the tabs that show by
        // default (which of several windows docked together shows first is otherwise an accident of their order).
        if(SelectDefaultTabs != 0)
        {
            --SelectDefaultTabs;
            for(PanelId panel : {PanelId::HIERARCHY, PanelId::VIEWPORT, PanelId::CONSOLE})
            {
                ImGuiWindow* window = ImGui::FindWindowByName(panels[static_cast<uint32_t>(panel)].Window);
                if(window != nullptr && window->DockNode != nullptr)
                {
                    window->DockNode->SelectedTabId = window->TabId;
                    if(window->DockNode->TabBar != nullptr)
                    {
                        window->DockNode->TabBar->NextSelectedTabId = window->TabId;
                    }
                }
            }
            //The window that appeared last has the focus (the history), and a menu that closes gives the focus
            //back to it - which brings its tab to the front. The viewport is the window to have the focus.
            if(SelectDefaultTabs == 0)
            {
                ImGui::SetWindowFocus(panels[static_cast<uint32_t>(PanelId::VIEWPORT)].Window);
            }
        }
        if(ui.FocusRequested)
        {
            ImGui::SetWindowFocus(panels[static_cast<uint32_t>(ui.FocusPanel)].Window);
            Context.ClearFocusRequest();
        }
    }

    void EditorLayer::Impl::HandleDocumentRequest()
    {
        std::string name;
        Json params;
        if(!Context.TakeDocumentRequest(name, params))
        {
            return;
        }
        if(Session.IsModified())
        {
            // Unsaved changes: the user decides first.
            GuardAction = std::move(name);
            GuardParams = std::move(params);
            OpenGuard = true;
            return;
        }
        Context.Run(name, std::move(params));
    }

    void EditorLayer::Impl::DrawDialogs()
    {
        const ImVec2 center = ImGui::GetMainViewport()->GetCenter();
        // --- unsaved changes ---
        if(OpenGuard)
        {
            ImGui::OpenPopup("Unsaved changes");
            OpenGuard = false;
        }
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        if(ImGui::BeginPopupModal("Unsaved changes", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        {
            const ImVec2 position = ImGui::GetWindowPos();
            Context.ItemRect("dialog/guard", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
            ImGui::TextUnformatted("The document has unsaved changes.");
            ImGui::TextDisabled("%s", GuardAction == "app.quit" ? "Save them before the program ends?" : "Save them before the document is replaced?");
            ImGui::Separator();
            if(ui::button(Context, "dialog/save", "Save", ui::Icon::SAVE, true, true))
            {
                if(Session.GetPath().empty())
                {
                    //the action goes on when the path dialog has written the file
                    GuardAfterSave = true;
                    OpenPathDialog(FileDialogPurpose::SAVE_AS);
                }
                else
                {
                    Context.Run("file.save");
                    Context.Run(GuardAction, GuardParams);
                    GuardAction.clear();
                }
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if(ui::button(Context, "dialog/discard", "Discard"))
            {
                GuardParams["discard"] = true;
                Context.Run(GuardAction, GuardParams);
                GuardAction.clear();
                ImGui::CloseCurrentPopup();
            }
            ImGui::SameLine();
            if(ui::button(Context, "dialog/cancel", "Cancel") || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            {
                GuardAction.clear();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        // --- file dialog (Browse + Examples) ---
        const FileDialogResult fileResult = Files.Draw(Context, center);
        if(fileResult.Action == FileDialogAction::ACCEPTED)
        {
            Json params = Json::object();
            params["path"] = fileResult.Path;
            if(fileResult.Purpose == FileDialogPurpose::OPEN)
            {
                Context.RequestDocument("file.open", std::move(params));
            }
            else if(fileResult.Purpose == FileDialogPurpose::SAVE_AS)
            {
                Context.Run("file.save", std::move(params));
                if(GuardAfterSave && !GuardAction.empty())
                {
                    Context.Run(GuardAction, GuardParams);
                }
            }
            else if(fileResult.Purpose == FileDialogPurpose::SAVE_RESULTS)
            {
                Context.Run("results.save", std::move(params));
            }
            else if(fileResult.Purpose == FileDialogPurpose::LOAD_RESULTS)
            {
                Context.Run("results.load", std::move(params));
            }
            else
            {
                Context.Run("file.compile", std::move(params));
            }
        }
        if(fileResult.Action != FileDialogAction::NONE)
        {
            GuardAfterSave = false;
            GuardAction.clear();
        }

        // --- export ---
        DrawExportDialog(center);

        // --- about ---
        if(OpenAbout)
        {
            ImGui::OpenPopup("About msim-editor");
            OpenAbout = false;
        }
        ImGui::SetNextWindowPos(center, ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        if(ImGui::BeginPopupModal("About msim-editor", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        {
            const std::string version = getVersionLine();
            ImGui::TextUnformatted(version.c_str());
            Context.Item("dialog/about", version);
            ImGui::TextDisabled("Editor for msim multibody simulations.");
            if(ui::button(Context, "dialog/close", "Close", ui::Icon::NONE, true, true) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            {
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        // --- keyboard shortcuts ---
        DrawShortcuts(center);
        // --- the model's issues (the status chip, Model > Validate) ---
        Bars.DrawIssues(Context);
    }

    void EditorLayer::Impl::DrawPalette()
    {
        const UiState& ui = Context.GetUi();
        if(!ui.PaletteOpen)
        {
            PaletteWasOpen = false;
            return;
        }
        const auto close = [this]()
        {
            Json params = Json::object();
            params["palette_open"] = false;
            Context.Run("ui.set_options", std::move(params));
        };
        const ImGuiViewport* viewport = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + 60.0f), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
        ImGui::SetNextWindowSize(ImVec2(520.0f, 0.0f), ImGuiCond_Always);
        bool open = true;
        if(ImGui::Begin("Command palette", &open, ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize))
        {
            const ImVec2 position = ImGui::GetWindowPos();
            Context.ItemRect("palette", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
            if(!PaletteWasOpen)
            {
                PaletteFilter.clear();
                ImGui::SetKeyboardFocusHere();
            }
            std::string typed;
            if(Context.TextField("palette/filter", "##filter", PaletteFilter, typed, -1.0f))
            {
                PaletteFilter = typed;
            }
            if(const char* live = Context.GetLiveText("palette/filter"))
            {
                PaletteFilter = live;
            }
            ImGui::TextDisabled("A command without parameters is executed; its answer shows in the console.");
            uint32_t shown = 0;
            for(const Command& command : Registry.GetCommands())
            {
                if(shown >= MaxPaletteRows)
                {
                    ImGui::TextDisabled("...");
                    break;
                }
                if(!PaletteFilter.empty() && command.Name.find(PaletteFilter) == std::string::npos)
                {
                    continue;
                }
                ++shown;
                const bool chosen = ImGui::Selectable(command.Name.c_str());
                Context.Item("palette/command/" + command.Name, command.Name);
                if(ImGui::IsItemHovered())
                {
                    ImGui::SetTooltip("%s", command.Doc.c_str());
                }
                if(chosen)
                {
                    if(command.Effect == CommandEffect::REPLACES_DOCUMENT || command.Name == "app.quit")
                    {
                        Context.RequestDocument(command.Name);
                    }
                    else
                    {
                        Context.RunReported(command.Name);
                    }
                    close();
                }
            }
            if(ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            {
                close();
            }
        }
        ImGui::End();
        if(!open)
        {
            close();
        }
        PaletteWasOpen = true;
    }

    void EditorLayer::Impl::HandleShortcuts()
    {
        const ImGuiIO& io = ImGui::GetIO();
        // While a text is being typed the keys belong to it; while a dialog is open, to the dialog.
        if(io.WantTextInput || ImGui::IsPopupOpen(nullptr, ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
        {
            return;
        }
        const SimState run = Session.GetSimRunner().GetState();
        // F5 and F10 ask whether the model is valid: the status of this document, not of the last frame's
        Bars.RefreshStatus(Context);
        if(io.KeyCtrl && io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_P, false))
        {
            Json params = Json::object();
            params["palette_open"] = !Context.GetUi().PaletteOpen;
            Context.Run("ui.set_options", std::move(params));
        }
        else if(io.KeyCtrl && !io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false))
        {
            if(Session.GetUndoStack().GetUndoCount() != 0)
            {
                Context.Run("edit.undo");
            }
        }
        else if(io.KeyCtrl && (ImGui::IsKeyPressed(ImGuiKey_Y, false) || (io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false))))
        {
            if(Session.GetUndoStack().GetRedoCount() != 0)
            {
                Context.Run("edit.redo");
            }
        }
        //Save as before Save: Ctrl+S must not answer Ctrl+Shift+S
        else if(io.KeyCtrl && io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_S, false))
        {
            OpenPathDialog(FileDialogPurpose::SAVE_AS);
        }
        else if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_S, false))
        {
            SaveDocument();
        }
        else if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_N, false))
        {
            Context.RequestDocument("file.new");
        }
        else if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_O, false))
        {
            OpenPathDialog(FileDialogPurpose::OPEN);
        }
        else if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_Q, false))
        {
            Context.RequestDocument("app.quit");
        }
        // the run (the toolbar's run group): F5 runs and pauses, F10 steps, Shift+F5 stops, Ctrl+Shift+F5 resets
        else if(io.KeyCtrl && io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_F5, false))
        {
            if(run != SimState::IDLE)
            {
                Context.Run("sim.reset");
            }
        }
        else if(io.KeyShift && !io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F5, false))
        {
            if(Session.GetPlayback().Active)
            {
                Context.Run("playback.stop");
            }
            if(run != SimState::IDLE)
            {
                Context.Run("sim.stop");
            }
        }
        else if(!io.KeyShift && !io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F5, false))
        {
            if(run == SimState::RUNNING)
            {
                Context.Run("sim.pause");
            }
            else if(run != SimState::IDLE || Bars.GetStatus().Valid)
            {
                if(run != SimState::PAUSED)
                {
                    Context.Run("sim.start");
                }
                Context.Run("sim.play");
            }
        }
        else if(!io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F10, false))
        {
            if(run == SimState::PAUSED || (run == SimState::IDLE && Bars.GetStatus().Valid))
            {
                if(run == SimState::IDLE)
                {
                    Context.Run("sim.start");
                }
                Json params = Json::object();
                params["steps"] = 1;
                Context.Run("sim.step", std::move(params));
            }
        }
    }

    EditorLayer::EditorLayer(Application& application, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log)
        : Layer("editor"), mImpl(std::make_unique<Impl>(application, session, registry, std::move(log)))
    {
        // The editor's fonts (a heavier weight, the icons) into the application's Dear ImGui context; ImPlot draws the
        // plots, in the theme's colours; its context lives as long as the layer (Dear ImGui's is the application's).
        ui::addEditorFonts();
        ImPlot::CreateContext();
        ui::applyPlotTheme();
    }

    EditorLayer::~EditorLayer()
    {
        if(mImpl != nullptr)
        {
            mImpl->States.ReleaseGpuResources(mImpl->App.GetDeviceManager());
        }
        mImpl.reset();
        ImPlot::DestroyContext();
    }

    void EditorLayer::OnDetach()
    {
        if(mImpl != nullptr)
        {
            mImpl->States.ReleaseGpuResources(mImpl->App.GetDeviceManager());
        }
    }

    void EditorLayer::ExecuteDeferred()
    {
        mImpl->Context.ExecuteDeferred();
    }

    uint32_t EditorLayer::GetPlotDrawnPoints(uint32_t index) const
    {
        return index < MaxPlots ? mImpl->Plots[index].GetDrawnPoints() : 0;
    }

    void EditorLayer::OnUpdate(const FrameTime& frameTime)
    {
        // The size of the text is a preference (ui.set_options): applied here, before the frame is built.
        static_assert(DefaultFontSize == static_cast<double>(DefaultUiFontSize) && MinFontSize == static_cast<double>(MinUiFontSize) && MaxFontSize == static_cast<double>(MaxUiFontSize), "uistate.h and mse/app/uifont.h must agree on the text sizes");
        const float fontSize = static_cast<float>(mImpl->Session.GetUi().FontSize);
        if(getUiFontSize() != fontSize)
        {
            setUiFontSize(fontSize);
        }
        // The UI scale (a preference) times the display's: the theme's sizes and the text are drawn at it.
        const float scale = mImpl->App.GetContentScale() * static_cast<float>(mImpl->Session.GetUi().UiScale);
        if(getThemeScale() != scale)
        {
            applyTheme(scale);
        }
        // A playing run advances with the frames: by the frame's time step, times the run's speed.
        if(mImpl->Session.GetSimRunner().GetState() == SimState::RUNNING)
        {
            Json params = Json::object();
            params["seconds"] = frameTime.DeltaSeconds;
            const CommandOutcome outcome = mImpl->Registry.Execute(mImpl->Session, "sim.advance", params);
            if(outcome.Status != CommandStatus::OK)
            {
                logWarn("editor", "sim.advance: {}", outcome.Error);
            }
        }
        // A playing playback likewise.
        else if(mImpl->Session.GetPlayback().Active && mImpl->Session.GetPlayback().Playing)
        {
            Json params = Json::object();
            params["seconds"] = frameTime.DeltaSeconds;
            const CommandOutcome outcome = mImpl->Registry.Execute(mImpl->Session, "playback.advance", params);
            if(outcome.Status != CommandStatus::OK)
            {
                logWarn("editor", "playback.advance: {}", outcome.Error);
            }
        }
    }

    void EditorLayer::OnImGui()
    {
        Impl& impl = *mImpl;
        impl.Context.BeginFrame(impl.App.GetWidth(), impl.App.GetHeight());
        impl.HandleShortcuts();
        impl.DrawMenuBar();
        // the main toolbar under the menu bar and the status bar at the bottom: the dock space takes what they leave
        switch(impl.Bars.DrawToolbar(impl.Context, impl.GetToolbarHeight()))
        {
        case ToolbarRequest::NEW:
            impl.Context.RequestDocument("file.new");
            break;
        case ToolbarRequest::OPEN:
            impl.OpenPathDialog(FileDialogPurpose::OPEN);
            break;
        case ToolbarRequest::SAVE:
            impl.SaveDocument();
            break;
        case ToolbarRequest::NONE:
            break;
        }
        impl.Bars.DrawStatusBar(impl.Context, impl.GetStatusBarHeight(), impl.App.GetFrameTime().DeltaSeconds);

        const ImGuiID dockSpaceId = ImGui::GetID("editor dock space");
        if(ImGui::DockBuilderGetNode(dockSpaceId) == nullptr || impl.Context.GetUi().ResetLayout)
        {
            impl.BuildDefaultLayout(dockSpaceId);
            impl.Context.ClearLayoutRequest();
        }
        ImGui::DockSpaceOverViewport(dockSpaceId, ImGui::GetMainViewport());

        impl.DrawPanels();
        impl.DrawPalette();
        // a request for another document (or to quit) first, so that its question opens in this frame
        impl.HandleDocumentRequest();
        impl.DrawDialogs();
        impl.Assets.PollChanges(impl.Context);

        // Now that nothing walks the document any more, what the panels asked for is done.
        impl.Context.Flush();
        impl.Context.EndFrame();
    }

    void EditorLayer::OnRender()
    {
        ++mImpl->FrameNumber;
        mImpl->Viewport.Render(mImpl->Context);
        mImpl->States.RenderThumbnails(mImpl->Context, mImpl->App, mImpl->FrameNumber);
    }

    bool EditorLayer::CaptureViewport(Image& image, std::string& error)
    {
        return mImpl->Viewport.Capture(image, error);
    }

    bool EditorLayer::Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error)
    {
        return mImpl->Viewport.Pick(x, y, result, error, &mImpl->Context.GetShownScene());
    }

    uint64_t EditorLayer::GetViewportFrames() const
    {
        return mImpl->Viewport.GetRenderedFrames();
    }

    void EditorLayer::SetContinuousRendering(bool continuous)
    {
        mImpl->Viewport.SetContinuous(continuous);
    }

    SceneRenderer* EditorLayer::GetSceneRenderer()
    {
        return mImpl->Viewport.GetRenderer();
    }

    uint32_t EditorLayer::GetConsoleShownCount() const
    {
        return mImpl->Console.GetShownCount();
    }

    uint64_t EditorLayer::GetExecutedCount() const
    {
        return mImpl->Context.GetExecutedCount();
    }

    bool EditorLayer::RequestClose()
    {
        if(!mImpl->Session.IsModified())
        {
            return true;
        }
        mImpl->Context.RequestDocument("app.quit");
        return false;
    }
}
