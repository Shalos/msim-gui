#include "panels.h"

#include <algorithm>
#include <charconv>
#include <initializer_list>
#include <string_view>
#include <cstring>

#include "ui/layout.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"

// The smaller panels: console, system parameters, solver options, asset browser, history, graphics.
namespace mse::editor
{
    namespace
    {
        // Narrowest field for the path of a file to import.
        constexpr float MinImportPathWidth = 100.0f;
        // Most files the asset browser lists and watches, and how deep it looks below the project directory.
        constexpr uint32_t MaxEntries = 2000;
        constexpr uint32_t MaxDepth = 4;
        // Frames between two looks at the directory, and between two looks at the files in use.
        constexpr uint64_t RefreshFrames = 120;
        constexpr uint64_t PollFrames = 30;
        constexpr const char* AssetDragType = "mse-asset";
        // Error lines of the console that are items: the newest ones.
        constexpr uint32_t MaxConsoleErrorItems = 16;
        // The colour of a log line by its level (the theme's tokens).
        ImU32 getLevelColor(LogLevel level)
        {
            const ThemeColors& colors = getThemeColors();
            switch(level)
            {
            case LogLevel::TRACE:
            case LogLevel::DEBUG:
                return colors.TextSecondary;
            case LogLevel::WARN:
                return colors.StatusWarning;
            case LogLevel::ERROR:
                return colors.StatusError;
            default:
                return colors.TextPrimary;
            }
        }

        void panelItem(UiContext& context, const char* name)
        {
            const ImVec2 position = ImGui::GetWindowPos();
            context.ItemRect(name, position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
        }

        std::string lowerExtension(const std::filesystem::path& path)
        {
            std::string extension = path.extension().string();
            for(char& c : extension)
            {
                c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            }
            return extension;
        }

        // "model", "image", "hdri", "msim", or nullptr for a file the browser does not show.
        const char* assetKind(const std::filesystem::path& path)
        {
            const std::string extension = lowerExtension(path);
            if(extension == ".gltf" || extension == ".glb")
            {
                return "model";
            }
            if(extension == ".png" || extension == ".jpg" || extension == ".jpeg")
            {
                return "image";
            }
            if(extension == ".hdr")
            {
                return "hdri";
            }
            if(extension == ".msim" || extension == ".msimb")
            {
                return "msim";
            }
            if(extension == ".lua")
            {
                return "script";
            }
            return nullptr;
        }
    }

    ConsolePanel::ConsolePanel(std::shared_ptr<MemoryLogSink> sink)
        : mSink(std::move(sink))
    {
    }

    uint32_t ConsolePanel::GetShownCount() const
    {
        return mShownCount;
    }

    void ConsolePanel::Draw(UiContext& context, bool& open)
    {
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::CONSOLE)].Window, &open))
        {
            panelItem(context, "console");
            ui::beginToolbar(context, "console/toolbar", ui::ToolbarStyle::PANEL);
            if(ui::iconButton(context, "console/clear", ui::Icon::CLEAR, "Clear", "Clear the log", {}, true, false, ui::ButtonSize::PANEL))
            {
                mSink->Clear();
            }
            ui::toolbarSeparator(context);
            // the levels shown, as chips
            const LogLevel levels[5] = {LogLevel::TRACE, LogLevel::DEBUG, LogLevel::INFO, LogLevel::WARN, LogLevel::ERROR};
            for(uint32_t i = 0; i < 5; ++i)
            {
                const std::string label(getLogLevelName(levels[i]));
                bool show = mShowLevel[i];
                if(ui::toggleChip(context, "console/level/" + label, label, show))
                {
                    mShowLevel[i] = show;
                }
            }
            ui::toolbarSeparator(context);
            bool follow = mAutoScroll;
            if(ui::toggle(context, "console/follow", "Follow the newest message", follow, ui::Icon::LAST))
            {
                mAutoScroll = follow;
            }
            ui::endToolbar(context);
            ImGui::Separator();

            // The command line and its answer stay at the bottom; the messages take the rest.
            const float answerLines = mAnswer.empty() ? 0.0f : std::min(static_cast<float>(std::count(mAnswer.begin(), mAnswer.end(), '\n') + 1), 6.0f);
            const float reserved = ImGui::GetFrameHeightWithSpacing() + answerLines * ImGui::GetTextLineHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y;
            if(ImGui::BeginChild("messages", ImVec2(0.0f, -reserved), ImGuiChildFlags_None, ImGuiWindowFlags_HorizontalScrollbar))
            {
                //the log is text in columns (time, level, category): the monospace font
                ImGui::PushFont(getMonospaceFont(), 0.0f);
                const std::vector<LogMessage> messages = mSink->GetMessages();
                // The newest error lines are items ("console/error_line/0" is the newest): what failed - a script
                // with its file and line, a run, a command - can be read by name.
                uint32_t errorsLeft = 0;
                if(mShowLevel[static_cast<uint32_t>(LogLevel::ERROR)])
                {
                    for(const LogMessage& message : messages)
                    {
                        errorsLeft += message.Level == LogLevel::ERROR ? 1 : 0;
                    }
                }
                mShownCount = 0;
                for(const LogMessage& message : messages)
                {
                    const uint32_t level = static_cast<uint32_t>(message.Level);
                    if(level >= 5 || !mShowLevel[level])
                    {
                        continue;
                    }
                    const std::string line = formatLogMessage(message);
                    ImGui::PushStyleColor(ImGuiCol_Text, getLevelColor(message.Level));
                    ImGui::TextUnformatted(line.c_str(), line.c_str() + line.size());
                    ImGui::PopStyleColor();
                    if(message.Level == LogLevel::ERROR)
                    {
                        --errorsLeft;
                        if(errorsLeft < MaxConsoleErrorItems)
                        {
                            context.Item("console/error_line/" + std::to_string(errorsLeft), message.Category + ": " + message.Text);
                        }
                    }
                    ++mShownCount;
                }
                // Stay at the newest message while the user has not scrolled up.
                if(mAutoScroll && ImGui::GetScrollY() >= ImGui::GetScrollMaxY())
                {
                    ImGui::SetScrollHereY(1.0f);
                }
                ImGui::PopFont();
            }
            ImGui::EndChild();

            // The command line: "<command> <parameters as a JSON object>", the parameters optional.
            std::string line;
            ImGui::AlignTextToFramePadding();
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextAccent);
            ImGui::TextUnformatted(">");
            ImGui::PopStyleColor();
            ImGui::SameLine();
            const bool entered = context.TextField("console/input", "##input", std::string(), line, -1.0f);
            if(context.GetLiveText("console/input") == nullptr)
            {
                //a placeholder in the empty line
                const ImVec2 at = ImGui::GetItemRectMin();
                ImGui::GetWindowDrawList()->AddText(ImVec2(at.x + ImGui::GetStyle().FramePadding.x, at.y + ImGui::GetStyle().FramePadding.y), getThemeColors().TextDisabled, "A command and its parameters: entity.rename {\"entity\": \"rod\", \"name\": \"link\"}");
            }
            if(entered && !line.empty())
            {
                if(mEntered.size() >= MaxConsoleHistory)
                {
                    mEntered.erase(mEntered.begin());
                }
                mEntered.push_back(line);
                const uint64_t space = line.find_first_of(" \t");
                const std::string name = line.substr(0, space);
                const std::string rest = space == std::string::npos ? std::string() : line.substr(space + 1);
                Json params = Json::object();
                std::string error;
                bool valid = true;
                if(rest.find_first_not_of(" \t") != std::string::npos)
                {
                    const std::optional<Json> parsed = parseJson(rest, error);
                    valid = parsed.has_value() && parsed->is_object();
                    if(valid)
                    {
                        params = *parsed;
                    }
                }
                if(valid)
                {
                    context.RunReported(name, std::move(params));
                }
                else
                {
                    mAnswer = "the parameters must be a JSON object, like {\"entity\": \"crank\"}" + (error.empty() ? std::string() : ": " + error);
                    mAnswerIsError = true;
                }
            }
            if(ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("A command and its parameters as JSON, for example:\nentity.rename {\"entity\": \"rod\", \"name\": \"link\"}\ncommand.list shows all commands.");
            }
            // What the command answered arrives after the frame that asked for it.
            std::string answer;
            bool failed = false;
            if(context.TakeReport(answer, failed))
            {
                mAnswer = std::move(answer);
                mAnswerIsError = failed;
            }
            if(!mAnswer.empty())
            {
                ImGui::PushStyleColor(ImGuiCol_Text, mAnswerIsError ? getThemeColors().StatusError : getThemeColors().StatusSuccess);
                ImGui::BeginChild("answer", ImVec2(0.0f, 0.0f));
                ImGui::TextUnformatted(mAnswer.c_str(), mAnswer.c_str() + mAnswer.size());
                ImGui::EndChild();
                ImGui::PopStyleColor();
                context.Item(mAnswerIsError ? "console/error" : "console/result", mAnswer);
            }
        }
        ImGui::End();
    }

    namespace
    {
        // The words a value of a quality setting is shown with ("soft_wide" -> "Soft wide", "msaa4" -> "MSAA 4x").
        std::string qualityLabel(std::string_view value)
        {
            if(value == "fxaa")
            {
                return "FXAA";
            }
            if(value.rfind("msaa", 0) == 0)
            {
                return "MSAA " + std::string(value.substr(4)) + "x";
            }
            std::string text(value);
            for(char& c : text)
            {
                c = c == '_' ? ' ' : c;
            }
            if(!text.empty() && text[0] >= 'a' && text[0] <= 'z')
            {
                text[0] = static_cast<char>(text[0] - 'a' + 'A');
            }
            return text;
        }

        // The choices of one setting of view.set_quality as a segmented control ("graphics/<member>"), each value a
        // segment named "graphics/<member>/<value>", the value in force selected; the label before it on its row.
        void qualityChoices(UiContext& context, const char* label, const char* member, std::initializer_list<std::string_view> values, std::string_view current)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(label);
            std::vector<std::string> items;
            std::vector<std::string> labels;
            for(const std::string_view value : values)
            {
                items.push_back(std::string("graphics/") + member + "/" + std::string(value));
                labels.push_back(qualityLabel(value));
            }
            std::vector<ui::Segment> segments;
            uint32_t selected = static_cast<uint32_t>(values.size());
            uint32_t index = 0;
            for(const std::string_view value : values)
            {
                segments.push_back({items[index], labels[index], ui::Icon::NONE, {}});
                if(value == current)
                {
                    selected = index;
                }
                ++index;
            }
            ui::sameRow(context);
            if(ui::segmentedControl(context, std::string("graphics/") + member, segments, selected))
            {
                const std::string text(*(values.begin() + selected));
                Json params = Json::object();
                int64_t number = 0;
                //a number where the setting is one
                if(std::from_chars(text.data(), text.data() + text.size(), number).ec == std::errc())
                {
                    params[member] = number;
                }
                else
                {
                    params[member] = text;
                }
                context.Run("view.set_quality", std::move(params));
            }
        }

        void qualityCheckbox(UiContext& context, const char* label, const char* member, bool current)
        {
            bool value = current;
            if(ui::toggle(context, std::string("graphics/") + member, label, value))
            {
                Json params = Json::object();
                params[member] = value;
                context.Run("view.set_quality", std::move(params));
            }
        }

        // A number typed into a field; what is no number goes to the command as it was typed, which says why.
        void qualityNumber(UiContext& context, const char* label, const char* member, const std::string& current, bool integer)
        {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(label);
            ui::sameRow(context);
            std::string committed;
            if(ui::numberField(context, std::string("graphics/") + member, current, committed, {}, 90.0f))
            {
                Json params = Json::object();
                double value = 0.0;
                int64_t whole = 0;
                const char* end = committed.data() + committed.size();
                if(integer && std::from_chars(committed.data(), end, whole).ptr == end && !committed.empty())
                {
                    params[member] = whole;
                }
                else if(!integer && std::from_chars(committed.data(), end, value).ptr == end && !committed.empty())
                {
                    params[member] = value;
                }
                else
                {
                    params[member] = committed;
                }
                context.Run("view.set_quality", std::move(params));
            }
        }
    }

    void drawGraphicsPanel(UiContext& context, bool& open)
    {
        ImGui::SetNextWindowSize(ImVec2(460.0f, 0.0f), ImGuiCond_FirstUseEver);
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::GRAPHICS)].Window, &open))
        {
            panelItem(context, "graphics");
            const RenderQuality& quality = context.GetUi().Quality;
            const QualityPreset preset = findQualityPreset(quality);
            qualityChoices(context, "Preset:", "preset", {"low", "medium", "high", "ultra"}, getQualityPresetName(preset));
            const std::string presetText = std::string("now: ") + std::string(getQualityPresetName(preset));
            context.Row(context.TextWidth(presetText));
            ImGui::TextDisabled("%s", presetText.c_str());
            context.Item("graphics/current", getQualityPresetName(preset));
            ImGui::Separator();
            qualityCheckbox(context, "Shadows", "shadows", quality.Shadows);
            qualityChoices(context, "Shadow map:", "shadow_map_size", {"512", "1024", "2048", "4096"}, std::to_string(quality.ShadowMapSize));
            qualityChoices(context, "Cascades:", "shadow_cascades", {"1", "2", "3", "4"}, std::to_string(quality.ShadowCascades));
            qualityChoices(context, "Shadow edge:", "shadow_filter", {"hard", "soft", "soft_wide"}, getShadowFilterName(quality.Filter));
            qualityNumber(context, "Blocker taps:", "shadow_blocker_taps", std::to_string(quality.ShadowBlockerTaps), true);
            context.NextOnRow();
            qualityNumber(context, "Filter taps:", "shadow_filter_taps", std::to_string(quality.ShadowFilterTaps), true);
            ImGui::Separator();
            qualityCheckbox(context, "Ambient occlusion", "ambient_occlusion", quality.AmbientOcclusion);
            qualityChoices(context, "Occlusion quality:", "ao_quality", {"low", "medium", "high"}, getAoQualityName(quality.Ao));
            ImGui::Separator();
            qualityChoices(context, "Anti-aliasing:", "anti_aliasing", {"off", "fxaa", "msaa2", "msaa4", "msaa8"}, getAntiAliasingName(quality.Aa));
            //what MSAA gets on this device (the request raised to a count it offers)
            const UiState& ui = context.GetUi();
            const std::string samples = ui.ViewportSamples != 0 ? std::to_string(ui.ViewportSamples) + " samples per pixel" : std::string("samples: no picture yet");
            context.Row(context.TextWidth(samples));
            ImGui::TextDisabled("%s", samples.c_str());
            context.Item("graphics/samples", ui.ViewportSamples != 0 ? std::to_string(ui.ViewportSamples) : std::string());
            ImGui::Separator();
            qualityNumber(context, "Resolution scale:", "resolution_scale", formatDouble(quality.ResolutionScale), false);
            const std::string picture = ui.ViewportPictureWidth != 0 ? std::to_string(ui.ViewportPictureWidth) + " x " + std::to_string(ui.ViewportPictureHeight) + " pixels" : std::string();
            context.Row(context.TextWidth(picture));
            ImGui::TextDisabled("%s", picture.c_str());
            context.Item("graphics/picture", picture);
            qualityNumber(context, "Frame cap (0: none):", "frame_cap", std::to_string(quality.FrameCap), true);
            qualityCheckbox(context, "Vsync", "vsync", quality.VSync);
        }
        ImGui::End();
    }

    void drawHistoryPanel(UiContext& context, bool& open)
    {
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::HISTORY)].Window, &open))
        {
            panelItem(context, "history");
            const UndoStack& stack = context.GetSession().GetUndoStack();
            ui::beginToolbar(context, "history/toolbar", ui::ToolbarStyle::PANEL);
            if(ui::iconButton(context, "history/undo", ui::Icon::UNDO, "Undo", {}, "Ctrl+Z", stack.GetUndoCount() != 0, false, ui::ButtonSize::PANEL, "Nothing to undo"))
            {
                context.Run("edit.undo");
            }
            if(ui::iconButton(context, "history/redo", ui::Icon::REDO, "Redo", {}, "Ctrl+Y", stack.GetRedoCount() != 0, false, ui::ButtonSize::PANEL, "Nothing to redo"))
            {
                context.Run("edit.redo");
            }
            const std::string count = std::to_string(stack.GetUndoCount()) + " steps" + (context.GetSession().IsModified() ? ", unsaved changes" : "");
            ui::sameRow(context);
            ui::placeWidget(context, context.TextWidth(count));
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%s", count.c_str());
            context.Item("history/count", std::to_string(stack.GetUndoCount()));
            ui::endToolbar(context);
            ImGui::Separator();
            if(ImGui::BeginChild("steps"))
            {
                // What can be redone (greyed, next first from the bottom up), then what was done, newest first.
                // A click on a step goes back, or forward, to the state after it.
                const std::vector<std::string> redoNames = stack.GetRedoNames();
                for(uint64_t i = redoNames.size(); i > 0; --i)
                {
                    ImGui::PushID(static_cast<int32_t>(1000 + i));
                    ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                    const bool chosen = ImGui::Selectable(redoNames[i - 1].c_str());
                    ImGui::PopStyleColor();
                    context.Item("history/redo/" + std::to_string(i - 1), redoNames[i - 1]);
                    if(chosen)
                    {
                        for(uint64_t k = 0; k < i; ++k)
                        {
                            context.Run("edit.redo");
                        }
                    }
                    ImGui::PopID();
                }
                const std::vector<std::string> undoNames = stack.GetUndoNames();
                for(uint64_t i = 0; i < undoNames.size(); ++i)
                {
                    ImGui::PushID(static_cast<int32_t>(i));
                    const bool chosen = ImGui::Selectable(undoNames[i].c_str(), i == 0);
                    context.Item("history/step/" + std::to_string(i), undoNames[i]);
                    if(chosen)
                    {
                        for(uint64_t k = 0; k < i; ++k)
                        {
                            context.Run("edit.undo");
                        }
                    }
                    ImGui::PopID();
                }
            }
            ImGui::EndChild();
        }
        ImGui::End();
    }

    void AssetPanel::Refresh(const EditorSession& session)
    {
        mEntries.clear();
        mDirectory = session.GetAssets().GetBaseDirectory();
        if(mDirectory.empty())
        {
            mDirectory = ".";
        }
        std::error_code code;
        //the directory as the panel shows it: relative to where the program runs when it lies below it
        const std::filesystem::path shown = mDirectory.is_absolute() ? std::filesystem::relative(mDirectory, std::filesystem::current_path(code), code) : mDirectory;
        const std::string shownGeneric = shown.generic_string();
        mShownDirectory = shownGeneric.empty() || shownGeneric.rfind("..", 0) == 0 ? mDirectory.filename().string() : shownGeneric;
        code.clear();
        std::filesystem::recursive_directory_iterator iterator(mDirectory, std::filesystem::directory_options::skip_permission_denied, code);
        const std::filesystem::recursive_directory_iterator end;
        // Bounded: at most MaxEntries files are listed and at most 20 times as many looked at.
        uint32_t seen = 0;
        while(!code && iterator != end && mEntries.size() < MaxEntries && seen < MaxEntries * 20)
        {
            ++seen;
            const std::filesystem::directory_entry& entry = *iterator;
            const std::string name = entry.path().filename().string();
            if(entry.is_directory(code))
            {
                //hidden directories and build trees hold nothing a model refers to
                if(iterator.depth() >= static_cast<int32_t>(MaxDepth) || (!name.empty() && name[0] == '.') || name.rfind("build", 0) == 0)
                {
                    iterator.disable_recursion_pending();
                }
            }
            else if(const char* kind = assetKind(entry.path()))
            {
                mEntries.push_back({entry.path().lexically_relative(mDirectory).generic_string(), kind});
            }
            iterator.increment(code);
        }
        std::sort(mEntries.begin(), mEntries.end(), [](const Entry& a, const Entry& b)
                  {
                      return a.Path < b.Path;
                  });
        mListed = true;
    }

    void AssetPanel::PollChanges(UiContext& context)
    {
        ++mPollCounter;
        if(mPollCounter % PollFrames != 0)
        {
            return;
        }
        const EditorSession& session = context.GetSession();
        const std::filesystem::path base = session.GetAssets().GetBaseDirectory();
        std::vector<std::pair<std::string, std::filesystem::file_time_type>> watched;
        for(const AssetInfo& asset : session.GetAssets().List())
        {
            if(watched.size() >= MaxEntries || asset.Reference.rfind("primitive:", 0) == 0)
            {
                continue;
            }
            std::error_code code;
            const std::filesystem::file_time_type changed = std::filesystem::last_write_time(base / asset.Reference, code);
            if(code)
            {
                continue;
            }
            const auto known = std::find_if(mWatched.begin(), mWatched.end(), [&asset](const auto& entry)
                                            {
                                                return entry.first == asset.Reference;
                                            });
            if(known != mWatched.end() && known->second != changed)
            {
                //the file changed on disk since it was looked at last
                Json params = Json::object();
                params["asset"] = asset.Reference;
                context.Run("asset.reload", std::move(params));
            }
            watched.emplace_back(asset.Reference, changed);
        }
        mWatched.swap(watched);
        // The script files whose properties the editor has read (the session's script cache) are watched the
        // same way: asset.reload checks a changed one again.
        std::vector<std::string> scripts;
        session.GetScriptCache().CollectChanged(scripts);
        for(const std::string& script : scripts)
        {
            Json params = Json::object();
            params["asset"] = script;
            context.Run("asset.reload", std::move(params));
        }
    }

    void AssetPanel::Draw(UiContext& context, bool& open)
    {
        ++mRefreshFrame;
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::ASSETS)].Window, &open))
        {
            panelItem(context, "assets");
            const EditorSession& session = context.GetSession();
            if(!mListed || mRefreshFrame % RefreshFrames == 0 || mDirectory != (session.GetAssets().GetBaseDirectory().empty() ? std::filesystem::path(".") : session.GetAssets().GetBaseDirectory()))
            {
                Refresh(session);
            }
            ui::beginToolbar(context, "assets/toolbar", ui::ToolbarStyle::PANEL);
            if(ui::iconButton(context, "assets/refresh", ui::Icon::REFRESH, "Refresh", "Look at the directory again", {}, true, false, ui::ButtonSize::PANEL))
            {
                Refresh(session);
            }
            if(ui::iconButton(context, "assets/reload", ui::Icon::RELOAD, "Reload all", "Read every asset in use from disk again", {}, true, false, ui::ButtonSize::PANEL))
            {
                context.Run("asset.reload");
            }
            ui::endToolbar(context);
            //the path field takes what the line has left before the Import button, or a line of its own
            const float importButton = ui::getButtonSide(ui::ButtonSize::PANEL) + ImGui::GetStyle().ItemSpacing.x;
            context.Row(MinImportPathWidth + importButton);
            std::string typed;
            if(context.TextField("assets/import_path", "##import", mImportPath, typed, std::max(MinImportPathWidth, ImGui::GetContentRegionAvail().x - importButton)))
            {
                mImportPath = typed;
            }
            if(const char* live = context.GetLiveText("assets/import_path"))
            {
                mImportPath = live;
            }
            if(mImportPath.empty() && context.GetLiveText("assets/import_path") == nullptr)
            {
                //a placeholder in the empty field
                const ImVec2 at = ImGui::GetItemRectMin();
                ImGui::GetWindowDrawList()->AddText(ImVec2(at.x + ImGui::GetStyle().FramePadding.x, at.y + ImGui::GetStyle().FramePadding.y), getThemeColors().TextDisabled, "glTF file to import (.gltf, .glb)");
            }
            if(ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("The path of a glTF file (.gltf, .glb) to import into the scene.");
            }
            ui::sameRow(context);
            if(ui::iconButton(context, "assets/import", ui::Icon::IMPORT, "Import", "Import the file into the scene", {}, !mImportPath.empty(), false, ui::ButtonSize::PANEL, "Type the path of a glTF file first"))
            {
                Json params = Json::object();
                params["asset"] = mImportPath;
                context.Run("asset.import", std::move(params));
            }
            //the directory (Refresh: relative to where the program runs when it lies below it)
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
            ImGui::TextUnformatted(mShownDirectory.c_str());
            ImGui::PopStyleColor();
            if(ImGui::IsItemHovered())
            {
                ImGui::SetTooltip("%s", mDirectory.string().c_str());
            }
            ImGui::Separator();
            if(ImGui::BeginChild("files"))
            {
                for(const Entry& entry : mEntries)
                {
                    ImGui::PushID(entry.Path.c_str());
                    const std::string label = entry.Path + "  (" + entry.Kind + ")";
                    ImGui::Selectable(label.c_str());
                    const std::string item = "assets/file/" + entry.Path;
                    context.Item(item, entry.Kind);
                    //a script is not imported: it is dragged onto the asset field of a Script component
                    const bool model = entry.Kind == "model" || entry.Kind == "hdri";
                    if(ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                    {
                        Json params = Json::object();
                        if(entry.Kind == "msim")
                        {
                            params["path"] = (mDirectory / entry.Path).string();
                            context.RequestDocument("file.open", std::move(params));
                        }
                        else if(model)
                        {
                            params["asset"] = entry.Path;
                            context.Run("asset.import", std::move(params));
                        }
                    }
                    // Dragged onto the viewport (a model is imported) or onto an asset field of the inspector.
                    if(entry.Kind != "msim" && ImGui::BeginDragDropSource())
                    {
                        ImGui::SetDragDropPayload(AssetDragType, entry.Path.data(), entry.Path.size());
                        ImGui::TextUnformatted(entry.Path.c_str());
                        ImGui::EndDragDropSource();
                    }
                    if(ImGui::BeginPopupContextItem("##context"))
                    {
                        if(context.MenuItem("assets/context/import", entry.Kind == "hdri" ? "Use as the environment" : "Import into the scene", nullptr, false, model))
                        {
                            Json params = Json::object();
                            params["asset"] = entry.Path;
                            context.Run("asset.import", std::move(params));
                        }
                        if(context.MenuItem("assets/context/reload", "Reload from disk", nullptr, false, entry.Kind != "msim"))
                        {
                            Json params = Json::object();
                            params["asset"] = entry.Path;
                            context.Run("asset.reload", std::move(params));
                        }
                        ImGui::EndPopup();
                    }
                    ImGui::PopID();
                }
                if(mEntries.empty())
                {
                    ui::emptyState(context, "assets/empty", ui::Icon::PANEL_ASSETS, "No models, images or environments below this directory.");
                }
            }
            ImGui::EndChild();
        }
        ImGui::End();
    }
}
