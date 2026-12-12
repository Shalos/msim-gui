#include "uicontext.h"

#include <algorithm>
#include <cstring>

#include <imgui_internal.h>

#include "mse/core/log.h"
#include "mse/sim/stateops.h"

namespace mse::editor
{
    namespace
    {
        // Room a text field that fills the rest of its line needs to be of use: below that it starts a new line.
        constexpr float MinFillWidth = 120.0f;

        void copyText(char* target, std::string_view text)
        {
            const uint64_t length = std::min<uint64_t>(text.size(), UiTextCapacity - 1);
            std::memcpy(target, text.data(), length);
            target[length] = '\0';
        }
    }

    UiContext::UiContext(EditorSession& session, const CommandRegistry& registry)
        : mSession(session), mRegistry(registry)
    {
    }

    const EditorSession& UiContext::GetSession() const
    {
        return mSession;
    }

    const CommandRegistry& UiContext::GetRegistry() const
    {
        return mRegistry;
    }

    const UiState& UiContext::GetUi() const
    {
        return mSession.GetUi();
    }

    const Scene& UiContext::GetScene() const
    {
        return mSession.GetScene();
    }

    void UiContext::RefreshStatePreview() const
    {
        const UiState& ui = mSession.GetUi();
        const bool liveRunOrPlayback = IsPlaybackShown() || mSession.GetSimRunner().GetState() == SimState::RUNNING;
        const bool wantPreview = !liveRunOrPlayback && ui.States.PreviewInViewport && !ui.States.SelectedState.IsNil();
        const Scene* source = &mSession.GetScene();
        const uint64_t change = mSession.GetChangeCount();
        const Uuid stateId = wantPreview ? ui.States.SelectedState : Uuid();

        if(mPreviewActive == wantPreview && (!wantPreview || (mPreviewSourceScene == source && mPreviewSourceChange == change && mPreviewStateId == stateId)))
        {
            return;
        }

        mPreviewActive = wantPreview;
        mPreviewSourceScene = source;
        mPreviewSourceChange = change;
        mPreviewStateId = stateId;
        mStatePreviewScene.reset();
        ++mStatePreviewSerial;

        if(!wantPreview)
        {
            return;
        }
        const SimStateSnapshot* snapshot = source->FindState(stateId);
        if(snapshot == nullptr || snapshot->Dimension != source->GetSettings().Dimension)
        {
            return;
        }
        std::unique_ptr<Scene> copy = source->Clone();
        std::string err;
        if(applyStateToScene(*copy, *snapshot, false, nullptr, err))
        {
            mStatePreviewScene = std::move(copy);
        }
    }

    const Scene& UiContext::GetShownScene() const
    {
        // A playback shows its sample, also over a finished run's last state.
        if(const Scene* playback = mSession.GetPlaybackScene(); playback != nullptr && mSession.GetPlayback().Active)
        {
            return *playback;
        }
        // A live running simulation always takes precedence over a static state preview.
        SimRunner& runner = mSession.GetSimRunner();
        if(runner.GetState() == SimState::RUNNING)
        {
            if(const Scene* run = runner.GetScene(); run != nullptr)
            {
                return *run;
            }
        }
        RefreshStatePreview();
        if(mStatePreviewScene != nullptr)
        {
            return *mStatePreviewScene;
        }
        if(const Scene* run = runner.GetScene(); run != nullptr)
        {
            return *run;
        }
        return mSession.GetScene();
    }

    bool UiContext::IsRunShown() const
    {
        return IsPlaybackShown() || (!IsStatePreviewShown() && mSession.GetSimRunner().GetScene() != nullptr);
    }

    bool UiContext::IsPlaybackShown() const
    {
        return mSession.GetPlaybackScene() != nullptr && mSession.GetPlayback().Active;
    }

    bool UiContext::IsStatePreviewShown() const
    {
        if(IsPlaybackShown() || mSession.GetSimRunner().GetState() == SimState::RUNNING)
        {
            return false;
        }
        RefreshStatePreview();
        return mStatePreviewScene != nullptr;
    }

    uint64_t UiContext::GetStatePreviewSerial() const
    {
        RefreshStatePreview();
        return mStatePreviewSerial;
    }

    const std::vector<SceneIssue>& UiContext::GetColliderIssues()
    {
        return mSession.GetColliderOverlay().GetDocumentIssues(mSession);
    }

    const ScriptInfo& UiContext::GetScriptInfo(std::string_view asset)
    {
        return mSession.GetScriptCache().Get(asset, mSession.GetProjectDirectory());
    }

    void UiContext::Run(std::string_view name, Json params)
    {
        if(mPending.size() >= MaxPendingCommands)
        {
            logWarn("editor", "more than {} commands in one frame: '{}' was dropped", MaxPendingCommands, name);
            return;
        }
        mPending.push_back({std::string(name), std::move(params), false});
    }

    void UiContext::RunBetweenFrames(std::string_view name, Json params)
    {
        if(mDeferred.size() >= MaxDeferredCommands)
        {
            logWarn("editor", "more than {} commands wait for the end of the frame: '{}' was dropped", MaxDeferredCommands, name);
            return;
        }
        mDeferred.push_back({std::string(name), std::move(params), false});
    }

    uint32_t UiContext::ExecuteDeferred()
    {
        //a command may draw frames, and a frame may ask for more: the list is taken first
        std::vector<Pending> deferred;
        deferred.swap(mDeferred);
        for(const Pending& command : deferred)
        {
            const CommandOutcome outcome = mRegistry.Execute(mSession, command.Name, command.Params);
            ++mExecuted;
            if(outcome.Status != CommandStatus::OK)
            {
                mLastError = command.Name + ": " + outcome.Error;
                logWarn("editor", "{}", mLastError);
            }
        }
        return static_cast<uint32_t>(deferred.size());
    }

    void UiContext::RunReported(std::string_view name, Json params)
    {
        Run(name, std::move(params));
        if(!mPending.empty() && mPending.back().Name == name)
        {
            mPending.back().Reported = true;
        }
    }

    bool UiContext::TakeReport(std::string& text, bool& failed)
    {
        if(!mHasReport)
        {
            return false;
        }
        mHasReport = false;
        text = std::move(mReport);
        failed = mReportFailed;
        mReport.clear();
        return true;
    }

    void UiContext::RunWatched(std::string_view name, Json params)
    {
        Run(name, std::move(params));
        if(!mPending.empty() && mPending.back().Name == name)
        {
            mPending.back().Watched = true;
        }
    }

    bool UiContext::TakeOutcome(CommandOutcome& outcome)
    {
        if(!mHasOutcome)
        {
            return false;
        }
        mHasOutcome = false;
        outcome = std::move(mOutcome);
        mOutcome = CommandOutcome();
        return true;
    }

    void UiContext::RequestDocument(std::string_view name, Json params)
    {
        mDocumentRequest = std::string(name);
        mDocumentParams = std::move(params);
    }

    bool UiContext::TakeDocumentRequest(std::string& name, Json& params)
    {
        if(mDocumentRequest.empty())
        {
            return false;
        }
        name = std::move(mDocumentRequest);
        params = std::move(mDocumentParams);
        mDocumentRequest.clear();
        mDocumentParams = Json::object();
        return true;
    }

    uint32_t UiContext::Flush()
    {
        //a command may ask for nothing new here: the list is taken first
        std::vector<Pending> pending;
        pending.swap(mPending);
        if(!pending.empty())
        {
            mLastError.clear();
        }
        for(const Pending& command : pending)
        {
            const CommandOutcome outcome = mRegistry.Execute(mSession, command.Name, command.Params);
            ++mExecuted;
            if(outcome.Status != CommandStatus::OK)
            {
                mLastError = command.Name + ": " + outcome.Error;
                logWarn("editor", "{}", mLastError);
            }
            if(command.Watched)
            {
                mHasOutcome = true;
                mOutcome = outcome;
            }
            if(command.Reported)
            {
                mHasReport = true;
                mReportFailed = outcome.Status != CommandStatus::OK;
                mReport.clear();
                if(mReportFailed)
                {
                    mReport = outcome.Error;
                }
                else
                {
                    formatJson(outcome.Result, JsonStyle::PRETTY, mReport);
                    //a long answer is cut: the console is no pager
                    if(mReport.size() > 16384)
                    {
                        mReport.resize(16384);
                        mReport += "\n...";
                    }
                }
            }
        }
        return static_cast<uint32_t>(pending.size());
    }

    const std::string& UiContext::GetLastError() const
    {
        return mLastError;
    }

    uint64_t UiContext::GetExecutedCount() const
    {
        return mExecuted;
    }

    void UiContext::BeginFrame(uint32_t width, uint32_t height)
    {
        mItems.clear();
        mSubmittedItem.clear();
        mDroppedItems = 0;
        mWidth = width;
        mHeight = height;
        mViewportVisible = false;
        mViewportRect = UiRect();
        mViewportPictureWidth = 0;
        mViewportPictureHeight = 0;
        mViewportSamples = 0;
    }

    void UiContext::EndFrame()
    {
        UiState& ui = mSession.GetUi();
        ui.Items.swap(mItems);
        ui.DroppedItems = mDroppedItems;
        ui.FrameWidth = mWidth;
        ui.FrameHeight = mHeight;
        ui.ViewportVisible = mViewportVisible;
        ui.ViewportRect = mViewportRect;
        ui.ViewportPictureWidth = mViewportPictureWidth;
        ui.ViewportPictureHeight = mViewportPictureHeight;
        ui.ViewportSamples = mViewportSamples;
        ++ui.Frame;
    }

    void UiContext::Item(std::string_view name, std::string_view text, bool enabled)
    {
        ItemRect(name, ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), ImGui::IsItemVisible(), enabled, text);
    }

    void UiContext::ItemRect(std::string_view name, const ImVec2& min, const ImVec2& max, bool visible, bool enabled, std::string_view text)
    {
        if(mItems.size() >= MaxUiItems)
        {
            ++mDroppedItems;
            return;
        }
        UiItem item;
        item.Name = std::string(name.substr(0, MaxUiItemText));
        item.Rect = {min.x, min.y, max.x, max.y};
        item.Visible = visible && max.x > min.x && max.y > min.y;
        item.Enabled = enabled;
        item.Text = std::string(text.substr(0, MaxUiItemText));
        mItems.push_back(std::move(item));
    }

    void UiContext::SetViewport(bool visible, const UiRect& rect, uint32_t pictureWidth, uint32_t pictureHeight, uint32_t samples)
    {
        mViewportVisible = visible;
        mViewportRect = rect;
        mViewportPictureWidth = pictureWidth;
        mViewportPictureHeight = pictureHeight;
        mViewportSamples = samples;
    }

    void UiContext::ClearFocusRequest()
    {
        mSession.GetUi().FocusRequested = false;
    }

    void UiContext::ClearScopeFocusRequest()
    {
        mSession.GetUi().FocusScope = 0;
    }

    void UiContext::ClearJacobianPlotFocusRequest()
    {
        mSession.GetUi().FocusJacobianPlot = false;
    }

    void UiContext::ClearLayoutRequest()
    {
        mSession.GetUi().ResetLayout = false;
    }

    void UiContext::ClearFrameRequest()
    {
        mSession.GetUi().FrameDocument = false;
    }

    std::string UiContext::NewMergeToken()
    {
        return "ui" + std::to_string(++mMergeCounter);
    }

    void UiContext::NextOnRow()
    {
        mRowPending = true;
    }

    void UiContext::ApplyRow(float width)
    {
        if(!mRowPending)
        {
            return;
        }
        mRowPending = false;
        //Dear ImGui's manual wrapping: where the widget would end on the line of the last item, against the right
        //edge of what the window shows (the cursor stands at the start of the next line now)
        const float lineEnd = ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x + width;
        const float visibleEnd = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
        if(lineEnd <= visibleEnd)
        {
            ImGui::SameLine();
        }
    }

    void UiContext::PlaceOnRow(float width)
    {
        ApplyRow(width);
    }

    void UiContext::Row(float width)
    {
        mRowPending = true;
        ApplyRow(width);
    }

    float UiContext::TextWidth(const char* text) const
    {
        return ImGui::CalcTextSize(text, nullptr, true).x;
    }

    float UiContext::TextWidth(const std::string& text) const
    {
        return TextWidth(text.c_str());
    }

    float UiContext::ButtonWidth(const char* label) const
    {
        return TextWidth(label) + 2.0f * ImGui::GetStyle().FramePadding.x;
    }

    float UiContext::CheckboxWidth(const char* label) const
    {
        const float text = TextWidth(label);
        return ImGui::GetFrameHeight() + (text > 0.0f ? ImGui::GetStyle().ItemInnerSpacing.x + text : 0.0f);
    }

    bool UiContext::Button(std::string_view name, const char* label, bool enabled)
    {
        ApplyRow(ButtonWidth(label));
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::Button(label);
        ImGui::EndDisabled();
        Item(name, label, enabled);
        return pressed && enabled;
    }

    bool UiContext::SmallButton(std::string_view name, const char* label, bool enabled)
    {
        ApplyRow(ButtonWidth(label));
        ImGui::BeginDisabled(!enabled);
        const bool pressed = ImGui::SmallButton(label);
        ImGui::EndDisabled();
        Item(name, label, enabled);
        return pressed && enabled;
    }

    bool UiContext::MenuItem(std::string_view name, const char* label, const char* shortcut, bool selected, bool enabled, const char* icon)
    {
        const bool chosen = ImGui::MenuItemEx(label, icon, shortcut, selected, enabled);
        Item(name, label, enabled);
        return chosen;
    }

    bool UiContext::Checkbox(std::string_view name, const char* label, bool& value, bool enabled)
    {
        bool shown = value;
        ApplyRow(CheckboxWidth(label));
        ImGui::BeginDisabled(!enabled);
        const bool changed = ImGui::Checkbox(label, &shown);
        ImGui::EndDisabled();
        Item(name, value ? "true" : "false", enabled);
        if(changed && enabled)
        {
            value = shown;
            return true;
        }
        return false;
    }

    bool UiContext::TextField(std::string_view name, const char* id, const std::string& current, std::string& committed, float width, bool enabled, std::string_view display, ImGuiInputTextFlags extraFlags)
    {
        const bool editing = mEditItem == name;
        const bool rounded = !display.empty() && display != current;
        char local[UiTextCapacity];
        char* buffer = mEditText;
        if(!editing)
        {
            copyText(local, rounded ? display : std::string_view(current));
            buffer = local;
        }
        //a field that fills the rest of its line (a negative width) still needs room to type into
        ApplyRow(width > 0.0f ? width : MinFillWidth);
        if(width != 0.0f)
        {
            ImGui::SetNextItemWidth(width);
        }
        ImGui::BeginDisabled(!enabled);
        const bool entered = ImGui::InputText(id, buffer, UiTextCapacity, ImGuiInputTextFlags_EnterReturnsTrue | ImGuiInputTextFlags_AutoSelectAll | extraFlags);
        ImGui::EndDisabled();
        const bool activated = ImGui::IsItemActivated();
        const bool deactivated = ImGui::IsItemDeactivated();
        if(entered && enabled)
        {
            mSubmittedItem = std::string(name);
        }
        const bool masked = (extraFlags & ImGuiInputTextFlags_Password) != 0;
        const std::string_view shownItem = editing ? std::string_view(mEditText) : std::string_view(current);
        Item(name, masked ? (shownItem.empty() ? std::string_view() : std::string_view("***")) : shownItem, enabled);
        if(rounded && !editing)
        {
            ItemRect(std::string(name) + "/shown", ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), ImGui::IsItemVisible(), enabled, display);
            //the full text in the tooltip: "<name>/shown/tooltip" while it shows
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort | ImGuiHoveredFlags_AllowWhenDisabled) && ImGui::BeginTooltip())
            {
                ImGui::TextUnformatted(current.c_str());
                const ImVec2 position = ImGui::GetWindowPos();
                const ImVec2 size = ImGui::GetWindowSize();
                ItemRect(std::string(name) + "/shown/tooltip", position, ImVec2(position.x + size.x, position.y + size.y), true, true, current);
                ImGui::EndTooltip();
            }
        }
        if(!enabled)
        {
            return false;
        }
        if(activated && !editing)
        {
            if(!mEditItem.empty())
            {
                //the field edited until now reports that it was left only in the next frame
                mLeftItem = mEditItem;
                mLeftText = mEditText;
                mLeftStart = mEditStart;
            }
            mEditItem = std::string(name);
            if(rounded)
            {
                //Dear ImGui took the shown (rounded) text when the field became active, as the text to edit and the one
                //Escape goes back to: both become the full text now, in the frame of the activation, so that no undo
                //step of the field's own lies between them and nothing typed is lost
                if(ImGuiInputTextState* state = ImGui::GetInputTextState(ImGui::GetItemID()))
                {
                    const int32_t length = static_cast<int32_t>(std::min<uint64_t>(current.size(), UiTextCapacity - 1));
                    state->TextToRevertTo.resize(length + 1);
                    std::memcpy(state->TextToRevertTo.Data, current.data(), static_cast<uint64_t>(length));
                    state->TextToRevertTo.Data[length] = 0;
                    if(state->TextA.Size < length + 1)
                    {
                        state->TextA.resize(length + 1);
                    }
                    std::memcpy(state->TextA.Data, current.data(), static_cast<uint64_t>(length));
                    state->TextA.Data[length] = 0;
                    state->TextLen = length;
                    state->SelectAll();
                }
                copyText(buffer, current);
            }
            copyText(mEditText, buffer);
            mEditStart = buffer;
            return false;
        }
        if(mLeftItem == name)
        {
            //only what was typed: a text left as it was when the edit started writes nothing (a command may have
            //changed the value meanwhile)
            const bool changed = mLeftText != mLeftStart && current != mLeftText;
            committed = mLeftText;
            mLeftItem.clear();
            return changed;
        }
        if(mEditItem != name)
        {
            return false;
        }
        if(entered || deactivated)
        {
            //Enter commits; leaving the field commits what was typed too (escape restores the text first); a text
            //left as it was when the edit started writes nothing
            const bool changed = mEditText != mEditStart && current != mEditText;
            committed = mEditText;
            mEditItem.clear();
            return changed;
        }
        return false;
    }

    bool UiContext::WasSubmitted(std::string_view name) const
    {
        return mSubmittedItem == name;
    }

    const char* UiContext::GetLiveText(std::string_view name) const
    {
        return mEditItem == name ? mEditText : nullptr;
    }
}
