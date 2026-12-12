#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <imgui.h>

#include "mse/core/json.h"
#include "mse/editor/commandregistry.h"
#include "mse/editor/session.h"

// What the panels share (private to the editor library). A panel reads the session and asks for commands; it
// never writes to the scene or to the session. The commands of a frame are executed after all panels were drawn,
// so no panel sees the document change under it while it walks it. Every item a test or an agent may aim at is
// recorded under a stable name with its rectangle (UiState::Items).
namespace mse::editor
{
    // Longest text a field of the user interface edits (bytes, with the terminator): the longest string of the
    // scene (4096) fits.
    inline constexpr uint32_t UiTextCapacity = 4097;

    class UiContext
    {
        public:
        // Most commands the panels of one frame can ask for; more are dropped with a log message (a frame asks
        // for a handful).
        static constexpr uint32_t MaxPendingCommands = 256;

        UiContext(EditorSession& session, const CommandRegistry& registry);

        const EditorSession& GetSession() const;
        const CommandRegistry& GetRegistry() const;
        const UiState& GetUi() const;
        // The document.
        const Scene& GetScene() const;
        // What the viewport shows: playback, active run, non-destructive state preview, or the document.
        const Scene& GetShownScene() const;
        // True while the viewport shows something else than the document: a run's copy, or a playback.
        bool IsRunShown() const;
        bool IsPlaybackShown() const;
        // True while idle with UiState::States.PreviewInViewport active on a compatible saved snapshot.
        bool IsStatePreviewShown() const;
        // Changes whenever the cached state preview scene is rebuilt or cleared (for viewport cache keys).
        uint64_t GetStatePreviewSerial() const;
        // What the collision world says about the document's colliders (errors and warnings by entity and field),
        // from the session's collider overlay: computed when the document changed, not per frame.
        const std::vector<SceneIssue>& GetColliderIssues();

        // What a script file declares (the session's script cache: the file is read when it is first asked for
        // and after asset.reload, not per frame). `asset` is a Script component's asset.
        const ScriptInfo& GetScriptInfo(std::string_view asset);

        // Rows that wrap. A panel lays several widgets on one line; in a narrow panel the line would be cut off at
        // the panel's edge. Instead of ImGui::SameLine() a panel says NextOnRow() before a widget of this context
        // (Button, SmallButton, Checkbox, TextField with a width) - it then goes on the same line if it fits and
        // on a new line if not - or Row(width) before a widget drawn with Dear ImGui directly that is `width`
        // pixels wide (TextWidth for a text). Every NextOnRow is used up by the next such widget.
        void NextOnRow();
        void Row(float width);
        // Uses up a NextOnRow for a widget `width` pixels wide drawn by the caller (the widget kit's): it then goes
        // on the same line if it fits. Without a NextOnRow before it does nothing.
        void PlaceOnRow(float width);
        float TextWidth(const char* text) const;
        float TextWidth(const std::string& text) const;
        // Width of a Button or SmallButton with this label, and of a Checkbox.
        float ButtonWidth(const char* label) const;
        float CheckboxWidth(const char* label) const;

        // Asks for a command. It is executed by Flush, after the panels of the frame.
        void Run(std::string_view name, Json params = Json::object());
        // Asks for a command that draws frames itself (a picture of a panel): it cannot run inside a frame, so it
        // is executed after this frame is finished and before the next (ExecuteDeferred). At most
        // MaxDeferredCommands wait; more are dropped with a log message.
        static constexpr uint32_t MaxDeferredCommands = 16;
        void RunBetweenFrames(std::string_view name, Json params = Json::object());
        // Executes them; called by the host when no frame is being drawn. Returns the number executed.
        uint32_t ExecuteDeferred();
        // The same, and what the command answers - its result as text, or its error - is kept for TakeReport (the
        // console's command line).
        void RunReported(std::string_view name, Json params = Json::object());
        // The answer to the last reported command, once: returns false if there is none since the last call.
        bool TakeReport(std::string& text, bool& failed);
        // Asks for a command whose whole outcome - status, result, error - a dialog shows: it is kept for
        // TakeOutcome, apart from the console's report. One outcome is kept: a later watched command replaces it.
        void RunWatched(std::string_view name, Json params = Json::object());
        // The outcome of the last watched command, once: returns false if there is none since the last call.
        bool TakeOutcome(CommandOutcome& outcome);
        // Asks for an action that replaces the document or ends the program (file.new, template.new, file.open,
        // app.quit). The layer asks about unsaved changes before it executes it.
        void RequestDocument(std::string_view name, Json params = Json::object());
        bool TakeDocumentRequest(std::string& name, Json& params);
        // Executes the commands asked for, in order. A command that fails is logged and its message kept as the
        // last error; returns the number executed.
        uint32_t Flush();
        // The message of the command that failed last, with the command's name; empty after a frame whose
        // commands all succeeded.
        const std::string& GetLastError() const;
        // Number of commands executed since the start (for tests and the status line).
        uint64_t GetExecutedCount() const;

        // Starts the list of the frame's items.
        void BeginFrame(uint32_t width, uint32_t height);
        // Makes the list the session's (UiState::Items) and counts the frame.
        void EndFrame();
        // Records the item Dear ImGui submitted last under a name.
        void Item(std::string_view name, std::string_view text = {}, bool enabled = true);
        void ItemRect(std::string_view name, const ImVec2& min, const ImVec2& max, bool visible, bool enabled, std::string_view text = {});
        // Where the viewport's picture is in this frame.
        // `pictureWidth`, `pictureHeight`: the size of the picture drawn (the panel's times the resolution scale),
        // `samples`: its samples per pixel.
        void SetViewport(bool visible, const UiRect& rect, uint32_t pictureWidth = 0, uint32_t pictureHeight = 0, uint32_t samples = 0);
        // Serves a one-shot request of the state (focus, reset of the layout): the layer calls these once it did.
        void ClearFocusRequest();
        // scope.focus's request (UiState::FocusScope), served by the scope's tab.
        void ClearScopeFocusRequest();
        // jacobian.set_view's focus_plot request (UiState::FocusJacobianPlot), served by the Jacobian plot window.
        void ClearJacobianPlotFocusRequest();
        void ClearLayoutRequest();
        void ClearFrameRequest();

        // A string no earlier edit had: the "merge" parameter of the commands of one drag, so that a drag is one
        // step of undo and the next drag another.
        std::string NewMergeToken();

        // --- widgets that record themselves ---
        bool Button(std::string_view name, const char* label, bool enabled = true);
        bool SmallButton(std::string_view name, const char* label, bool enabled = true);
        // `icon`: the glyph drawn before the label (the widget kit's icons are text), or nullptr.
        bool MenuItem(std::string_view name, const char* label, const char* shortcut = nullptr, bool selected = false, bool enabled = true, const char* icon = nullptr);
        // Returns true when the user changed it; `value` is then the new value (the session still has the old).
        bool Checkbox(std::string_view name, const char* label, bool& value, bool enabled = true);
        // A line of text the user edits. `current` is what the session holds. Returns true when the user
        // committed another text (enter, or leaving the field after a change); `committed` is then the text.
        // While the field is being edited GetLiveText returns what was typed so far. `display`, if not empty, is what
        // the field shows while it is not being edited (a number rounded for reading): an edit starts from `current`,
        // the item's text is `current`, and `<name>/shown` records `display` where the two differ (its tooltip, the full text,
        // is `<name>/shown/tooltip`).
        bool TextField(std::string_view name, const char* id, const std::string& current, std::string& committed, float width = 0.0f, bool enabled = true, std::string_view display = {}, ImGuiInputTextFlags extraFlags = ImGuiInputTextFlags_None);
        // True in the frame in which enter was pressed in the field `name`, whether or not its text had changed.
        bool WasSubmitted(std::string_view name) const;
        // The text of the field being edited, or nullptr if `name` is not being edited.
        const char* GetLiveText(std::string_view name) const;

        private:
        struct Pending
        {
            std::string Name;
            Json Params;
            bool Reported = false;
            bool Watched = false;
        };

        EditorSession& mSession;
        const CommandRegistry& mRegistry;
        std::vector<Pending> mPending;  // bounded by MaxPendingCommands
        std::vector<Pending> mDeferred;  // bounded by MaxDeferredCommands
        std::vector<UiItem> mItems;  // bounded by MaxUiItems
        uint32_t mDroppedItems = 0;
        uint32_t mWidth = 0;
        uint32_t mHeight = 0;
        bool mViewportVisible = false;
        UiRect mViewportRect;
        uint32_t mViewportPictureWidth = 0;
        uint32_t mViewportPictureHeight = 0;
        uint32_t mViewportSamples = 0;
        std::string mLastError;
        uint64_t mExecuted = 0;
        uint64_t mMergeCounter = 0;
        // NextOnRow was called and no widget has used it yet.
        bool mRowPending = false;
        void ApplyRow(float width);
        // The one text field being edited: its item name and its text.
        std::string mEditItem;
        // The text the field being edited started from, and that of the field left (mLeftItem).
        std::string mEditStart;
        std::string mLeftStart;
        char mEditText[UiTextCapacity] = {};
        // A field that lost the keyboard to another field in the frame before it could report so: its text
        // waits here until it does.
        // The field in which enter was pressed in this frame.
        std::string mSubmittedItem;
        std::string mLeftItem;
        std::string mLeftText;
        std::string mReport;
        bool mReportFailed = false;
        bool mHasReport = false;
        CommandOutcome mOutcome;
        bool mHasOutcome = false;
        std::string mDocumentRequest;
        Json mDocumentParams;

        // Cached non-destructive state preview scene (rebuilt lazily when scene/selection/preview toggle changes).
        void RefreshStatePreview() const;
        mutable std::unique_ptr<Scene> mStatePreviewScene;
        mutable const Scene* mPreviewSourceScene = nullptr;
        mutable uint64_t mPreviewSourceChange = ~0ull;
        mutable Uuid mPreviewStateId;
        mutable bool mPreviewActive = false;
        mutable uint64_t mStatePreviewSerial = 0;
    };
}
