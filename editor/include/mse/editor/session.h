#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "mse/analysis/blockrun.h"
#include "mse/asset/assetregistry.h"
#include "mse/core/uuid.h"
#include "mse/editor/collideroverlay.h"
#include "mse/editor/eventlog.h"
#include "mse/editor/framehost.h"
#include "mse/editor/playback.h"
#include "mse/editor/plots.h"
#include "mse/editor/scriptcache.h"
#include "mse/editor/uistate.h"
#include "mse/editor/undostack.h"
#include "mse/scene/scene.h"
#include "mse/script/scripthost.h"
#include "mse/script/scriptrun.h"
#include "mse/sim/recording.h"
#include "mse/sim/simrunner.h"

namespace mse::editor
{
    // What the editor works on: the document (a scene, the file it belongs to, whether it has unsaved changes), the
    // selection, the history, and the request to end the program. Commands are the only code that changes it
    // (commandregistry.h); panels and transports read it.
    class EditorSession
    {
        public:
        EditorSession();

        Scene& GetScene();
        const Scene& GetScene() const;
        // Makes another scene the document: the selection and the history are emptied, `path` is the file it
        // belongs to (empty: none yet), and the document counts as saved.
        void ReplaceScene(std::unique_ptr<Scene> scene, std::filesystem::path path);

        // The file the document was opened from or last saved to; empty if there is none.
        const std::filesystem::path& GetPath() const;
        void SetPath(std::filesystem::path path);

        // Selected entities, in the order they were selected; no entity twice. May name entities that no longer
        // exist only inside the history.
        const std::vector<Uuid>& GetSelection() const;
        void SetSelection(std::vector<Uuid> selection);
        // A number that every executed selecting command increments, whether or not the selection's content changed:
        // every selection.* command but selection.get, a selection step of undo or redo, a command that creates and
        // selects, a new or opened document. What ui.inspect asked for counts while it has not changed since
        // (getInspected).
        uint64_t GetSelectionSerial() const;
        void NoteSelection();

        UndoStack& GetUndoStack();
        const UndoStack& GetUndoStack() const;

        // True if the document differs from what was last saved or opened. The selection is not part of the
        // document: selecting something leaves it unmodified.
        bool IsModified() const;
        void MarkSaved();

        bool IsQuitRequested() const;
        void RequestQuit();

        // The assets the document refers to. References are relative to the directory of the document's file, and
        // to the working directory while it has none: the registry's base directory follows the path.
        AssetRegistry& GetAssets();
        const AssetRegistry& GetAssets() const;
        // A number that grows with every change of the document or the selection (an edit applied or taken back, a
        // new document): what shows the document asks it to know when to draw again.
        uint64_t GetChangeCount() const;
        void NoteChange();
        // The widths of the document's signal blocks (mse/scene/blockwidths.h), inferred again only when the document
        // changed (GetChangeCount): for what is drawn in every frame (rule 20).
        const BlockWidths& GetBlockWidths() const;
        // The simulation of the document. A run works on a copy of the scene, so it never changes the document and
        // editing the document does not change a run. ReplaceScene ends the run.
        SimRunner& GetSimRunner();
        const SimRunner& GetSimRunner() const;
        // Default simulation run options toggled from the toolbar / Simulate menu / sim.set_options.
        // Reset to finite + recording on ReplaceScene so document switches never leak options across models.
        bool GetSimInfinite() const;
        void SetSimInfinite(bool infinite);
        bool GetSimRecord() const;
        void SetSimRecord(bool record);
        // The Script components of the current run (mse/script/scriptrun.h): what sim.status reports of them.
        // nullptr if there is no run or the run has no scripts. `usesInput`: the run reads the frame host's input,
        // so it is ended when the frame host changes. The sim commands set it; Stop through ClearScriptRun.
        const std::shared_ptr<ScriptRun>& GetScriptRun() const;
        void SetScriptRun(std::shared_ptr<ScriptRun> run, bool usesInput);
        // The BlockRun of the current run (mse/analysis/blockrun.h): provides live external output telemetry for sim.status.
        const std::shared_ptr<BlockRun>& GetBlockRun() const;
        void SetBlockRun(std::shared_ptr<BlockRun> run);
        // The directory script files and the scene's assets are read from: the document's, or the working
        // directory while the document has no file.
        std::filesystem::path GetProjectDirectory() const;
        // What script.run's last script failed with (Kind NONE: it did not fail, or none was run).
        const ScriptError& GetScriptError() const;
        void SetScriptError(ScriptError error);
        // True while script.run executes a script: a script cannot start another.
        bool IsScriptRunning() const;
        void SetScriptRunning(bool running);
        // What the script files that Script components name declare (scriptcache.h).
        ScriptCache& GetScriptCache();
        const ScriptCache& GetScriptCache() const;
        // The results that the results and analysis commands read: the recording of the current or last run, or a
        // results file that was loaded; nullptr if there are none. ReplaceScene forgets them.
        const std::shared_ptr<SimRecording>& GetResults() const;
        // Other results end a playback (it showed the old ones). `fromFile`: the results were loaded, not recorded
        // by a run of this document.
        void SetResults(std::shared_ptr<SimRecording> results, bool fromFile = false);
        // The new recording of the run that is reset: the model is still the one built when the run started, so
        // the results stay as current or as stale as they were.
        void SetResultsOfSameRun(std::shared_ptr<SimRecording> results);
        // True if the results were recorded by a run of this document and the document was changed since that run
        // started (undo back to the state of the run makes them current again). Loaded results are never stale;
        // how they fit the document is matchRecording's answer.
        bool AreResultsStale() const;
        // True if a run exists and the model was changed since it started: the run still steps the older model.
        // Unlike AreResultsStale it does not depend on which results are shown (loaded ones, none).
        bool IsRunStale() const;
        bool AreResultsFromFile() const;

        // Playback of the results (playback.h): its state, and the copy of the document that is posed as the
        // sample shown - nullptr unless playback is active. The playback.* commands are the only code that
        // changes either; ReplaceScene and SetResults end a playback.
        PlaybackState& GetPlayback();
        const PlaybackState& GetPlayback() const;
        const Scene* GetPlaybackScene() const;
        Scene* GetPlaybackScene();
        void SetPlaybackScene(std::unique_ptr<Scene> scene);
        void EndPlayback();
        // What was computed from the results and is kept (catalogue, series, points): brought up to date with the
        // results by whoever reads it (GetResultsCache does).
        ResultsCache& GetResultsCache();
        // The collision world as the viewport draws it (collideroverlay.h): the wireframes of the colliders and the
        // markers of the contacts of what is shown, and the issues of the document's colliders.
        ColliderOverlay& GetColliderOverlay();
        // The plots (plots.h): definitions of what the plot panels show, and the settings of the frequency
        // analysis, behind the plot.* and spectrum.* commands. The definitions are part of the document: they are
        // the members "plots" and "spectrum" of the scene's editor data (Scene::GetEditorData), changed by
        // EDITOR_DATA edits and saved with the model; what is here is that data read into structures, plus what
        // is not saved - the cursor and the held curves. Code that changes a definition here must write it to
        // the document through an edit (plotcommands.cpp does). SetResults lets the plots that hold keep the
        // curves of the results that go.
        std::array<PlotDefinition, MaxPlots>& GetPlots();
        const std::array<PlotDefinition, MaxPlots>& GetPlots() const;
        SpectrumSettings& GetSpectrum();
        const SpectrumSettings& GetSpectrum() const;
        // Reads the plots and the spectrum's settings from the document's editor data again (after an edit of
        // it; `replaced`: after the document was replaced - cursors and held curves go too). A plot that comes
        // into use opens its panel, one that goes out of use closes it. Returns what could not be read (at most
        // MaxEditorDataWarnings lines): such an entry is left out, never an error.
        std::vector<std::string> SyncEditorData(bool replaced);
        // What ReplaceScene's reading of the editor data left out, for file.open to report.
        const std::vector<std::string>& GetEditorDataWarnings() const;

        // The state of the user interface (uistate.h): commands change it, the panels draw by it. ReplaceScene
        // asks the viewport to frame the new document.
        UiState& GetUi();
        const UiState& GetUi() const;
        // The program's frame loop, for the commands that need frames; nullptr if the program draws none (then
        // those commands fail with a message). Not owned; whoever sets it clears it before it goes away. A run
        // whose scripts read the input of the host that goes is stopped (its results stay).
        FrameHost* GetFrameHost() const;
        void SetFrameHost(FrameHost* host);
        // --sandbox-dir: the one directory in which commands may name files (empty: no limit). The registry checks
        // every parameter that is a file's name against it before a command runs; SetSandboxDirectory resolves the
        // directory once (symbolic links included) and returns false if it does not exist.
        const std::filesystem::path& GetSandboxDirectory() const;
        bool SetSandboxDirectory(const std::filesystem::path& directory);
        // True if there is no sandbox directory, or if the file - with every symbolic link on the way to it
        // resolved, as far as the path exists - lies inside it. A relative path is relative to the working
        // directory.
        bool IsInsideSandbox(const std::filesystem::path& path) const;
        // What happened, for clients that ask (eventlog.h). Not part of the document or of the editor's state:
        // nothing reads it but events.poll.
        EventLog& GetEvents();
        const EventLog& GetEvents() const;
        // The directory of the user's preferences; empty: none are read or written.
        const std::string& GetConfigDirectory() const;
        void SetConfigDirectory(std::string directory);

        private:
        std::unique_ptr<Scene> mScene;
        std::filesystem::path mPath;
        AssetRegistry mAssets;
        std::vector<Uuid> mSelection;
        uint64_t mSelectionSerial = 0;
        UndoStack mUndoStack;
        uint64_t mSavedSerial = 0;
        bool mQuitRequested = false;
        SimRunner mSimRunner;
        bool mSimInfinite = false;
        bool mSimRecord = true;
        std::shared_ptr<ScriptRun> mScriptRun;
        std::shared_ptr<BlockRun> mBlockRun;
        bool mScriptRunUsesInput = false;
        ScriptError mScriptError;
        bool mScriptRunning = false;
        ScriptCache mScriptCache;
        std::shared_ptr<SimRecording> mResults;
        // The document's serial number when the results' run started; meaningless for loaded results.
        uint64_t mResultsSerial = 0;
        bool mResultsFromFile = false;
        // The document's model serial number when the current run started (SetResults with a run's recording).
        uint64_t mRunSerial = 0;
        PlaybackState mPlayback;
        std::unique_ptr<Scene> mPlaybackScene;
        ResultsCache mResultsCache;
        ColliderOverlay mColliderOverlay;
        std::array<PlotDefinition, MaxPlots> mPlots;
        SpectrumSettings mSpectrum;
        std::vector<std::string> mEditorDataWarnings;
        UiState mUi;
        FrameHost* mFrameHost = nullptr;
        uint64_t mChangeCount = 0;
        mutable BlockWidths mBlockWidths;
        mutable uint64_t mBlockWidthsCount = 0;  // the change count mBlockWidths was inferred at
        mutable bool mBlockWidthsValid = false;
        std::string mConfigDirectory;
        std::filesystem::path mSandboxDirectory;
        EventLog mEvents;
    };

    // Applies an edit to the session's document (`forward`), or takes it back. Returns false and sets `error` if the
    // document is not in the state the edit starts from (an entity or component it names is missing, or exists
    // already); the document is then unchanged.
    bool applyEdit(EditorSession& session, const SceneEdit& edit, bool forward, std::string& error);

    // Takes back the last command of the history, or applies the last one taken back again. Return false and set
    // `error` if there is none.
    bool undo(EditorSession& session, std::string& error);
    bool redo(EditorSession& session, std::string& error);

    // What Properties shows: UiState::Inspected while no selecting command ran since it was set (ENTITY otherwise), and
    // PARAMETERS in place of a PARAMETER whose parameter the settings no longer have.
    InspectedItem getInspected(const EditorSession& session);
}
