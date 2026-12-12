#include "session.h"

#include <algorithm>

#include "mse/core/asserts.h"
#include "mse/core/filesource.h"
#include "mse/core/log.h"
#include "mse/editor/diagramgroups.h"
#include "mse/scene/scenefile.h"

namespace mse::editor
{
    namespace
    {
        bool fail(std::string& error, std::string message)
        {
            error = std::move(message);
            return false;
        }

        bool applyField(Scene& scene, const SceneEdit& edit, bool forward, std::string& error)
        {
            const ComponentInfo* info = findComponent(edit.Component);
            const FieldInfo* field = info != nullptr ? findField(*info, edit.Field) : nullptr;
            if(field == nullptr)
            {
                return fail(error, "there is no field " + edit.Component + "." + edit.Field);
            }
            void* instance = nullptr;
            if(info->Singleton)
            {
                instance = &scene.GetSettings();
            }
            else
            {
                instance = scene.GetComponent(scene.FindEntity(edit.Entity), *info);
            }
            if(instance == nullptr)
            {
                return fail(error, "the entity " + edit.Entity.ToString() + " has no " + edit.Component + " component");
            }
            if(!field->Set(instance, forward ? edit.After : edit.Before))
            {
                return fail(error, "the value does not fit the field " + edit.Component + "." + edit.Field);
            }
            return true;
        }

        bool applyComponent(Scene& scene, const SceneEdit& edit, bool forward, std::string& error)
        {
            const ComponentInfo* info = findComponent(edit.Component);
            const Entity entity = scene.FindEntity(edit.Entity);
            if(info == nullptr || info->Singleton || info->Required || entity == NullEntity)
            {
                return fail(error, "the entity " + edit.Entity.ToString() + " or the component " + edit.Component + " does not exist");
            }
            const bool add = edit.Added == forward;
            if(add == scene.HasComponent(entity, *info))
            {
                return fail(error, std::string("the entity ") + (add ? "already has a " : "has no ") + edit.Component + " component");
            }
            if(!add)
            {
                scene.RemoveComponent(entity, *info);
                return true;
            }
            std::vector<std::string> unknownKeys;
            std::string reason;
            if(!componentFromJson(*info, edit.Data, scene.AddComponent(entity, *info), unknownKeys, reason))
            {
                scene.RemoveComponent(entity, *info);
                return fail(error, edit.Component + "." + reason);
            }
            return true;
        }

        bool applyEntities(Scene& scene, const SceneEdit& edit, bool forward, std::string& error)
        {
            const bool create = edit.Added == forward;
            const Entity root = scene.FindEntity(edit.Entity);
            if(!create)
            {
                if(root == NullEntity)
                {
                    return fail(error, "the entity " + edit.Entity.ToString() + " does not exist");
                }
                scene.DestroyEntity(root);
                return true;
            }
            if(root != NullEntity || !edit.Data.is_array() || edit.Data.empty())
            {
                return fail(error, "the entity " + edit.Entity.ToString() + " exists already");
            }
            std::vector<std::string> warnings;
            Entity created = NullEntity;
            for(uint64_t i = 0; i < edit.Data.size(); ++i)
            {
                //the root at its sibling position, each descendant after its siblings (they are in order)
                const Entity entity = entityFromJson(scene, edit.Data[i], i == 0 ? edit.IndexAfter : AtEnd, warnings, error);
                if(entity == NullEntity)
                {
                    if(created != NullEntity)
                    {
                        scene.DestroyEntity(created);
                    }
                    return false;
                }
                if(i == 0)
                {
                    created = entity;
                }
            }
            return true;
        }

        bool applyMove(Scene& scene, const SceneEdit& edit, bool forward, std::string& error)
        {
            const Entity entity = scene.FindEntity(edit.Entity);
            const Uuid& parentId = forward ? edit.ParentAfter : edit.ParentBefore;
            const Entity parent = parentId.IsNil() ? NullEntity : scene.FindEntity(parentId);
            if(entity == NullEntity || (!parentId.IsNil() && parent == NullEntity))
            {
                return fail(error, "the entity " + edit.Entity.ToString() + " or its new parent does not exist");
            }
            if(!scene.SetParent(entity, parent, forward ? edit.IndexAfter : edit.IndexBefore))
            {
                return fail(error, "the entity cannot become a child of itself or of one of its descendants, and the hierarchy cannot be deeper than " + std::to_string(MaxHierarchyDepth) + " levels");
            }
            return true;
        }

        // Applies the edits of a record in order, or takes them back in reverse order. If one fails, the ones
        // before it are reverted, so the document is unchanged.
        bool applyRecord(EditorSession& session, const UndoRecord& record, bool forward, std::string& error)
        {
            const uint64_t count = record.Edits.size();
            for(uint64_t i = 0; i < count; ++i)
            {
                const SceneEdit& edit = record.Edits[forward ? i : count - 1 - i];
                if(!applyEdit(session, edit, forward, error))
                {
                    for(uint64_t k = i; k > 0; --k)
                    {
                        std::string ignored;
                        const bool restored = applyEdit(session, record.Edits[forward ? k - 1 : count - k], !forward, ignored);
                        MSE_ASSERT(restored, "an edit that was just applied could not be taken back");
                    }
                    return false;
                }
            }
            //a selection step undone or redone counts as selecting (getInspected)
            if(std::any_of(record.Edits.begin(), record.Edits.end(), [](const SceneEdit& edit)
                           {
                               return edit.Kind == EditKind::SELECTION;
                           }))
            {
                session.NoteSelection();
            }
            return true;
        }
    }

    EditorSession::EditorSession()
        : mScene(std::make_unique<Scene>())
    {
        mSavedSerial = mUndoStack.GetDocumentSerial();
    }

    Scene& EditorSession::GetScene()
    {
        return *mScene;
    }

    const Scene& EditorSession::GetScene() const
    {
        return *mScene;
    }

    void EditorSession::ReplaceScene(std::unique_ptr<Scene> scene, std::filesystem::path path)
    {
        MSE_ASSERT(scene != nullptr, "ReplaceScene: no scene");
        if(scene == nullptr)
        {
            return;
        }
        mScene = std::move(scene);
        mPath = std::move(path);
        mAssets.SetBaseDirectory(mPath.parent_path());
        mSelection.clear();
        ++mSelectionSerial;
        mUndoStack.Clear();
        mSavedSerial = mUndoStack.GetDocumentSerial();
        //a run and its results belong to the document that is gone
        mSimRunner.Stop();
        mSimInfinite = false;
        mSimRecord = true;
        SetScriptRun(nullptr, false);
        SetBlockRun(nullptr);
        mScriptCache.Clear();
        EndPlayback();
        mResults.reset();
        mResultsFromFile = false;
        mColliderOverlay.Clear();
        //the plots and the spectrum's settings are the new document's
        mEditorDataWarnings = SyncEditorData(true);
        //and the diagram's groups that could not be read (a count of their own, docs/architecture.md, "Groups")
        std::vector<std::string> groupWarnings;
        readDiagramGroups(mScene->GetEditorData(), &groupWarnings);
        mEditorDataWarnings.insert(mEditorDataWarnings.end(), groupWarnings.begin(), groupWarnings.end());
        //the viewport looks at the new document; open scope windows belong to the document that is gone
        mUi.OpenScopes.clear();
        mUi.FocusScope = 0;
        mUi.Jacobian.SelectedCells.clear();
        mUi.Jacobian.ShowPlot = false;
        mUi.FocusJacobianPlot = false;
        mUi.States.SelectedState = Uuid();
        mUi.States.PreviewInViewport = false;
        mUi.FrameDocument = true;
        ++mChangeCount;
    }

    UiState& EditorSession::GetUi()
    {
        return mUi;
    }

    const UiState& EditorSession::GetUi() const
    {
        return mUi;
    }

    FrameHost* EditorSession::GetFrameHost() const
    {
        return mFrameHost;
    }

    void EditorSession::SetFrameHost(FrameHost* host)
    {
        if(host != mFrameHost && mScriptRunUsesInput)
        {
            //the scripts of the run read the input of the host that goes
            mSimRunner.Stop();
            SetScriptRun(nullptr, false);
            SetBlockRun(nullptr);
        }
        mFrameHost = host;
    }

    const std::shared_ptr<ScriptRun>& EditorSession::GetScriptRun() const
    {
        return mScriptRun;
    }

    void EditorSession::SetScriptRun(std::shared_ptr<ScriptRun> run, bool usesInput)
    {
        mScriptRun = std::move(run);
        mScriptRunUsesInput = mScriptRun != nullptr && usesInput;
    }

    const std::shared_ptr<BlockRun>& EditorSession::GetBlockRun() const
    {
        return mBlockRun;
    }

    void EditorSession::SetBlockRun(std::shared_ptr<BlockRun> run)
    {
        mBlockRun = std::move(run);
    }

    std::filesystem::path EditorSession::GetProjectDirectory() const
    {
        if(!mAssets.GetBaseDirectory().empty())
        {
            return mAssets.GetBaseDirectory();
        }
        std::error_code code;
        return std::filesystem::current_path(code);
    }

    const ScriptError& EditorSession::GetScriptError() const
    {
        return mScriptError;
    }

    void EditorSession::SetScriptError(ScriptError error)
    {
        mScriptError = std::move(error);
    }

    bool EditorSession::IsScriptRunning() const
    {
        return mScriptRunning;
    }

    void EditorSession::SetScriptRunning(bool running)
    {
        mScriptRunning = running;
    }

    ScriptCache& EditorSession::GetScriptCache()
    {
        return mScriptCache;
    }

    const ScriptCache& EditorSession::GetScriptCache() const
    {
        return mScriptCache;
    }

    const std::filesystem::path& EditorSession::GetSandboxDirectory() const
    {
        return mSandboxDirectory;
    }

    bool EditorSession::SetSandboxDirectory(const std::filesystem::path& directory)
    {
        if(directory.empty())
        {
            mSandboxDirectory.clear();
            mAssets.SetFence({});
            mScriptCache.SetFence({});
            return true;
        }
        std::error_code code;
        const std::filesystem::path resolved = std::filesystem::canonical(directory, code);
        if(code || !std::filesystem::is_directory(resolved, code))
        {
            return false;
        }
        mSandboxDirectory = resolved;
        //what a scene names - assets, scripts - is read only from inside it too, whatever a field holds
        mAssets.SetFence(resolved);
        mScriptCache.SetFence(resolved);
        return true;
    }

    bool EditorSession::IsInsideSandbox(const std::filesystem::path& path) const
    {
        if(mSandboxDirectory.empty())
        {
            return true;
        }
        //links resolved as far as the path exists; ".." in the part that does not exist is refused
        return isPathInside(path, mSandboxDirectory);
    }

    EventLog& EditorSession::GetEvents()
    {
        return mEvents;
    }

    const EventLog& EditorSession::GetEvents() const
    {
        return mEvents;
    }

    const std::string& EditorSession::GetConfigDirectory() const
    {
        return mConfigDirectory;
    }

    void EditorSession::SetConfigDirectory(std::string directory)
    {
        mConfigDirectory = std::move(directory);
    }

    SimRunner& EditorSession::GetSimRunner()
    {
        return mSimRunner;
    }

    const SimRunner& EditorSession::GetSimRunner() const
    {
        return mSimRunner;
    }

    bool EditorSession::GetSimInfinite() const
    {
        return mSimInfinite;
    }

    void EditorSession::SetSimInfinite(bool infinite)
    {
        mSimInfinite = infinite;
    }

    bool EditorSession::GetSimRecord() const
    {
        return mSimRecord;
    }

    void EditorSession::SetSimRecord(bool record)
    {
        mSimRecord = record;
    }

    const std::shared_ptr<SimRecording>& EditorSession::GetResults() const
    {
        return mResults;
    }

    void EditorSession::SetResults(std::shared_ptr<SimRecording> results, bool fromFile)
    {
        if(results != mResults)
        {
            EndPlayback();
            //plots that hold keep the curves of the results that go
            if(mResults != nullptr && mResults->GetSampleCount() > 0)
            {
                for(PlotDefinition& plot : mPlots)
                {
                    if(plot.Used && plot.Hold)
                    {
                        mResultsCache.Update(mResults, mScene.get(), mChangeCount);
                        holdPlotCurves(mResultsCache, plot);
                    }
                }
            }
        }
        mResults = std::move(results);
        mResultsSerial = mUndoStack.GetModelSerial();
        mResultsFromFile = fromFile;
        if(!fromFile && mResults != nullptr)
        {
            //a run's recording: the run started on the model as it is now
            mRunSerial = mResultsSerial;
        }
    }

    void EditorSession::SetResultsOfSameRun(std::shared_ptr<SimRecording> results)
    {
        //the run's recording is the model's the run started on - not the model of results shown in between (a file
        //loaded, or none after results.clear: their serial is the model's as it is now)
        const uint64_t runSerial = mRunSerial;
        SetResults(std::move(results), false);
        mResultsSerial = runSerial;
        mRunSerial = runSerial;
    }

    bool EditorSession::AreResultsStale() const
    {
        return mResults != nullptr && !mResultsFromFile && mUndoStack.GetModelSerial() != mResultsSerial;
    }

    bool EditorSession::IsRunStale() const
    {
        return mSimRunner.GetState() != SimState::IDLE && mUndoStack.GetModelSerial() != mRunSerial;
    }

    bool EditorSession::AreResultsFromFile() const
    {
        return mResults != nullptr && mResultsFromFile;
    }

    PlaybackState& EditorSession::GetPlayback()
    {
        return mPlayback;
    }

    const PlaybackState& EditorSession::GetPlayback() const
    {
        return mPlayback;
    }

    const Scene* EditorSession::GetPlaybackScene() const
    {
        return mPlaybackScene.get();
    }

    Scene* EditorSession::GetPlaybackScene()
    {
        return mPlaybackScene.get();
    }

    void EditorSession::SetPlaybackScene(std::unique_ptr<Scene> scene)
    {
        mPlaybackScene = std::move(scene);
    }

    void EditorSession::EndPlayback()
    {
        //speed and loop are the user's settings: they stay
        mPlayback.Active = false;
        mPlayback.Playing = false;
        mPlayback.Sample = 0;
        mPlayback.Time = 0.0;
        mPlayback.MissingBodies = 0;
        mPlaybackScene.reset();
    }

    std::array<PlotDefinition, MaxPlots>& EditorSession::GetPlots()
    {
        return mPlots;
    }

    const std::array<PlotDefinition, MaxPlots>& EditorSession::GetPlots() const
    {
        return mPlots;
    }

    SpectrumSettings& EditorSession::GetSpectrum()
    {
        return mSpectrum;
    }

    const SpectrumSettings& EditorSession::GetSpectrum() const
    {
        return mSpectrum;
    }

    std::vector<std::string> EditorSession::SyncEditorData(bool replaced)
    {
        std::vector<std::string> warnings;
        std::array<bool, MaxPlots> used = {};
        for(uint32_t i = 0; i < MaxPlots; ++i)
        {
            used[i] = mPlots[i].Used;
            if(replaced)
            {
                //held curves and the cursor belong to the document that is gone
                mPlots[i] = PlotDefinition();
            }
        }
        readPlotEditorData(mScene->GetEditorData(), mPlots, mSpectrum, warnings);
        for(uint32_t i = 0; i < MaxPlots; ++i)
        {
            //a plot that came into use shows its panel, one that went out of use closes it
            if(mPlots[i].Used != used[i] || (replaced && mPlots[i].Used))
            {
                mUi.PanelOpen[static_cast<uint32_t>(PanelId::PLOT_1) + i] = mPlots[i].Used;
            }
        }
        return warnings;
    }

    const std::vector<std::string>& EditorSession::GetEditorDataWarnings() const
    {
        return mEditorDataWarnings;
    }

    ColliderOverlay& EditorSession::GetColliderOverlay()
    {
        return mColliderOverlay;
    }

    ResultsCache& EditorSession::GetResultsCache()
    {
        mResultsCache.Update(mResults, mScene.get(), mChangeCount);
        return mResultsCache;
    }

    const std::filesystem::path& EditorSession::GetPath() const
    {
        return mPath;
    }

    void EditorSession::SetPath(std::filesystem::path path)
    {
        mPath = std::move(path);
        mAssets.SetBaseDirectory(mPath.parent_path());
    }

    AssetRegistry& EditorSession::GetAssets()
    {
        return mAssets;
    }

    const AssetRegistry& EditorSession::GetAssets() const
    {
        return mAssets;
    }

    uint64_t EditorSession::GetChangeCount() const
    {
        return mChangeCount;
    }

    void EditorSession::NoteChange()
    {
        ++mChangeCount;
    }

    const BlockWidths& EditorSession::GetBlockWidths() const
    {
        if(!mBlockWidthsValid || mBlockWidthsCount != mChangeCount)
        {
            std::vector<WidthIssue> issues;
            inferBlockWidths(*mScene, mBlockWidths, issues);
            mBlockWidthsCount = mChangeCount;
            mBlockWidthsValid = true;
        }
        return mBlockWidths;
    }

    const std::vector<Uuid>& EditorSession::GetSelection() const
    {
        return mSelection;
    }

    void EditorSession::SetSelection(std::vector<Uuid> selection)
    {
        mSelection = std::move(selection);
    }

    uint64_t EditorSession::GetSelectionSerial() const
    {
        return mSelectionSerial;
    }

    void EditorSession::NoteSelection()
    {
        ++mSelectionSerial;
    }

    InspectedItem getInspected(const EditorSession& session)
    {
        const InspectedItem& asked = session.GetUi().Inspected;
        if(asked.Kind == InspectedKind::ENTITY || asked.SelectionSerial != session.GetSelectionSerial())
        {
            return InspectedItem{InspectedKind::ENTITY, std::string(), session.GetSelectionSerial()};
        }
        if(asked.Kind == InspectedKind::PARAMETER)
        {
            const PropertyList& parameters = session.GetScene().GetSettings().Parameters;
            const bool known = std::any_of(parameters.begin(), parameters.end(), [&asked](const Property& property)
                                           {
                                               return property.Name == asked.Parameter;
                                           });
            if(!known)
            {
                return InspectedItem{InspectedKind::PARAMETERS, std::string(), asked.SelectionSerial};
            }
        }
        return asked;
    }

    UndoStack& EditorSession::GetUndoStack()
    {
        return mUndoStack;
    }

    const UndoStack& EditorSession::GetUndoStack() const
    {
        return mUndoStack;
    }

    bool EditorSession::IsModified() const
    {
        return mUndoStack.GetDocumentSerial() != mSavedSerial;
    }

    void EditorSession::MarkSaved()
    {
        mSavedSerial = mUndoStack.GetDocumentSerial();
    }

    bool EditorSession::IsQuitRequested() const
    {
        return mQuitRequested;
    }

    void EditorSession::RequestQuit()
    {
        mQuitRequested = true;
    }

    bool applyEdit(EditorSession& session, const SceneEdit& edit, bool forward, std::string& error)
    {
        Scene& scene = session.GetScene();
        session.NoteChange();
        switch(edit.Kind)
        {
        case EditKind::FIELD:
            return applyField(scene, edit, forward, error);
        case EditKind::COMPONENT:
            return applyComponent(scene, edit, forward, error);
        case EditKind::ENTITIES:
            return applyEntities(scene, edit, forward, error);
        case EditKind::MOVE:
            return applyMove(scene, edit, forward, error);
        case EditKind::SELECTION:
            session.SetSelection(forward ? edit.SelectionAfter : edit.SelectionBefore);
            return true;
        case EditKind::EDITOR_DATA:
        {
            const Json& from = forward ? edit.EditorBefore : edit.EditorAfter;
            const Json& to = forward ? edit.EditorAfter : edit.EditorBefore;
            Json data = scene.GetEditorData();
            const Json* present = jsonFind(data, edit.Field);
            if(edit.Field.empty() || (present == nullptr ? !from.is_null() : *present != from))
            {
                return fail(error, "the editor data '" + edit.Field.substr(0, 64) + "' is not what the edit starts from");
            }
            if(to.is_null())
            {
                data.erase(edit.Field);
            }
            else if(present != nullptr)
            {
                data[edit.Field] = to;
            }
            else
            {
                //a member that comes back goes where it stood (IndexAfter forward, IndexBefore backward), so that
                //undo gives the document's bytes back and not the same members in another order
                const uint32_t place = forward ? edit.IndexAfter : edit.IndexBefore;
                Json ordered = Json::object();
                uint32_t index = 0;
                for(auto member = data.begin(); member != data.end(); ++member, ++index)
                {
                    if(index == place)
                    {
                        ordered[edit.Field] = to;
                    }
                    ordered[member.key()] = member.value();
                }
                if(jsonFind(ordered, edit.Field) == nullptr)
                {
                    ordered[edit.Field] = to;
                }
                data = std::move(ordered);
            }
            scene.SetEditorData(std::move(data));
            //what the session shows of it (plots, the spectrum's settings) follows the document
            session.SyncEditorData(false);
            return true;
        }
        case EditKind::STATES:
        {
            const Json& from = forward ? edit.StatesBefore : edit.StatesAfter;
            const Json& to = forward ? edit.StatesAfter : edit.StatesBefore;
            if(sceneStatesToJson(scene.GetSceneStates()) != from)
            {
                return fail(error, "the scene's simulation states are not what the edit starts from");
            }
            SceneStates next;
            std::string parseError;
            if(!sceneStatesFromJson(to, next, parseError))
            {
                return fail(error, "invalid simulation states in edit: " + parseError);
            }
            scene.SetSceneStates(std::move(next));
            const Uuid& selected = session.GetUi().States.SelectedState;
            if(!selected.IsNil() && scene.FindState(selected) == nullptr)
            {
                session.GetUi().States.SelectedState = Uuid();
                session.GetUi().States.PreviewInViewport = false;
            }
            return true;
        }
        }
        return fail(error, "unknown kind of edit");
    }

    bool undo(EditorSession& session, std::string& error)
    {
        const UndoRecord* record = session.GetUndoStack().PeekUndo();
        if(record == nullptr)
        {
            return fail(error, "there is nothing to undo");
        }
        if(!applyRecord(session, *record, false, error))
        {
            logError("editor", "undo of '{}' failed: {}", record->Command, error);
            return false;
        }
        session.GetUndoStack().MoveBack();
        return true;
    }

    bool redo(EditorSession& session, std::string& error)
    {
        const UndoRecord* record = session.GetUndoStack().PeekRedo();
        if(record == nullptr)
        {
            return fail(error, "there is nothing to redo");
        }
        if(!applyRecord(session, *record, true, error))
        {
            logError("editor", "redo of '{}' failed: {}", record->Command, error);
            return false;
        }
        session.GetUndoStack().MoveForward();
        return true;
    }
}
