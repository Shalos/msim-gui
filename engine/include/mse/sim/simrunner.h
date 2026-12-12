#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/asset/assetregistry.h"
#include "mse/physics/contact.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/sim/modelbuild.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/recording.h"
#include "mse/sim/simhooks.h"

namespace mse
{
    enum class SimState : uint8_t
    {
        // No run: nothing is built.
        IDLE,
        // A run exists and stands still at its current time.
        PAUSED,
        // A run exists and advances with the frames (SimRunner::Advance).
        RUNNING,
        // The run has reached the end time.
        FINISHED,
        // The run stopped because the model could not be stepped further (GetError says why).
        FAILED
    };

    // "idle", "paused", "running", "finished", "failed"
    std::string_view getSimStateName(SimState state);

    struct SimStartOptions
    {
        // Memory the recording may use (clamped to MinRecordingBytes ... MaxRecordingBytes).
        uint64_t MemoryLimit = DefaultRecordingBytes;
        // Record every n-th step (1: every step). Raised by the runner if the run would not fit the memory limit.
        uint32_t RecordEvery = 1;
        // Where the mesh of a convex hull or mesh collider comes from. nullptr: a scene with such a collider is
        // refused. Used by Start only; the run keeps no pointer to it.
        AssetRegistry* Assets = nullptr;
        // false: the run has no collision world even if the scene has colliders: no contacts, no events, no
        // contact forces.
        bool Physics = true;
        // Most contact events (BEGIN and END) the recording's log holds (clamped to MaxContactEventLimit); a run
        // that would record more stops as failed. The log's storage, this many events of sizeof(ContactEvent) =
        // 120 bytes (31 MB of address space by default, used as events arrive), is reserved when the recording
        // begins, so that a step never allocates for it. Nothing is reserved for a run without colliders.
        uint32_t ContactEventLimit = DefaultContactEventLimit;
        // The bounds of the collision world. More colliders than MaxColliders refuses the start; more touching
        // pairs in one step than MaxContacts stops the run as failed.
        PhysicsLimits Limits;
        // What the run calls at its start, after every step, with every frame and at its end (simhooks.h), in this
        // order: the scripts, then the signal blocks (startScriptedRun makes the list, mse/script/scriptrun.h).
        // Empty: nothing is called - and a scene that has enabled Script components gets a warning in the report
        // when no hook runs scripts (SimRunHooks::RunsScripts), because its scripts do not run. The runner keeps
        // them for the life of the run.
        std::vector<std::shared_ptr<SimRunHooks>> Hooks;
        // Optional override for which simulation state snapshot the run starts from.
        // std::nullopt uses scene.GetStartState(); a nil Uuid() forces the built-in "Model definition" start state;
        // a non-nil Uuid starts from that named snapshot on the scene.
        std::optional<Uuid> StartStateOverride;
        // True: run continuously without stopping at EndTime (GetTotalSteps() == 0); recording full auto-pauses
        // recording instead of failing the run.
        bool Infinite = false;
        // False: skip SimRecording frame appends and ContactLog event appends (0 memory/allocations per step while
        // physics contacts, forces, scripts, blocks, ScopeRing buffers, and external outputs still run).
        bool Record = true;
    };

    // What a call that steps did.
    struct SimStepOutcome
    {
        // Steps taken by this call.
        uint64_t Steps = 0;
        // The run is at its end time.
        bool Finished = false;
        // The call ended because its own bound was reached (the step budget, the time budget, or the cap of
        // Advance), with the run not finished.
        bool BudgetReached = false;
        // The model failed during the call (state FAILED).
        bool Failed = false;
    };

    // Most steps one call of Step or RunToEnd takes, whatever is asked for: a request never runs without bound.
    // A million steps of the nine example models take 4 to 90 s.
    inline constexpr uint64_t MaxStepsPerCall = 1000000;
    // Most steps Advance takes for one frame; what a frame would need beyond it is dropped, so a slow frame does
    // not make the next one slower still.
    inline constexpr uint32_t MaxStepsPerAdvance = 2000;
    // Most steps a run can have (end time / step size): beyond it a run is refused. Far more than can be simulated
    // in useful time; it keeps the step counts and the recording interval inside 32 bits.
    inline constexpr uint64_t MaxRunSteps = 4000000000ull;
    // The range of the real-time factor.
    inline constexpr double MinSimSpeed = 0.001;
    inline constexpr double MaxSimSpeed = 1000.0;

    // Runs a simulation of a scene: start, step, pause, stop, reset, run to the end time, or advance with the
    // frames at a real-time factor.
    //
    // The run works on a copy of the scene (Scene::Clone), made when it starts: the document is never read again
    // and never written, and editing it during a run changes nothing of the run. The copy's Transform components
    // follow the bodies (GetScene), so whatever draws the run draws the copy.
    //
    // Every step is evaluated and recorded (SimRecording): step 0 is the start state. The run ends at the settings'
    // end time: floor(end time / step size) steps; a run is never stepped beyond it.
    //
    // Contacts: if the scene has an enabled Collider (and SimStartOptions::Physics is set), the run owns the
    // collision world of its copy of the scene (mse/physics/physicsworld.h). After every step - and at the start
    // state, step 0 - the bodies' poses and velocities go to the world, the world finds the pairs that touch, the
    // BEGIN and END events of the step are appended to the recording's ContactLog, and in a dynamic model the
    // penalty response (mse/sim/contactresponse.h) sets the contact forces that act during the next step; then the
    // frame is recorded, so the frame of a step shows the force that acts from that step on. A contact is found
    // at the first step at which the shapes overlap: never early, less than one step late. A pair that overlaps at
    // the start begins at time 0. A kinematic model's contacts carry the analysed velocities (its results are
    // evaluated at every step for that, recorded or not). A world that cannot go on (more touching pairs than
    // PhysicsLimits::MaxContacts) or a full log stops the run as failed, with the reason; no event is dropped.
    // A scene without an enabled collider gets no world, and its run is bit for bit what it is without this.
    //
    // Memory: the recording has a hard limit (SimStartOptions::MemoryLimit). If the steps to the end time would not
    // fit, only every n-th step is recorded (the smallest n that fits; GetRecording()->GetRecordEvery() says which),
    // so the recorded steps are always evenly spaced: sample i is step i * n. A run whose model does not fit the
    // limit twice, or with more than MaxRunSteps steps, is refused. A recording that is full although the plan said
    // it would fit stops the run as failed rather than growing.
    class SimRunner
    {
        public:
        SimRunner();
        ~SimRunner();
        SimRunner(const SimRunner&) = delete;
        SimRunner& operator=(const SimRunner&) = delete;

        // Starts a run of the scene at time 0, paused, replacing any run there is. Returns false, with the reason in
        // `report`, if the model is not valid or a collider cannot be built (PhysicsWorld::Create's errors; its
        // warnings and those of checkPenaltyResponse are added to the report of a run that starts). After a refusal
        // the run there was is untouched (IDLE if there was none; an earlier recording stays readable). The run's copy
        // of the scene gets its bound fields' values first (applyBindings, mse/sim/bindings.h).
        bool Start(const Scene& scene, const SimStartOptions& options, ModelReport& report);
        // Ends the run: the model, the collision world and the copy of the scene go; the recording stays, with
        // its contact log.
        void Stop();
        // Back to time 0 with the model as it was started, paused; the recording starts again, the contacts are
        // forgotten (a pair that touches at the start begins again at time 0) and no contact force acts. False if
        // there is no run.
        bool Reset();
        // RUNNING / PAUSED. False if there is no run or it is finished or failed.
        bool Play();
        bool Pause();

        // Takes up to `steps` steps (at most MaxStepsPerCall) and leaves the run paused (or finished, or failed).
        SimStepOutcome Step(uint64_t steps);
        // Steps until the end time, until `maxSteps` steps were taken (at most MaxStepsPerCall) or until
        // `maxSeconds` of wall-clock time have passed (0: no time bound), whichever comes first. The steps taken are
        // the same steps whatever ends the call: calling again continues the same trajectory.
        SimStepOutcome RunToEnd(uint64_t maxSteps, double maxSeconds);
        // What a frame does while RUNNING: takes the steps that `seconds` of frame time are worth at the real-time
        // factor (a fraction of a step is carried over to the next frame), at most MaxStepsPerAdvance. Does nothing
        // in any other state.
        SimStepOutcome Advance(double seconds);

        // The real-time factor of Advance: simulated seconds per second of frame time. Clamped to MinSimSpeed ...
        // MaxSimSpeed.
        void SetSpeed(double factor);
        double GetSpeed() const;

        // Infinite play mode: when true, stepping never stops at EndTime (GetTotalSteps() returns 0). Switching to
        // false mid-run past mEndSteps immediately finishes the run and invokes OnRunFinish. Does not reopen FINISHED.
        bool IsInfinite() const;
        void SetInfinite(bool infinite);

        // Toggleable recording: when false, frames and contact events are not appended to SimRecording (0 memory
        // growth). Toggling false -> true mid-run appends subsequent steps without erasing earlier segments.
        bool IsRecording() const;
        bool IsRecordingFull() const;
        void SetRecording(bool record);

        SimState GetState() const;
        // Why the run failed; empty otherwise.
        const std::string& GetError() const;
        // The simulated time, the steps taken and the steps of the whole run (0 without a run).
        double GetTime() const;
        uint64_t GetStepCount() const;
        uint64_t GetTotalSteps() const;

        // The run's copy of the scene with the bodies' transforms at the current state, or nullptr without a run.
        const Scene* GetScene();
        // The model of the run, or nullptr.
        const SimModel* GetModel() const;

        // --- for the hooks of the run (SimStartOptions::Hooks), which are called between a step and its record ---
        // The run's copy of the scene for a hook that changes it (transforms at the current state); nullptr
        // without a run. The entities of bodies, of what the model was built from and of colliders must stay.
        Scene* GetMutableScene();
        // The model, to change spring-dampers, driver expressions or parameters; call InvalidateFrame after a
        // change. Script forces are set through the two functions below.
        SimModel* GetMutableModel();
        // SimModel::SetScriptForce / ClearScriptForce on the run's model; the frame of the current state is
        // evaluated again when it is next needed, so the recorded frame shows the force. False without a run or
        // if the model refuses.
        bool SetScriptForce(uint32_t body, const Vec3& force, const Vec3& torque);
        void ClearScriptForce(uint32_t body);
        // SimModel::SetBlockForce on the run's model (the signal blocks' actuators), with the frame made stale as
        // above. False without a run or if the model refuses.
        bool SetBlockForce(uint32_t body, const Vec3& force, const Vec3& torque);
        // The frame of the current state is no longer what the model would give (a parameter was changed).
        void InvalidateFrame();
        // The frame of the current state (SimModel::WriteFrame; evaluated if it is not current), for a value that
        // is not part of the state: accelerations, forces, multipliers. `valid` is false if msim-core could not
        // evaluate the results (the values other than time and positions are then NaN). Empty without a run.
        // The model's part is evaluated; the block outputs at its end (GetBlockValues) are what the hooks wrote.
        std::span<const double> GetCurrentFrame(bool& valid);
        // The block outputs of the run (SimRunHooks::OnPrepare named them; GetRecording()->GetInfo().Blocks): the
        // last part of every frame - each block's Width values in element order -, written by the hook that evaluates
        // the blocks before the frame is recorded.
        // NaN at the start of a run until the first pass (BlockValuesWritten). Empty without blocks.
        const std::vector<SimBlockInfo>& GetBlocks() const;
        std::span<double> GetBlockValues();
        std::span<const double> GetBlockValues() const;
        // Called by the hook after a pass over the blocks: the values hold that pass's outputs. False from the
        // start of a run (Start, Reset) until the first call.
        void SetBlockValuesWritten();
        bool AreBlockValuesWritten() const;
        // Evaluations of the current state's frame (SimModel::WriteFrame) since the run began (Start, Reset): what a
        // recording, the hooks and GetCurrentFrame cost the run in msim-core's results evaluation.
        uint64_t GetFrameEvaluationCount() const;
        // Asked for by a hook: after the step in progress is recorded, a call that steps returns with the run
        // PAUSED (also when it was playing) / the run is FINISHED there, before its end time. Outside a hook
        // call they act at the next step.
        void RequestPause();
        void RequestFinish();
        // The collision world of the run at the current step, for its contacts and events (those of the last
        // step taken), queries and wireframes; nullptr without a run and for a run without colliders.
        const PhysicsWorld* GetPhysicsWorld() const;
        // The recording of the current run, or of the last one after Stop; nullptr before the first run.
        std::shared_ptr<SimRecording> GetRecording() const;
        // What checkModel and the build said about the model of the current or last run.
        const ModelReport& GetReport() const;

        private:
        // The collision world of a run and what the response needs; defined in simrunner.cpp.
        struct Physics;

        void BeginRecording();
        void FinishHooks();
        void EndHooks();
        bool FailFromHook(std::string& error);
        bool StepOnce();
        bool UpdateContacts();
        bool UpdateForces();
        void EvaluateFrame();
        void Record();
        void SyncScene();
        SimStepOutcome Finish(uint64_t steps, bool budgetReached) const;

        std::unique_ptr<Scene> mScene;  // the copy the run works on
        std::unique_ptr<SimModel> mModel;
        std::unique_ptr<Physics> mPhysics;  // nullptr: the run has no colliders
        std::unique_ptr<class ForceSystem> mForces;  // nullptr: the run has no active non-gravity Force elements
        std::vector<SimForceInfo> mRecordedForces;  // active non-gravity forces in frame order
        std::vector<Entity> mBodyEntities;  // entity of each body in mScene, by body index
        std::shared_ptr<SimRecording> mRecording;
        std::vector<double> mFrame;  // one frame of workspace: model part, force outputs, block outputs
        uint32_t mModelFrameSize = 0;  // doubles of the model's part of mFrame
        std::vector<SimBlockInfo> mBlocks;  // the block outputs of the run (OnPrepare), in frame order
        bool mBlockValuesWritten = false;  // a pass over the blocks has written mFrame's block part
        uint64_t mFrameEvaluations = 0;  // EvaluateFrame calls since the run began
        bool mFrameCurrent = false;  // mFrame is the frame of the current state
        bool mFrameValid = false;  // msim-core could evaluate it
        ModelReport mReport;
        SimStartOptions mOptions;
        SimState mState = SimState::IDLE;
        std::string mError;
        std::string mHookError;  // scratch error passed to hooks, reused so StepOnce allocates nothing
        uint64_t mEndSteps = 0;
        bool mInfinite = false;
        bool mRecordingEnabled = true;
        bool mRecordingFull = false;
        bool mContactLogReserved = false;
        double mSpeed = 1.0;
        double mAccumulator = 0.0;  // frame time not yet simulated, in simulated seconds
        bool mSceneDirty = false;  // the copy's transforms are behind the model's state
        std::vector<std::shared_ptr<SimRunHooks>> mHooks;  // in the order they are called; empty: nothing is called
        bool mHooksFinished = false;  // OnRunFinish has been called for the current run
        bool mPauseRequested = false;  // a hook asked for a pause after the step in progress
        bool mFinishRequested = false;  // a hook asked for the run to end with the step in progress
    };
}
