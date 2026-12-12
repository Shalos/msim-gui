#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "mse/analysis/blockrun.h"
#include "mse/analysis/outputformat.h"
#include "mse/analysis/signals.h"
#include "mse/asset/assetregistry.h"
#include "mse/core/input.h"
#include "mse/core/pack.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/renderquality.h"
#include "mse/scene/scene.h"
#include "mse/script/scriptrun.h"
#include "mse/sim/recording.h"
#include "mse/sim/simrunner.h"

// The exported program's scene: a pack (mse/core/pack.h, docs/pack-format.md) played as a simulation run with its
// scripts and its collision world. Everything the scene reads - the model, assets, script files - comes out of the
// pack. Nothing here needs a graphics device.
namespace mse::runtime
{
    // Largest description of a pack (".msimpak/info.json") the program reads: 1 MiB; the export writes some
    // hundred bytes.
    inline constexpr uint64_t MaxPackInfoBytes = 1024ull * 1024;
    // The window sizes a pack may ask for (the export's bounds).
    inline constexpr uint32_t MinPackWindowSize = 16;
    inline constexpr uint32_t MaxPackWindowSize = 16384;
    // Most lines the player writes into the log about assets the pack does not hold.
    inline constexpr uint32_t MaxMissingAssetWarnings = 64;
    // Steps RunToEnd asks the runner for in one piece: between two pieces the time bound is looked at.
    inline constexpr uint64_t RunSliceSteps = 100000;

    // The pack's description: the entry ".msimpak/info.json".
    struct PackInfo
    {
        std::string Name;
        std::string Title;
        uint32_t Width = 1280;
        uint32_t Height = 720;
        bool Hud = true;
        // Optional v1 extensions (omitted from .msimpak/info.json when equal to legacy defaults).
        bool Visualization = true;
        bool Controls = false;
        bool Loop = false;
        bool StartPaused = false;
        double Speed = 1.0;
        bool AllowExternalOutputs = false;
        bool AllowCameraControl = true;
        bool Fullscreen = false;
        bool VSync = true;
        bool Infinite = false;
        bool Record = true;
        // "mechanism": how the program draws the model's mechanism (auto, off, shapes, wires, both; "on", written
        // before the shapes, is WIRES). A pack without the member (written before the member existed) is AUTO.
        MechanismMode Mechanism = MechanismMode::AUTO;
        // "quality": the graphics quality's preset (low, medium, high, ultra). A pack without the member (written
        // before it existed) is HIGH, what the program always drew.
        QualityPreset Quality = QualityPreset::HIGH;
        uint64_t Seed = 1;
        uint64_t ScriptInstructions = 10000000;
        double ScriptMemoryMb = 64.0;
        std::string ProgramVersion;
        std::string MsimCoreVersion;
        // The entry as it is in the pack.
        std::string Text;
    };

    // Reads and checks the description. False with `kind` and `error` (one line that names the pack, the entry
    // and, where one is wrong, the member): CORRUPT for an entry that is missing, damaged, larger than
    // MaxPackInfoBytes, not JSON, or has a member that is missing, of the wrong type or out of range; VERSION for
    // a description of a newer version than 1. The members "mechanism" and "quality" may be missing; every other must be
    // there.
    bool readPackInfo(const PackReader& pack, PackInfo& info, PackError& kind, std::string& error);

    struct PlayerOptions
    {
        // The run starts paused.
        bool Paused = false;
        // The real-time factor at start.
        double Speed = 1.0;
        // Automatically restart the run when it reaches end_time during Advance().
        bool Loop = false;
        // Run continuously past end_time without stopping.
        bool Infinite = false;
        // Record simulation frames and contact events (false: O(1) memory).
        bool Record = true;
        // Opt-in flag allowing external signal output blocks (file_output, ...) to write outside the pack.
        bool AllowExternalOutputs = false;
        // Optional base directory for relative file_output paths (empty: current working directory).
        std::filesystem::path OutputBaseDirectory;
        // Optional sandbox fence directory for file_output paths (empty: unrestricted).
        std::filesystem::path SandboxDirectory;
        // Optional script RNG seed override (false: use PackInfo::Seed).
        bool HasSeed = false;
        uint64_t Seed = 1;
    };

    class RuntimePlayer
    {
        public:
        // The player of a pack: its description read and checked, its scene loaded. nullptr with `kind` and
        // `error` (one line that names the pack and what is wrong) for a pack without a description or a scene,
        // or with one that is damaged. Assets the scene names that the pack does not hold get a warning each in
        // the log (at most MaxMissingAssetWarnings); they do not refuse the pack.
        static std::unique_ptr<RuntimePlayer> Create(std::shared_ptr<const PackReader> pack, const PlayerOptions& options, PackError& kind, std::string& error);
        ~RuntimePlayer();
        RuntimePlayer(const RuntimePlayer&) = delete;
        RuntimePlayer& operator=(const RuntimePlayer&) = delete;

        // Begins a run of the pack's scene at time 0 with its scripts (context RUNTIME; seed and limits from
        // the description; `keys` is the input the scripts see, nullptr: none - it must outlive the player) and
        // lets it play, unless the options say paused. False if the model cannot be simulated or a script failed
        // while the run began: the state is then FAILED and GetFailure says why.
        bool Start(const Input* keys = nullptr);
        // A new run from the pack's scene with the input of the last Start; a run that stood paused begins paused.
        bool Restart();
        // Ends the active run cleanly (flushing/closing external signal outputs).
        void Stop();
        // PAUSED <-> RUNNING; nothing in any other state.
        void TogglePause();
        void SetPaused(bool paused);
        void Play();
        void Pause();
        void SetLoop(bool loop);
        bool IsLoop() const;
        void SetInfinite(bool infinite);
        bool IsInfinite() const;
        void SetRecording(bool record);
        bool IsRecording() const;
        bool IsRecordingFull() const;
        // Non-destructive scrubbing over recorded samples (clones a display scene so the live run is untouched).
        bool SeekSample(uint64_t sample);
        bool IsScrubbing() const;
        uint64_t GetScrubSample() const;
        void ExitScrub();
        double GetDisplayTime() const;
        uint64_t GetDisplayStep() const;
        // The real-time factor of Advance (clamped to MinSimSpeed ... MaxSimSpeed); kept across Restart.
        void SetSpeed(double factor);
        double GetSpeed() const;
        // A frame: a playing run takes the steps `seconds` are worth (SimRunner::Advance).
        SimStepOutcome Advance(double seconds);
        // Takes `steps` steps and leaves the run paused (or finished, or failed).
        SimStepOutcome Step(uint64_t steps);
        // Steps to the end time, in pieces of RunSliceSteps, until the run is finished or failed, `maxSteps`
        // steps were taken or `maxSeconds` of wall-clock time have passed (0: no time bound).
        SimStepOutcome RunToEnd(uint64_t maxSteps, double maxSeconds);

        // The run's copy of the scene while there is a run, else the pack's scene.
        const Scene& GetScene();
        // The pack's scene as it was cooked - the document, which a run copies and never changes.
        const Scene& GetPackScene() const;
        // The runner's state; FAILED also when a start was refused.
        SimState GetState() const;
        // One line: why the run failed or could not start (a script's error with its file and line); empty
        // otherwise.
        const std::string& GetFailure() const;
        double GetTime() const;
        // The end time of the scene's settings.
        double GetEndTime() const;
        uint64_t GetStepCount() const;
        uint64_t GetTotalSteps() const;
        // The recording of the current or the last run; nullptr before the first.
        std::shared_ptr<SimRecording> GetRecording() const;
        const PackInfo& GetInfo() const;
        const PackReader& GetPack() const;
        // The scene's assets, read from the pack: what draws the scene takes them from here.
        AssetRegistry& GetAssets();
        // Runs begun since the player was made (Start and Restart).
        uint32_t GetRunCount() const;

        // O(1) runtime signal, parameter, body-pose, external-force, and external-output introspection (used by HUD & C SDK).
        uint32_t GetSignalCount() const;
        std::string_view GetSignalName(uint32_t index) const;
        bool FindSignal(std::string_view name, uint32_t& index) const;
        bool GetSignalValue(uint32_t index, double& value) const;
        bool GetSignalValue(std::string_view name, double& value) const;
        bool GetParameter(std::string_view name, double& value) const;
        bool SetParameter(std::string_view name, double value, std::string& error);
        bool GetBodyPose(std::string_view name, Vec3& pos, Quat& rot, Vec3& linVel, Vec3& angVel) const;
        bool SetBodyForce(std::string_view name, const Vec3& force);
        bool SetBodyTorque(std::string_view name, const Vec3& torque);
        void ClearBodyExternalForces();
        const std::vector<OutputStatus>& GetOutputStatuses() const;

        private:
        RuntimePlayer();
        bool Begin(bool paused);
        void RebuildIndices();

        std::shared_ptr<const PackReader> mPack;
        std::shared_ptr<const PackFileSource> mFiles;
        PackInfo mInfo;
        PlayerOptions mOptions;
        std::unique_ptr<Scene> mScene;
        std::unique_ptr<Scene> mScrubScene;
        bool mScrubbing = false;
        uint64_t mScrubSample = 0;
        bool mLoop = false;
        bool mInfinite = false;
        bool mRecord = true;
        // Declared before the runner: the run's hooks and collision world use them until the runner is gone.
        AssetRegistry mAssets;
        std::shared_ptr<ScriptRun> mScripts;
        std::shared_ptr<BlockRun> mBlockRun;
        mutable SimRunner mRunner;
        std::unique_ptr<SignalCatalogue> mCatalogue;
        std::unordered_map<std::string, uint32_t> mSignalIndex;
        std::unordered_map<std::string, uint32_t> mBodyIndex;
        const Input* mKeys = nullptr;
        // A start that was refused (the model cannot be simulated): there is no run to carry the failure.
        bool mRefused = false;
        std::string mFailure;
        uint32_t mRunCount = 0;
    };
}
