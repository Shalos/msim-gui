#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

#include "mse/analysis/blockrun.h"
#include "mse/analysis/outputformat.h"
#include "mse/core/input.h"
#include "mse/scene/scene.h"
#include "mse/script/scripthost.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/simhooks.h"
#include "mse/sim/simrunner.h"

// The Script components of a scene during a run: the hooks of the run (mse/sim/simhooks.h) that load the script
// files, give every entity with a Script its instance and call the callbacks. docs/lua-api.md, "The life of a
// script component", states the order of the calls; in short:
//   - the run begins (SimRunner::Start and Reset): a new Lua state; the classes are loaded and the instances
//     made in scene order; on_create of all; on_start of all; then the callbacks of the start state;
//   - the callbacks of a state (the start state and after every step): on_collision_begin / on_collision_end for
//     the step's contact events, on_fixed_update(dt) of every instance in scene order, the flush, and then the
//     forces the scripts added go to the model, where they act until the next state;
//   - a frame of a playing run (SimRunner::Advance): on_update(seconds) in scene order, then the flush;
//   - the flush is where creation and destruction happen: on_destroy of the instances whose entities
//     scene.destroy marked, the entities destroyed, instances for Script components that were added, with their
//     on_create and on_start;
//   - the run ends (Stop, Reset, a new Start, the runner's destruction): on_destroy of all in reverse scene
//     order, the state closed, and the run's copy of the scene put back to what it was before the scripts
//     changed it.
// An error of a script - at load or in a callback - stops the run as FAILED with formatScriptError's line; GetError
// keeps it in parts. An error in on_destroy at the end of the run is logged and the others are still called.
namespace mse
{
    // Most Script instances of a run; a scene with more fails when its run begins.
    inline constexpr uint32_t MaxScriptInstances = 4096;
    // Most rounds of one flush: scripts whose on_create or on_destroy create or destroy scripts again are served
    // this often, then the run fails.
    inline constexpr uint32_t MaxScriptFlushRounds = 16;

    struct ScriptRunOptions
    {
        // Where script files are read from (Script.asset is a path relative to it); nothing outside it is read.
        std::filesystem::path ProjectDirectory;
        // Read script files from this source instead (ScriptHostOptions::Files): the pack of an exported program.
        std::shared_ptr<const FileSource> Files;
        // WallSeconds is ignored: the callbacks of a run are bounded by instructions only.
        ScriptLimits Limits;
        // Seed of math.random and of the identifiers of scene.create: the same seed gives the same run.
        uint64_t Seed = 1;
        // The input of the frames (input.*); nullptr: nothing is down. Must outlive the run.
        const Input* Keys = nullptr;
        // RUN (the editor) or RUNTIME (the exported program).
        ScriptContext Context = ScriptContext::RUN;
        // Configuration for external signal output blocks (file_output, ...).
        BlockOutputOptions Outputs;
    };

    class ScriptRun : public SimRunHooks
    {
        public:
        static std::shared_ptr<ScriptRun> Create(const ScriptRunOptions& options);
        ~ScriptRun() override;
        ScriptRun(const ScriptRun&) = delete;
        ScriptRun& operator=(const ScriptRun&) = delete;

        bool OnRunBegin(SimRunner& runner, std::string& error) override;
        bool OnStep(SimRunner& runner, std::string& error) override;
        bool OnFrame(SimRunner& runner, double seconds, std::string& error) override;
        void OnRunEnd(SimRunner& runner) override;
        bool RunsScripts() const override;

        // The error that stopped the run (Kind NONE: none). Kept until the run begins again.
        const ScriptError& GetError() const;
        // Script instances alive now (0 outside a run).
        uint32_t GetInstanceCount() const;
        // Instructions, memory and calls of the run's Lua state; after the run has ended, those of its end.
        const ScriptStats& GetStats() const;
        // The Lua state of the run; nullptr outside a run. Between two steps a caller may run text in it
        // (ScriptHost::RunText) to look at the run as its scripts see it; forces cannot be added that way.
        ScriptHost* GetHost();

        private:
        struct Impl;
        explicit ScriptRun(const ScriptRunOptions& options);

        std::unique_ptr<Impl> mImpl;
    };

    // True if the scene has an enabled Script component that names a file.
    bool hasRunnableScript(const Scene& scene);

    // The one way to start a run with its scripts and blocks (the editor and the exported program): if the scene has
    // a runnable Script, a ScriptRun becomes the first of the run's hooks; if it has a Block, a BlockRun the last
    // (addBlockRun, mse/analysis/blockrun.h): the blocks are evaluated after the scripts in every step. A scene with
    // neither is started with the options as they are and pays nothing. Then SimRunner::Start. Returns what Start
    // returns.
    // A script that fails while the run begins (a file that does not load, an error in on_create or on_start)
    // does not refuse the start: the run exists, FAILED, with the error in runner.GetError() and run->GetError().
    // `run` receives the ScriptRun, or nullptr if there is none; `blockRun` receives the BlockRun, or nullptr if
    // the scene has no blocks.
    bool startScriptedRun(SimRunner& runner, const Scene& scene, SimStartOptions options, const ScriptRunOptions& scriptOptions, ModelReport& report, std::shared_ptr<ScriptRun>* run = nullptr, std::shared_ptr<BlockRun>* blockRun = nullptr);
}
