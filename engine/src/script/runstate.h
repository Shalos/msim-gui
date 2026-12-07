#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "mse/analysis/signals.h"
#include "mse/core/uuid.h"
#include "mse/scene/scene.h"
#include "mse/script/scriptrun.h"
#include "mse/sim/recording.h"
#include "mse/sim/simrunner.h"

#include "binding.h"

// What the API functions and the run of a scene's scripts (scriptrun.cpp) share, private to engine/src/script: the
// state of a run that the functions read and change, and the helpers every API file uses to reach the scene and
// the run of its environment. No header of Lua is needed here.
namespace mse
{
    struct ScriptHostImpl;

    // Most values an API function returns in one list (entities, names, contact events), as a command's lists.
    inline constexpr uint32_t MaxScriptListValues = 100000;
    // Most samples results.signal and results.times return in one array.
    inline constexpr uint32_t MaxScriptSeriesValues = 1000000;

    // The components a run's model and collision world were built from: fixed while the run lasts.
    bool isScriptModelComponent(std::string_view component);

    // One Script component of a run: the instance table of its entity.
    struct ScriptInstance
    {
        Uuid Entity;
        // Script.asset as the instance was created from it, and the file's name relative to the project
        std::string Asset;
        std::string Script;
        ScriptRef Table;
        // on_create / on_start were called
        bool Created = false;
        bool Started = false;
        // its entity waits for the flush to be destroyed: no further callback
        bool Marked = false;
    };

    // The force and moment the scripts have added to one body during the callbacks of the current state.
    struct ScriptWrench
    {
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
        bool Touched = false;
        // the model holds a script force of the state before
        bool Applied = false;
    };

    // The state of a run of scripts (owned by ScriptRun; ScriptHostImpl::Run points at it while the run lasts).
    struct ScriptRunState
    {
        // In scene order. Changed only between rounds of callbacks (the flush), never while one is iterated.
        std::vector<ScriptInstance> Instances;
        std::unordered_map<Uuid, uint32_t> InstanceOf;

        // Entities scene.destroy has marked, in the order they were marked (an entity before its descendants);
        // bounded by the entities of the scene.
        std::vector<Uuid> Marked;
        std::unordered_set<Uuid> MarkedSet;
        // A Script component was added, removed or changed, or the order of the entities changed: the flush
        // brings the instances in line.
        bool ScriptsChanged = false;

        // By body index of the model.
        std::vector<ScriptWrench> Wrenches;
        // the bodies with Touched or Applied set (at most one entry per body)
        std::vector<uint32_t> Active;
        // sim.add_force and sim.add_torque are accepted (a callback of a state is running)
        bool ForcesOpen = false;

        std::unordered_map<Uuid, uint32_t> BodyOf;

        // The run's copy of the scene as it was before a script first changed it; the run ends by putting it
        // back, so that a reset starts from the scene the run was started with. nullptr: nothing was changed.
        std::unique_ptr<Scene> Snapshot;
        // The generator of the identifiers of scene.create (splitmix64 from the run's seed): the same run
        // creates the same identifiers.
        uint64_t IdState = 0;
    };

    // What results.* and sim.signal keep between calls: the catalogue of a recording (its names are built once),
    // and the last series that had to be computed as a whole.
    struct ScriptResultsCache
    {
        std::shared_ptr<SimRecording> Recording;
        std::unique_ptr<SignalCatalogue> Catalogue;
        // samples of the recording when the catalogue was made (it keeps the energy it computed first)
        uint32_t CatalogueSamples = 0;
        std::string SeriesName;
        uint32_t SeriesSamples = 0;
        std::vector<double> Series;
    };

    // --- helpers of the API files; each returns false after call.Fail(...) ---

    // The scene of the environment to read; in a run its transforms are brought to the current state first.
    bool getScriptScene(ScriptCall& call, const Scene*& scene);
    // The scene to change: the run's copy. Fails in the editor context ("the document is changed through
    // editor.exec") and without a scene. The first call of a run takes the snapshot the run ends with.
    bool getScriptMutableScene(ScriptCall& call, Scene*& scene);
    // The entity of argument `index` in `scene`; fails if it does not exist or waits to be destroyed.
    bool getScriptEntity(ScriptCall& call, const Scene& scene, uint32_t index, Entity& entity);
    // True if the entity is alive for scripts: it exists and is not marked for destruction.
    bool isScriptEntityAlive(ScriptCall& call, const Scene& scene, const Uuid& id);
    // The run of the environment: its runner and model. Fails with "there is no run".
    bool getScriptRun(ScriptCall& call, SimRunner*& runner, const SimModel*& model);
    // The catalogue of a recording, from the host's cache. With `current`, a catalogue whose computed series
    // are those of the recording's samples now.
    const SignalCatalogue& getScriptCatalogue(ScriptHostImpl& host, const std::shared_ptr<SimRecording>& recording, bool current);
    ScriptResultsCache& getScriptResultsCache(ScriptHostImpl& host);
}
