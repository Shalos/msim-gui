#pragma once

#include <string>
#include <vector>

#include "mse/scene/scene.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/recording.h"

namespace mse
{
    class SimRunner;

    // What a run calls out to while it is stepped: the place where scripts run (mse/script/scriptrun.h) and signal
    // blocks are evaluated (mse/analysis/blockrun.h); the runner knows only this interface, because those modules
    // are above the simulation in the layering. A run has a list of hooks, called in its order (the scripts first,
    // then the blocks); a run without hooks pays one check of an empty list per step and is bit for bit what it is
    // without this.
    //
    // Every function is called with the run at a state whose contacts are found (the collision world holds the
    // events of that step, the penalty response has set its forces) and whose frame is not yet recorded: what a
    // hook sets on the model - a script force, a spring-damper's parameters - is part of the frame recorded for
    // that step and acts from it to the next step. A function that returns false stops the run as FAILED with
    // `error` as the reason. A hook must not step, start, stop or reset the runner it is called from; it may ask
    // for a pause or an early end (SimRunner::RequestPause, RequestFinish).
    class SimRunHooks
    {
        public:
        virtual ~SimRunHooks() = default;

        // SimRunner::Start, once the model is built and before anything of the run exists (the run there was, if
        // any, still runs), with the run's copy of the scene, the model's description, the list of block outputs
        // and the start's report: a hook that writes values of its own into every frame - the block outputs -
        // appends them to the list (its values are then GetBlockValues()[first ...], `first` the list's size before
        // the call); a hook that cannot run with this scene and model adds an error to the report and returns
        // false, which refuses the start. The default adds nothing.
        virtual bool OnPrepare(const Scene&, const SimModelInfo&, std::vector<SimBlockInfo>&, ModelReport&)
        {
            return true;
        }
        // True for the hooks that run the scene's Script components; a run of a scene with scripts and no such
        // hook warns that its scripts do not run.
        virtual bool RunsScripts() const
        {
            return false;
        }
        // The run stands at its start state, step 0 (SimRunner::Start and Reset).
        virtual bool OnRunBegin(SimRunner& runner, std::string& error) = 0;
        // A step was taken (steps 1, 2, ...).
        virtual bool OnStep(SimRunner& runner, std::string& error) = 0;
        // SimRunner::Advance has taken a frame's steps (possibly none) of a run that is playing; `seconds` is the
        // frame time it was given. Not called by Step and RunToEnd: what the simulation computes must not depend
        // on it.
        virtual bool OnFrame(SimRunner& runner, double seconds, std::string& error) = 0;
        // The run reached a terminal state (FINISHED or FAILED). Called at most once per run, before OnRunEnd, so
        // external output sinks flush and close files as soon as the run finishes (before sim.stop).
        virtual void OnRunFinish(SimRunner& /*runner*/)
        {
        }
        // The run ends: Stop, Reset (before the run begins again), a new Start, the runner's destruction. The
        // model and the scene still exist.
        virtual void OnRunEnd(SimRunner& runner) = 0;
    };
}
