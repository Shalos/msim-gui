#include "runstate.h"

#include "luastate.h"

namespace mse
{
    bool isScriptModelComponent(std::string_view component)
    {
        for(const char* name : {"Body", "Joint", "Driver", "SpringDamper", "PointOfInterest", "AttachmentPoint", "Bindings", "Block", "Collider"})
        {
            if(component == name)
            {
                return true;
            }
        }
        return false;
    }

    bool getScriptScene(ScriptCall& call, const Scene*& scene)
    {
        ScriptHostImpl& host = call.GetHost();
        const ScriptEnvironment& environment = host.Environment;
        scene = environment.ReadScene;
        if(host.Run != nullptr && environment.Runner != nullptr)
        {
            // the run's copy, with the bodies' transforms at the current state
            scene = environment.Runner->GetMutableScene();
        }
        if(scene == nullptr)
        {
            return call.Fail("{}: there is no scene", call.GetFunction().Name);
        }
        return true;
    }

    bool getScriptMutableScene(ScriptCall& call, Scene*& scene)
    {
        ScriptHostImpl& host = call.GetHost();
        const ScriptEnvironment& environment = host.Environment;
        if(host.Options.Context == ScriptContext::EDITOR)
        {
            return call.Fail("{}: the document is changed through editor.exec", call.GetFunction().Name);
        }
        scene = environment.MutableScene;
        if(host.Run != nullptr && environment.Runner != nullptr)
        {
            scene = environment.Runner->GetMutableScene();
        }
        if(scene == nullptr)
        {
            return call.Fail("{}: there is no scene to change", call.GetFunction().Name);
        }
        if(host.Run != nullptr && host.Run->Snapshot == nullptr)
        {
            host.Run->Snapshot = scene->Clone();
        }
        return true;
    }

    bool isScriptEntityAlive(ScriptCall& call, const Scene& scene, const Uuid& id)
    {
        const ScriptRunState* run = call.GetHost().Run;
        return !id.IsNil() && scene.FindEntity(id) != NullEntity && (run == nullptr || !run->MarkedSet.contains(id));
    }

    bool getScriptEntity(ScriptCall& call, const Scene& scene, uint32_t index, Entity& entity)
    {
        const Uuid id = call.GetEntity(index);
        entity = scene.FindEntity(id);
        if(entity == NullEntity || !isScriptEntityAlive(call, scene, id))
        {
            entity = NullEntity;
            return call.Fail("{}: the entity {} does not exist (it was destroyed, or it belongs to another scene)", call.GetFunction().Name, id.ToString());
        }
        return true;
    }

    bool getScriptRun(ScriptCall& call, SimRunner*& runner, const SimModel*& model)
    {
        runner = call.GetEnvironment().Runner;
        model = runner != nullptr ? runner->GetModel() : nullptr;
        if(model == nullptr)
        {
            return call.Fail("{}: there is no run", call.GetFunction().Name);
        }
        return true;
    }

    ScriptResultsCache& getScriptResultsCache(ScriptHostImpl& host)
    {
        if(host.ResultsCache == nullptr)
        {
            host.ResultsCache = std::make_shared<ScriptResultsCache>();
        }
        return *host.ResultsCache;
    }

    const SignalCatalogue& getScriptCatalogue(ScriptHostImpl& host, const std::shared_ptr<SimRecording>& recording, bool current)
    {
        ScriptResultsCache& cache = getScriptResultsCache(host);
        // The cache holds the recording, so its address names it for as long as the catalogue is kept. A catalogue
        // computes the energy of the samples it finds when an energy signal is first read and keeps it: for the
        // series of a recording that has grown since, a new one is made.
        if(cache.Catalogue == nullptr || cache.Recording != recording || (current && cache.CatalogueSamples != recording->GetSampleCount()))
        {
            cache.Recording = recording;
            cache.Catalogue = std::make_unique<SignalCatalogue>(recording);
            cache.CatalogueSamples = recording->GetSampleCount();
            cache.SeriesName.clear();
            cache.Series.clear();
        }
        return *cache.Catalogue;
    }
}
