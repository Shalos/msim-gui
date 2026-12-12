#include "scriptrun.h"

#include <algorithm>
#include <format>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "mse/analysis/blockrun.h"
#include "mse/script/blockscript.h"
#include "mse/core/log.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/reflection.h"

#include "hostinternal.h"
#include "luastate.h"
#include "runstate.h"

namespace mse
{
    namespace
    {
        // Script.fields as the JSON object an instance is created from.
        Json fieldsToJson(const PropertyList& fields)
        {
            Json object = Json::object();
            for(const Property& property : fields)
            {
                std::visit([&object, &property](const auto& value)
                           {
                               object[property.Name] = value;
                           },
                           property.Value);
            }
            return object;
        }

        // Makes the children of one parent (NullEntity: the roots) in `scene` those of the snapshot, in its
        // order; an entity the scene has lost is created again. Entities that the snapshot does not have are
        // gone by now.
        void restoreChildren(Scene& scene, const Scene& snapshot, Entity snapshotParent)
        {
            const std::vector<Entity> wanted = snapshotParent == NullEntity ? snapshot.GetRoots() : snapshot.GetChildren(snapshotParent);
            const Entity parent = snapshotParent == NullEntity ? NullEntity : scene.FindEntity(snapshot.GetId(snapshotParent));
            if(snapshotParent != NullEntity && parent == NullEntity)
            {
                return;
            }
            const std::vector<Entity> present = parent == NullEntity ? scene.GetRoots() : scene.GetChildren(parent);
            bool same = wanted.size() == present.size();
            for(uint64_t i = 0; same && i < wanted.size(); i++)
            {
                same = snapshot.GetId(wanted[i]) == scene.GetId(present[i]);
            }
            if(same)
            {
                return;
            }
            for(uint32_t i = 0; i < wanted.size(); i++)
            {
                const Uuid& id = snapshot.GetId(wanted[i]);
                const Entity entity = scene.FindEntity(id);
                if(entity == NullEntity)
                {
                    scene.CreateEntity(snapshot.GetName(wanted[i]), id, parent, i);
                }
                else
                {
                    // never a cycle: the parent stands where the snapshot has it, above this entity
                    scene.SetParent(entity, parent, i);
                }
            }
        }

        // Puts a run's copy of the scene back to the snapshot taken before the scripts first changed it: the
        // entities, their order and every component. The handles of entities that were never destroyed stay
        // valid (the runner holds those of the bodies, which scripts cannot destroy). The transforms of bodies
        // become those of the snapshot's moment; the runner writes them again when it next shows a state.
        void restoreScene(Scene& scene, const Scene& snapshot)
        {
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                // a descendant of an entity destroyed here is gone already
                if(scene.IsValid(entity) && snapshot.FindEntity(scene.GetId(entity)) == NullEntity)
                {
                    scene.DestroyEntity(entity);
                }
            }
            const std::vector<Entity> order = snapshot.GetEntitiesInOrder();
            restoreChildren(scene, snapshot, NullEntity);
            for(const Entity source : order)
            {
                restoreChildren(scene, snapshot, source);
            }
            for(const Entity source : order)
            {
                const Entity entity = scene.FindEntity(snapshot.GetId(source));
                if(entity == NullEntity)
                {
                    continue;
                }
                for(const ComponentInfo& info : getComponentTable())
                {
                    // the identifier is the entity; the hierarchy was restored above
                    if(info.Singleton || info.Key || std::string_view(info.Name) == "Hierarchy")
                    {
                        continue;
                    }
                    const void* from = snapshot.GetComponent(source, info);
                    if(from != nullptr)
                    {
                        info.Copy(from, scene.AddComponent(entity, info));
                    }
                    else if(!info.Required && scene.HasComponent(entity, info))
                    {
                        scene.RemoveComponent(entity, info);
                    }
                }
            }
        }

        struct LoadedClass
        {
            ScriptRef Table;
            std::string Script;
        };
    }

    struct ScriptRun::Impl
    {
        ScriptRunOptions Options;
        std::unique_ptr<ScriptHost> Host;
        ScriptRunState State;
        ScriptError Error;
        ScriptStats Stats;
        bool Failed = false;
        double StepSize = 0.0;
        // by Script.asset; at most one per instance
        std::unordered_map<std::string, LoadedClass> Classes;

        // Records the error of a script with what the run knows about it and gives its line. Returns false.
        bool Fail(ScriptError error, const Scene* scene, const Uuid& entity, std::string_view script, std::string_view function, std::string& text)
        {
            if(!script.empty())
            {
                error.Script = std::string(script);
            }
            if(error.Function.empty())
            {
                error.Function = std::string(function);
            }
            error.Entity = entity;
            const Entity found = scene != nullptr && !entity.IsNil() ? scene->FindEntity(entity) : NullEntity;
            error.EntityName = found != NullEntity ? scene->GetName(found) : std::string();
            Error = std::move(error);
            Failed = true;
            State.ForcesOpen = false;
            text = formatScriptError(Error);
            return false;
        }

        bool FailRun(ScriptErrorKind kind, std::string message, std::string& text)
        {
            ScriptError error;
            error.Kind = kind;
            error.Message = std::move(message);
            return Fail(std::move(error), nullptr, Uuid(), {}, {}, text);
        }

        // Calls a callback of an instance. `forces`: the callback may add forces.
        bool Call(const Scene& scene, ScriptInstance& instance, std::string_view name, std::span<const ScriptValue> arguments, bool forces, std::string& text)
        {
            State.ForcesOpen = forces;
            ScriptError error;
            const bool succeeded = callScriptMethod(*Host, instance.Table, name, arguments, error);
            State.ForcesOpen = false;
            if(!succeeded)
            {
                error.Function = std::string(name);
                // by value: Fail may be given the instance's own strings
                const Uuid entity = instance.Entity;
                const std::string script = instance.Script;
                return Fail(std::move(error), &scene, entity, script, name, text);
            }
            return true;
        }

        void RebuildIndex()
        {
            State.InstanceOf.clear();
            for(uint32_t i = 0; i < State.Instances.size(); i++)
            {
                State.InstanceOf[State.Instances[i].Entity] = i;
            }
        }

        // Makes the instance of an entity's Script. False after Fail.
        bool CreateInstance(const Scene& scene, const Uuid& entity, const ScriptComponent& component, ScriptInstance& instance, std::string& text)
        {
            ScriptError error;
            auto loaded = Classes.find(component.Asset);
            if(loaded == Classes.end())
            {
                LoadedClass entry;
                if(!loadScriptClass(*Host, std::filesystem::path(component.Asset), entry.Table, entry.Script, error))
                {
                    const std::string script = entry.Script.empty() ? component.Asset : entry.Script;
                    return Fail(std::move(error), &scene, entity, script, "chunk", text);
                }
                loaded = Classes.emplace(component.Asset, std::move(entry)).first;
            }
            instance.Entity = entity;
            instance.Asset = component.Asset;
            instance.Script = loaded->second.Script;
            if(!createScriptInstance(*Host, loaded->second.Table, entity, fieldsToJson(component.Fields), instance.Table, error))
            {
                return Fail(std::move(error), &scene, entity, instance.Script, "instance", text);
            }
            return true;
        }

        // Brings the instances in line with the scene's Script components, in scene order: an entity whose
        // enabled Script names a file gets an instance if it has none of that file; an instance whose component
        // is gone, disabled or names another file gets its on_destroy and is dropped. Then on_create of the
        // new ones in scene order, then their on_start. False after Fail.
        bool Reconcile(Scene& scene, bool forces, std::string& text)
        {
            State.ScriptsChanged = false;
            std::vector<ScriptInstance> old = std::move(State.Instances);
            std::vector<bool> kept(old.size(), false);
            std::vector<ScriptInstance> next;
            next.reserve(old.size());
            bool succeeded = true;
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                const ScriptComponent* component = scene.TryGet<ScriptComponent>(entity);
                const Uuid& id = scene.GetId(entity);
                if(component == nullptr || !component->Enabled || component->Asset.empty() || State.MarkedSet.contains(id))
                {
                    continue;
                }
                const auto found = State.InstanceOf.find(id);
                if(found != State.InstanceOf.end() && !kept[found->second] && old[found->second].Asset == component->Asset)
                {
                    kept[found->second] = true;
                    next.push_back(std::move(old[found->second]));
                    continue;
                }
                if(next.size() >= MaxScriptInstances)
                {
                    ScriptError error;
                    error.Kind = ScriptErrorKind::LOAD;
                    error.Message = std::format("the scene has more than {} script instances", MaxScriptInstances);
                    succeeded = Fail(std::move(error), &scene, id, component->Asset, "instance", text);
                    break;
                }
                ScriptInstance instance;
                if(!CreateInstance(scene, id, *component, instance, text))
                {
                    succeeded = false;
                    break;
                }
                next.push_back(std::move(instance));
            }
            // what is dropped: still called and released if the run goes on; after a failure it stays, so that
            // the end of the run finds every instance that was created
            std::vector<ScriptInstance> dropped;
            for(uint32_t i = 0; i < old.size(); i++)
            {
                if(!kept[i])
                {
                    (succeeded ? dropped : next).push_back(std::move(old[i]));
                }
            }
            State.Instances = std::move(next);
            RebuildIndex();
            if(!succeeded)
            {
                return false;
            }
            for(ScriptInstance& instance : dropped)
            {
                if(instance.Created && !Call(scene, instance, "on_destroy", {}, false, text))
                {
                    return false;
                }
                releaseScriptRef(*Host, instance.Table);
            }
            // The instances are not moved from here on: callbacks change flags only.
            for(ScriptInstance& instance : State.Instances)
            {
                if(!instance.Created && !instance.Marked)
                {
                    instance.Created = true;
                    if(!Call(scene, instance, "on_create", {}, false, text))
                    {
                        return false;
                    }
                }
            }
            for(ScriptInstance& instance : State.Instances)
            {
                if(instance.Created && !instance.Started && !instance.Marked)
                {
                    instance.Started = true;
                    if(!Call(scene, instance, "on_start", {}, forces, text))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        // The defined point for destruction and creation: after a round of callbacks, never inside one.
        bool Flush(Scene& scene, bool forces, std::string& text)
        {
            for(uint32_t round = 0; round < MaxScriptFlushRounds; round++)
            {
                if(State.Marked.empty() && !State.ScriptsChanged)
                {
                    return true;
                }
                if(!State.Marked.empty())
                {
                    // what is marked now; an on_destroy may mark more, which the next round serves
                    const uint64_t marked = State.Marked.size();
                    std::vector<uint32_t> leaving;
                    for(uint32_t i = 0; i < State.Instances.size(); i++)
                    {
                        if(State.Instances[i].Marked)
                        {
                            leaving.push_back(i);
                        }
                    }
                    for(const uint32_t index : leaving)
                    {
                        ScriptInstance& instance = State.Instances[index];
                        if(instance.Created && !Call(scene, instance, "on_destroy", {}, false, text))
                        {
                            return false;
                        }
                    }
                    for(uint64_t i = 0; i < marked; i++)
                    {
                        const Entity entity = scene.FindEntity(State.Marked[i]);
                        if(entity != NullEntity)
                        {
                            scene.DestroyEntity(entity);
                        }
                        State.MarkedSet.erase(State.Marked[i]);
                    }
                    State.Marked.erase(State.Marked.begin(), State.Marked.begin() + static_cast<int64_t>(marked));
                    // from the back, so that the indices before stay right
                    for(uint64_t i = leaving.size(); i > 0; i--)
                    {
                        releaseScriptRef(*Host, State.Instances[leaving[i - 1]].Table);
                        State.Instances.erase(State.Instances.begin() + leaving[i - 1]);
                    }
                    RebuildIndex();
                }
                if(State.ScriptsChanged && !Reconcile(scene, forces, text))
                {
                    return false;
                }
            }
            if(State.Marked.empty() && !State.ScriptsChanged)
            {
                return true;
            }
            return FailRun(ScriptErrorKind::RUNTIME, std::format("the scripts keep creating and destroying scripts: the flush did not settle in {} rounds", MaxScriptFlushRounds), text);
        }

        // The collision callbacks of the step's contact events, in the world's order: for each BEGIN and END
        // the script of collider A's entity, then of A's body entity if that is another entity, then the same
        // for B.
        bool RunCollisions(SimRunner& runner, const Scene& scene, std::string& text)
        {
            const PhysicsWorld* world = runner.GetPhysicsWorld();
            if(world == nullptr || State.Instances.empty())
            {
                return true;
            }
            for(const ContactEvent& event : world->GetEvents())
            {
                if(event.Phase == ContactPhase::PERSIST)
                {
                    continue;
                }
                const std::string_view name = event.Phase == ContactPhase::BEGIN ? "on_collision_begin" : "on_collision_end";
                for(uint32_t side = 0; side < 2; side++)
                {
                    const ColliderInfo& own = world->GetCollider(side == 0 ? event.ColliderA : event.ColliderB);
                    const ColliderInfo& other = world->GetCollider(side == 0 ? event.ColliderB : event.ColliderA);
                    const Uuid targets[2] = {own.Entity, own.BodyEntity != own.Entity ? own.BodyEntity : Uuid()};
                    for(const Uuid& target : targets)
                    {
                        const auto found = target.IsNil() ? State.InstanceOf.end() : State.InstanceOf.find(target);
                        if(found == State.InstanceOf.end())
                        {
                            continue;
                        }
                        ScriptInstance& instance = State.Instances[found->second];
                        if(instance.Marked || !instance.Started)
                        {
                            continue;
                        }
                        // the normal points from this side to the other
                        const ScriptRecordField contact[] = {
                            scriptRecordVec3("position", event.Position),
                            scriptRecordVec3("normal", side == 0 ? event.Normal : -event.Normal),
                            scriptRecordNumber("depth", event.Depth),
                            scriptRecordNumber("max_depth", event.MaxDepth),
                            scriptRecordNumber("approach_speed", event.ApproachSpeed),
                            scriptRecordNumber("time", event.Time),
                            scriptRecordInteger("step", static_cast<int64_t>(event.Step)),
                        };
                        const ScriptValue arguments[] = {scriptEntity(other.Entity), scriptRecord(contact)};
                        if(!Call(scene, instance, name, arguments, true, text))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;
        }

        // The callbacks of a state. `first`: the start state, whose accumulators on_start may have filled.
        bool RunState(SimRunner& runner, bool first, std::string& text)
        {
            Scene* scene = runner.GetMutableScene();
            if(scene == nullptr)
            {
                return FailRun(ScriptErrorKind::RUNTIME, "the run has no scene", text);
            }
            if(!first)
            {
                for(const uint32_t body : State.Active)
                {
                    ScriptWrench& wrench = State.Wrenches[body];
                    wrench.Force = Vec3(0.0);
                    wrench.Torque = Vec3(0.0);
                    wrench.Touched = false;
                }
            }
            if(!RunCollisions(runner, *scene, text))
            {
                return false;
            }
            const ScriptValue step[] = {scriptNumber(StepSize)};
            for(ScriptInstance& instance : State.Instances)
            {
                if(!instance.Marked && instance.Started && !Call(*scene, instance, "on_fixed_update", step, true, text))
                {
                    return false;
                }
            }
            if(!Flush(*scene, true, text))
            {
                return false;
            }
            // The forces of this state go to the model, where they act until the next state; a body that had one
            // and got none now is cleared. A run whose scripts add no force never touches the model.
            uint64_t kept = 0;
            for(const uint32_t body : State.Active)
            {
                ScriptWrench& wrench = State.Wrenches[body];
                if(wrench.Touched)
                {
                    if(!runner.SetScriptForce(body, wrench.Force, wrench.Torque))
                    {
                        return FailRun(ScriptErrorKind::RUNTIME, std::format("the model refused the script force on body {} (a force that is not finite?)", body), text);
                    }
                    wrench.Applied = true;
                    State.Active[kept++] = body;
                }
                else if(wrench.Applied)
                {
                    runner.ClearScriptForce(body);
                    wrench.Applied = false;
                }
            }
            State.Active.resize(kept);
            return true;
        }
    };

    ScriptRun::ScriptRun(const ScriptRunOptions& options)
        : mImpl(std::make_unique<Impl>())
    {
        mImpl->Options = options;
        mImpl->Options.Limits.WallSeconds = 0.0;
        if(mImpl->Options.Context == ScriptContext::EDITOR)
        {
            mImpl->Options.Context = ScriptContext::RUN;
        }
    }

    ScriptRun::~ScriptRun() = default;

    std::shared_ptr<ScriptRun> ScriptRun::Create(const ScriptRunOptions& options)
    {
        return std::shared_ptr<ScriptRun>(new ScriptRun(options));
    }

    bool ScriptRun::OnRunBegin(SimRunner& runner, std::string& error)
    {
        Impl& impl = *mImpl;
        impl.Failed = false;
        impl.Error = ScriptError();
        impl.State = ScriptRunState();
        impl.Classes.clear();
        Scene* scene = runner.GetMutableScene();
        const SimModel* model = runner.GetModel();
        if(scene == nullptr || model == nullptr)
        {
            return impl.FailRun(ScriptErrorKind::RUNTIME, "the run has no scene", error);
        }
        ScriptHostOptions hostOptions;
        hostOptions.Context = impl.Options.Context;
        hostOptions.Limits = impl.Options.Limits;
        hostOptions.ProjectDirectory = impl.Options.ProjectDirectory;
        hostOptions.Files = impl.Options.Files;
        hostOptions.Seed = impl.Options.Seed;
        impl.Host = ScriptHost::Create(hostOptions);
        if(impl.Host == nullptr)
        {
            return impl.FailRun(ScriptErrorKind::MEMORY, "the script state of the run cannot be created", error);
        }
        ScriptEnvironment environment;
        environment.Context = impl.Options.Context;
        environment.MutableScene = scene;
        environment.ReadScene = scene;
        environment.Runner = &runner;
        environment.Results = runner.GetRecording();
        environment.Keys = impl.Options.Keys;
        impl.Host->SetEnvironment(environment);
        impl.Host->GetImpl().Run = &impl.State;

        const SimModelInfo& info = model->GetInfo();
        impl.StepSize = info.StepSize;
        impl.State.IdState = impl.Options.Seed;
        impl.State.Wrenches.assign(info.Bodies.size(), ScriptWrench());
        impl.State.Active.reserve(info.Bodies.size());
        for(uint32_t body = 0; body < info.Bodies.size(); body++)
        {
            impl.State.BodyOf[info.Bodies[body].Id] = body;
        }
        return impl.Reconcile(*scene, true, error) && impl.RunState(runner, true, error);
    }

    bool ScriptRun::OnStep(SimRunner& runner, std::string& error)
    {
        Impl& impl = *mImpl;
        if(impl.Failed || impl.Host == nullptr)
        {
            error = impl.Failed ? formatScriptError(impl.Error) : std::string("the run of the scripts has not begun");
            return false;
        }
        return impl.RunState(runner, false, error);
    }

    bool ScriptRun::OnFrame(SimRunner& runner, double seconds, std::string& error)
    {
        Impl& impl = *mImpl;
        Scene* scene = runner.GetMutableScene();
        if(impl.Failed || impl.Host == nullptr || scene == nullptr)
        {
            error = impl.Failed ? formatScriptError(impl.Error) : std::string("the run of the scripts has not begun");
            return false;
        }
        const ScriptValue frame[] = {scriptNumber(seconds)};
        for(ScriptInstance& instance : impl.State.Instances)
        {
            if(!instance.Marked && instance.Started && !impl.Call(*scene, instance, "on_update", frame, false, error))
            {
                return false;
            }
        }
        return impl.Flush(*scene, false, error);
    }

    bool ScriptRun::RunsScripts() const
    {
        return true;
    }

    void ScriptRun::OnRunEnd(SimRunner& runner)
    {
        Impl& impl = *mImpl;
        if(impl.Host == nullptr)
        {
            return;
        }
        Scene* scene = runner.GetMutableScene();
        impl.State.ForcesOpen = false;
        // children before parents; an error is logged and the others are still called
        for(uint64_t i = impl.State.Instances.size(); i > 0; i--)
        {
            ScriptInstance& instance = impl.State.Instances[i - 1];
            if(!instance.Created)
            {
                continue;
            }
            ScriptError error;
            if(!callScriptMethod(*impl.Host, instance.Table, "on_destroy", {}, error))
            {
                error.Script = instance.Script;
                error.Function = "on_destroy";
                error.Entity = instance.Entity;
                const Entity entity = scene != nullptr ? scene->FindEntity(instance.Entity) : NullEntity;
                error.EntityName = entity != NullEntity ? scene->GetName(entity) : std::string();
                logError("script", "{} (at the end of the run; the other scripts are still ended)", formatScriptError(error));
            }
        }
        if(scene != nullptr && impl.State.Snapshot != nullptr)
        {
            restoreScene(*scene, *impl.State.Snapshot);
        }
        impl.Stats = impl.Host->GetStats();
        impl.Host->GetImpl().Run = nullptr;
        impl.Host.reset();
        impl.State = ScriptRunState();
        impl.Classes.clear();
    }

    const ScriptError& ScriptRun::GetError() const
    {
        return mImpl->Error;
    }

    uint32_t ScriptRun::GetInstanceCount() const
    {
        return static_cast<uint32_t>(mImpl->State.Instances.size());
    }

    const ScriptStats& ScriptRun::GetStats() const
    {
        return mImpl->Host != nullptr ? mImpl->Host->GetStats() : mImpl->Stats;
    }

    ScriptHost* ScriptRun::GetHost()
    {
        return mImpl->Host.get();
    }

    bool hasRunnableScript(const Scene& scene)
    {
        for(const auto [entity, script] : scene.GetRegistry().view<const ScriptComponent>().each())
        {
            if(script.Enabled && !script.Asset.empty())
            {
                return true;
            }
        }
        return false;
    }

    bool startScriptedRun(SimRunner& runner, const Scene& scene, SimStartOptions options, const ScriptRunOptions& scriptOptions, ModelReport& report, std::shared_ptr<ScriptRun>* run, std::shared_ptr<BlockRun>* blockRun)
    {
        std::shared_ptr<ScriptRun> scripts;
        if(hasRunnableScript(scene))
        {
            scripts = ScriptRun::Create(scriptOptions);
            //the scripts first: the blocks read what they set, and they read the blocks' outputs of the step before
            options.Hooks.insert(options.Hooks.begin(), scripts);
        }
        std::shared_ptr<BlockScriptEvaluator> blockScripts;
        if(hasScriptBlock(scene))
        {
            blockScripts = std::make_shared<LuaBlockScriptEvaluator>(scriptOptions);
        }
        BlockOutputOptions outputOptions = scriptOptions.Outputs;
        if(outputOptions.BaseDirectory.empty() && !scriptOptions.ProjectDirectory.empty())
        {
            outputOptions.BaseDirectory = scriptOptions.ProjectDirectory;
        }
        std::shared_ptr<BlockRun> blocks = addBlockRun(scene, options, std::move(blockScripts), std::move(outputOptions));
        const bool started = runner.Start(scene, options, report);
        if(run != nullptr)
        {
            *run = started ? scripts : nullptr;
        }
        if(blockRun != nullptr)
        {
            *blockRun = started ? blocks : nullptr;
        }
        return started;
    }
}
