#include "simrunner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <glm/gtc/quaternion.hpp>

#include "mse/core/log.h"
#include "mse/sim/bindings.h"
#include "mse/sim/contactresponse.h"
#include "mse/sim/forcerun.h"
#include "mse/sim/stateops.h"

namespace mse
{
    // The collision world of a run. The vectors that a step writes are sized when the run starts.
    struct SimRunner::Physics
    {
        std::unique_ptr<PhysicsWorld> World;
        // Per moving body of the world: its index in the model.
        std::vector<uint32_t> ModelBodies;
        // Per collider: its body in the model and its response.
        std::vector<PenaltyCollider> Colliders;
        // A dynamic model in which at least two colliders respond: contact forces can arise.
        bool Responds = false;
        // A kinematic model: its velocities come with the results, which are evaluated before the contacts.
        bool Kinematic = false;
        // Per body of the model (only those of ModelBodies are used): origin, velocities, and the contact forces
        // of the step.
        std::vector<Vec3> Positions;
        std::vector<Vec3> Linear;
        std::vector<Vec3> Angular;
        std::vector<BodyWrench> Wrenches;
    };

    namespace
    {
        bool hasEnabledCollider(const Scene& scene)
        {
            for(const auto [entity, collider] : scene.GetRegistry().view<ColliderComponent>().each())
            {
                if(collider.Enabled)
                {
                    return true;
                }
            }
            return false;
        }

        bool hasEnabledScript(const Scene& scene)
        {
            for(const auto [entity, script] : scene.GetRegistry().view<ScriptComponent>().each())
            {
                if(script.Enabled && !script.Asset.empty())
                {
                    return true;
                }
            }
            return false;
        }

        // The steps of a run: floor(end time / step size), where a quotient that is a whole number up to rounding
        // (2.0 / 0.005 = 400.00000000000006 or 399.99999999999994) counts as that number.
        uint64_t countSteps(double endTime, double stepSize)
        {
            const double quotient = endTime / stepSize;
            if(!(quotient > 0.0))
            {
                return 0;
            }
            //beyond the limit the caller refuses the run; the comparison keeps the conversion below defined
            if(quotient > 2.0 * static_cast<double>(MaxRunSteps))
            {
                return 2 * MaxRunSteps;
            }
            return static_cast<uint64_t>(std::floor(quotient * (1.0 + 1e-12) + 1e-9));
        }

        void refuse(ModelReport& report, std::string message)
        {
            report.Valid = false;
            if(report.Issues.size() < MaxSceneIssues)
            {
                report.Issues.push_back({IssueSeverity::ERROR, Uuid(), "", "", std::move(message)});
            }
        }
    }

    std::string_view getSimStateName(SimState state)
    {
        switch(state)
        {
        case SimState::IDLE:
            return "idle";
        case SimState::PAUSED:
            return "paused";
        case SimState::RUNNING:
            return "running";
        case SimState::FINISHED:
            return "finished";
        default:
            return "failed";
        }
    }

    SimRunner::SimRunner() = default;

    SimRunner::~SimRunner()
    {
        EndHooks();
    }

    void SimRunner::FinishHooks()
    {
        if(mModel == nullptr || mHooksFinished)
        {
            return;
        }
        mHooksFinished = true;
        for(const std::shared_ptr<SimRunHooks>& hooks : mHooks)
        {
            hooks->OnRunFinish(*this);
        }
    }

    void SimRunner::EndHooks()
    {
        if(mModel == nullptr)
        {
            return;
        }
        mHooksFinished = true;
        for(const std::shared_ptr<SimRunHooks>& hooks : mHooks)
        {
            hooks->OnRunEnd(*this);
        }
    }

    bool SimRunner::FailFromHook(std::string& error)
    {
        mState = SimState::FAILED;
        mError = std::move(error);
        //the hooks are the run's scripts (mse/sim/simhooks.h): their failure is logged as theirs, where the console
        //and a filter by category look for script errors
        logError("script", "{}", mError);
        FinishHooks();
        return false;
    }

    bool SimRunner::Start(const Scene& scene, const SimStartOptions& options, ModelReport& report)
    {
        //everything is built beside the current run, which is replaced only when the new one stands
        std::unique_ptr<Scene> copy = scene.Clone();
        //the parameters' values in the bound fields and the active start state (mse/sim/stateops.h): the model reads plain values
        std::string startError;
        if(!prepareStartScene(*copy, options.StartStateOverride, nullptr, startError))
        {
            report = checkModel(*copy);
            refuse(report, std::move(startError));
            return false;
        }
        std::unique_ptr<SimModel> model = SimModel::Create(*copy, report);
        if(model == nullptr)
        {
            return false;
        }
        const bool scripted = std::any_of(options.Hooks.begin(), options.Hooks.end(), [](const std::shared_ptr<SimRunHooks>& hooks)
                                          {
                                              return hooks != nullptr && hooks->RunsScripts();
                                          });
        if(!scripted && hasEnabledScript(*copy) && report.Issues.size() < MaxSceneIssues)
        {
            report.Issues.push_back({IssueSeverity::WARNING, Uuid(), "Script", "", "the scene has Script components, but this run was started without a script host: no script runs"});
        }
        const SimModelInfo& info = model->GetInfo();
        //the collision world, if the scene has a collider: its errors refuse the start as the model's do
        std::unique_ptr<Physics> physics;
        if(options.Physics && hasEnabledCollider(*copy))
        {
            std::vector<SceneIssue> issues;
            std::unique_ptr<PhysicsWorld> world = PhysicsWorld::Create(*copy, options.Assets, options.Limits, issues);
            const auto addIssues = [&report](std::vector<SceneIssue>& list)
            {
                for(SceneIssue& issue : list)
                {
                    if(report.Issues.size() < MaxSceneIssues)
                    {
                        report.Issues.push_back(std::move(issue));
                    }
                }
                list.clear();
            };
            addIssues(issues);
            if(world == nullptr)
            {
                report.Valid = false;
                return false;
            }
            if(world->GetColliderCount() > 0)
            {
                physics = std::make_unique<Physics>();
                if(!mapPhysicsBodies(*world, info, physics->ModelBodies))
                {
                    refuse(report, "a collider moves with a body that the model does not have");
                    return false;
                }
                collectPenaltyColliders(*copy, *world, physics->ModelBodies, physics->Colliders);
                checkPenaltyResponse(*world, info, physics->Colliders, issues);
                addIssues(issues);
                uint32_t responding = 0;
                for(const PenaltyCollider& collider : physics->Colliders)
                {
                    responding += collider.Responds ? 1 : 0;
                }
                physics->Kinematic = info.Analysis != AnalysisType::DYNAMIC;
                physics->Responds = !physics->Kinematic && responding >= 2;
                physics->Positions.assign(info.Bodies.size(), Vec3(0.0));
                physics->Linear.assign(info.Bodies.size(), Vec3(0.0));
                physics->Angular.assign(info.Bodies.size(), Vec3(0.0));
                physics->Wrenches.assign(info.Bodies.size(), BodyWrench());
                physics->World = std::move(world);
            }
        }
        //force elements (non-gravity ForceComponent): prepared once, zero allocations per step
        std::unique_ptr<ForceSystem> forces = std::make_unique<ForceSystem>();
        std::vector<SimForceInfo> recordedForces;
        if(!forces->Prepare(*copy, info, report, recordedForces))
        {
            report.Valid = false;
            return false;
        }
        if(recordedForces.empty())
        {
            forces.reset();
        }
        SimModelInfo infoForPrepare = info;
        infoForPrepare.Forces = recordedForces;
        //what the hooks add to every frame (the block outputs), or their refusal
        std::vector<SimBlockInfo> blocks;
        for(const std::shared_ptr<SimRunHooks>& hooks : options.Hooks)
        {
            if(hooks != nullptr && !hooks->OnPrepare(*copy, infoForPrepare, blocks, report))
            {
                report.Valid = false;
                return false;
            }
        }
        const uint64_t rawSteps = countSteps(info.EndTime, info.StepSize);
        if(!options.Infinite && rawSteps > MaxRunSteps)
        {
            refuse(report, "the run would take more than " + std::to_string(MaxRunSteps) + " steps (end time / step size): raise the step size or lower the end time");
            return false;
        }
        const uint64_t endSteps = std::min(rawSteps, MaxRunSteps);
        SimStartOptions used = options;
        used.MemoryLimit = std::clamp(options.MemoryLimit, MinRecordingBytes, MaxRecordingBytes);
        used.RecordEvery = std::max<uint32_t>(options.RecordEvery, 1);
        used.ContactEventLimit = std::min(options.ContactEventLimit, MaxContactEventLimit);
        //the registry is used above and not kept
        used.Assets = nullptr;
        const uint32_t totalFrameDoubles = makeFrameLayout(infoForPrepare, getBlockValueCount(blocks)).Size;
        if(totalFrameDoubles > MaxFrameDoubles)
        {
            refuse(report, "a recorded frame would have " + std::to_string(totalFrameDoubles) + " values, above the limit of " + std::to_string(MaxFrameDoubles));
            return false;
        }
        const uint64_t frameBytes = static_cast<uint64_t>(totalFrameDoubles) * sizeof(double);
        const uint64_t capacity = used.MemoryLimit / frameBytes;
        if(capacity < 2)
        {
            refuse(report, "the recording's memory limit of " + std::to_string(used.MemoryLimit) + " bytes holds fewer than two steps of this model (" + std::to_string(frameBytes) + " bytes each): raise the limit");
            return false;
        }
        // In finite mode, raise RecordEvery so steps 0, n, 2n, ... up to endSteps fit inside MemoryLimit.
        // In infinite mode, preserve caller's RecordEvery (auto-pausing recording if memory fills up).
        if(!used.Infinite)
        {
            const uint64_t needed = endSteps / capacity + 1;
            if(needed > used.RecordEvery)
            {
                used.RecordEvery = static_cast<uint32_t>(needed);
                logWarn("sim", "the run of {} steps does not fit the recording's memory limit of {} bytes: one step in {} is recorded", endSteps, used.MemoryLimit, used.RecordEvery);
            }
        }

        //the run there was ends here, with its model and scene still in place for its hooks
        EndHooks();
        mScene = std::move(copy);
        mModel = std::move(model);
        mPhysics = std::move(physics);
        mForces = std::move(forces);
        mRecordedForces = std::move(recordedForces);
        mReport = report;
        mHooks.clear();
        for(std::shared_ptr<SimRunHooks>& hooks : used.Hooks)
        {
            if(hooks != nullptr)
            {
                mHooks.push_back(std::move(hooks));
            }
        }
        //kept in mHooks alone, so that Stop releases them
        used.Hooks.clear();
        mOptions = used;
        mEndSteps = endSteps;
        mInfinite = used.Infinite;
        mRecordingEnabled = used.Record;
        mRecordingFull = false;
        mContactLogReserved = false;
        mBodyEntities.clear();
        for(const SimBodyInfo& body : mModel->GetInfo().Bodies)
        {
            mBodyEntities.push_back(mScene->FindEntity(body.Id));
        }
        mModelFrameSize = mModel->GetLayout().Size;
        mBlocks = std::move(blocks);
        mFrame.assign(totalFrameDoubles, 0.0);
        BeginRecording();
        return true;
    }

    void SimRunner::BeginRecording()
    {
        if(mBlocks.empty() && mRecordedForces.empty())
        {
            mRecording = std::make_shared<SimRecording>(mModel->GetInfo(), mOptions.MemoryLimit, mOptions.RecordEvery);
        }
        else
        {
            SimModelInfo info = mModel->GetInfo();
            info.Forces = mRecordedForces;
            info.Blocks = mBlocks;
            mRecording = std::make_shared<SimRecording>(std::move(info), mOptions.MemoryLimit, mOptions.RecordEvery);
        }
        const SimFrameLayout& layout = mRecording->GetLayout();
        std::fill(mFrame.begin() + layout.Forces, mFrame.begin() + layout.Blocks, 0.0);
        //no block has an output before the first pass of this run
        std::fill(mFrame.begin() + layout.Blocks, mFrame.end(), std::numeric_limits<double>::quiet_NaN());
        mBlockValuesWritten = false;
        mFrameEvaluations = 0;
        mError.clear();
        mAccumulator = 0.0;
        mState = SimState::PAUSED;
        mSceneDirty = true;
        mFrameCurrent = false;
        mHooksFinished = false;
        mPauseRequested = false;
        mFinishRequested = false;
        mRecordingFull = false;
        mContactLogReserved = false;
        if(mPhysics != nullptr)
        {
            //the log of this recording: its colliders, and all of its storage now when recording is enabled so no step allocates for it
            const PhysicsWorld& world = *mPhysics->World;
            std::vector<ContactLogCollider> colliders;
            colliders.reserve(world.GetColliderCount());
            for(uint32_t index = 0; index < world.GetColliderCount(); ++index)
            {
                colliders.push_back({world.GetCollider(index).Entity, world.GetCollider(index).Name});
            }
            ContactLog log(mOptions.ContactEventLimit);
            log.SetColliders(std::move(colliders));
            if(mRecordingEnabled)
            {
                log.Reserve(log.GetCapacity());
                mContactLogReserved = true;
            }
            mRecording->GetContactLog() = std::move(log);
            //the start state is a step like any other: what touches now begins at time 0
            mPhysics->World->ResetContacts();
            if(mPhysics->Kinematic)
            {
                EvaluateFrame();
            }
            UpdateContacts();
        }
        if(mForces != nullptr && mState == SimState::PAUSED)
        {
            mForces->Reset(*mModel);
            UpdateForces();
        }
        for(uint32_t i = 0; i < mHooks.size() && mState == SimState::PAUSED; ++i)
        {
            mHookError.clear();
            if(!mHooks[i]->OnRunBegin(*this, mHookError))
            {
                FailFromHook(mHookError);
            }
        }
        if(mState == SimState::PAUSED && mRecordingEnabled)
        {
            Record();
        }
        if(mState == SimState::PAUSED && ((!mInfinite && mEndSteps == 0) || mFinishRequested))
        {
            mState = SimState::FINISHED;
            FinishHooks();
        }
        mFinishRequested = false;
        mPauseRequested = false;
    }

    void SimRunner::Stop()
    {
        EndHooks();
        mHooks.clear();
        mBlocks.clear();
        mForces.reset();
        mRecordedForces.clear();
        mModel.reset();
        mPhysics.reset();
        mScene.reset();
        mBodyEntities.clear();
        mFrameCurrent = false;
        mState = SimState::IDLE;
        mError.clear();
        mEndSteps = 0;
        mInfinite = false;
        mRecordingFull = false;
        mContactLogReserved = false;
        mAccumulator = 0.0;
        mSceneDirty = false;
    }

    bool SimRunner::Reset()
    {
        if(mModel == nullptr)
        {
            return false;
        }
        EndHooks();
        //Begin also takes the contact forces and the script forces off the bodies
        mModel->Begin();
        BeginRecording();
        return true;
    }

    bool SimRunner::Play()
    {
        if(mState != SimState::PAUSED && mState != SimState::RUNNING)
        {
            return false;
        }
        mState = SimState::RUNNING;
        return true;
    }

    bool SimRunner::Pause()
    {
        if(mState != SimState::PAUSED && mState != SimState::RUNNING)
        {
            return false;
        }
        mState = SimState::PAUSED;
        mAccumulator = 0.0;
        return true;
    }

    void SimRunner::EvaluateFrame()
    {
        //the model's part; the block outputs after it are the hooks'
        mFrameValid = mModel->WriteFrame(std::span<double>(mFrame).first(mModelFrameSize));
        mFrameCurrent = true;
        mFrameEvaluations++;
    }

    void SimRunner::Record()
    {
        if(!mFrameCurrent)
        {
            EvaluateFrame();
        }
        if(!mFrameValid)
        {
            //the state is recorded, the results of this step are NaN
            mRecording->CountInvalid();
            logWarn("sim", "{}", mModel->GetError());
        }
        if(!mRecording->Append(mFrame))
        {
            if(mInfinite)
            {
                mRecordingEnabled = false;
                mRecordingFull = true;
                logWarn("sim", "the recording is full ({} steps in {} bytes): recording paused while infinite simulation continues", mRecording->GetSampleCount(), mRecording->GetMemoryBytes());
            }
            else
            {
                mState = SimState::FAILED;
                mError = "the recording is full (" + std::to_string(mRecording->GetSampleCount()) + " steps in " + std::to_string(mRecording->GetMemoryBytes()) + " bytes): the run was stopped";
                logError("sim", "{}", mError);
                FinishHooks();
            }
        }
    }

    // The contacts of the state the model is at: poses and velocities to the world, the pairs that touch, the
    // step's BEGIN and END into the log, and the contact forces that act from here to the next step. Returns
    // false, with the run FAILED, if the world or the log cannot take it. Allocates nothing unless it fails.
    bool SimRunner::UpdateContacts()
    {
        Physics& physics = *mPhysics;
        PhysicsWorld& world = *physics.World;
        const auto fail = [this](std::string message)
        {
            mState = SimState::FAILED;
            mError = std::move(message);
            logError("sim", "{}", mError);
            FinishHooks();
            return false;
        };
        const uint64_t step = mModel->GetStepCount();
        for(uint32_t body = 0; body < physics.ModelBodies.size(); ++body)
        {
            const uint32_t index = physics.ModelBodies[body];
            physics.Positions[index] = mModel->GetBodyPosition(index);
            physics.Linear[index] = mModel->GetBodyLinearVelocity(index);
            physics.Angular[index] = mModel->GetBodyAngularVelocity(index);
            if(!world.SetBodyPose(body, physics.Positions[index], mModel->GetBodyRotation(index)) || !world.SetBodyVelocity(body, physics.Linear[index], physics.Angular[index]))
            {
                return fail("the pose or the velocity of the body '" + mModel->GetInfo().Bodies[index].Name + "' is not finite at step " + std::to_string(step) + ": the contacts cannot be found; the run was stopped");
            }
        }
        if(!world.Update(step, mModel->GetTime()))
        {
            return fail(world.GetError() + "; the run was stopped");
        }
        if(mRecordingEnabled)
        {
            ContactLog& log = mRecording->GetContactLog();
            for(const ContactEvent& event : world.GetEvents())
            {
                if(event.Phase != ContactPhase::PERSIST && !log.Append(event))
                {
                    if(mInfinite)
                    {
                        mRecordingEnabled = false;
                        mRecordingFull = true;
                        logWarn("sim", "the contact log is full ({} events) at step {}: recording paused while infinite simulation continues", log.GetEvents().size(), step);
                        break;
                    }
                    return fail("the contact log is full (" + std::to_string(log.GetEvents().size()) + " events) at step " + std::to_string(step) + ": the run was stopped; a run can be started with a higher limit of contact events, up to " + std::to_string(MaxContactEventLimit));
                }
            }
        }
        if(!physics.Responds)
        {
            return true;
        }
        for(const uint32_t index : physics.ModelBodies)
        {
            physics.Wrenches[index] = BodyWrench();
        }
        const double stepSize = mModel->GetInfo().StepSize;
        for(const Contact& contact : world.GetContacts())
        {
            addPenaltyForces(contact, physics.Colliders, physics.Positions, physics.Linear, physics.Angular, stepSize, physics.Wrenches);
        }
        //a body in a responding contact gets its force for the next step; one that has left its contacts is back at
        //its constant force. msim-core is not told anything about a body that never had a contact force
        for(const uint32_t index : physics.ModelBodies)
        {
            const BodyWrench& wrench = physics.Wrenches[index];
            if(!wrench.Touched)
            {
                mModel->ClearContactForce(index);
            }
            else if(!mModel->SetContactForce(index, wrench.Force, wrench.Torque))
            {
                return fail("the contact force on the body '" + mModel->GetInfo().Bodies[index].Name + "' is not finite at step " + std::to_string(step) + ": the run was stopped");
            }
        }
        return true;
    }

    bool SimRunner::UpdateForces()
    {
        mHookError.clear();
        if(!mForces->Evaluate(mModel->GetTime(), mModel->GetInfo().StepSize, *mModel, mFrame, mRecording->GetLayout(), mHookError))
        {
            mState = SimState::FAILED;
            mError = mHookError;
            logError("sim", "{}", mError);
            FinishHooks();
            return false;
        }
        mFrameCurrent = false;
        return true;
    }

    bool SimRunner::StepOnce()
    {
        if(!mModel->Step())
        {
            mState = SimState::FAILED;
            mError = mModel->GetError();
            logError("sim", "{}", mError);
            FinishHooks();
            return false;
        }
        mSceneDirty = true;
        mFrameCurrent = false;
        if(mPhysics != nullptr)
        {
            if(mPhysics->Kinematic)
            {
                EvaluateFrame();
            }
            if(!UpdateContacts())
            {
                return false;
            }
        }
        if(mForces != nullptr && !UpdateForces())
        {
            return false;
        }
        for(const std::shared_ptr<SimRunHooks>& hooks : mHooks)
        {
            mHookError.clear();
            if(!hooks->OnStep(*this, mHookError))
            {
                return FailFromHook(mHookError);
            }
        }
        if(mRecordingEnabled && mModel->GetStepCount() % mOptions.RecordEvery == 0)
        {
            Record();
            if(mState == SimState::FAILED)
            {
                return false;
            }
        }
        if((!mInfinite && mModel->GetStepCount() >= mEndSteps) || mFinishRequested)
        {
            mState = SimState::FINISHED;
            mFinishRequested = false;
            FinishHooks();
        }
        return true;
    }

    SimStepOutcome SimRunner::Finish(uint64_t steps, bool budgetReached) const
    {
        SimStepOutcome outcome;
        outcome.Steps = steps;
        outcome.Finished = mState == SimState::FINISHED;
        outcome.Failed = mState == SimState::FAILED;
        outcome.BudgetReached = budgetReached && !outcome.Finished && !outcome.Failed;
        return outcome;
    }

    SimStepOutcome SimRunner::Step(uint64_t steps)
    {
        if(mState != SimState::PAUSED && mState != SimState::RUNNING)
        {
            return Finish(0, false);
        }
        mState = SimState::PAUSED;
        mAccumulator = 0.0;
        const uint64_t limit = std::min(steps, MaxStepsPerCall);
        uint64_t taken = 0;
        mPauseRequested = false;
        while(taken < limit && mState == SimState::PAUSED && !mPauseRequested && StepOnce())
        {
            taken++;
        }
        mPauseRequested = false;
        return Finish(taken, taken == limit && limit < steps);
    }

    SimStepOutcome SimRunner::RunToEnd(uint64_t maxSteps, double maxSeconds)
    {
        if(mState != SimState::PAUSED && mState != SimState::RUNNING)
        {
            return Finish(0, false);
        }
        mState = SimState::PAUSED;
        mAccumulator = 0.0;
        const uint64_t limit = std::min(maxSteps, MaxStepsPerCall);
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        uint64_t taken = 0;
        bool budgetReached = false;
        mPauseRequested = false;
        while(mState == SimState::PAUSED && !mPauseRequested)
        {
            if(taken >= limit || (maxSeconds > 0.0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() >= maxSeconds))
            {
                budgetReached = true;
                break;
            }
            if(!StepOnce())
            {
                break;
            }
            taken++;
        }
        mPauseRequested = false;
        return Finish(taken, budgetReached);
    }

    SimStepOutcome SimRunner::Advance(double seconds)
    {
        if(mState != SimState::RUNNING || !(seconds > 0.0) || !std::isfinite(seconds))
        {
            return Finish(0, false);
        }
        const double stepSize = mModel->GetInfo().StepSize;
        mAccumulator += seconds * mSpeed;
        const double due = std::floor(mAccumulator / stepSize);
        const bool capped = due > static_cast<double>(MaxStepsPerAdvance);
        const uint32_t steps = capped ? MaxStepsPerAdvance : static_cast<uint32_t>(due);
        //what the cap leaves undone is dropped, not carried over
        mAccumulator = capped ? 0.0 : mAccumulator - static_cast<double>(steps) * stepSize;
        uint64_t taken = 0;
        mPauseRequested = false;
        while(taken < steps && mState == SimState::RUNNING && !mPauseRequested && StepOnce())
        {
            taken++;
        }
        for(uint32_t i = 0; i < mHooks.size() && mState == SimState::RUNNING; ++i)
        {
            mHookError.clear();
            if(!mHooks[i]->OnFrame(*this, seconds, mHookError))
            {
                FailFromHook(mHookError);
            }
        }
        if(mPauseRequested && mState == SimState::RUNNING)
        {
            mState = SimState::PAUSED;
            mAccumulator = 0.0;
        }
        mPauseRequested = false;
        return Finish(taken, capped);
    }

    void SimRunner::SetSpeed(double factor)
    {
        if(std::isfinite(factor))
        {
            mSpeed = std::clamp(factor, MinSimSpeed, MaxSimSpeed);
        }
    }

    double SimRunner::GetSpeed() const
    {
        return mSpeed;
    }

    bool SimRunner::IsInfinite() const
    {
        return mInfinite;
    }

    void SimRunner::SetInfinite(bool infinite)
    {
        mInfinite = infinite;
        if(!mInfinite && (mState == SimState::RUNNING || mState == SimState::PAUSED) && mModel != nullptr && mModel->GetStepCount() >= mEndSteps)
        {
            mState = SimState::FINISHED;
            mFinishRequested = false;
            mAccumulator = 0.0;
            FinishHooks();
        }
    }

    bool SimRunner::IsRecording() const
    {
        return mRecordingEnabled;
    }

    bool SimRunner::IsRecordingFull() const
    {
        return mRecordingFull;
    }

    void SimRunner::SetRecording(bool record)
    {
        mRecordingEnabled = record;
        mRecordingFull = false;
        if(mRecordingEnabled && mPhysics != nullptr && mRecording != nullptr && !mContactLogReserved)
        {
            ContactLog& log = mRecording->GetContactLog();
            log.Reserve(log.GetCapacity());
            mContactLogReserved = true;
        }
    }

    SimState SimRunner::GetState() const
    {
        return mState;
    }

    const std::string& SimRunner::GetError() const
    {
        return mError;
    }

    double SimRunner::GetTime() const
    {
        return mModel != nullptr ? mModel->GetTime() : 0.0;
    }

    uint64_t SimRunner::GetStepCount() const
    {
        return mModel != nullptr ? mModel->GetStepCount() : 0;
    }

    uint64_t SimRunner::GetTotalSteps() const
    {
        return mInfinite ? 0 : mEndSteps;
    }

    void SimRunner::SyncScene()
    {
        for(uint32_t body = 0; body < mBodyEntities.size(); ++body)
        {
            const Entity entity = mBodyEntities[body];
            if(!mScene->IsValid(entity))
            {
                continue;
            }
            TransformComponent& transform = *mScene->TryGet<TransformComponent>(entity);
            const Vec3 position = mModel->GetBodyPosition(body);
            const Quat rotation = mModel->GetBodyRotation(body);
            const Entity parent = mScene->GetParent(entity);
            if(parent == NullEntity)
            {
                transform.Position = position;
                transform.Rotation = rotation;
                continue;
            }
            //under a parent: the local transform that puts the body where the simulation has it. Parents come before
            //their children in the body order, so the parent's world matrix is already this state's
            const Mat4 parentWorld = mScene->GetWorldMatrix(parent);
            transform.Position = Vec3(glm::inverse(parentWorld) * Vec4(position, 1.0));
            glm::dmat3 axes(parentWorld);
            for(int32_t column = 0; column < 3; ++column)
            {
                const double length = glm::length(axes[column]);
                if(length > 0.0)
                {
                    axes[column] /= length;
                }
            }
            transform.Rotation = glm::normalize(glm::inverse(glm::quat_cast(axes)) * rotation);
        }
        mSceneDirty = false;
    }

    const Scene* SimRunner::GetScene()
    {
        if(mScene == nullptr)
        {
            return nullptr;
        }
        if(mSceneDirty && mModel != nullptr)
        {
            SyncScene();
        }
        return mScene.get();
    }

    const SimModel* SimRunner::GetModel() const
    {
        return mModel.get();
    }

    Scene* SimRunner::GetMutableScene()
    {
        if(mScene != nullptr && mSceneDirty && mModel != nullptr)
        {
            SyncScene();
        }
        return mScene.get();
    }

    SimModel* SimRunner::GetMutableModel()
    {
        return mModel.get();
    }

    bool SimRunner::SetScriptForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        if(mModel == nullptr || !mModel->SetScriptForce(body, force, torque))
        {
            return false;
        }
        mFrameCurrent = false;
        return true;
    }

    void SimRunner::ClearScriptForce(uint32_t body)
    {
        if(mModel != nullptr)
        {
            mModel->ClearScriptForce(body);
            mFrameCurrent = false;
        }
    }

    bool SimRunner::SetBlockForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        if(mModel == nullptr || !mModel->SetBlockForce(body, force, torque))
        {
            return false;
        }
        mFrameCurrent = false;
        return true;
    }

    void SimRunner::InvalidateFrame()
    {
        mFrameCurrent = false;
    }

    std::span<const double> SimRunner::GetCurrentFrame(bool& valid)
    {
        valid = false;
        if(mModel == nullptr)
        {
            return {};
        }
        if(!mFrameCurrent)
        {
            EvaluateFrame();
        }
        valid = mFrameValid;
        return mFrame;
    }

    const std::vector<SimBlockInfo>& SimRunner::GetBlocks() const
    {
        return mBlocks;
    }

    std::span<double> SimRunner::GetBlockValues()
    {
        return mModel != nullptr && mRecording != nullptr ? std::span<double>(mFrame).subspan(mRecording->GetLayout().Blocks) : std::span<double>();
    }

    std::span<const double> SimRunner::GetBlockValues() const
    {
        return mModel != nullptr && mRecording != nullptr ? std::span<const double>(mFrame).subspan(mRecording->GetLayout().Blocks) : std::span<const double>();
    }

    void SimRunner::SetBlockValuesWritten()
    {
        mBlockValuesWritten = true;
    }

    bool SimRunner::AreBlockValuesWritten() const
    {
        return mBlockValuesWritten;
    }

    uint64_t SimRunner::GetFrameEvaluationCount() const
    {
        return mFrameEvaluations;
    }

    void SimRunner::RequestPause()
    {
        mPauseRequested = true;
    }

    void SimRunner::RequestFinish()
    {
        mFinishRequested = true;
    }

    const PhysicsWorld* SimRunner::GetPhysicsWorld() const
    {
        return mPhysics != nullptr ? mPhysics->World.get() : nullptr;
    }

    std::shared_ptr<SimRecording> SimRunner::GetRecording() const
    {
        return mRecording;
    }

    const ModelReport& SimRunner::GetReport() const
    {
        return mReport;
    }
}
