#include <cmath>
#include <span>
#include <string>
#include <utility>

#include "mse/sim/bindings.h"
#include "mse/sim/modelbuild.h"
#include "mse/sim/simrunner.h"

#include "binding.h"
#include "luastate.h"
#include "runstate.h"

// The sim group of the script API: the run a script belongs to (in the editor context: the session's run) - its
// time, the state of its bodies, and what a script may change of it while it runs: forces on bodies, the
// parameters of spring-dampers, the expressions of drivers and their parameters.
//
// Script forces: all scripts add to one force and one moment per body during the callbacks of a state; the run
// (scriptrun.cpp) hands the sums to the model after them, where they act until the next state. Nothing here
// touches the model's force directly.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        constexpr uint8_t InRuns = ScriptInRun | ScriptInRuntime;

        const char* nameOf(ScriptCall& call)
        {
            return call.GetFunction().Name;
        }

        // The body of the model that the entity argument `index` is. False after Fail.
        bool findBody(ScriptCall& call, const SimModel& model, uint32_t index, uint32_t& body)
        {
            const Uuid id = call.GetEntity(index);
            const ScriptRunState* run = call.GetHost().Run;
            if(run != nullptr)
            {
                const auto found = run->BodyOf.find(id);
                if(found != run->BodyOf.end())
                {
                    body = found->second;
                    return true;
                }
            }
            else
            {
                // the editor context: the session's run may be another at every call, so nothing is kept
                const std::vector<SimBodyInfo>& bodies = model.GetInfo().Bodies;
                chargeScriptInstructions(call.GetHost(), bodies.size());
                for(uint32_t i = 0; i < bodies.size(); i++)
                {
                    if(bodies[i].Id == id)
                    {
                        body = i;
                        return true;
                    }
                }
            }
            return call.Fail("{}: the entity {} is no body of the run's model", nameOf(call), id.ToString());
        }

        bool findBodyOfRun(ScriptCall& call, SimRunner*& runner, const SimModel*& model, uint32_t& body)
        {
            return getScriptRun(call, runner, model) && findBody(call, *model, 0, body);
        }

        bool runSimTime(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            call.ReturnNumber(runner->GetTime());
            return true;
        }

        bool runSimStep(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            call.ReturnInteger(static_cast<int64_t>(runner->GetStepCount()));
            return true;
        }

        bool runSimDt(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            call.ReturnNumber(model->GetInfo().StepSize);
            return true;
        }

        bool runSimTotalSteps(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            call.ReturnInteger(static_cast<int64_t>(runner->GetTotalSteps()));
            return true;
        }

        bool runSimState(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            call.ReturnString(getSimStateName(runner->GetState()));
            return true;
        }

        bool runSimPause(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            runner->RequestPause();
            return true;
        }

        bool runSimFinish(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            runner->RequestFinish();
            return true;
        }

        bool runSimPosition(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            call.ReturnVec3(model->GetBodyPosition(body));
            return true;
        }

        bool runSimRotation(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            call.ReturnQuat(model->GetBodyRotation(body));
            return true;
        }

        bool runSimAngle(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            const SimModelInfo& info = model->GetInfo();
            const std::span<const double> positions = model->GetPositions();
            const uint64_t index = static_cast<uint64_t>(body) * 3 + 2;
            if(info.Dimension != ModelDimension::PLANAR || index >= positions.size())
            {
                return call.Fail("sim.angle: only a body of a planar model has an angle; use sim.rotation");
            }
            call.ReturnNumber(positions[index]);
            return true;
        }

        // A kinematic model's velocities are analysed with the frame: it is evaluated before they are read.
        void prepareVelocities(SimRunner& runner, const SimModel& model)
        {
            if(model.GetInfo().Analysis != AnalysisType::DYNAMIC)
            {
                bool valid = false;
                runner.GetCurrentFrame(valid);
            }
        }

        bool runSimVelocity(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            prepareVelocities(*runner, *model);
            call.ReturnVec3(model->GetBodyLinearVelocity(body));
            return true;
        }

        bool runSimAngularVelocity(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            prepareVelocities(*runner, *model);
            call.ReturnVec3(model->GetBodyAngularVelocity(body));
            return true;
        }

        // `count` values of the current frame from `first`; empty (after Fail) if the frame does not have them.
        std::span<const double> frameValues(ScriptCall& call, SimRunner& runner, uint32_t first, uint32_t count)
        {
            bool valid = false;
            const std::span<const double> frame = runner.GetCurrentFrame(valid);
            if(static_cast<uint64_t>(first) + count > frame.size())
            {
                call.Fail("{}: the run has no frame of the current state", nameOf(call));
                return {};
            }
            return frame.subspan(first, count);
        }

        bool runSimAcceleration(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            const SimFrameLayout& layout = model->GetLayout();
            const std::span<const double> values = frameValues(call, *runner, layout.Acceleration + body * layout.Velocities, layout.Velocities);
            if(values.empty())
            {
                return false;
            }
            call.ReturnVec3(layout.Velocities == 3 ? Vec3(values[0], values[1], 0.0) : Vec3(values[0], values[1], values[2]));
            return true;
        }

        bool runSimAngularAcceleration(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            const SimFrameLayout& layout = model->GetLayout();
            const std::span<const double> values = frameValues(call, *runner, layout.Acceleration + body * layout.Velocities, layout.Velocities);
            if(values.empty())
            {
                return false;
            }
            call.ReturnVec3(layout.Velocities == 3 ? Vec3(0.0, 0.0, values[2]) : Vec3(values[3], values[4], values[5]));
            return true;
        }

        // The coordinates of a body in the current frame: 0 positions, 1 velocities, 2 accelerations.
        bool returnCoordinates(ScriptCall& call, uint32_t kind)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            const SimFrameLayout& layout = model->GetLayout();
            const uint32_t count = kind == 0 ? layout.Positions : layout.Velocities;
            const uint32_t first = (kind == 0 ? layout.Position : (kind == 1 ? layout.Velocity : layout.Acceleration)) + body * count;
            const std::span<const double> values = frameValues(call, *runner, first, count);
            if(values.empty())
            {
                return false;
            }
            call.ReturnNumberArray().assign(values.begin(), values.end());
            return true;
        }

        bool runSimQ(ScriptCall& call)
        {
            return returnCoordinates(call, 0);
        }

        bool runSimQd(ScriptCall& call)
        {
            return returnCoordinates(call, 1);
        }

        bool runSimQdd(ScriptCall& call)
        {
            return returnCoordinates(call, 2);
        }

        bool isFinite(const Vec3& value)
        {
            return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
        }

        // Adds to the wrench the scripts collect for a body during the callbacks of a state.
        bool addWrench(ScriptCall& call, const Vec3& force, bool isTorque)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t body = 0;
            if(!findBodyOfRun(call, runner, model, body))
            {
                return false;
            }
            ScriptRunState* run = call.GetHost().Run;
            if(run == nullptr || !run->ForcesOpen)
            {
                return call.Fail("{}: a force is added in on_start, on_fixed_update and the collision callbacks only: it acts from the state at which it is added to the next and must be added again at every state", nameOf(call));
            }
            if(model->GetInfo().Analysis != AnalysisType::DYNAMIC)
            {
                return call.Fail("{}: the motion of a kinematic model is prescribed: it takes no force", nameOf(call));
            }
            if(body == 0 || body >= run->Wrenches.size() || model->GetInfo().Bodies[body].Ground)
            {
                return call.Fail("{}: the ground takes no force", nameOf(call));
            }
            Vec3 torque(0.0);
            Vec3 linear(0.0);
            if(isTorque)
            {
                torque = force;
            }
            else
            {
                linear = force;
                if(!call.IsNil(2))
                {
                    torque = glm::cross(call.GetVec3(2) - model->GetBodyPosition(body), force);
                }
            }
            if(!isFinite(linear) || !isFinite(torque))
            {
                return call.Fail("{}: the {} is not finite", nameOf(call), isTorque ? "torque" : "force or its point");
            }
            ScriptWrench& wrench = run->Wrenches[body];
            if(!wrench.Touched && !wrench.Applied)
            {
                run->Active.push_back(body);
            }
            wrench.Touched = true;
            wrench.Force += linear;
            wrench.Torque += torque;
            return true;
        }

        bool runSimAddForce(ScriptCall& call)
        {
            return addWrench(call, call.GetVec3(1), false);
        }

        bool runSimAddTorque(ScriptCall& call)
        {
            return addWrench(call, call.GetVec3(1), true);
        }

        bool runSimSignal(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            const std::shared_ptr<SimRecording> recording = runner->GetRecording();
            if(recording == nullptr)
            {
                return call.Fail("sim.signal: the run has no recording");
            }
            const SignalInfo* signal = getScriptCatalogue(call.GetHost(), recording, false).Find(call.GetString(0));
            if(signal == nullptr)
            {
                return call.Fail("sim.signal: there is no signal '{}'; results.names lists them", call.GetString(0).substr(0, 128));
            }
            if(signal->Source != SignalSource::FRAME && signal->Source != SignalSource::NEGATED_FRAME)
            {
                return call.Fail("sim.signal: '{}' is computed from the recording, not a value of the current state: read it from results", signal->Name);
            }
            const std::span<const double> values = frameValues(call, *runner, signal->Index, 1);
            if(values.empty())
            {
                return false;
            }
            call.ReturnNumber(signal->Source == SignalSource::NEGATED_FRAME ? -values[0] : values[0]);
            return true;
        }

        // The spring-damper of the model that the entity argument 0 is. False after Fail.
        bool findSpring(ScriptCall& call, const SimModel& model, uint32_t& index)
        {
            const Uuid id = call.GetEntity(0);
            const std::vector<SimSpringDamperInfo>& springs = model.GetInfo().SpringDampers;
            chargeScriptInstructions(call.GetHost(), springs.size());
            for(uint32_t i = 0; i < springs.size(); i++)
            {
                if(springs[i].Id == id)
                {
                    index = i;
                    return true;
                }
            }
            return call.Fail("{}: the entity {} is no spring-damper of the run's model (a disabled one is not part of it)", nameOf(call), id.ToString());
        }

        bool runSimSpring(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t index = 0;
            SimSpringDamperValues values;
            if(!getScriptRun(call, runner, model) || !findSpring(call, *model, index))
            {
                return false;
            }
            if(!model->GetSpringDamper(index, values))
            {
                return call.Fail("sim.spring: the model has no such spring-damper");
            }
            std::vector<ScriptRecordField>& record = call.ReturnRecord();
            record.push_back(scriptRecordNumber("free_length", values.FreeLength));
            record.push_back(scriptRecordNumber("stiffness", values.Stiffness));
            record.push_back(scriptRecordNumber("damping", values.Damping));
            record.push_back(scriptRecordNumber("actuator_force", values.ActuatorForce));
            return true;
        }

        bool runSimSetSpring(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t index = 0;
            SimSpringDamperValues values;
            if(!getScriptRun(call, runner, model) || !findSpring(call, *model, index))
            {
                return false;
            }
            SimModel* mutableModel = runner->GetMutableModel();
            if(mutableModel == nullptr || !mutableModel->GetSpringDamper(index, values))
            {
                return call.Fail("sim.set_spring: the model has no such spring-damper");
            }
            const Json& given = call.GetTable(1);
            if(!given.is_object())
            {
                return call.Fail("sim.set_spring: the values are a table with the names free_length, stiffness, damping, actuator_force");
            }
            for(const auto& [key, value] : given.items())
            {
                double number = 0.0;
                double* target = key == "free_length" ? &values.FreeLength : (key == "stiffness" ? &values.Stiffness : (key == "damping" ? &values.Damping : (key == "actuator_force" ? &values.ActuatorForce : nullptr)));
                if(target == nullptr)
                {
                    return call.Fail("sim.set_spring: a spring-damper has no value '{}' (free_length, stiffness, damping, actuator_force)", key.substr(0, 64));
                }
                if(!jsonToDouble(value, number))
                {
                    return call.Fail("sim.set_spring: {} must be a number", key);
                }
                *target = number;
            }
            if(!mutableModel->SetSpringDamper(index, values))
            {
                return call.Fail("sim.set_spring: the values must be finite, and free_length, stiffness and damping not negative");
            }
            runner->InvalidateFrame();
            return true;
        }

        // The driver of the model that the entity argument 0 is: its index among the constraints.
        bool findDriver(ScriptCall& call, const SimModel& model, uint32_t& index)
        {
            const Uuid id = call.GetEntity(0);
            const std::vector<SimConstraintInfo>& constraints = model.GetInfo().Constraints;
            chargeScriptInstructions(call.GetHost(), constraints.size());
            for(uint32_t i = 0; i < constraints.size(); i++)
            {
                if(constraints[i].Kind == SimConstraintKind::DRIVER && constraints[i].Id == id)
                {
                    index = i;
                    return true;
                }
            }
            return call.Fail("{}: the entity {} is no driver of the run's model", nameOf(call), id.ToString());
        }

        bool runSimDriver(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t index = 0;
            if(!getScriptRun(call, runner, model) || !findDriver(call, *model, index))
            {
                return false;
            }
            call.ReturnString(model->GetDriverExpression(index));
            return true;
        }

        bool runSimSetDriver(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            uint32_t index = 0;
            if(!getScriptRun(call, runner, model) || !findDriver(call, *model, index))
            {
                return false;
            }
            std::string reason;
            SimModel* mutableModel = runner->GetMutableModel();
            if(mutableModel == nullptr || !mutableModel->SetDriverExpression(index, call.GetString(1), reason))
            {
                return call.Fail("sim.set_driver: {}", reason);
            }
            runner->InvalidateFrame();
            return true;
        }

        bool runSimParameter(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            double value = 0.0;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            if(!model->GetParameter(call.GetString(0), value))
            {
                return call.Fail("sim.parameter: the run's settings have no parameter '{}'", call.GetString(0).substr(0, 64));
            }
            call.ReturnNumber(value);
            return true;
        }

        bool runSimSetParameter(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            std::string reason;
            SimModel* mutableModel = runner->GetMutableModel();
            //the drivers and the fields bound to the parameter, as the editor's command sim.set_parameter does
            ParameterChange change;
            if(mutableModel == nullptr || !setRunParameter(*mutableModel, call.GetString(0), call.GetNumber(1), change, reason))
            {
                return call.Fail("sim.set_parameter: {}", reason);
            }
            runner->InvalidateFrame();
            return true;
        }

        bool runSimBlockValue(ScriptCall& call)
        {
            SimRunner* runner = nullptr;
            const SimModel* model = nullptr;
            if(!getScriptRun(call, runner, model))
            {
                return false;
            }
            //a block by its name or its identifier: first among the outputs, then among the run's blocks (a scope, an actuator)
            const std::string_view name = call.GetString(0);
            const std::vector<SimBlockInfo>& blocks = runner->GetBlocks();
            chargeScriptInstructions(call.GetHost(), blocks.size());
            //an identifier first: a block may be named like another block's identifier
            const std::optional<Uuid> id = Uuid::Parse(name);
            uint32_t found = static_cast<uint32_t>(blocks.size());
            for(uint32_t i = 0; i < blocks.size() && id.has_value(); i++)
            {
                found = blocks[i].Id == *id ? i : found;
            }
            for(uint32_t i = 0; i < blocks.size() && found == blocks.size(); i++)
            {
                found = blocks[i].Name == name ? i : found;
            }
            //an element (1-based) of a vector, or the whole signal
            const bool element = !call.IsNil(1);
            const double number = element ? call.GetNumber(1) : 0.0;
            const auto checkElement = [&](uint32_t width)
            {
                if(element && !(number >= 1.0 && number <= static_cast<double>(width) && number == std::floor(number)))
                {
                    return call.Fail("sim.block_value: the block '{}' has {} value{}: element {} is none of them", name.substr(0, 64), width, width == 1 ? "" : "s", number);
                }
                return true;
            };
            if(found < blocks.size())
            {
                //before the run's first pass over the blocks there is no output, whatever element is asked for
                if(!runner->AreBlockValuesWritten())
                {
                    call.ReturnNil();
                    return true;
                }
                const uint32_t width = blocks[found].Width;
                if(!checkElement(width))
                {
                    return false;
                }
                //the block's values follow those of the blocks before it
                uint32_t offset = 0;
                for(uint32_t i = 0; i < found; ++i)
                {
                    offset += blocks[i].Width;
                }
                const std::span<const double> values = std::as_const(*runner).GetBlockValues().subspan(offset, width);
                if(element || width == 1)
                {
                    call.ReturnNumber(values[element ? static_cast<uint32_t>(number) - 1 : 0]);
                }
                else
                {
                    call.ReturnNumberArray().assign(values.begin(), values.end());
                }
                return true;
            }
            if(const Scene* scene = runner->GetScene(); scene != nullptr)
            {
                //a scope or an actuator by its identifier
                const Entity byId = id.has_value() ? scene->FindEntity(*id) : NullEntity;
                if(byId != NullEntity && scene->TryGet<BlockComponent>(byId) != nullptr)
                {
                    call.ReturnNil();
                    return true;
                }
                for(const Entity entity : scene->FindEntitiesByName(std::string(name)))
                {
                    if(scene->TryGet<BlockComponent>(entity) != nullptr)
                    {
                        //a block without an output: a scope or an actuator
                        call.ReturnNil();
                        return true;
                    }
                }
            }
            return call.Fail("sim.block_value: the run has no block '{}'", name.substr(0, 64));
        }
    }

    void registerScriptSimApi(std::vector<ScriptApiFunction>& api)
    {
        const ScriptApiParam body = {"entity", T::ENTITY, "an entity that is a body of the run's model"};
        api.push_back({.Name = "sim.time",
                       .Doc = "The simulated time of the run at the current state, in seconds. Every function of `sim` needs a run - in the editor context the session's - and raises `there is no run` without one.",
                       .Params = {},
                       .Returns = {{"time", T::NUMBER, "seconds since the start of the run"}},
                       .Example = "print(\"t =\", sim.time())",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimTime});
        api.push_back({.Name = "sim.step",
                       .Doc = "The number of steps taken: 0 at the start state.",
                       .Params = {},
                       .Returns = {{"step", T::INTEGER, "steps taken"}},
                       .Example = "if sim.step() % 100 == 0 then print(\"step\", sim.step()) end",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimStep});
        api.push_back({.Name = "sim.dt",
                       .Doc = "The step size of the run: the time from one state to the next, which is also the argument of `on_fixed_update`.",
                       .Params = {},
                       .Returns = {{"dt", T::NUMBER, "seconds"}},
                       .Example = "local steps_per_second = 1 / sim.dt()",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimDt});
        api.push_back({.Name = "sim.total_steps",
                       .Doc = "The steps of the whole run: the settings' end time over the step size.",
                       .Params = {},
                       .Returns = {{"steps", T::INTEGER, "steps from the start to the end time"}},
                       .Example = "local progress = sim.step() / math.max(1, sim.total_steps())",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimTotalSteps});
        api.push_back({.Name = "sim.state",
                       .Doc = "The state of the run: `paused`, `running`, `finished` or `failed`. During a callback it says how the run is being stepped (`running`: with the frames; `paused`: by a stepping command), so what the simulation computes should not depend on it.",
                       .Params = {},
                       .Returns = {{"state", T::STRING, "the state's name"}},
                       .Example = "print(sim.state())",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimState});
        api.push_back({.Name = "sim.pause",
                       .Doc = "Asks the run to pause: after the step in progress is recorded, a stepping call returns and a playing run stands still.",
                       .Params = {},
                       .Returns = {},
                       .Example = "local Watch = {}\nfunction Watch:on_fixed_update(dt)\n    if sim.time() >= 0.5 then sim.pause() end\nend\nreturn Watch",
                       .Contexts = InRuns,
                       .Run = runSimPause});
        api.push_back({.Name = "sim.finish",
                       .Doc = "Asks the run to end: the step in progress is recorded and the run is finished there, before its end time.",
                       .Params = {},
                       .Returns = {},
                       .Example = "local Stop = {}\nfunction Stop:on_collision_begin(other, contact)\n    sim.finish()\nend\nreturn Stop",
                       .Contexts = InRuns,
                       .Run = runSimFinish});
        api.push_back({.Name = "sim.position",
                       .Doc = "The position of a body's origin at the current state, world coordinates. An entity that is no body of the run's model is an error (for any entity's place use `Entity:position`).",
                       .Params = {body},
                       .Returns = {{"position", T::VEC3, "world coordinates"}},
                       .Example = "local p = sim.position(scene.find(\"crank\"))\nprint(p.x, p.y)",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimPosition});
        api.push_back({.Name = "sim.rotation",
                       .Doc = "The rotation of a body at the current state, a unit quaternion in the world frame (a planar body's is about Z by its angle).",
                       .Params = {body},
                       .Returns = {{"rotation", T::QUAT, "world rotation"}},
                       .Example = "local axis, angle = sim.rotation(scene.find(\"crank\")):to_axis_angle()",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimRotation});
        api.push_back({.Name = "sim.angle",
                       .Doc = "The angle of a body of a planar model: its coordinate phi in radians, which is not wrapped (it counts turns). An error in a spatial model.",
                       .Params = {body},
                       .Returns = {{"angle", T::NUMBER, "radians"}},
                       .Example = "local phi = sim.angle(scene.find(\"crank\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimAngle});
        api.push_back({.Name = "sim.velocity",
                       .Doc = "The velocity of a body's origin at the current state, world frame.",
                       .Params = {body},
                       .Returns = {{"velocity", T::VEC3, "world frame"}},
                       .Example = "local speed = sim.velocity(scene.find(\"crank\")):length()",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimVelocity});
        api.push_back({.Name = "sim.angular_velocity",
                       .Doc = "The angular velocity of a body at the current state, world frame (a planar body's is (0, 0, omega)).",
                       .Params = {body},
                       .Returns = {{"angular_velocity", T::VEC3, "world frame, radians per second"}},
                       .Example = "local omega = sim.angular_velocity(scene.find(\"crank\")).z",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimAngularVelocity});
        api.push_back({.Name = "sim.acceleration",
                       .Doc = "The acceleration of a body's origin at the current state, world frame, as the run records it. It is evaluated with the forces the model has at the moment of the call: the script forces of the state before, until the callbacks of this state have ended.",
                       .Params = {body},
                       .Returns = {{"acceleration", T::VEC3, "world frame"}},
                       .Example = "local a = sim.acceleration(scene.find(\"crank\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimAcceleration});
        api.push_back({.Name = "sim.angular_acceleration",
                       .Doc = "The angular acceleration of a body at the current state as the run records it: in a planar model (0, 0, phi''), in a spatial model in the body's own coordinates. Evaluated like `sim.acceleration`.",
                       .Params = {body},
                       .Returns = {{"angular_acceleration", T::VEC3, "planar: about Z; spatial: body coordinates"}},
                       .Example = "local alpha = sim.angular_acceleration(scene.find(\"crank\")).z",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimAngularAcceleration});
        api.push_back({.Name = "sim.q",
                       .Doc = "The position coordinates of a body as the run records them: x, y, phi in a planar model; x, y, z, e0, e1, e2, e3 (the Euler parameters) in a spatial one.",
                       .Params = {body},
                       .Returns = {{"q", T::TABLE, "an array of 3 or 7 numbers"}},
                       .Example = "local x, y, phi = table.unpack(sim.q(scene.find(\"crank\")))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimQ});
        api.push_back({.Name = "sim.qd",
                       .Doc = "The velocity coordinates of a body as the run records them: x', y', phi' in a planar model; x', y', z' and the angular velocity in the body's coordinates in a spatial one.",
                       .Params = {body},
                       .Returns = {{"qd", T::TABLE, "an array of 3 or 6 numbers"}},
                       .Example = "local qd = sim.qd(scene.find(\"crank\"))\nprint(qd[3])",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimQd});
        api.push_back({.Name = "sim.qdd",
                       .Doc = "The accelerations of a body's coordinates as the run records them (as `sim.qd`; evaluated like `sim.acceleration`).",
                       .Params = {body},
                       .Returns = {{"qdd", T::TABLE, "an array of 3 or 6 numbers"}},
                       .Example = "local qdd = sim.qdd(scene.find(\"crank\"))\nprint(#qdd)",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimQdd});
        api.push_back({.Name = "sim.add_force",
                       .Doc = "Adds a force to a body, world frame, acting at a world point (default: the body's origin; a point elsewhere adds the moment `(point - origin) x force`). The forces and torques of all scripts are summed per body during the callbacks of a state - `on_start`, the collision callbacks, `on_fixed_update` - and then act, constant, from that state to the next: a force lasts exactly one step and must be added again at every state to persist. Calling it anywhere else (`on_update`, `on_create`, `on_destroy`, the editor context) is an error, as is a kinematic model, the ground and a value that is not finite. A planar model uses the force's x and y and the moment's z.",
                       .Params = {body, {"force", T::VEC3, "the force, world frame"}, {"point", T::VEC3, "where it acts, world coordinates", true}},
                       .Returns = {},
                       .Example = "local Thruster = {properties = {thrust = 10.0}}\nfunction Thruster:on_fixed_update(dt)\n    sim.add_force(self.entity, vec3(0, self.thrust, 0))\nend\nreturn Thruster",
                       .Contexts = InRuns,
                       .Run = runSimAddForce});
        api.push_back({.Name = "sim.add_torque",
                       .Doc = "Adds a torque to a body, world frame, with the rules of `sim.add_force`.",
                       .Params = {body, {"torque", T::VEC3, "the torque, world frame"}},
                       .Returns = {},
                       .Example = "local Motor = {properties = {kp = 40.0, kd = 6.0, target = 0.0}}\nfunction Motor:on_fixed_update(dt)\n    local phi = sim.angle(self.entity)\n    local omega = sim.angular_velocity(self.entity).z\n    sim.add_torque(self.entity, vec3(0, 0, -self.kp * (phi - self.target) - self.kd * omega))\nend\nreturn Motor",
                       .Contexts = InRuns,
                       .Run = runSimAddTorque});
        api.push_back({.Name = "sim.signal",
                       .Doc = "The value at the current state of a signal of the results (docs/results-format.md names them: `<object>.<property>.<variable>`) that is a value of the state's frame: positions, velocities, accelerations, forces, multipliers, constraint errors, spring-damper lengths and forces. Signals that are computed from the recording (points of interest, energy, driver targets, a spring-damper's energy and power) are an error: read them from `results`. Evaluated like `sim.acceleration`.",
                       .Params = {{"name", T::STRING, "the signal's name"}},
                       .Returns = {{"value", T::NUMBER, "the value now"}},
                       .Example = "local reaction = sim.signal(\"pivot.joint_force_i.fx\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimSignal});
        api.push_back({.Name = "sim.spring",
                       .Doc = "The parameters of a spring-damper of the run as the simulation uses them now.",
                       .Params = {{"entity", T::ENTITY, "an entity that is an enabled spring-damper of the run's model"}},
                       .Returns = {{"values", T::TABLE, "`free_length`, `stiffness`, `damping`, `actuator_force`"}},
                       .Example = "local spring = sim.spring(scene.find(\"spring\"))\nprint(spring.stiffness, spring.free_length)",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimSpring});
        api.push_back({.Name = "sim.set_spring",
                       .Doc = "Changes parameters of a spring-damper of the run; they act from the current state on and last until they are changed again or the run is reset. The values must be finite, and free length, stiffness and damping not negative. The energy signals of the results keep using the values the run started with.",
                       .Params = {{"entity", T::ENTITY, "an entity that is an enabled spring-damper of the run's model"}, {"values", T::TABLE, "any of `free_length`, `stiffness`, `damping`, `actuator_force`"}},
                       .Returns = {},
                       .Example = "local Actuator = {}\nfunction Actuator:on_fixed_update(dt)\n    sim.set_spring(scene.find(\"spring\"), {actuator_force = 5 * math.sin(sim.time())})\nend\nreturn Actuator",
                       .Contexts = InRuns,
                       .Run = runSimSetSpring});
        api.push_back({.Name = "sim.driver",
                       .Doc = "The expression a driver of the run follows now.",
                       .Params = {{"entity", T::ENTITY, "an entity that is a driver of the run's model"}},
                       .Returns = {{"expression", T::STRING, "the expression's text"}},
                       .Example = "print(sim.driver(scene.find(\"drive_x\")))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimDriver});
        api.push_back({.Name = "sim.set_driver",
                       .Doc = "Replaces the expression of a driver of the run from the next step on (an expression of the time `t` and the settings' parameters). A text that is no expression is an error and changes nothing. A target that jumps is the script's concern: the model then no longer satisfies the driver and the next step pulls it there or fails. The results' driver_target signals keep the expression the run started with.",
                       .Params = {{"entity", T::ENTITY, "an entity that is a driver of the run's model"}, {"expression", T::STRING, "the new expression"}},
                       .Returns = {},
                       .Example = "local Switch = {}\nfunction Switch:on_collision_begin(other, contact)\n    local x = sim.position(self.entity).x\n    sim.set_driver(scene.find(\"drive_x\"), string.format(\"%.17g\", x))\nend\nreturn Switch",
                       .Contexts = InRuns,
                       .Run = runSimSetDriver});
        api.push_back({.Name = "sim.parameter",
                       .Doc = "The current value of one of the settings' expression parameters in the run.",
                       .Params = {{"name", T::STRING, "the parameter's name"}},
                       .Returns = {{"value", T::NUMBER, "the value"}},
                       .Example = "print(sim.parameter(\"speed\"))",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimParameter});
        api.push_back({.Name = "sim.set_parameter",
                       .Doc = "Changes the value of an expression parameter in the run: every driver's expression uses the new value from the next step on, until the run is reset, and so does every field bound to it (the Bindings component) whose binding is run - a body's force and torque, a spring-damper's values; a field whose binding is start keeps the value the run started with. A value that would put a bound field out of its range is an error and changes nothing. The results' driver_target signals and energy signals keep the values the run started with.",
                       .Params = {{"name", T::STRING, "the parameter's name"}, {"value", T::NUMBER, "the new value (finite)"}},
                       .Returns = {},
                       .Example = "local Ramp = {}\nfunction Ramp:on_fixed_update(dt)\n    if sim.step() == 100 then sim.set_parameter(\"speed\", 0) end\nend\nreturn Ramp",
                       .Contexts = InRuns,
                       .Run = runSimSetParameter});
        api.push_back({.Name = "sim.block_value",
                       .Doc = "The output of a signal block (the Block component) in the last pass over the blocks: the run evaluates them after the scripts in every step, so a script's on_fixed_update sees the outputs of the step before; nil before the run's first pass (the start state's callbacks) and for a scope or an actuator, which have no output (an actuator's value is its input's), whatever element is. A block of one value gives a number, a vector signal of n values a table of n numbers, or the number of one element when element is given (1 ... n; element 1 of a block of one value is its value; another element is an error). The block is named by its entity's identifier or its name (an identifier is looked for first).",
                       .Params = {{"name", T::STRING, "the block's name or identifier"}, {"element", T::NUMBER | T::NIL, "the element of a vector, 1 ... its width (a whole number); nil or left out: the whole signal", true}},
                       .Returns = {{"value", T::NUMBER | T::TABLE | T::NIL, "the output: a number, a table of numbers for a vector, or nil"}},
                       .Example = "local Watch = {}\nfunction Watch:on_fixed_update(dt)\n    local value = sim.block_value(\"crank_x\")\n    if value ~= nil then print(\"crank_x =\", value) end\nend\nreturn Watch",
                       .Contexts = ScriptEverywhere,
                       .Run = runSimBlockValue});
    }
}
