#include "commandsets.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/quaternion.hpp>

#include "mse/analysis/blockrun.h"
#include "mse/analysis/outputformat.h"
#include "mse/analysis/signals.h"
#include "mse/analysis/spectrum.h"
#include "mse/core/checksum.h"
#include "mse/core/fileio.h"
#include "mse/scene/blockrules.h"
#include "mse/script/scriptcheck.h"
#include "mse/script/scriptrun.h"
#include "mse/sim/bindings.h"
#include "mse/sim/contactresponse.h"
#include "mse/sim/forcerun.h"
#include "mse/sim/jacobian.h"
#include "mse/sim/modelbuild.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/resultsfile.h"
#include "mse/sim/simrunner.h"
#include "mse/sim/stateops.h"
#include "physicscommands.h"

// The commands of the simulation: sim.* (the run of the document's model), results.* (what a run recorded, and
// results files), analysis.* (signals, derived signals, points, spectra and energy, computed from the results).
//
// None of them changes the document: a run works on a copy of the scene. They change the session's run and results,
// so they are session commands (outside undo) or read-only.
//
// Bounds: a request that steps takes at most MaxStepsPerCall steps and, for sim.run, also ends after its time budget;
// a request that returns values returns at most MaxPointsPerRequest of them per list (it thins the samples out
// evenly and says so); a spectrum takes at most MaxSpectrumSamples samples and returns at most MaxBinsPerRequest bins.
namespace mse::editor
{
    namespace
    {
        // Most values of one list in a response: 100,000 numbers are about 2 MB of text, well inside a protocol line.
        constexpr int64_t MaxPointsPerRequest = 100000;
        constexpr int64_t DefaultPoints = 1000;
        constexpr int64_t MaxBinsPerRequest = 65536;
        constexpr int64_t DefaultBins = 512;
        constexpr int64_t MaxPeaks = 100;
        constexpr int64_t DefaultPeaks = 5;
        // Most signals analysis.signals lists (a model of some hundred bodies has a few thousand).
        constexpr uint32_t MaxSignalsListed = 10000;
        // The step and time budgets of sim.run unless the request gives others, and the longest time budget.
        constexpr int64_t DefaultRunSteps = 100000;
        constexpr double DefaultRunSeconds = 10.0;
        constexpr double MaxRunSeconds = 600.0;
        const char* const NoResults = "there are no results: run the simulation (sim.run) or load a results file (results.load)";

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        Json vectorJson(const Vec3& v)
        {
            return Json::array({numberOrNull(v.x), numberOrNull(v.y), numberOrNull(v.z)});
        }

        Json spanJson(std::span<const double> values)
        {
            Json list = Json::array();
            for(double value : values)
            {
                list.push_back(numberOrNull(value));
            }
            return list;
        }

        // A script's error in parts. No member is called "error" (the protocol tests look for that word).
        Json scriptErrorJson(const ScriptError& error)
        {
            Json json = Json::object();
            json["kind"] = std::string(getScriptErrorKindName(error.Kind));
            json["script"] = error.Script;
            json["entity"] = error.Entity.IsNil() ? Json(nullptr) : Json(error.Entity.ToString());
            json["entity_name"] = error.EntityName;
            json["function"] = error.Function;
            json["file"] = error.File;
            json["line"] = error.Line;
            json["message"] = error.Message;
            return json;
        }

        // The state of the run, as every sim command returns it.
        void writeStatus(const EditorSession& session, Json& result)
        {
            const SimRunner& runner = session.GetSimRunner();
            const std::shared_ptr<SimRecording> recording = runner.GetRecording();
            const bool active = runner.GetState() != SimState::IDLE;
            result["state"] = std::string(getSimStateName(runner.GetState()));
            result["time"] = numberOrNull(runner.GetTime());
            result["steps"] = runner.GetStepCount();
            result["total_steps"] = runner.GetTotalSteps();
            result["step_size"] = active ? Json(runner.GetModel()->GetInfo().StepSize) : Json(nullptr);
            result["end_time"] = active ? Json(runner.GetModel()->GetInfo().EndTime) : Json(nullptr);
            result["speed"] = runner.GetSpeed();
            result["infinite"] = active ? runner.IsInfinite() : session.GetSimInfinite();
            result["recording"] = active ? runner.IsRecording() : session.GetSimRecord();
            result["recording_full"] = active && runner.IsRecordingFull();
            result["failure"] = runner.GetError().empty() ? Json(nullptr) : Json(runner.GetError());
            result["samples"] = active && recording != nullptr ? recording->GetSampleCount() : 0;
            result["record_every"] = active && recording != nullptr ? recording->GetRecordEvery() : 0;
            result["memory_bytes"] = active && recording != nullptr ? recording->GetMemoryBytes() : 0;
            result["memory_limit"] = active && recording != nullptr ? recording->GetMemoryLimit() : 0;
            //the collision world of the run: it has one if the scene had an enabled collider when it started
            const PhysicsWorld* world = runner.GetPhysicsWorld();
            result["collision_world"] = world != nullptr;
            result["colliders"] = world != nullptr ? world->GetColliderCount() : 0;
            result["contacts"] = world != nullptr ? world->GetContacts().size() : 0;
            result["contact_events"] = active && recording != nullptr ? recording->GetContactLog().GetEvents().size() : 0;
            //the Script components of the run: none if the scene had no script to run or scripts were switched off
            const std::shared_ptr<ScriptRun>& scripts = session.GetScriptRun();
            result["scripts"] = active && scripts != nullptr ? scripts->GetInstanceCount() : 0;
            result["script_failure"] = active && scripts != nullptr && scripts->GetError().Kind != ScriptErrorKind::NONE ? scriptErrorJson(scripts->GetError()) : Json(nullptr);
            //external signal output blocks (file_output, ...): empty array when none exist or idle
            Json outputs = Json::array();
            const std::shared_ptr<BlockRun>& blocks = session.GetBlockRun();
            if(active && blocks != nullptr)
            {
                for(const OutputStatus& out : blocks->GetOutputStatuses())
                {
                    Json item = Json::object();
                    item["name"] = out.Name;
                    item["kind"] = std::string(getBlockKindName(out.Kind));
                    item["enabled"] = out.Enabled;
                    item["connected"] = out.Connected;
                    item["target"] = out.Target;
                    item["format"] = out.FormatLabel.empty() ? std::string(getBlockOutputFormatName(out.Format)) : out.FormatLabel;
                    item["channels"] = out.Channels;
                    item["sent"] = out.Sent;
                    item["bytes"] = out.Bytes;
                    item["dropped"] = out.Dropped;
                    item["last_error"] = out.LastError;
                    outputs.push_back(std::move(item));
                }
            }
            result["outputs"] = std::move(outputs);
        }

        void writeOutcome(const SimStepOutcome& outcome, Json& result)
        {
            result["steps_taken"] = outcome.Steps;
            result["finished"] = outcome.Finished;
            result["budget_reached"] = outcome.BudgetReached;
        }

        // What sim.step, sim.run, sim.advance and sim.play say when the model was changed after the run started: the run is the
        // older model's and is not started again without being asked.
        constexpr std::string_view StaleRunWarning = "the model was changed after this run started: the run, its steps and its results are those of the older model; sim.start begins a run of the model as it is now";

        void writeStale(const EditorSession& session, Json& result)
        {
            const bool stale = session.IsRunStale();
            result["stale"] = stale;
            result["warning"] = stale ? Json(std::string(StaleRunWarning)) : Json(nullptr);
        }

        // "the model cannot be simulated: <first error> (N errors in all; sim.validate lists them)"
        std::string firstError(const ModelReport& report)
        {
            uint32_t errors = 0;
            std::string first;
            for(const SceneIssue& issue : report.Issues)
            {
                if(issue.Severity == IssueSeverity::ERROR)
                {
                    if(errors == 0)
                    {
                        first = (issue.Component.empty() ? "" : issue.Component + (issue.Field.empty() ? "" : "." + issue.Field) + ": ") + issue.Message;
                    }
                    errors++;
                }
            }
            return "the model cannot be simulated: " + first + (errors > 1 ? " (" + std::to_string(errors) + " errors in all; sim.validate lists them)" : "");
        }

        // What a start needs beyond the scene: the options of the run and those of its scripts.
        struct RunOptions
        {
            SimStartOptions Start;
            ScriptRunOptions Script;
            // false: the run is started without its scripts
            bool Scripts = true;
            // false: external output blocks do not touch disk/network/serial (still format into scratch buffers)
            bool ExternalOutputs = true;
        };

        // The options of a run from the request ("memory_limit_mb", "record_every", "physics", "contact_event_limit",
        // "scripts", "script_instructions", "script_memory_mb"). Hull and mesh colliders take their meshes from the
        // session's asset registry; script files are read from the project directory.
        bool readStartOptions(CommandContext& context, RunOptions& run)
        {
            SimStartOptions& options = run.Start;
            options.Infinite = context.GetSession().GetSimInfinite();
            options.Record = context.GetSession().GetSimRecord();
            if(const Json* infinite = context.Find("infinite"))
            {
                jsonToBool(*infinite, options.Infinite);
            }
            if(const Json* record = context.Find("record"))
            {
                jsonToBool(*record, options.Record);
            }
            if(const Json* scripts = context.Find("scripts"))
            {
                jsonToBool(*scripts, run.Scripts);
            }
            if(const Json* externalOutputs = context.Find("external_outputs"))
            {
                jsonToBool(*externalOutputs, run.ExternalOutputs);
            }
            if(context.Find("script_instructions") != nullptr)
            {
                const int64_t instructions = context.GetInteger("script_instructions");
                if(instructions < static_cast<int64_t>(MinScriptCallInstructions) || instructions > static_cast<int64_t>(MaxScriptCallInstructions))
                {
                    return context.FailParam("script_instructions", "must be between " + std::to_string(MinScriptCallInstructions) + " and " + std::to_string(MaxScriptCallInstructions));
                }
                run.Script.Limits.CallInstructions = static_cast<uint64_t>(instructions);
            }
            if(context.Find("script_memory_mb") != nullptr)
            {
                const double megabytes = context.GetNumber("script_memory_mb");
                const double lowest = static_cast<double>(MinScriptMemoryBytes) / (1024.0 * 1024.0);
                const double highest = static_cast<double>(MaxScriptMemoryBytes) / (1024.0 * 1024.0);
                if(!(megabytes >= lowest && megabytes <= highest))
                {
                    return context.FailParam("script_memory_mb", "must be between " + formatDouble(lowest) + " and " + formatDouble(highest));
                }
                run.Script.Limits.MemoryBytes = static_cast<uint64_t>(megabytes * 1024.0 * 1024.0);
            }
            options.Assets = &context.GetSession().GetAssets();
            if(const Json* physics = context.Find("physics"))
            {
                jsonToBool(*physics, options.Physics);
            }
            if(context.Find("contact_event_limit") != nullptr)
            {
                const int64_t limit = context.GetInteger("contact_event_limit");
                if(limit < 1 || limit > static_cast<int64_t>(MaxContactEventLimit))
                {
                    return context.FailParam("contact_event_limit", "must be between 1 and " + std::to_string(MaxContactEventLimit));
                }
                options.ContactEventLimit = static_cast<uint32_t>(limit);
            }
            if(context.Find("memory_limit_mb") != nullptr)
            {
                const double megabytes = context.GetNumber("memory_limit_mb");
                const double lowest = static_cast<double>(MinRecordingBytes) / (1024.0 * 1024.0);
                const double highest = static_cast<double>(MaxRecordingBytes) / (1024.0 * 1024.0);
                if(!(megabytes >= lowest && megabytes <= highest))
                {
                    return context.FailParam("memory_limit_mb", "must be between " + formatDouble(lowest) + " and " + formatDouble(highest));
                }
                options.MemoryLimit = static_cast<uint64_t>(megabytes * 1024.0 * 1024.0);
            }
            if(context.Find("record_every") != nullptr)
            {
                const int64_t every = context.GetInteger("record_every");
                if(every < 1 || every > 1000000)
                {
                    return context.FailParam("record_every", "must be between 1 and 1000000");
                }
                options.RecordEvery = static_cast<uint32_t>(every);
            }
            if(const Json* stateParam = context.Find("state"))
            {
                Uuid stateId;
                if(!resolveStateParam(context, *stateParam, "state", true, stateId))
                {
                    return false;
                }
                options.StartStateOverride = stateId;
            }
            return true;
        }

        // Starts a run of the document, with its Script components unless the request switched them off: the
        // scripts read their files from the project directory and the input of the frames, if the program draws
        // any. A scene without a script to run is started exactly as without this module.
        bool startRun(CommandContext& context, RunOptions& options)
        {
            EditorSession& session = context.GetSession();
            ModelReport report;
            //the run that goes ends here, before the session forgets its scripts
            std::shared_ptr<ScriptRun> scripts;
            std::shared_ptr<BlockRun> blocks;
            BlockOutputOptions outputOptions;
            outputOptions.EnableExternalOutputs = options.ExternalOutputs;
            outputOptions.BaseDirectory = session.GetProjectDirectory();
            outputOptions.SandboxDirectory = session.GetSandboxDirectory();
            bool started = false;
            if(options.Scripts)
            {
                options.Script.ProjectDirectory = session.GetProjectDirectory();
                options.Script.Outputs = outputOptions;
                if(!session.GetSandboxDirectory().empty())
                {
                    //the run's scripts are read from inside the sandbox only
                    options.Script.Files = std::make_shared<DirectoryFileSource>(options.Script.ProjectDirectory, true, session.GetSandboxDirectory());
                }
                options.Script.Keys = session.GetFrameHost() != nullptr ? session.GetFrameHost()->GetInput() : nullptr;
                started = startScriptedRun(session.GetSimRunner(), session.GetScene(), options.Start, options.Script, report, &scripts, &blocks);
            }
            else
            {
                //without the scripts, but with the blocks: they belong to the model's run as its recorded channels
                SimStartOptions start = options.Start;
                blocks = addBlockRun(session.GetScene(), start, {}, outputOptions);
                started = session.GetSimRunner().Start(session.GetScene(), start, report);
            }
            if(!started)
            {
                //a start that fails leaves the run there was (SimRunner::Start), and so its scripts
                return context.Fail(firstError(report));
            }
            session.GetUi().States.PreviewInViewport = false;
            session.SetScriptRun(scripts, scripts != nullptr && options.Script.Keys != nullptr);
            session.SetBlockRun(blocks);
            if(const std::shared_ptr<SimRecording>& recording = session.GetSimRunner().GetRecording(); recording != nullptr)
            {
                if(const Scene* runScene = session.GetSimRunner().GetScene(); runScene != nullptr && recording->GetJacobianModel() == nullptr)
                {
                    std::string jacobianError;
                    recording->SetJacobianModel(SimJacobianModel::Create(*runScene, jacobianError));
                }
            }
            session.SetResults(session.GetSimRunner().GetRecording());
            return true;
        }

        bool requireRun(CommandContext& context)
        {
            if(context.GetSession().GetSimRunner().GetState() == SimState::IDLE)
            {
                return context.FailCode(ErrorNoRun, "there is no run: sim.start begins one");
            }
            return true;
        }

        // For the commands that step: the run must be able to move.
        bool requireSteppable(CommandContext& context)
        {
            const SimRunner& runner = context.GetSession().GetSimRunner();
            if(!requireRun(context))
            {
                return false;
            }
            if(runner.GetState() == SimState::FAILED)
            {
                return context.FailCode(ErrorRunFailed, "the run has failed and cannot continue (" + runner.GetError() + "); sim.reset or sim.start begins again");
            }
            return true;
        }

        // --- sim ---

        bool simValidate(CommandContext& context)
        {
            ModelReport report;
            //building the model is the complete check: msim-core evaluates it at its start
            //as a run builds it: from a copy with the parameters' values and active start state applied
            const std::unique_ptr<Scene> bound = context.GetScene().Clone();
            std::string startError;
            std::unique_ptr<SimModel> model;
            if(!prepareStartScene(*bound, std::nullopt, nullptr, startError))
            {
                report = checkModel(*bound);
                report.Valid = false;
                if(report.Issues.size() < MaxSceneIssues)
                {
                    report.Issues.push_back({IssueSeverity::ERROR, Uuid(), "SimSettings", "start_state", std::move(startError)});
                }
            }
            else
            {
                model = SimModel::Create(*bound, report);
            }
            std::vector<SimForceInfo> recordedForces;
            if(model != nullptr)
            {
                ForceSystem forces;
                if(!forces.Prepare(*bound, model->GetInfo(), report, recordedForces))
                {
                    report.Valid = false;
                }
            }
            //the blocks' plan, as a start makes it: the order of their links, their sources
            if(model != nullptr && hasBlocks(*bound))
            {
                SimModelInfo infoForBlocks = model->GetInfo();
                infoForBlocks.Forces = std::move(recordedForces);
                BlockPlan plan;
                if(!buildBlockPlan(*bound, infoForBlocks, plan, report.Issues))
                {
                    report.Valid = false;
                }
            }
            //the colliders, as physics.validate checks them and as a start would: the world is built once, and what
            //it says follows the model's issues in the order SimRunner::Start reports them
            std::vector<SceneIssue> colliderIssues;
            const std::unique_ptr<PhysicsWorld> world = buildDocumentWorld(context.GetSession(), colliderIssues);
            if(world == nullptr)
            {
                report.Valid = false;
            }
            else if(model != nullptr && world->GetColliderCount() > 0)
            {
                //what a start would warn about the penalty response
                std::vector<uint32_t> modelBodies;
                if(mapPhysicsBodies(*world, model->GetInfo(), modelBodies))
                {
                    std::vector<PenaltyCollider> colliders;
                    collectPenaltyColliders(context.GetScene(), *world, modelBodies, colliders);
                    checkPenaltyResponse(*world, model->GetInfo(), colliders, colliderIssues);
                }
                else
                {
                    report.Valid = false;
                    colliderIssues.push_back({IssueSeverity::ERROR, Uuid(), "", "", "a collider moves with a body that the model does not have"});
                }
            }
            for(SceneIssue& issue : colliderIssues)
            {
                if(report.Issues.size() < MaxSceneIssues)
                {
                    report.Issues.push_back(std::move(issue));
                }
            }
            //the Script components: a file that is missing or does not load, a field of the wrong kind. The run of
            //such a scene starts and fails at once, so it is not valid.
            for(SceneIssue& issue : checkSceneScripts(context.GetScene(), context.GetSession().GetProjectDirectory(), ScriptLimits(), context.GetSession().GetSandboxDirectory()))
            {
                report.Valid = report.Valid && issue.Severity != IssueSeverity::ERROR;
                if(report.Issues.size() < MaxSceneIssues)
                {
                    report.Issues.push_back(std::move(issue));
                }
            }
            uint32_t errors = 0;
            uint32_t warnings = 0;
            Json issues = sceneIssuesJson(context.GetScene(), report.Issues, errors, warnings);
            Json& result = context.Result();
            result["valid"] = report.Valid;
            result["errors"] = errors;
            result["warnings"] = warnings;
            result["issues"] = std::move(issues);
            result["bodies"] = report.Bodies;
            result["coordinates"] = report.Coordinates;
            result["joints"] = report.Joints;
            result["drivers"] = report.Drivers;
            result["spring_dampers"] = report.SpringDampers;
            result["points"] = report.Points;
            result["constraint_equations"] = report.ConstraintEquations;
            result["degrees_of_freedom"] = report.DegreesOfFreedom;
            result["explanation"] = report.Explanation;
            result["initial_constraint_error"] = numberOrNull(report.InitialConstraintError);
            result["initial_velocity_error"] = numberOrNull(report.InitialVelocityError);
            return true;
        }

        bool simStart(CommandContext& context)
        {
            RunOptions options;
            if(!readStartOptions(context, options) || !startRun(context, options))
            {
                return false;
            }
            writeStatus(context.GetSession(), context.Result());
            Json warnings = Json::array();
            for(const SceneIssue& issue : context.GetSession().GetSimRunner().GetReport().Issues)
            {
                if(issue.Severity == IssueSeverity::WARNING)
                {
                    warnings.push_back(issue.Message);
                }
            }
            context.Result()["warnings"] = std::move(warnings);
            context.Result()["degrees_of_freedom"] = context.GetSession().GetSimRunner().GetReport().DegreesOfFreedom;
            return true;
        }

        bool simStep(CommandContext& context)
        {
            const int64_t steps = context.GetInteger("steps", 1);
            if(steps < 1 || steps > static_cast<int64_t>(MaxStepsPerCall))
            {
                return context.FailParam("steps", "must be between 1 and " + std::to_string(MaxStepsPerCall));
            }
            if(!requireSteppable(context))
            {
                return false;
            }
            const SimStepOutcome outcome = context.GetSession().GetSimRunner().Step(static_cast<uint64_t>(steps));
            writeStatus(context.GetSession(), context.Result());
            writeOutcome(outcome, context.Result());
            writeStale(context.GetSession(), context.Result());
            return true;
        }

        bool simRun(CommandContext& context)
        {
            const int64_t maxSteps = context.GetInteger("max_steps", DefaultRunSteps);
            if(maxSteps < 1 || maxSteps > static_cast<int64_t>(MaxStepsPerCall))
            {
                return context.FailParam("max_steps", "must be between 1 and " + std::to_string(MaxStepsPerCall));
            }
            const double maxSeconds = context.GetNumber("max_seconds", DefaultRunSeconds);
            if(!(maxSeconds > 0.0 && maxSeconds <= MaxRunSeconds))
            {
                return context.FailParam("max_seconds", "must be greater than 0 and at most " + formatDouble(MaxRunSeconds));
            }
            //the options of a start are checked also when the run exists and they are not used
            RunOptions options;
            if(!readStartOptions(context, options))
            {
                return false;
            }
            if(context.GetSession().GetSimRunner().GetState() == SimState::IDLE && !startRun(context, options))
            {
                return false;
            }
            if(!requireSteppable(context))
            {
                return false;
            }
            const SimStepOutcome outcome = context.GetSession().GetSimRunner().RunToEnd(static_cast<uint64_t>(maxSteps), maxSeconds);
            writeStatus(context.GetSession(), context.Result());
            writeOutcome(outcome, context.Result());
            writeStale(context.GetSession(), context.Result());
            return true;
        }

        bool simPlay(CommandContext& context)
        {
            if(!requireSteppable(context))
            {
                return false;
            }
            SimRunner& runner = context.GetSession().GetSimRunner();
            if(!runner.Play())
            {
                return context.Fail(std::string("the run is at its end time; sim.reset or sim.start begins again") + (context.GetSession().IsRunStale() ? " (" + std::string(StaleRunWarning) + ")" : ""));
            }
            writeStatus(context.GetSession(), context.Result());
            writeStale(context.GetSession(), context.Result());
            return true;
        }

        bool simPause(CommandContext& context)
        {
            if(!requireRun(context))
            {
                return false;
            }
            //a run that is finished or failed stands still already
            context.GetSession().GetSimRunner().Pause();
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool simAdvance(CommandContext& context)
        {
            const double seconds = context.GetNumber("seconds");
            if(!(seconds >= 0.0) || !std::isfinite(seconds))
            {
                return context.FailParam("seconds", "must be 0 or greater");
            }
            if(!requireRun(context))
            {
                return false;
            }
            const SimStepOutcome outcome = context.GetSession().GetSimRunner().Advance(seconds);
            writeStatus(context.GetSession(), context.Result());
            writeOutcome(outcome, context.Result());
            writeStale(context.GetSession(), context.Result());
            return true;
        }

        bool simSetSpeed(CommandContext& context)
        {
            const double factor = context.GetNumber("factor");
            if(!(factor >= MinSimSpeed && factor <= MaxSimSpeed))
            {
                return context.FailParam("factor", "must be between " + formatDouble(MinSimSpeed) + " and " + formatDouble(MaxSimSpeed));
            }
            context.GetSession().GetSimRunner().SetSpeed(factor);
            context.Result()["speed"] = context.GetSession().GetSimRunner().GetSpeed();
            return true;
        }

        bool simSetOptions(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            SimRunner& runner = session.GetSimRunner();
            const bool active = runner.GetState() != SimState::IDLE;
            if(const Json* infinite = context.Find("infinite"))
            {
                bool value = false;
                if(!jsonToBool(*infinite, value))
                {
                    return context.FailParam("infinite", "must be a boolean");
                }
                session.SetSimInfinite(value);
                if(active)
                {
                    runner.SetInfinite(value);
                }
            }
            if(const Json* record = context.Find("record"))
            {
                bool value = true;
                if(!jsonToBool(*record, value))
                {
                    return context.FailParam("record", "must be a boolean");
                }
                session.SetSimRecord(value);
                if(active)
                {
                    runner.SetRecording(value);
                }
            }
            const bool stillActive = runner.GetState() != SimState::IDLE;
            context.Result()["infinite"] = stillActive ? runner.IsInfinite() : session.GetSimInfinite();
            context.Result()["recording"] = stillActive ? runner.IsRecording() : session.GetSimRecord();
            context.Result()["recording_full"] = stillActive && runner.IsRecordingFull();
            return true;
        }

        bool simStop(CommandContext& context)
        {
            SimRunner& runner = context.GetSession().GetSimRunner();
            context.Result()["stopped"] = runner.GetState() != SimState::IDLE;
            runner.Stop();
            context.GetSession().SetScriptRun(nullptr, false);
            context.GetSession().SetBlockRun(nullptr);
            return true;
        }

        bool simSetParameter(CommandContext& context)
        {
            if(!requireRun(context))
            {
                return false;
            }
            SimRunner& runner = context.GetSession().GetSimRunner();
            if(runner.GetState() == SimState::FAILED)
            {
                return context.FailCode(ErrorRunFailed, "the run has failed and cannot continue (" + runner.GetError() + "); sim.reset or sim.start begins again");
            }
            const std::string name = context.GetString("name");
            const double value = context.GetNumber("value", 0.0);
            SimModel* model = runner.GetMutableModel();
            double current = 0.0;
            if(model == nullptr || !model->GetParameter(name, current))
            {
                return context.FailParam("name", "the run's settings have no parameter '" + name.substr(0, 64) + "'");
            }
            ParameterChange change;
            std::string error;
            if(!setRunParameter(*model, name, value, change, error))
            {
                return context.FailParam("value", error);
            }
            //the state's frame is evaluated again with the new values when it is read
            runner.InvalidateFrame();
            context.Result()["parameter"] = name;
            context.Result()["value"] = value;
            context.Result()["applied"] = change.Applied;
            context.Result()["at_start"] = change.AtStart;
            context.Result()["step"] = runner.GetStepCount();
            context.Result()["time"] = runner.GetTime();
            return true;
        }

        bool simReset(CommandContext& context)
        {
            if(!requireRun(context))
            {
                return false;
            }
            context.GetSession().GetSimRunner().Reset();
            context.GetSession().SetResultsOfSameRun(context.GetSession().GetSimRunner().GetRecording());
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool simStatus(CommandContext& context)
        {
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool simTransform(CommandContext& context)
        {
            Entity entity = NullEntity;
            if(!context.ResolveEntity("entity", entity) || !requireRun(context))
            {
                return false;
            }
            const Scene* scene = context.GetSession().GetSimRunner().GetScene();
            const Entity simulated = scene->FindEntity(context.GetScene().GetId(entity));
            if(simulated == NullEntity)
            {
                return context.FailParam("entity", "the entity is not part of the run: it was created after the run started");
            }
            const TransformComponent& transform = *scene->TryGet<TransformComponent>(simulated);
            const Mat4 world = scene->GetWorldMatrix(simulated);
            Json& result = context.Result();
            result["time"] = numberOrNull(context.GetSession().GetSimRunner().GetTime());
            result["position"] = vectorJson(transform.Position);
            result["rotation"] = Json::array({numberOrNull(transform.Rotation.w), numberOrNull(transform.Rotation.x), numberOrNull(transform.Rotation.y), numberOrNull(transform.Rotation.z)});
            result["scale"] = vectorJson(transform.Scale);
            result["world_position"] = vectorJson(Vec3(world[3]));
            Json matrix = Json::array();
            for(int32_t column = 0; column < 4; ++column)
            {
                for(int32_t row = 0; row < 4; ++row)
                {
                    matrix.push_back(numberOrNull(world[column][row]));
                }
            }
            result["world_matrix"] = std::move(matrix);
            return true;
        }

        // --- results ---

        // A run that still records: paused or running.
        bool isRunInProgress(const EditorSession& session)
        {
            const SimState state = session.GetSimRunner().GetState();
            return state == SimState::PAUSED || state == SimState::RUNNING;
        }

        // The session's results, or nullptr after context.Fail.
        std::shared_ptr<SimRecording> requireResults(CommandContext& context)
        {
            const std::shared_ptr<SimRecording>& results = context.GetSession().GetResults();
            if(results == nullptr)
            {
                context.FailCode(ErrorNoResults, NoResults);
            }
            return results;
        }

        bool resultsInfo(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const SimModelInfo& info = results->GetInfo();
            const uint32_t samples = results->GetSampleCount();
            Json& result = context.Result();
            result["samples"] = samples;
            result["time_start"] = samples > 0 ? numberOrNull(results->GetTime(0)) : Json(nullptr);
            result["time_end"] = samples > 0 ? numberOrNull(results->GetTime(samples - 1)) : Json(nullptr);
            result["sample_period"] = results->GetSamplePeriod();
            result["record_every"] = results->GetRecordEvery();
            result["step_size"] = info.StepSize;
            result["dimension"] = info.Dimension == ModelDimension::PLANAR ? "planar" : "spatial";
            result["analysis"] = info.Analysis == AnalysisType::KINEMATIC ? "kinematic" : "dynamic";
            result["bodies"] = info.Bodies.size();
            result["constraints"] = info.Constraints.size();
            result["constraint_equations"] = info.GetRowCount();
            result["spring_dampers"] = info.SpringDampers.size();
            result["points"] = info.Points.size();
            result["values_per_sample"] = results->GetLayout().Size;
            result["memory_bytes"] = results->GetMemoryBytes();
            result["invalid_samples"] = results->GetInvalidCount();
            result["from_run"] = results == context.GetSession().GetSimRunner().GetRecording();
            return true;
        }

        bool resultsSample(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const uint32_t samples = results->GetSampleCount();
            if(samples == 0)
            {
                return context.Fail("the results hold no sample");
            }
            if(context.Find("index") != nullptr && context.Find("time") != nullptr)
            {
                return context.FailParam("time", "give either index or time, not both");
            }
            uint32_t sample = samples - 1;
            if(context.Find("index") != nullptr)
            {
                const int64_t index = context.GetInteger("index");
                if(index < 0 || index >= static_cast<int64_t>(samples))
                {
                    return context.FailParam("index", "must be between 0 and " + std::to_string(samples - 1));
                }
                sample = static_cast<uint32_t>(index);
            }
            else if(context.Find("time") != nullptr)
            {
                // Nearest sample by binary search over GetTime(i) (supports both uniform and burst-recorded runs).
                const double time = context.GetNumber("time");
                uint32_t lo = 0;
                uint32_t hi = samples;
                while(lo < hi)
                {
                    const uint32_t mid = lo + (hi - lo) / 2u;
                    if(results->GetTime(mid) < time)
                    {
                        lo = mid + 1u;
                    }
                    else
                    {
                        hi = mid;
                    }
                }
                if(lo == 0)
                {
                    sample = 0;
                }
                else if(lo >= samples)
                {
                    sample = samples - 1u;
                }
                else
                {
                    const double distPrev = std::fabs(time - results->GetTime(lo - 1u));
                    const double distCurr = std::fabs(results->GetTime(lo) - time);
                    sample = distPrev < distCurr ? (lo - 1u) : lo;
                }
            }
            const SimModelInfo& info = results->GetInfo();
            const SimFrameLayout& layout = results->GetLayout();
            const std::span<const double> frame = results->GetFrame(sample);
            Json& result = context.Result();
            result["index"] = sample;
            result["time"] = numberOrNull(frame[layout.Time]);
            Json bodies = Json::array();
            for(uint32_t body = 0; body < info.Bodies.size(); ++body)
            {
                Json item = Json::object();
                item["name"] = info.Bodies[body].Name;
                item["id"] = info.Bodies[body].Id.ToString();
                item["position"] = spanJson(frame.subspan(layout.Position + body * layout.Positions, layout.Positions));
                item["velocity"] = spanJson(frame.subspan(layout.Velocity + body * layout.Velocities, layout.Velocities));
                item["acceleration"] = spanJson(frame.subspan(layout.Acceleration + body * layout.Velocities, layout.Velocities));
                item["applied_force"] = spanJson(frame.subspan(layout.AppliedForce + body * layout.Velocities, layout.Velocities));
                item["constraint_force"] = spanJson(frame.subspan(layout.ConstraintForce + body * layout.Velocities, layout.Velocities));
                bodies.push_back(std::move(item));
            }
            result["bodies"] = std::move(bodies);
            Json constraints = Json::array();
            for(uint32_t index = 0; index < info.Constraints.size(); ++index)
            {
                const SimConstraintInfo& constraint = info.Constraints[index];
                Json item = Json::object();
                item["name"] = constraint.Name;
                item["id"] = constraint.Id.ToString();
                item["kind"] = constraint.Kind == SimConstraintKind::GROUND ? "ground" : (constraint.Kind == SimConstraintKind::DRIVER ? "driver" : "joint");
                item["multipliers"] = spanJson(frame.subspan(layout.Multiplier + constraint.FirstRow, constraint.RowCount));
                item["constraint_error"] = spanJson(frame.subspan(layout.ConstraintError + constraint.FirstRow, constraint.RowCount));
                item["constraint_velocity_error"] = spanJson(frame.subspan(layout.ConstraintVelocityError + constraint.FirstRow, constraint.RowCount));
                item["force_i"] = spanJson(frame.subspan(layout.JointForce + index * 2 * layout.Velocities, layout.Velocities));
                item["force_j"] = spanJson(frame.subspan(layout.JointForce + index * 2 * layout.Velocities + layout.Velocities, layout.Velocities));
                constraints.push_back(std::move(item));
            }
            result["constraints"] = std::move(constraints);
            Json springs = Json::array();
            for(uint32_t spring = 0; spring < info.SpringDampers.size(); ++spring)
            {
                Json item = Json::object();
                item["name"] = info.SpringDampers[spring].Name;
                item["id"] = info.SpringDampers[spring].Id.ToString();
                item["length"] = numberOrNull(frame[layout.SpringLength + spring]);
                item["rate"] = numberOrNull(frame[layout.SpringRate + spring]);
                item["force"] = numberOrNull(frame[layout.SpringForce + spring]);
                springs.push_back(std::move(item));
            }
            result["spring_dampers"] = std::move(springs);
            return true;
        }

        bool resultsSave(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            std::string error;
            if(!saveResults(*results, path, error))
            {
                return context.FailAt("path", ErrorFile, error);
            }
            context.Result()["path"] = path.string();
            context.Result()["samples"] = results->GetSampleCount();
            return true;
        }

        bool resultsChecksumCommand(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            //the bytes are written once: the number and the size are those of the same file
            std::vector<uint8_t> data;
            std::string error;
            if(!writeResults(*results, data, error))
            {
                return context.Fail(error);
            }
            context.Result()["sha256"] = sha256Hex(data);
            context.Result()["samples"] = results->GetSampleCount();
            context.Result()["bytes"] = static_cast<uint64_t>(data.size());
            return true;
        }

        bool resultsLoad(CommandContext& context)
        {
            if(isRunInProgress(context.GetSession()))
            {
                return context.Fail("a run is in progress, and its recording is what the results commands read: let it finish or sim.stop first");
            }
            const std::filesystem::path path = context.GetString("path");
            ResultsLoadResult loaded = loadResults(path);
            if(loaded.Loaded == nullptr)
            {
                return context.FailAt("path", ErrorFile, loaded.Error);
            }
            context.Result()["samples"] = loaded.Loaded->GetSampleCount();
            context.Result()["bodies"] = loaded.Loaded->GetInfo().Bodies.size();
            context.GetSession().SetResults(std::move(loaded.Loaded), true);
            return true;
        }

        bool resultsClear(CommandContext& context)
        {
            if(isRunInProgress(context.GetSession()))
            {
                return context.Fail("a run is in progress, and its recording is what the results commands read: let it finish or sim.stop first");
            }
            context.Result()["cleared"] = context.GetSession().GetResults() != nullptr;
            context.GetSession().SetResults(nullptr);
            return true;
        }

        bool resultsExportCsv(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const std::filesystem::path path = context.GetString("path");
            if(path.empty())
            {
                return context.FailParam("path", "must not be empty");
            }
            std::vector<std::string> names;
            if(const Json* signals = context.Find("signals"))
            {
                for(const Json& name : *signals)
                {
                    std::string text;
                    jsonToString(name, text);
                    names.push_back(std::move(text));
                }
            }
            const SignalCatalogue catalogue(results);
            std::string text;
            std::string error;
            if(!catalogue.WriteCsv(names, text, error))
            {
                return context.FailParam("signals", error);
            }
            if(!writeTextFile(path, text))
            {
                return context.FailAt("path", ErrorFile, "cannot write the file '" + path.string() + "'");
            }
            context.Result()["path"] = path.string();
            context.Result()["rows"] = results->GetSampleCount();
            context.Result()["columns"] = (names.empty() ? catalogue.GetSignals().size() - 1 : names.size()) + 1;
            context.Result()["bytes"] = text.size();
            return true;
        }

        // --- analysis ---

        // The samples a request asks for: those with a time from "from" to "to" (all by default), thinned out evenly
        // to at most "max_points".
        struct SampleRange
        {
            uint32_t First = 0;
            // samples in the range
            uint32_t Count = 0;
            // every Stride-th of them is returned
            uint32_t Stride = 1;
        };

        bool selectRange(CommandContext& context, const SimRecording& recording, bool thin, SampleRange& range)
        {
            const uint32_t samples = recording.GetSampleCount();
            if(samples == 0)
            {
                return context.Fail("the results hold no sample");
            }
            const double start = recording.GetTime(0);
            const double period = recording.GetSamplePeriod();
            //a time is matched to a sample within a thousandth of the sample period
            const double slack = 1e-3;
            uint32_t first = 0;
            uint32_t last = samples - 1;
            if(context.Find("from") != nullptr)
            {
                const double position = std::ceil((context.GetNumber("from") - start) / period - slack);
                if(position > static_cast<double>(samples - 1))
                {
                    return context.FailParam("from", "is after the last sample (t = " + formatDouble(recording.GetTime(samples - 1)) + ")");
                }
                first = static_cast<uint32_t>(std::max(position, 0.0));
            }
            if(context.Find("to") != nullptr)
            {
                const double position = std::floor((context.GetNumber("to") - start) / period + slack);
                if(position < static_cast<double>(first))
                {
                    return context.FailParam("to", "no sample lies between from and to");
                }
                last = static_cast<uint32_t>(std::min(position, static_cast<double>(samples - 1)));
            }
            range.First = first;
            range.Count = last - first + 1;
            range.Stride = 1;
            if(thin)
            {
                const int64_t maxPoints = context.GetInteger("max_points", DefaultPoints);
                if(maxPoints < 1 || maxPoints > MaxPointsPerRequest)
                {
                    return context.FailParam("max_points", "must be between 1 and " + std::to_string(MaxPointsPerRequest));
                }
                range.Stride = static_cast<uint32_t>((static_cast<uint64_t>(range.Count) + static_cast<uint64_t>(maxPoints) - 1) / static_cast<uint64_t>(maxPoints));
            }
            return true;
        }

        Json thinJson(const std::vector<double>& values, const SampleRange& range)
        {
            Json list = Json::array();
            for(uint32_t i = 0; i < range.Count; i += range.Stride)
            {
                list.push_back(numberOrNull(values[range.First + i]));
            }
            return list;
        }

        // The values of a range with their time, and what describes them: every analysis command that returns a
        // signal uses it.
        void writeSeries(const SignalCatalogue& catalogue, const std::vector<double>& values, const SampleRange& range, Json& result)
        {
            double low = 0.0;
            double high = 0.0;
            double sum = 0.0;
            double squares = 0.0;
            uint32_t finite = 0;
            //where the smallest and the largest value are (the first of equal ones), and the range's first and last
            uint32_t lowAt = 0;
            uint32_t highAt = 0;
            double first = 0.0;
            double last = 0.0;
            const std::vector<double> times = catalogue.GetTimes();
            for(uint32_t i = 0; i < range.Count; ++i)
            {
                const double value = values[range.First + i];
                if(!std::isfinite(value))
                {
                    continue;
                }
                if(finite == 0 || value < low)
                {
                    low = value;
                    lowAt = range.First + i;
                }
                if(finite == 0 || value > high)
                {
                    high = value;
                    highAt = range.First + i;
                }
                first = finite == 0 ? value : first;
                last = value;
                sum += value;
                squares += value * value;
                finite++;
            }
            result["count"] = range.Count;
            result["stride"] = range.Stride;
            result["time"] = thinJson(catalogue.GetTimes(), range);
            result["values"] = thinJson(values, range);
            result["min"] = finite > 0 ? Json(low) : Json(nullptr);
            result["max"] = finite > 0 ? Json(high) : Json(nullptr);
            result["mean"] = finite > 0 ? numberOrNull(sum / finite) : Json(nullptr);
            result["rms"] = finite > 0 ? numberOrNull(std::sqrt(squares / finite)) : Json(nullptr);
            result["t_min"] = finite > 0 && lowAt < times.size() ? numberOrNull(times[lowAt]) : Json(nullptr);
            result["t_max"] = finite > 0 && highAt < times.size() ? numberOrNull(times[highAt]) : Json(nullptr);
            result["first"] = finite > 0 ? Json(first) : Json(nullptr);
            result["last"] = finite > 0 ? Json(last) : Json(nullptr);
        }

        // The (name in the expression, signal) pairs of the "variables" parameter.
        bool readVariables(CommandContext& context, std::vector<std::pair<std::string, std::string>>& variables)
        {
            if(const Json* given = context.Find("variables"))
            {
                for(auto member = given->begin(); member != given->end(); ++member)
                {
                    std::string signal;
                    if(!jsonToString(member.value(), signal))
                    {
                        return context.FailParam("variables." + member.key().substr(0, 64), "expected the name of a signal");
                    }
                    variables.emplace_back(member.key(), std::move(signal));
                }
            }
            return true;
        }

        // The values of the signal a request names with "signal", or computes with "expression" and "variables".
        bool readSignal(CommandContext& context, const SignalCatalogue& catalogue, std::vector<double>& values, std::string& unit)
        {
            const bool hasSignal = context.Find("signal") != nullptr;
            const bool hasExpression = context.Find("expression") != nullptr;
            if(hasSignal == hasExpression)
            {
                return context.FailParam(hasSignal ? "expression" : "signal", "give either signal or expression");
            }
            if(hasSignal)
            {
                const std::string name = context.GetString("signal");
                const SignalInfo* signal = catalogue.Find(name);
                if(signal == nullptr)
                {
                    return context.FailParam("signal", "there is no signal '" + name.substr(0, 128) + "'; analysis.signals lists them");
                }
                values = catalogue.GetValues(*signal);
                unit = signal->Unit;
                return true;
            }
            std::vector<std::pair<std::string, std::string>> variables;
            if(!readVariables(context, variables))
            {
                return false;
            }
            std::string error;
            if(!catalogue.EvaluateExpression(context.GetString("expression"), variables, values, error))
            {
                return context.FailParam("expression", error);
            }
            unit = "none";
            return true;
        }

        bool analysisSignals(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const SignalCatalogue catalogue(results);
            const std::string object = context.GetString("object");
            const std::string kind = context.GetString("kind");
            const std::string property = context.GetString("property");
            Json list = Json::array();
            uint32_t matching = 0;
            for(const SignalInfo& signal : catalogue.GetSignals())
            {
                if((!object.empty() && signal.Object != object && signal.Id != object) || (!kind.empty() && signal.Kind != kind) || (!property.empty() && signal.Property != property))
                {
                    continue;
                }
                matching++;
                if(list.size() >= MaxSignalsListed)
                {
                    continue;
                }
                Json item = Json::object();
                item["name"] = signal.Name;
                item["object"] = signal.Object;
                item["id"] = signal.Id.empty() ? Json(nullptr) : Json(signal.Id);
                item["kind"] = signal.Kind;
                item["property"] = signal.Property;
                item["variable"] = signal.Variable;
                item["unit"] = signal.Unit;
                list.push_back(std::move(item));
            }
            context.Result()["count"] = matching;
            context.Result()["truncated"] = matching > list.size();
            context.Result()["signals"] = std::move(list);
            return true;
        }

        bool analysisSignal(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const SignalCatalogue catalogue(results);
            const std::string name = context.GetString("name");
            const SignalInfo* signal = catalogue.Find(name);
            if(signal == nullptr)
            {
                return context.FailParam("name", "there is no signal '" + name.substr(0, 128) + "'; analysis.signals lists them");
            }
            SampleRange range;
            if(!selectRange(context, *results, true, range))
            {
                return false;
            }
            context.Result()["name"] = signal->Name;
            context.Result()["unit"] = signal->Unit;
            writeSeries(catalogue, catalogue.GetValues(*signal), range, context.Result());
            return true;
        }

        bool analysisDerive(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const SignalCatalogue catalogue(results);
            std::vector<std::pair<std::string, std::string>> variables;
            if(!readVariables(context, variables))
            {
                return false;
            }
            std::vector<double> values;
            std::string error;
            if(!catalogue.EvaluateExpression(context.GetString("expression"), variables, values, error))
            {
                return context.FailParam("expression", error);
            }
            SampleRange range;
            if(!selectRange(context, *results, true, range))
            {
                return false;
            }
            writeSeries(catalogue, values, range, context.Result());
            return true;
        }

        bool analysisPoint(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            //a body of the results, by identifier or by a name only one of them has (the results may come from a file,
            //so the document's entities are not asked)
            const SimModelInfo& info = results->GetInfo();
            const std::string text = context.GetString("body");
            uint32_t body = 0;
            uint32_t matches = 0;
            for(uint32_t i = 0; i < info.Bodies.size(); ++i)
            {
                if(info.Bodies[i].Id.ToString() == text || info.Bodies[i].Name == text)
                {
                    body = i;
                    matches++;
                }
            }
            if(matches != 1)
            {
                const std::string quoted = "'" + text.substr(0, 64) + "'";
                return context.FailParam("body", matches == 0 ? "the results have no body " + quoted : std::to_string(matches) + " bodies of the results are named " + quoted + "; use the identifier");
            }
            const Json& position = *context.Find("position");
            Vec3 point(0.0);
            bool numbers = position.size() == 3;
            for(uint32_t i = 0; numbers && i < 3; ++i)
            {
                double value = 0.0;
                numbers = jsonToDouble(position[i], value) && std::isfinite(value);
                point[static_cast<int32_t>(i)] = value;
            }
            if(!numbers)
            {
                return context.FailParam("position", "expected three numbers [x, y, z]");
            }
            SampleRange range;
            if(!selectRange(context, *results, true, range))
            {
                return false;
            }
            PointKinematics kinematics;
            evaluatePoint(*results, body, point, kinematics);
            const SignalCatalogue catalogue(results);
            Json& result = context.Result();
            result["body"] = info.Bodies[body].Name;
            result["count"] = range.Count;
            result["stride"] = range.Stride;
            result["time"] = thinJson(catalogue.GetTimes(), range);
            const char* const axes[] = {"x", "y", "z"};
            Json positions = Json::object();
            Json velocities = Json::object();
            Json accelerations = Json::object();
            for(uint32_t axis = 0; axis < 3; ++axis)
            {
                positions[axes[axis]] = thinJson(kinematics.Position[axis], range);
                velocities[axes[axis]] = thinJson(kinematics.Velocity[axis], range);
                accelerations[axes[axis]] = thinJson(kinematics.Acceleration[axis], range);
            }
            result["position"] = std::move(positions);
            result["velocity"] = std::move(velocities);
            result["acceleration"] = std::move(accelerations);
            return true;
        }

        bool analysisFft(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            const SignalCatalogue catalogue(results);
            std::vector<double> values;
            std::string unit;
            if(!readSignal(context, catalogue, values, unit))
            {
                return false;
            }
            SpectrumOptions options;
            options.Window = WindowType::HANN;
            if(!findWindow(context.GetString("window", "hann"), options.Window))
            {
                return context.FailParam("window", "unknown window");
            }
            bool removeMean = true;
            if(const Json* given = context.Find("remove_mean"))
            {
                jsonToBool(*given, removeMean);
            }
            options.RemoveMean = removeMean;
            const int64_t maxBins = context.GetInteger("max_bins", DefaultBins);
            if(maxBins < 1 || maxBins > MaxBinsPerRequest)
            {
                return context.FailParam("max_bins", "must be between 1 and " + std::to_string(MaxBinsPerRequest));
            }
            const int64_t peakCount = context.GetInteger("peaks", DefaultPeaks);
            if(peakCount < 0 || peakCount > MaxPeaks)
            {
                return context.FailParam("peaks", "must be between 0 and " + std::to_string(MaxPeaks));
            }
            SampleRange range;
            if(!selectRange(context, *results, false, range))
            {
                return false;
            }
            Spectrum spectrum;
            std::string error;
            if(!computeSpectrum(std::span<const double>(values).subspan(range.First, range.Count), results->GetSamplePeriod(), options, spectrum, error))
            {
                return context.Fail(error + " (from and to choose a part of the run)");
            }
            const uint64_t bins = spectrum.Frequency.size();
            const uint64_t returned = std::min<uint64_t>(bins, static_cast<uint64_t>(maxBins));
            Json& result = context.Result();
            result["samples"] = spectrum.SampleCount;
            result["sample_period"] = results->GetSamplePeriod();
            result["resolution"] = spectrum.Resolution;
            result["window"] = std::string(getWindowName(options.Window));
            result["coherent_gain"] = spectrum.CoherentGain;
            result["bins"] = bins;
            result["truncated"] = returned < bins;
            result["frequency"] = spanJson(std::span<const double>(spectrum.Frequency).first(returned));
            result["amplitude"] = spanJson(std::span<const double>(spectrum.Amplitude).first(returned));
            result["phase"] = spanJson(std::span<const double>(spectrum.Phase).first(returned));
            //the largest local maxima of the amplitude over all bins (bin 0 is the mean, not an oscillation)
            std::vector<uint32_t> maxima;
            for(uint32_t k = 1; k < bins; ++k)
            {
                const bool aboveLeft = spectrum.Amplitude[k] > spectrum.Amplitude[k - 1];
                const bool aboveRight = k + 1 == bins || spectrum.Amplitude[k] >= spectrum.Amplitude[k + 1];
                if(aboveLeft && aboveRight)
                {
                    maxima.push_back(k);
                }
            }
            std::sort(maxima.begin(), maxima.end(), [&spectrum](uint32_t a, uint32_t b)
                      {
                          return spectrum.Amplitude[a] != spectrum.Amplitude[b] ? spectrum.Amplitude[a] > spectrum.Amplitude[b] : a < b;
                      });
            Json peaks = Json::array();
            for(uint32_t i = 0; i < maxima.size() && i < static_cast<uint32_t>(peakCount); ++i)
            {
                Json peak = Json::object();
                peak["bin"] = maxima[i];
                peak["frequency"] = spectrum.Frequency[maxima[i]];
                peak["amplitude"] = spectrum.Amplitude[maxima[i]];
                peak["phase"] = spectrum.Phase[maxima[i]];
                peaks.push_back(std::move(peak));
            }
            result["peaks"] = std::move(peaks);
            return true;
        }

        bool analysisEnergy(CommandContext& context)
        {
            const std::shared_ptr<SimRecording> results = requireResults(context);
            if(results == nullptr)
            {
                return false;
            }
            SampleRange range;
            if(!selectRange(context, *results, true, range))
            {
                return false;
            }
            const EnergySeries energy = computeEnergy(*results);
            const SignalCatalogue catalogue(results);
            double drift = 0.0;
            for(uint32_t i = 0; i < range.Count; ++i)
            {
                const double difference = std::fabs(energy.Balance[range.First + i] - energy.Balance[range.First]);
                //NaN (a sample without results) does not count
                drift = difference > drift ? difference : drift;
            }
            Json& result = context.Result();
            result["count"] = range.Count;
            result["stride"] = range.Stride;
            result["time"] = thinJson(catalogue.GetTimes(), range);
            result["kinetic"] = thinJson(energy.Kinetic, range);
            result["potential"] = thinJson(energy.Potential, range);
            result["elastic"] = thinJson(energy.Elastic, range);
            result["mechanical"] = thinJson(energy.Mechanical, range);
            result["dissipated"] = thinJson(energy.Dissipated, range);
            result["external_work"] = thinJson(energy.ExternalWork, range);
            result["balance"] = thinJson(energy.Balance, range);
            result["balance_drift"] = numberOrNull(drift);
            return true;
        }

        // Adds members to an object schema made by objectSchema.
        Json withMembers(Json schema, std::initializer_list<SchemaProperty> members)
        {
            for(const SchemaProperty& member : members)
            {
                schema["properties"][member.Name] = member.Schema;
                if(member.Required)
                {
                    schema["required"].push_back(member.Name);
                }
            }
            return schema;
        }
    }

    void registerSimCommands(CommandRegistry& registry)
    {
        const auto numberList = [](std::string_view description)
        {
            return arraySchema(anySchema("Number, or null where there is no finite value."), description);
        };
        const Json status = objectSchema({{"state", enumSchema({"idle", "paused", "running", "finished", "failed"}, "State of the run: idle (none), paused, running (advancing with the frames), finished (at the end time), failed.")},
                                          {"time", numberSchema("Simulated time.")},
                                          {"steps", integerSchema("Steps taken since the start.")},
                                          {"total_steps", integerSchema("Steps of the whole run: end time / step size, or 0 while infinite play is enabled.")},
                                          {"step_size", anySchema("Step size of the run, or null without a run.")},
                                          {"end_time", anySchema("End time of the run, or null without a run.")},
                                          {"speed", numberSchema("Real-time factor used by sim.advance.")},
                                          {"infinite", booleanSchema("True if infinite play is enabled (runs continuously past end time).")},
                                          {"recording", booleanSchema("True if simulation steps and contact events are currently being recorded.")},
                                          {"recording_full", booleanSchema("True if recording auto-paused during an infinite run because the recording buffer or contact log reached its limit.")},
                                          {"failure", anySchema("Why the run failed, or null.")},
                                          {"samples", integerSchema("Steps recorded so far.")},
                                          {"record_every", integerSchema("Every n-th step is recorded (1: every step).")},
                                          {"memory_bytes", integerSchema("Memory the recording uses.")},
                                          {"memory_limit", integerSchema("Memory the recording may use.")},
                                          {"collision_world", booleanSchema("True if the run has a collision world: the scene had an enabled collider when it started, and physics was not switched off.")},
                                          {"colliders", integerSchema("Colliders of the run's collision world.")},
                                          {"contacts", integerSchema("Pairs of colliders that touch at the current step (physics.contacts lists them).")},
                                          {"contact_events", integerSchema("Contact events recorded so far: the begin and the end of every contact (physics.events lists them).")},
                                          {"scripts", integerSchema("Script instances of the run: the entities whose Script component runs a file (0 without a run, and for a run without scripts).")},
                                          {"script_failure", anySchema("null, or the script error that stopped the run, in parts: kind (syntax, load, runtime, argument, budget, memory), script (the file), entity (identifier or null), entity_name, function (the callback, or chunk), "
                                                                       "file and line (where it was raised; empty and 0 if unknown), message. failure has the same as one line.")},
                                          {"outputs", arraySchema(objectSchema({{"name", stringSchema("Name of the external output block.")},
                                                                                {"kind", stringSchema("Kind of external output block (file_output, ...).")},
                                                                                {"enabled", booleanSchema("True if external outputs are enabled for this run.")},
                                                                                {"connected", booleanSchema("True while the output target is open/connected.")},
                                                                                {"target", stringSchema("Configured output target (file path, endpoint, etc.).")},
                                                                                {"format", stringSchema("Wire format (csv, tsv, json_object, json_array, binary_f64, binary_f32).")},
                                                                                {"channels", integerSchema("Total combined scalar channels emitted per sample.")},
                                                                                {"sent", integerSchema("Samples written to the target.")},
                                                                                {"bytes", integerSchema("Total formatted/written bytes.")},
                                                                                {"dropped", integerSchema("Samples dropped due to disabled outputs or I/O errors.")},
                                                                                {"last_error", stringSchema("Last I/O error message, or empty.")}}),
                                                                  "Live telemetry for all external signal output blocks in the run.")}});
        const Json scriptsParam = booleanSchema("False: the run is started without its Script components (default true).");
        const Json externalOutputsParam = booleanSchema("False: external signal output blocks (file_output, ...) do not write to disk/network/serial while still updating formatted byte telemetry (default true).");
        const Json infiniteParam = booleanSchema("True: run continuously past end time without stopping (inherits the session's infinite option when omitted, default false).");
        const Json recordParam = booleanSchema("False: run without recording time-history samples or contact events for O(1) memory (inherits the session's record option when omitted, default true).");
        const Json scriptInstructionsParam = integerSchema("Most instructions of the Lua virtual machine one callback of a script may execute (default 10000000, from 1000 to 1099511627776); a callback that needs more stops the run as failed.");
        const Json scriptMemoryParam = numberSchema("Memory the run's Lua state may use, in MiB (default 64, from 1 to 1024); a script that needs more stops the run as failed.");
        const Json physicsParam = booleanSchema("False: the run has no collision world even if the scene has colliders: no contacts, no events, no contact forces (default true).");
        const Json eventLimitParam = integerSchema("Most contact events the run records (default 262144, at most 4194304); a run that would record more stops as failed.");
        const Json stateParam = anySchema("Optional simulation state override for t = 0: snapshot UUID, snapshot name, \"model\", or null for Model definition. Omitted uses the model's active StartState.");
        const Json staleMember = booleanSchema("True if the model was changed after this run started: the run and its results are those of the older model. The run is not started again without being asked: sim.start does that.");
        const Json warningMember = anySchema("null, or - when stale is true - one sentence that says so and names sim.start.");
        const Json stepped = withMembers(status, {{"steps_taken", integerSchema("Steps taken by this request.")},
                                                  {"finished", booleanSchema("True if the run is at its end time.")},
                                                  {"budget_reached", booleanSchema("True if the request ended at its own bound with the run not finished: send it again to continue.")},
                                                  {"stale", staleMember},
                                                  {"warning", warningMember}});
        const Json rangeFrom = numberSchema("Only samples at or after this time.");
        const Json rangeTo = numberSchema("Only samples at or before this time.");
        const Json maxPoints = integerSchema("Most values returned per list (default 1000, at most 100000); if the range has more samples, every n-th is returned.");
        const Json series = objectSchema({{"count", integerSchema("Samples in the range.")},
                                          {"stride", integerSchema("Every n-th sample of the range is returned (1: all).")},
                                          {"time", numberList("Times of the returned samples.")},
                                          {"values", numberList("Values at those times; null where a value is not finite.")},
                                          {"min", anySchema("Smallest value of the range (all its samples), or null if none is finite.")},
                                          {"max", anySchema("Largest value of the range.")},
                                          {"mean", anySchema("Mean of the range.")},
                                          {"rms", anySchema("Root mean square of the range.")},
                                          {"t_min", anySchema("Time of the smallest value (the first, if several samples have it).")},
                                          {"t_max", anySchema("Time of the largest value.")},
                                          {"first", anySchema("The value of the range's first sample that is finite: with all its digits, whatever max_points is.")},
                                          {"last", anySchema("The value of the range's last sample that is finite: the end value of a run.")}});
        const Json axes = objectSchema({{"x", numberList("The x components, world frame.")}, {"y", numberList("The y components.")}, {"z", numberList("The z components (0 in a planar model).")}}, "One list per axis.");

        registry.Register({"sim.validate",
                           "Checks whether the scene is a model that can be simulated, and counts its degrees of freedom. On top of scene.validate: exactly one ground body; no spatial kinematic analysis (msim-core cannot do it); as many constraint equations as "
                           "coordinates for a kinematic analysis and not more for a dynamic one; fixed joints to the ground only; joints with their axes; no coordinate driven twice. A valid model is built and evaluated at its start, which adds warnings if it does not "
                           "start assembled or its start velocities do not fit its joints and drivers. The colliders are checked as physics.validate checks them (an error there is an error here), and a valid model with colliders gets the warnings a start "
                           "gives about a penalty response whose stiffness or damping is too high for the body's mass and the step size. The Script components are checked as script.validate checks them without parameters: a file that is missing or does not load "
                           "and a field of another kind than the script declares are errors, and the model is then not valid (its run would start and fail at once). The signal blocks are planned as a start plans them: a loop of links without an integrator or a low-pass, a source whose entity has no such signal and more than 1024 blocks are errors.",
                           objectSchema({}),
                           objectSchema({{"valid", booleanSchema("True if the model can be simulated (warnings allowed).")},
                                         {"errors", integerSchema("Number of errors.")},
                                         {"warnings", integerSchema("Number of warnings.")},
                                         {"issues", arraySchema(objectSchema({{"severity", enumSchema({"error", "warning"}, "Kind of issue.")},
                                                                              {"entity", entityOrNullSchema("Identifier of the entity, or null for the settings and the model as a whole.")},
                                                                              {"name", anySchema("Name of the entity, or null.")},
                                                                              {"component", stringSchema("Component name; may be empty.")},
                                                                              {"field", stringSchema("Field name; may be empty.")},
                                                                              {"message", stringSchema("What is wrong.")}}),
                                                                "The issues: those of scene.validate, then those of the model, then those of the colliders, then those of the Script components.")},
                                         {"bodies", integerSchema("Bodies, the ground included.")},
                                         {"coordinates", integerSchema("Coordinates: 3 per body in a planar model, 6 in a spatial one.")},
                                         {"joints", integerSchema("Joints.")},
                                         {"drivers", integerSchema("Drivers.")},
                                         {"spring_dampers", integerSchema("Enabled spring-dampers.")},
                                         {"points", integerSchema("Points of interest.")},
                                         {"constraint_equations", integerSchema("Constraint equations of the ground, the joints and the drivers.")},
                                         {"degrees_of_freedom", integerSchema("Coordinates minus constraint equations.")},
                                         {"explanation", stringSchema("The count in words, and what it means for the kind of analysis.")},
                                         {"initial_constraint_error", anySchema("Largest violation of a constraint equation at the start (0 if the model was not built).")},
                                         {"initial_velocity_error", anySchema("Largest violation of the velocity form of a constraint equation at the start.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           simValidate});
        registry.Register({"sim.start",
                           "Starts a run of the document's model at time 0, paused, in place of any run there is. The run works on a copy of the scene: the document is not changed by it, and later edits do not reach it. Every step is recorded; if the steps to the end "
                           "time do not fit the memory limit, only every n-th step is recorded (record_every in the result). If the scene has an enabled collider the run gets a collision world: contacts are found with every step, and their begin and end are "
                           "recorded. Every entity with an enabled Script component that names a file gets its script instance (docs/lua-api.md); the files are read from the document's directory (the working directory while the document has no file). A script that fails "
                           "when the run begins does not refuse the start: the run exists in state failed, with failure and script_failure set. Fails, leaving things as they are, if the model is not valid or a collider cannot be built.",
                           objectSchema({{"memory_limit_mb", numberSchema("Memory the recording may use, in MiB (default 256, from 0.0625 to 1024)."), false},
                                         {"record_every", integerSchema("Record every n-th step (default 1); raised if the run would not fit the memory limit."), false},
                                         {"physics", physicsParam, false},
                                         {"contact_event_limit", eventLimitParam, false},
                                         {"scripts", scriptsParam, false},
                                         {"script_instructions", scriptInstructionsParam, false},
                                         {"script_memory_mb", scriptMemoryParam, false},
                                         {"external_outputs", externalOutputsParam, false},
                                         {"infinite", infiniteParam, false},
                                         {"record", recordParam, false},
                                         {"state", stateParam, false}}),
                           withMembers(status, {{"warnings", arraySchema(stringSchema("Warning."), "The warnings of sim.validate.")}, {"degrees_of_freedom", integerSchema("Degrees of freedom of the model.")}}),
                           CommandEffect::SESSION,
                           example(R"({"record_every": 1})"),
                           simStart});
        registry.Register({"sim.step",
                           "Takes steps of the run and leaves it paused. Needs a run (sim.start). Stops at the end time.",
                           objectSchema({{"steps", integerSchema("Steps to take (default 1, at most 1000000)."), false}}),
                           stepped,
                           CommandEffect::SESSION,
                           example(R"({"steps": 10})"),
                           simStep});
        registry.Register({"sim.run",
                           "Runs to the end time, starting a run first if there is none. A run that exists is continued, or returned as it is when it has finished - also when the model was changed since it started: the result then has stale set and a warning. A request is bounded: it ends after max_steps steps or max_seconds of computing time, whichever comes first, with budget_reached set (including when infinite is true, so infinite runs stop cleanly at the request budget); sending it again continues the same run, "
                           "and the results do not depend on where requests ended. physics, contact_event_limit, scripts, script_instructions, script_memory_mb, external_outputs, infinite and record are those of sim.start: they are used when this request starts the run and mean nothing for a run that exists.",
                           objectSchema({{"max_steps", integerSchema("Most steps this request takes (default 100000, at most 1000000)."), false},
                                         {"max_seconds", numberSchema("Most computing time of this request in seconds (default 10, at most 600)."), false},
                                         {"physics", physicsParam, false},
                                         {"contact_event_limit", eventLimitParam, false},
                                         {"scripts", scriptsParam, false},
                                         {"script_instructions", scriptInstructionsParam, false},
                                         {"script_memory_mb", scriptMemoryParam, false},
                                         {"external_outputs", externalOutputsParam, false},
                                         {"infinite", infiniteParam, false},
                                         {"record", recordParam, false},
                                         {"state", stateParam, false}}),
                           stepped,
                           CommandEffect::SESSION,
                           example(R"({"max_steps": 1000})"),
                           simRun});
        registry.Register({"sim.play", "Lets the run advance with the frames (sim.advance), at the real-time factor. Needs a run that is not at its end.", objectSchema({}), withMembers(status, {{"stale", staleMember}, {"warning", warningMember}}), CommandEffect::SESSION, example("{}"), simPlay});
        registry.Register({"sim.pause", "Pauses the run where it is. Needs a run.", objectSchema({}), status, CommandEffect::SESSION, example("{}"), simPause});
        registry.Register({"sim.advance",
                           "What a frame does for a run that is playing: takes the steps that the frame's time is worth at the real-time factor (at most 2000; what a frame would need beyond that is dropped). Does nothing while the run is paused. Needs a run.",
                           objectSchema({{"seconds", numberSchema("Frame time in seconds.")}}),
                           stepped,
                           CommandEffect::SESSION,
                           example(R"({"seconds": 0.016})"),
                           simAdvance});
        registry.Register({"sim.set_speed",
                           "Sets the real-time factor: simulated seconds per second of frame time while the run plays.",
                           objectSchema({{"factor", numberSchema("The factor, from 0.001 to 1000 (1: real time).")}}),
                           objectSchema({{"speed", numberSchema("The factor now.")}}),
                           CommandEffect::SESSION,
                           example(R"({"factor": 2.0})"),
                           simSetSpeed});
        registry.Register({"sim.set_options",
                           "Sets infinite play and/or sample recording options for the session and, when a run is active, toggles them live on the running simulation. Turning infinite off after passing end time finishes the run; toggling recording off stops storing samples without discarding previously recorded samples.",
                           objectSchema({{"infinite", booleanSchema("True: run continuously past end time without stopping."), false},
                                         {"record", booleanSchema("True: record time-history samples and contact events; false: run with O(1) memory."), false}}),
                           objectSchema({{"infinite", booleanSchema("Whether infinite play is currently enabled.")},
                                         {"recording", booleanSchema("Whether recording is currently enabled.")},
                                         {"recording_full", booleanSchema("True if recording auto-paused in infinite mode because the buffer reached its limit.")}}),
                           CommandEffect::SESSION,
                           example(R"({"infinite": false, "record": true})"),
                           simSetOptions});
        registry.Register({"sim.set_parameter",
                           "Changes a parameter of the settings in the run, from the current state on, as a script's sim.set_parameter does: every driver's expression uses the new value from the next step, and so does every field bound to the parameter (the Bindings component) whose binding is run - a body's force and torque, a spring-damper's free "
                           "length, stiffness, damping and actuator force. Fields whose binding is start (a mass, an initial velocity, a joint's length) keep the value the run started with. The document is not changed; sim.reset puts the run's values back. Refused, with nothing changed, if the run has no such parameter or the value would put a bound field "
                           "out of its range. Needs a run that has not failed.",
                           objectSchema({{"name", stringSchema("The parameter's name.")}, {"value", numberSchema("The new value (finite).")}}),
                           objectSchema({{"parameter", stringSchema("The parameter.")},
                                         {"value", numberSchema("Its value now.")},
                                         {"applied", integerSchema("Bound fields that follow the new value from the next step on.")},
                                         {"at_start", integerSchema("Bound fields that keep their start value (their binding is start).")},
                                         {"step", integerSchema("The step the run is at: the change acts from it to the next.")},
                                         {"time", numberSchema("The run's time.")}}),
                           CommandEffect::SESSION,
                           example(R"({"name": "omega", "value": 3.0})"),
                           simSetParameter});
        registry.Register({"sim.stop", "Ends the run. Its results stay for the results and analysis commands.", objectSchema({}), objectSchema({{"stopped", booleanSchema("False if there was no run.")}}), CommandEffect::SESSION, example("{}"), simStop});
        registry.Register({"sim.reset", "Takes the run back to time 0, paused, with the model as it was started (later edits of the document are not in it; sim.start takes them). The recording starts again. Needs a run.", objectSchema({}), status, CommandEffect::SESSION, example("{}"), simReset});
        registry.Register({"sim.status", "Returns the state of the run.", objectSchema({}), status, CommandEffect::READ_ONLY, example("{}"), simStatus});
        registry.Register({"sim.transform",
                           "Returns the transform of an entity in the run's copy of the scene at the current time: bodies are where the simulation has them, and their children follow. Needs a run.",
                           objectSchema({{"entity", entitySchema("The entity.")}}),
                           objectSchema({{"time", numberSchema("Simulated time.")},
                                         {"position", arraySchema(anySchema("Number."), "The local position [x, y, z].")},
                                         {"rotation", arraySchema(anySchema("Number."), "The local rotation as a quaternion [w, x, y, z].")},
                                         {"scale", arraySchema(anySchema("Number."), "The local scale [x, y, z].")},
                                         {"world_position", arraySchema(anySchema("Number."), "The world position [x, y, z].")},
                                         {"world_matrix", arraySchema(anySchema("Number."), "The 4x4 world matrix, 16 numbers, column by column.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "crank"})"),
                           simTransform});

        registry.Register({"results.info",
                           "Describes the results: those of the current or last run, or of a loaded results file.",
                           objectSchema({}),
                           objectSchema({{"samples", integerSchema("Recorded steps.")},
                                         {"time_start", anySchema("Time of the first sample, or null if there is none.")},
                                         {"time_end", anySchema("Time of the last sample.")},
                                         {"sample_period", numberSchema("Time between two samples.")},
                                         {"record_every", integerSchema("Simulation steps between two samples.")},
                                         {"step_size", numberSchema("Step size of the run.")},
                                         {"dimension", enumSchema({"planar", "spatial"}, "Kind of model.")},
                                         {"analysis", enumSchema({"kinematic", "dynamic"}, "Kind of analysis.")},
                                         {"bodies", integerSchema("Bodies, the ground included.")},
                                         {"constraints", integerSchema("Constraints: the ground's fixed joint, the joints and the drivers.")},
                                         {"constraint_equations", integerSchema("Their equations.")},
                                         {"spring_dampers", integerSchema("Spring-dampers.")},
                                         {"points", integerSchema("Points of interest.")},
                                         {"values_per_sample", integerSchema("Numbers recorded per step.")},
                                         {"memory_bytes", integerSchema("Memory the samples use.")},
                                         {"invalid_samples", integerSchema("Samples whose results msim-core could not evaluate (their values are null).")},
                                         {"from_run", booleanSchema("True for the recording of the current or last run, false for a loaded file.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           resultsInfo});
        const Json perBody = objectSchema({{"name", stringSchema("Name of the entity.")},
                                           {"id", stringSchema("Identifier of the entity.")},
                                           {"position", numberList("The coordinates: x, y, phi (planar) or x, y, z, e0, e1, e2, e3 (spatial).")},
                                           {"velocity", numberList("Their rates: x, y, phi (planar) or x, y, z and the angular velocity in body coordinates (spatial).")},
                                           {"acceleration", numberList("The accelerations, as the velocities.")},
                                           {"applied_force", numberList("Force and moment of the body's own forces and the spring-dampers: fx, fy, tz (planar) or fx, fy, fz, tx, ty, tz with the moment in body coordinates (spatial).")},
                                           {"constraint_force", numberList("Force and moment of all joints on the body, at its origin; mass times acceleration is applied plus constraint force.")}});
        const Json perConstraint = objectSchema({{"name", stringSchema("Name of the entity.")},
                                                 {"id", stringSchema("Identifier of the entity.")},
                                                 {"kind", enumSchema({"ground", "joint", "driver"}, "The ground's fixed joint, a joint or a driver.")},
                                                 {"multipliers", numberList("Lagrange multipliers, one per constraint equation.")},
                                                 {"constraint_error", numberList("Values of the constraint equations (0 when satisfied).")},
                                                 {"constraint_velocity_error", numberList("Values of their velocity form.")},
                                                 {"force_i", numberList("The constraint's force and moment on its body i, at the body's origin.")},
                                                 {"force_j", numberList("The same on its body j; zeros for a driver and the ground's joint.")}});
        const Json perSpring = objectSchema({{"name", stringSchema("Name of the entity.")}, {"id", stringSchema("Identifier of the entity.")}, {"length", anySchema("Length.")}, {"rate", anySchema("Rate of the length.")}, {"force", anySchema("Force; positive pushes the points apart.")}});
        registry.Register({"results.sample",
                           "Returns everything recorded for one step: by index, or the sample nearest to a time; the last sample without either.",
                           objectSchema({{"index", integerSchema("Index of the sample, from 0."), false}, {"time", numberSchema("A time; the nearest sample is returned."), false}}),
                           objectSchema({{"index", integerSchema("Index of the sample.")},
                                         {"time", numberSchema("Its time.")},
                                         {"bodies", arraySchema(perBody, "The bodies in model order; the first is the ground.")},
                                         {"constraints", arraySchema(perConstraint, "The constraints in model order.")},
                                         {"spring_dampers", arraySchema(perSpring, "The spring-dampers in model order.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"time": 0.5})"),
                           resultsSample});
        registry.Register({"results.save",
                           "Writes the results as a results file (.msimres): the description of the simulated model and every sample, in a binary form with checksums.",
                           objectSchema({{"path", pathSchema("The file to write.")}}),
                           objectSchema({{"path", stringSchema("The file that was written.")}, {"samples", integerSchema("Samples written.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank.msimres"})"),
                           resultsSave});
        registry.Register({"results.checksum",
                           "Returns the identity of the results: the SHA-256 of the results file (.msimres) they are written as. It is the number sha256sum prints for the file results.save writes, and the number an exported program prints as results_sha256 "
                           "when it is run with --verify: two runs gave the same results, bit for bit, exactly if the numbers are the same.",
                           objectSchema({}),
                           objectSchema({{"sha256", stringSchema("The SHA-256 of the results file's bytes: 64 lower-case hexadecimal digits.")}, {"samples", integerSchema("Samples of the results.")}, {"bytes", integerSchema("Size of the results file in bytes.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           resultsChecksumCommand});
        registry.Register({"results.export_csv",
                           "Writes signals of the results as a CSV file: a header line, then one line per sample, numbers with all their digits. Without a list of signals every signal is written.",
                           objectSchema({{"path", pathSchema("The file to write.")}, {"signals", arraySchema(stringSchema("Signal name."), "The signals to write, in this order after the time (default: all)."), false}}),
                           objectSchema({{"path", stringSchema("The file that was written.")}, {"rows", integerSchema("Lines after the header.")}, {"columns", integerSchema("Columns, the time included.")}, {"bytes", integerSchema("Size of the file.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank.csv", "signals": ["crank.position.phi", "slider.position.x"]})"),
                           resultsExportCsv});
        registry.Register({"results.load",
                           "Makes the content of a results file (.msimres) the results. Not while a run is in progress (paused or running). If the file cannot be read the results stay as they are.",
                           objectSchema({{"path", pathSchema("The file to read.")}}),
                           objectSchema({{"samples", integerSchema("Samples loaded.")}, {"bodies", integerSchema("Bodies of the simulated model.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "slider_crank.msimres"})"),
                           resultsLoad});
        registry.Register({"results.clear", "Forgets the results. Not while a run is in progress (paused or running).", objectSchema({}), objectSchema({{"cleared", booleanSchema("False if there were none.")}}), CommandEffect::SESSION, example("{}"), resultsClear});

        registry.Register({"analysis.signals",
                           "Lists the signals of the results: every quantity over time, named \"<object>.<property>.<variable>\" (and \"time\"). An object is an entity's name, or its identifier if the name is not unique; \"system\" has the energies.",
                           objectSchema({{"object", stringSchema("Only signals of this object (name or identifier)."), false},
                                         {"kind", enumSchema({"system", "body", "joint", "driver", "spring_damper", "point"}, "Only signals of objects of this kind."), false},
                                         {"property", stringSchema("Only signals of this property."), false}}),
                           objectSchema({{"count", integerSchema("Matching signals.")},
                                         {"truncated", booleanSchema("True if there are more than the 10000 that are listed.")},
                                         {"signals", arraySchema(objectSchema({{"name", stringSchema("The signal's name.")},
                                                                               {"object", stringSchema("The object.")},
                                                                               {"id", anySchema("Identifier of the object's entity, or null for the system.")},
                                                                               {"kind", stringSchema("Kind of object.")},
                                                                               {"property", stringSchema("The property.")},
                                                                               {"variable", stringSchema("The variable.")},
                                                                               {"unit", stringSchema("What the values measure: time, length, angle, velocity, angular_velocity, acceleration, angular_acceleration, force, torque, energy, power or none.")}}),
                                                                 "The signals in model order.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"object": "crank"})"),
                           analysisSignals});
        registry.Register({"analysis.signal",
                           "Returns the values of a signal over time, with minimum, maximum, mean and root mean square.",
                           objectSchema({{"name", stringSchema("The signal's name (analysis.signals).")}, {"from", rangeFrom, false}, {"to", rangeTo, false}, {"max_points", maxPoints, false}}),
                           withMembers(series, {{"name", stringSchema("The signal's name.")}, {"unit", stringSchema("What the values measure.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"name": "slider.position.x", "max_points": 50})"),
                           analysisSignal});
        registry.Register({"analysis.derive",
                           "Evaluates an expression sample by sample: t is the time, each variable a signal, and the parameters of the run's settings can be used. The expression language is that of the drivers.",
                           objectSchema({{"expression", stringSchema("The expression.")}, {"variables", mapSchema("Names used in the expression, each with the name of the signal it stands for (at most 16)."), false}, {"from", rangeFrom, false}, {"to", rangeTo, false}, {"max_points", maxPoints, false}}),
                           series,
                           CommandEffect::READ_ONLY,
                           example(R"json({"expression": "x - 0.1*cos(phi)", "variables": {"x": "slider.position.x", "phi": "crank.position.phi"}, "max_points": 50})json"),
                           analysisDerive});
        registry.Register({"analysis.point",
                           "Computes position, velocity and acceleration of any point fixed to a body from the recorded motion, without simulating again.",
                           objectSchema({{"body", stringSchema("A body of the results: its identifier or its name.")}, {"position", arraySchema(numberSchema("Coordinate."), "The point in body coordinates [x, y, z].")}, {"from", rangeFrom, false}, {"to", rangeTo, false}, {"max_points", maxPoints, false}}),
                           objectSchema({{"body", stringSchema("Name of the body.")},
                                         {"count", integerSchema("Samples in the range.")},
                                         {"stride", integerSchema("Every n-th sample of the range is returned.")},
                                         {"time", numberList("Times of the returned samples.")},
                                         {"position", axes},
                                         {"velocity", axes},
                                         {"acceleration", axes}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"body": "rod", "position": [0.15, 0.0, 0.0], "max_points": 50})"),
                           analysisPoint});
        registry.Register({"analysis.fft",
                           "Computes the single-sided amplitude and phase spectrum of a signal, or of an expression over signals. A sine of amplitude A appears with amplitude A (the window's gain is divided out); the phase is that of a cosine. Takes at most 1048576 "
                           "samples (from and to choose a part).",
                           objectSchema({{"signal", stringSchema("The signal's name."), false},
                                         {"expression", stringSchema("An expression instead of a signal, as in analysis.derive."), false},
                                         {"variables", mapSchema("The expression's variables."), false},
                                         {"window", enumSchema({"rectangular", "hann", "hamming", "blackman", "flat_top"}, "Window function (default hann)."), false},
                                         {"remove_mean", booleanSchema("Subtract the mean first (default true)."), false},
                                         {"from", rangeFrom, false},
                                         {"to", rangeTo, false},
                                         {"max_bins", integerSchema("Most bins returned, from frequency 0 up (default 512, at most 65536)."), false},
                                         {"peaks", integerSchema("Number of peaks reported (default 5, at most 100)."), false}}),
                           objectSchema({{"samples", integerSchema("Samples analysed.")},
                                         {"sample_period", numberSchema("Time between two samples.")},
                                         {"resolution", numberSchema("Frequency distance of two bins: 1 / (samples * sample period).")},
                                         {"window", stringSchema("The window used.")},
                                         {"coherent_gain", numberSchema("The window's mean, by which the amplitudes were divided.")},
                                         {"bins", integerSchema("Bins of the whole spectrum: samples / 2 + 1.")},
                                         {"truncated", booleanSchema("True if fewer bins are returned than the spectrum has.")},
                                         {"frequency", numberList("Frequencies of the returned bins, in cycles per time unit.")},
                                         {"amplitude", numberList("Amplitudes.")},
                                         {"phase", numberList("Phases in radians.")},
                                         {"peaks", arraySchema(objectSchema({{"bin", integerSchema("Index of the bin.")}, {"frequency", numberSchema("Its frequency.")}, {"amplitude", numberSchema("Its amplitude.")}, {"phase", numberSchema("Its phase.")}}),
                                                               "The largest local maxima of the amplitude over the whole spectrum (without bin 0), largest first.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"signal": "slider.position.x", "window": "hann", "max_bins": 32})"),
                           analysisFft});
        registry.Register({"analysis.energy",
                           "Returns the energy of the model over time: kinetic, potential (of the bodies' constant forces), elastic (of the spring-dampers), their sum, what the dampers dissipated, the work the drivers put in, and the balance mechanical + dissipated - "
                           "external work, which stays constant up to the error of the integration.",
                           objectSchema({{"from", rangeFrom, false}, {"to", rangeTo, false}, {"max_points", maxPoints, false}}),
                           objectSchema({{"count", integerSchema("Samples in the range.")},
                                         {"stride", integerSchema("Every n-th sample of the range is returned.")},
                                         {"time", numberList("Times of the returned samples.")},
                                         {"kinetic", numberList("Kinetic energy of the bodies.")},
                                         {"potential", numberList("Potential of the bodies' constant forces, their weight included.")},
                                         {"elastic", numberList("Energy of the spring-dampers' springs and constant actuator forces.")},
                                         {"mechanical", numberList("Kinetic + potential + elastic.")},
                                         {"dissipated", numberList("Energy the dampers have taken out since the start of the run.")},
                                         {"external_work", numberList("Work the drivers have put in since the start of the run.")},
                                         {"balance", numberList("Mechanical + dissipated - external work.")},
                                         {"balance_drift", anySchema("Largest change of the balance from the first sample of the range.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"max_points": 50})"),
                           analysisEnergy});
    }
}
