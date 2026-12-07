#include "player.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#include "mse/core/json.h"
#include "mse/core/log.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scenefile.h"
#include "mse/script/scripthost.h"

namespace mse::runtime
{
    namespace
    {
        // The version of the description this program reads.
        constexpr int64_t PackInfoVersion = 1;

        // "<pack>: the entry '.msimpak/info.json': <what>"
        std::string infoError(const PackReader& pack, const std::string& what)
        {
            return pack.GetName() + ": the entry '" + std::string(PackInfoName) + "': " + what;
        }

        // A member of the description that must be there; nullptr with `error` otherwise.
        const Json* findMember(const PackReader& pack, const Json& json, const char* name, std::string& error)
        {
            const Json* member = jsonFind(json, name);
            if(member == nullptr)
            {
                error = infoError(pack, std::string("the member '") + name + "' is missing");
            }
            return member;
        }

        bool readString(const PackReader& pack, const Json& json, const char* name, std::string& value, std::string& error)
        {
            const Json* member = findMember(pack, json, name, error);
            if(member == nullptr)
            {
                return false;
            }
            if(!jsonToString(*member, value))
            {
                error = infoError(pack, std::string("the member '") + name + "' must be a string, not " + std::string(getJsonTypeName(*member)));
                return false;
            }
            return true;
        }

        // A whole number from `lowest` to `highest`.
        bool readInteger(const PackReader& pack, const Json& json, const char* name, int64_t lowest, int64_t highest, int64_t& value, std::string& error)
        {
            const Json* member = findMember(pack, json, name, error);
            if(member == nullptr)
            {
                return false;
            }
            if(!jsonToInt(*member, value))
            {
                error = infoError(pack, std::string("the member '") + name + "' must be a whole number, not " + std::string(getJsonTypeName(*member)));
                return false;
            }
            if(value < lowest || value > highest)
            {
                error = infoError(pack, std::string("the member '") + name + "' must be between " + std::to_string(lowest) + " and " + std::to_string(highest) + ", not " + std::to_string(value));
                return false;
            }
            return true;
        }

        // The file a reference names: without the "#texture<N>" of a glTF file's texture.
        std::string_view filePart(std::string_view reference)
        {
            const uint64_t marker = reference.rfind(TextureMarker);
            return marker == std::string_view::npos ? reference : reference.substr(0, marker);
        }

        // A warning for every asset the scene names and the pack does not hold (an export with allow_missing):
        // the scene is played without it, as the editor shows a model whose file is gone.
        void warnMissingAssets(const Scene& scene, const PackFileSource& files)
        {
            uint32_t warnings = 0;
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                for(const ComponentInfo& component : getComponentTable())
                {
                    const void* data = component.Singleton ? nullptr : scene.GetComponent(entity, component);
                    // a script file that is missing fails the run with the script host's line
                    if(data == nullptr || std::string_view(component.Name) == "Script" || std::string_view(component.Name) == "Block")
                    {
                        continue;
                    }
                    for(const FieldInfo& field : component.Fields)
                    {
                        if(field.Type != FieldType::ASSET)
                        {
                            continue;
                        }
                        const FieldValue value = field.Get(data);
                        const std::string* reference = std::get_if<std::string>(&value);
                        if(reference == nullptr || reference->empty() || reference->rfind(PrimitivePrefix, 0) == 0)
                        {
                            continue;
                        }
                        if(files.Stat(filePart(*reference)).Status == FileStatus::OK)
                        {
                            continue;
                        }
                        if(warnings == MaxMissingAssetWarnings)
                        {
                            logWarn("runtime", "more assets are not in the pack; no further lines");
                            return;
                        }
                        ++warnings;
                        logWarn("runtime", "entity '{}' ({}.{}): the file '{}' is not in the pack", scene.GetName(entity), component.Name, field.Name, filePart(*reference));
                    }
                }
            }
        }

        // "the model cannot be simulated: <first error> (N errors in all)", as the editor's sim.start says it.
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
            return "the model cannot be simulated: " + first + (errors > 1 ? " (" + std::to_string(errors) + " errors in all)" : "");
        }
    }

    bool readPackInfo(const PackReader& pack, PackInfo& info, PackError& kind, std::string& error)
    {
        kind = PackError::CORRUPT;
        const PackEntry* entry = pack.Find(PackInfoName);
        if(entry == nullptr)
        {
            error = pack.GetName() + ": the pack has no entry '" + std::string(PackInfoName) + "' (its description)";
            return false;
        }
        std::vector<uint8_t> data;
        if(!pack.Read(*entry, MaxPackInfoBytes, data, error))
        {
            return false;
        }
        info = PackInfo();
        info.Text.assign(data.begin(), data.end());
        std::string parseError;
        const std::optional<Json> json = parseJson(info.Text, parseError);
        if(!json.has_value())
        {
            error = infoError(pack, "not JSON: " + parseError);
            return false;
        }
        if(!json->is_object())
        {
            error = infoError(pack, "must be a JSON object, not " + std::string(getJsonTypeName(*json)));
            return false;
        }
        std::string format;
        if(!readString(pack, *json, "format", format, error))
        {
            return false;
        }
        if(format != "msimpak-info")
        {
            error = infoError(pack, "the member 'format' must be \"msimpak-info\"");
            return false;
        }
        int64_t version = 0;
        if(!readInteger(pack, *json, "version", 1, INT64_MAX, version, error))
        {
            return false;
        }
        if(version > PackInfoVersion)
        {
            kind = PackError::VERSION;
            error = infoError(pack, "version " + std::to_string(version) + "; this program reads version " + std::to_string(PackInfoVersion));
            return false;
        }
        int64_t width = 0;
        int64_t height = 0;
        int64_t seed = 0;
        int64_t instructions = 0;
        if(!readString(pack, *json, "name", info.Name, error) || !readString(pack, *json, "title", info.Title, error)
           || !readInteger(pack, *json, "width", MinPackWindowSize, MaxPackWindowSize, width, error)
           || !readInteger(pack, *json, "height", MinPackWindowSize, MaxPackWindowSize, height, error)
           || !readInteger(pack, *json, "seed", 0, INT64_MAX, seed, error)
           || !readInteger(pack, *json, "script_instructions", static_cast<int64_t>(MinScriptCallInstructions), static_cast<int64_t>(MaxScriptCallInstructions), instructions, error)
           || !readString(pack, *json, "program_version", info.ProgramVersion, error) || !readString(pack, *json, "msim_core_version", info.MsimCoreVersion, error))
        {
            return false;
        }
        const Json* hud = findMember(pack, *json, "hud", error);
        if(hud == nullptr)
        {
            return false;
        }
        if(!jsonToBool(*hud, info.Hud))
        {
            error = infoError(pack, "the member 'hud' must be true or false, not " + std::string(getJsonTypeName(*hud)));
            return false;
        }
        // optional: the packs written before the program drew mechanisms do not have it
        if(const Json* mechanism = jsonFind(*json, "mechanism"))
        {
            std::string name;
            if(!jsonToString(*mechanism, name) || !parseMechanismMode(name, info.Mechanism))
            {
                error = infoError(pack, "the member 'mechanism' must be \"auto\", \"off\", \"meshes\", \"shapes\", \"wires\" or \"both\" (\"on\" is read as \"wires\")" + (mechanism->is_string() ? std::string() : ", not " + std::string(getJsonTypeName(*mechanism))));
                return false;
            }
        }
        // optional: the packs written before the graphics quality do not have it
        if(const Json* quality = jsonFind(*json, "quality"))
        {
            std::string name;
            if(!jsonToString(*quality, name) || !parseQualityPreset(name, info.Quality))
            {
                error = infoError(pack, "the member 'quality' must be \"low\", \"medium\", \"high\" or \"ultra\"" + (quality->is_string() ? std::string() : ", not " + std::string(getJsonTypeName(*quality))));
                return false;
            }
        }
        const Json* memory = findMember(pack, *json, "script_memory_mb", error);
        if(memory == nullptr)
        {
            return false;
        }
        const double megabyte = 1024.0 * 1024.0;
        if(!jsonToDouble(*memory, info.ScriptMemoryMb))
        {
            error = infoError(pack, "the member 'script_memory_mb' must be a number, not " + std::string(getJsonTypeName(*memory)));
            return false;
        }
        if(!(info.ScriptMemoryMb >= static_cast<double>(MinScriptMemoryBytes) / megabyte && info.ScriptMemoryMb <= static_cast<double>(MaxScriptMemoryBytes) / megabyte))
        {
            error = infoError(pack, "the member 'script_memory_mb' must be between " + formatDouble(static_cast<double>(MinScriptMemoryBytes) / megabyte) + " and " + formatDouble(static_cast<double>(MaxScriptMemoryBytes) / megabyte));
            return false;
        }
        info.Width = static_cast<uint32_t>(width);
        info.Height = static_cast<uint32_t>(height);
        info.Seed = static_cast<uint64_t>(seed);
        info.ScriptInstructions = static_cast<uint64_t>(instructions);
        kind = PackError::NONE;
        return true;
    }

    RuntimePlayer::RuntimePlayer() = default;

    RuntimePlayer::~RuntimePlayer()
    {
        // The run ends while its scripts, the assets and the input they read are still there.
        mRunner.Stop();
    }

    std::unique_ptr<RuntimePlayer> RuntimePlayer::Create(std::shared_ptr<const PackReader> pack, const PlayerOptions& options, PackError& kind, std::string& error)
    {
        kind = PackError::CORRUPT;
        if(pack == nullptr)
        {
            kind = PackError::MISSING;
            error = "there is no pack";
            return nullptr;
        }
        std::unique_ptr<RuntimePlayer> player(new RuntimePlayer());
        if(!readPackInfo(*pack, player->mInfo, kind, error))
        {
            return nullptr;
        }
        kind = PackError::CORRUPT;
        if(pack->Find(PackSceneName) == nullptr)
        {
            error = pack->GetName() + ": the pack has no entry '" + std::string(PackSceneName) + "' (its scene)";
            return nullptr;
        }
        player->mPack = pack;
        player->mFiles = std::make_shared<PackFileSource>(pack);
        SceneLoadResult loaded = loadSceneFrom(*player->mFiles, PackSceneName);
        if(loaded.Loaded == nullptr)
        {
            // the reader's line names the pack; the scene reader's does not
            error = loaded.Error.find(pack->GetName()) != std::string::npos ? loaded.Error : pack->GetName() + ": the entry '" + std::string(PackSceneName) + "': " + loaded.Error;
            return nullptr;
        }
        for(const std::string& warning : loaded.Warnings)
        {
            logWarn("runtime", "{}: {}", PackSceneName, warning);
        }
        player->mScene = std::move(loaded.Loaded);
        player->mOptions = options;
        player->mAssets.SetFileSource(player->mFiles);
        player->mRunner.SetSpeed(options.Speed);
        warnMissingAssets(*player->mScene, *player->mFiles);
        kind = PackError::NONE;
        return player;
    }

    bool RuntimePlayer::Begin(bool paused)
    {
        SimStartOptions start;
        start.Assets = &mAssets;
        ScriptRunOptions scripts;
        scripts.Files = mFiles;
        scripts.Context = ScriptContext::RUNTIME;
        scripts.Seed = mInfo.Seed;
        scripts.Limits.CallInstructions = mInfo.ScriptInstructions;
        scripts.Limits.MemoryBytes = static_cast<uint64_t>(mInfo.ScriptMemoryMb * 1024.0 * 1024.0);
        scripts.Keys = mKeys;
        ModelReport report;
        mFailure.clear();
        const double speed = mRunner.GetSpeed();
        // a start that is refused leaves the run there was: it ends first, so that the state is the new run's
        mRunner.Stop();
        mScripts.reset();
        ++mRunCount;
        mRefused = !startScriptedRun(mRunner, *mScene, start, scripts, report, &mScripts);
        mRunner.SetSpeed(speed);
        if(mRefused)
        {
            mFailure = firstError(report);
            return false;
        }
        for(const SceneIssue& issue : report.Issues)
        {
            // what the model's check warns about is the same for every run of the pack: said once
            if(issue.Severity == IssueSeverity::WARNING && mRunCount == 1)
            {
                logWarn("runtime", "{}", issue.Message);
            }
        }
        if(mRunner.GetState() == SimState::FAILED)
        {
            mFailure = mRunner.GetError();
            return false;
        }
        if(!paused)
        {
            mRunner.Play();
        }
        return true;
    }

    bool RuntimePlayer::Start(const Input* keys)
    {
        mKeys = keys;
        return Begin(mOptions.Paused);
    }

    bool RuntimePlayer::Restart()
    {
        return Begin(mRunner.GetState() == SimState::PAUSED);
    }

    void RuntimePlayer::TogglePause()
    {
        if(mRunner.GetState() == SimState::RUNNING)
        {
            mRunner.Pause();
        }
        else if(mRunner.GetState() == SimState::PAUSED)
        {
            mRunner.Play();
        }
    }

    void RuntimePlayer::SetSpeed(double factor)
    {
        mRunner.SetSpeed(factor);
    }

    double RuntimePlayer::GetSpeed() const
    {
        return mRunner.GetSpeed();
    }

    SimStepOutcome RuntimePlayer::Advance(double seconds)
    {
        const SimStepOutcome outcome = mRunner.Advance(seconds);
        if(mRunner.GetState() == SimState::FAILED && mFailure.empty())
        {
            mFailure = mRunner.GetError();
        }
        return outcome;
    }

    SimStepOutcome RuntimePlayer::Step(uint64_t steps)
    {
        SimStepOutcome outcome;
        const SimState state = mRunner.GetState();
        if(state != SimState::PAUSED && state != SimState::RUNNING)
        {
            outcome.Finished = state == SimState::FINISHED;
            outcome.Failed = GetState() == SimState::FAILED;
            return outcome;
        }
        outcome = mRunner.Step(steps);
        if(mRunner.GetState() == SimState::FAILED && mFailure.empty())
        {
            mFailure = mRunner.GetError();
        }
        return outcome;
    }

    SimStepOutcome RuntimePlayer::RunToEnd(uint64_t maxSteps, double maxSeconds)
    {
        SimStepOutcome total;
        const std::chrono::steady_clock::time_point begin = std::chrono::steady_clock::now();
        // Every piece takes at least one step or ends the loop, so there are at most maxSteps pieces.
        while(total.Steps < maxSteps)
        {
            const SimState state = mRunner.GetState();
            if(state != SimState::PAUSED && state != SimState::RUNNING)
            {
                break;
            }
            double secondsLeft = 0.0;
            if(maxSeconds > 0.0)
            {
                secondsLeft = maxSeconds - std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
                if(!(secondsLeft > 0.0))
                {
                    break;
                }
            }
            const SimStepOutcome piece = mRunner.RunToEnd(std::min(RunSliceSteps, maxSteps - total.Steps), secondsLeft);
            total.Steps += piece.Steps;
            if(piece.Steps == 0 && !piece.Finished && !piece.Failed)
            {
                break;
            }
        }
        if(mRunner.GetState() == SimState::FAILED && mFailure.empty())
        {
            mFailure = mRunner.GetError();
        }
        total.Finished = mRunner.GetState() == SimState::FINISHED;
        total.Failed = GetState() == SimState::FAILED;
        total.BudgetReached = !total.Finished && !total.Failed;
        return total;
    }

    const Scene& RuntimePlayer::GetScene()
    {
        const Scene* running = mRunner.GetScene();
        return running != nullptr ? *running : *mScene;
    }

    const Scene& RuntimePlayer::GetPackScene() const
    {
        return *mScene;
    }

    SimState RuntimePlayer::GetState() const
    {
        return mRefused ? SimState::FAILED : mRunner.GetState();
    }

    const std::string& RuntimePlayer::GetFailure() const
    {
        return mFailure;
    }

    double RuntimePlayer::GetTime() const
    {
        return mRunner.GetTime();
    }

    double RuntimePlayer::GetEndTime() const
    {
        return mScene->GetSettings().EndTime;
    }

    uint64_t RuntimePlayer::GetStepCount() const
    {
        return mRunner.GetStepCount();
    }

    uint64_t RuntimePlayer::GetTotalSteps() const
    {
        return mRunner.GetTotalSteps();
    }

    std::shared_ptr<SimRecording> RuntimePlayer::GetRecording() const
    {
        return mRunner.GetRecording();
    }

    const PackInfo& RuntimePlayer::GetInfo() const
    {
        return mInfo;
    }

    const PackReader& RuntimePlayer::GetPack() const
    {
        return *mPack;
    }

    AssetRegistry& RuntimePlayer::GetAssets()
    {
        return mAssets;
    }

    uint32_t RuntimePlayer::GetRunCount() const
    {
        return mRunCount;
    }
}
