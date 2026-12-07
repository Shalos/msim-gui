#include "commandsets.h"

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/gtc/quaternion.hpp>

#include "mse/core/json.h"
#include "mse/editor/session.h"
#include "mse/editor/uistate.h"
#include "mse/scene/reflection.h"
#include "mse/scene/state.h"
#include "mse/sim/stateops.h"

// Commands for simulation state snapshots (state.*): listing, inspecting with assembly diagnostics, capturing from
// model or recording, editing, duplicating, deleting, selecting the active StartState, applying to the model
// definition, exporting/importing standalone .msimstate files, and controlling the States panel view.
namespace mse::editor
{
    namespace
    {
        constexpr double MinQuatNormSquared = 1e-24;
        constexpr double UnitQuatTolerance = 1e-12;
        constexpr const char* MergeDoc = "Coalescing key: consecutive edits with the same key on the same state merge into one undo step.";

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

        bool getBool(const CommandContext& context, std::string_view key, bool defaultValue = false)
        {
            const Json* member = context.Find(key);
            bool value = defaultValue;
            if(member != nullptr)
            {
                jsonToBool(*member, value);
            }
            return value;
        }

        char asciiLower(char c)
        {
            if(c >= 'A' && c <= 'Z')
            {
                return static_cast<char>(c - 'A' + 'a');
            }
            return c;
        }

        bool equalsIgnoreCaseAscii(std::string_view a, std::string_view b)
        {
            if(a.size() != b.size())
            {
                return false;
            }
            for(uint64_t i = 0; i < a.size(); ++i)
            {
                if(asciiLower(a[i]) != asciiLower(b[i]))
                {
                    return false;
                }
            }
            return true;
        }

        std::string_view trimAsciiWhitespace(std::string_view text)
        {
            uint64_t start = 0;
            while(start < text.size() && (text[start] == ' ' || text[start] == '\t'))
            {
                ++start;
            }
            uint64_t end = text.size();
            while(end > start && (text[end - 1] == ' ' || text[end - 1] == '\t'))
            {
                --end;
            }
            return text.substr(start, end - start);
        }

        bool isBuiltInStateAlias(std::string_view text)
        {
            const std::string_view trimmed = trimAsciiWhitespace(text);
            return equalsIgnoreCaseAscii(trimmed, ModelDefinitionStateName) || equalsIgnoreCaseAscii(trimmed, "model");
        }

        const char* dimensionName(ModelDimension dim)
        {
            return dim == ModelDimension::PLANAR ? "planar" : "spatial";
        }

        const char* analysisName(AnalysisType analysis)
        {
            return analysis == AnalysisType::KINEMATIC ? "kinematic" : "dynamic";
        }

        Json vec3Json(const Vec3& v)
        {
            return Json::array({numberOrNull(v.x), numberOrNull(v.y), numberOrNull(v.z)});
        }

        Json quatJson(const Quat& q)
        {
            return Json::array({numberOrNull(q.w), numberOrNull(q.x), numberOrNull(q.y), numberOrNull(q.z)});
        }

        Json stringListJson(const std::vector<std::string>& items)
        {
            Json arr = Json::array();
            for(const std::string& item : items)
            {
                arr.push_back(item);
            }
            return arr;
        }

        bool readVec3(const Json& json, Vec3& out, std::string& reason)
        {
            if(!json.is_array() || json.size() != 3)
            {
                reason = "expected an array of 3 numbers [x, y, z]";
                return false;
            }
            double v[3] = {};
            for(uint32_t i = 0; i < 3; ++i)
            {
                if(!jsonToDouble(json[i], v[i]) || !std::isfinite(v[i]))
                {
                    reason = "expected finite numbers [x, y, z]";
                    return false;
                }
            }
            out = Vec3(v[0], v[1], v[2]);
            return true;
        }

        bool readQuat(const Json& json, Quat& out, std::string& reason)
        {
            if(!json.is_array() || json.size() != 4)
            {
                reason = "expected an array of 4 numbers [w, x, y, z]";
                return false;
            }
            double v[4] = {};
            for(uint32_t i = 0; i < 4; ++i)
            {
                if(!jsonToDouble(json[i], v[i]) || !std::isfinite(v[i]))
                {
                    reason = "expected finite numbers [w, x, y, z]";
                    return false;
                }
            }
            const double normSq = v[0] * v[0] + v[1] * v[1] + v[2] * v[2] + v[3] * v[3];
            if(!std::isfinite(normSq) || normSq < MinQuatNormSquared)
            {
                reason = "quaternion is degenerate (length < 1e-12)";
                return false;
            }
            if(std::fabs(normSq - 1.0) > UnitQuatTolerance)
            {
                const double inv = 1.0 / std::sqrt(normSq);
                for(uint32_t i = 0; i < 4; ++i)
                {
                    v[i] *= inv;
                }
            }
            out = Quat(v[0], v[1], v[2], v[3]);
            return true;
        }

        Uuid generateUniqueStateId(const Scene& scene)
        {
            Uuid id;
            do
            {
                id = Uuid::Generate();
            } while(id.IsNil() || scene.FindState(id) != nullptr);
            return id;
        }

        std::string truncateUtf8(std::string_view text, uint64_t maxBytes)
        {
            if(text.size() <= maxBytes)
            {
                return std::string(text);
            }
            uint64_t cut = maxBytes;
            while(cut > 0 && (static_cast<uint8_t>(text[cut]) & 0xC0u) == 0x80u)
            {
                --cut;
            }
            return std::string(text.substr(0, cut));
        }

        std::string makeUniqueStateName(const Scene& scene, std::string_view base)
        {
            std::string candidate = truncateUtf8(base, MaxStateNameBytes);
            std::string reason;
            if(!isValidStateName(candidate, reason))
            {
                candidate = "State";
            }
            if(scene.FindStateByName(candidate) == nullptr)
            {
                return candidate;
            }
            for(uint32_t suffix = 2; suffix < 10000; ++suffix)
            {
                const std::string tag = " " + std::to_string(suffix);
                const std::string next = truncateUtf8(candidate, MaxStateNameBytes - tag.size()) + tag;
                if(isValidStateName(next, reason) && scene.FindStateByName(next) == nullptr)
                {
                    return next;
                }
            }
            return "State " + Uuid::Generate().ToString().substr(0, 8);
        }

        SceneEdit makeStatesEdit(const SceneStates& before, const SceneStates& after, bool affectsStartState)
        {
            SceneEdit edit;
            edit.Kind = EditKind::STATES;
            edit.StatesBefore = sceneStatesToJson(before);
            edit.StatesAfter = sceneStatesToJson(after);
            edit.AffectsStartState = affectsStartState;
            return edit;
        }

        Json stateSummaryJson(const SimStateSnapshot& state, bool builtIn, bool isStart)
        {
            Json obj = Json::object();
            obj["id"] = builtIn ? Json(nullptr) : Json(state.Id.ToString());
            obj["name"] = state.Name;
            obj["built_in"] = builtIn;
            obj["is_start"] = isStart;
            obj["dimension"] = dimensionName(state.Dimension);
            obj["analysis"] = analysisName(state.Analysis);
            obj["time"] = numberOrNull(state.Time);
            obj["has_velocities"] = state.HasVelocities;
            obj["body_count"] = static_cast<uint32_t>(state.Bodies.size());
            obj["notes"] = state.Notes;
            return obj;
        }

        Json bodyEntryJson(const BodyStateEntry& body)
        {
            Json obj = Json::object();
            obj["entity"] = body.EntityId.ToString();
            obj["name"] = body.Name;
            obj["position"] = vec3Json(body.Position);
            obj["rotation"] = quatJson(body.Rotation);
            obj["angle"] = numberOrNull(body.Angle);
            obj["linear_velocity"] = vec3Json(body.LinearVelocity);
            obj["angular_velocity"] = vec3Json(body.AngularVelocity);
            return obj;
        }

        Json assemblyReportJson(const StateAssemblyReport& report)
        {
            Json obj = Json::object();
            obj["checked"] = report.Checked;
            obj["valid"] = report.Valid;
            obj["max_constraint_error"] = numberOrNull(report.MaxConstraintError);
            obj["max_velocity_error"] = numberOrNull(report.MaxVelocityError);
            obj["worst_constraint"] = report.WorstConstraint;
            obj["message"] = report.Message;
            obj["matched_by_id"] = report.Match.MatchedById;
            obj["matched_by_name"] = report.Match.MatchedByName;
            obj["missing_in_snapshot"] = stringListJson(report.Match.MissingInSnapshot);
            obj["extra_in_snapshot"] = stringListJson(report.Match.ExtraInSnapshot);
            obj["dimension_mismatch"] = report.Match.DimensionMismatch;
            return obj;
        }

        // --- command handlers ---

        bool stateList(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            const Uuid& startId = scene.GetStartState();
            const SimStateSnapshot modelDef = captureStateFromScene(scene, Uuid(), ModelDefinitionStateName);

            Json list = Json::array();
            list.push_back(stateSummaryJson(modelDef, true, startId.IsNil()));
            for(const SimStateSnapshot& state : scene.GetStates())
            {
                list.push_back(stateSummaryJson(state, false, state.Id == startId));
            }

            Json& result = context.Result();
            result["start_state"] = startId.IsNil() ? Json(nullptr) : Json(startId.ToString());
            result["max_states"] = MaxStateSnapshots;
            result["states"] = std::move(list);
            return true;
        }

        bool stateGet(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Uuid stateId;
            if(const Json* param = context.Find("state"))
            {
                if(!resolveStateParam(context, *param, "state", true, stateId))
                {
                    return false;
                }
            }

            const bool builtIn = stateId.IsNil();
            SimStateSnapshot snapshot;
            if(builtIn)
            {
                snapshot = captureStateFromScene(scene, Uuid(), ModelDefinitionStateName);
            }
            else
            {
                const SimStateSnapshot* found = scene.FindState(stateId);
                if(found == nullptr)
                {
                    return context.FailParam("state", "simulation state not found");
                }
                snapshot = *found;
            }

            const bool isStart = builtIn ? scene.GetStartState().IsNil() : (scene.GetStartState() == snapshot.Id);
            const StateAssemblyReport assembly = evaluateStateAssembly(scene, snapshot);

            Json bodies = Json::array();
            for(const BodyStateEntry& body : snapshot.Bodies)
            {
                bodies.push_back(bodyEntryJson(body));
            }

            Json& result = context.Result();
            result["id"] = builtIn ? Json(nullptr) : Json(snapshot.Id.ToString());
            result["name"] = snapshot.Name;
            result["built_in"] = builtIn;
            result["is_start"] = isStart;
            result["dimension"] = dimensionName(snapshot.Dimension);
            result["analysis"] = analysisName(snapshot.Analysis);
            result["time"] = numberOrNull(snapshot.Time);
            result["has_velocities"] = snapshot.HasVelocities;
            result["notes"] = snapshot.Notes;
            result["bodies"] = std::move(bodies);
            result["assembly"] = assemblyReportJson(assembly);
            return true;
        }

        bool stateCapture(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            if(scene.GetStates().size() >= MaxStateSnapshots)
            {
                return context.Fail("the document already holds the maximum of " + std::to_string(MaxStateSnapshots) + " simulation states");
            }

            const std::string source = context.GetString("source", "recording");
            const std::string notes = context.GetString("notes", "");
            if(!isValidUtf8(notes) || notes.size() > MaxStateNotesBytes)
            {
                return context.FailParam("notes", "notes must be valid UTF-8 and at most " + std::to_string(MaxStateNotesBytes) + " bytes");
            }

            const bool setAsStart = getBool(context, "set_as_start", false);
            const bool selectState = getBool(context, "select", false);

            SimStateSnapshot snapshot;
            const Uuid newId = generateUniqueStateId(scene);
            std::string autoBase;

            if(source == "model")
            {
                if(context.Find("sample") != nullptr)
                {
                    return context.FailParam("sample", "\"sample\" can only be used when source is \"recording\"");
                }
                snapshot = captureStateFromScene(scene, newId, "", notes);
                autoBase = "Model copy";
            }
            else
            {
                const std::shared_ptr<SimRecording>& recording = session.GetResults();
                if(recording == nullptr || recording->GetSampleCount() == 0)
                {
                    return context.FailCode(ErrorNoResults, "there are no results: run a simulation (sim.run) or load results (results.load)");
                }
                uint32_t sample = 0;
                if(context.Find("sample") != nullptr)
                {
                    const int64_t requested = context.GetInteger("sample", -1);
                    if(requested < 0 || static_cast<uint64_t>(requested) >= recording->GetSampleCount())
                    {
                        return context.FailParam("sample", "sample " + std::to_string(requested) + " is out of range (0 to " + std::to_string(recording->GetSampleCount() - 1) + ")");
                    }
                    sample = static_cast<uint32_t>(requested);
                }
                else
                {
                    const PlaybackState& playback = session.GetPlayback();
                    sample = playback.Active ? std::min(playback.Sample, recording->GetSampleCount() - 1) : (recording->GetSampleCount() - 1);
                }
                std::string captureError;
                if(!captureStateFromRecording(scene, *recording, sample, newId, "", notes, snapshot, captureError))
                {
                    return context.Fail(std::move(captureError));
                }
                char timeBuf[48];
                std::snprintf(timeBuf, sizeof(timeBuf), "State t=%.2fs", snapshot.Time);
                autoBase = timeBuf;
            }

            if(context.Find("name") != nullptr)
            {
                const std::string requestedName = context.GetString("name");
                std::string reason;
                if(!isValidStateName(requestedName, reason))
                {
                    return context.FailParam("name", reason);
                }
                if(scene.FindStateByName(requestedName) != nullptr)
                {
                    return context.FailParam("name", "a simulation state named '" + requestedName + "' already exists");
                }
                snapshot.Name = requestedName;
            }
            else
            {
                snapshot.Name = makeUniqueStateName(scene, autoBase);
            }

            if(setAsStart && snapshot.Dimension != scene.GetSettings().Dimension)
            {
                return context.FailParam("set_as_start", "cannot set a state whose dimension does not match the model as the start state");
            }

            const SceneStates before = scene.GetSceneStates();
            SceneStates after = before;
            after.Items.push_back(snapshot);
            if(setAsStart)
            {
                after.StartState = snapshot.Id;
            }

            if(!context.Apply(makeStatesEdit(before, after, setAsStart)))
            {
                return false;
            }
            if(selectState)
            {
                session.GetUi().States.SelectedState = snapshot.Id;
            }

            Json& result = context.Result();
            result["id"] = snapshot.Id.ToString();
            result["name"] = snapshot.Name;
            result["time"] = numberOrNull(snapshot.Time);
            result["body_count"] = static_cast<uint32_t>(snapshot.Bodies.size());
            result["is_start"] = setAsStart;
            return true;
        }

        bool stateUpdate(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            Uuid stateId;
            if(!resolveStateParam(context, *context.Find("state"), "state", false, stateId))
            {
                return false;
            }

            const SceneStates before = scene.GetSceneStates();
            SceneStates after = before;
            SimStateSnapshot* target = nullptr;
            for(SimStateSnapshot& item : after.Items)
            {
                if(item.Id == stateId)
                {
                    target = &item;
                    break;
                }
            }
            if(target == nullptr)
            {
                return context.FailParam("state", "simulation state not found");
            }

            const SimStateSnapshot original = *target;
            bool physicsChanged = false;

            if(context.Find("name") != nullptr)
            {
                const std::string newName = context.GetString("name");
                std::string reason;
                if(!isValidStateName(newName, reason))
                {
                    return context.FailParam("name", reason);
                }
                for(const SimStateSnapshot& other : after.Items)
                {
                    if(other.Id != target->Id && other.Name == newName)
                    {
                        return context.FailParam("name", "a simulation state named '" + newName + "' already exists");
                    }
                }
                target->Name = newName;
            }

            if(context.Find("notes") != nullptr)
            {
                const std::string newNotes = context.GetString("notes");
                if(!isValidUtf8(newNotes) || newNotes.size() > MaxStateNotesBytes)
                {
                    return context.FailParam("notes", "notes must be valid UTF-8 and at most " + std::to_string(MaxStateNotesBytes) + " bytes");
                }
                target->Notes = newNotes;
            }

            if(context.Find("from_sample") != nullptr)
            {
                const std::shared_ptr<SimRecording>& recording = session.GetResults();
                if(recording == nullptr || recording->GetSampleCount() == 0)
                {
                    return context.FailCode(ErrorNoResults, "there are no results: run a simulation (sim.run) or load results (results.load)");
                }
                const int64_t sample = context.GetInteger("from_sample", -1);
                if(sample < 0 || static_cast<uint64_t>(sample) >= recording->GetSampleCount())
                {
                    return context.FailParam("from_sample", "sample " + std::to_string(sample) + " is out of range (0 to " + std::to_string(recording->GetSampleCount() - 1) + ")");
                }
                SimStateSnapshot recaptured;
                std::string capErr;
                if(!captureStateFromRecording(scene, *recording, static_cast<uint32_t>(sample), target->Id, target->Name, target->Notes, recaptured, capErr))
                {
                    return context.Fail(std::move(capErr));
                }
                if(target->Bodies != recaptured.Bodies || target->Time != recaptured.Time || target->Dimension != recaptured.Dimension || target->Analysis != recaptured.Analysis || target->HasVelocities != recaptured.HasVelocities)
                {
                    physicsChanged = true;
                }
                *target = std::move(recaptured);
            }

            if(getBool(context, "zero_velocities", false))
            {
                for(BodyStateEntry& body : target->Bodies)
                {
                    if(body.LinearVelocity != Vec3(0.0) || body.AngularVelocity != Vec3(0.0))
                    {
                        body.LinearVelocity = Vec3(0.0);
                        body.AngularVelocity = Vec3(0.0);
                        physicsChanged = true;
                    }
                }
            }

            if(const Json* bodiesParam = context.Find("bodies"))
            {
                if(!bodiesParam->is_array())
                {
                    return context.FailParam("bodies", "expected an array of body state updates");
                }
                for(uint64_t i = 0; i < bodiesParam->size(); ++i)
                {
                    const Json& patch = (*bodiesParam)[i];
                    const std::string itemPath = "bodies/" + std::to_string(i);
                    std::string entityKey;
                    const Json* entityJson = jsonFind(patch, "entity");
                    if(entityJson == nullptr || !jsonToString(*entityJson, entityKey))
                    {
                        return context.FailParam(itemPath + "/entity", "expected a body entity UUID or name");
                    }

                    BodyStateEntry* body = nullptr;
                    if(const std::optional<Uuid> parsedId = Uuid::Parse(entityKey))
                    {
                        for(BodyStateEntry& candidate : target->Bodies)
                        {
                            if(candidate.EntityId == *parsedId)
                            {
                                body = &candidate;
                                break;
                            }
                        }
                    }
                    if(body == nullptr)
                    {
                        uint32_t nameMatches = 0;
                        for(BodyStateEntry& candidate : target->Bodies)
                        {
                            if(candidate.Name == entityKey)
                            {
                                body = &candidate;
                                ++nameMatches;
                            }
                        }
                        if(nameMatches > 1)
                        {
                            return context.FailParam(itemPath + "/entity", "multiple bodies in the state are named '" + entityKey + "'; use the entity UUID");
                        }
                    }
                    if(body == nullptr)
                    {
                        return context.FailParam(itemPath + "/entity", "state has no body '" + entityKey.substr(0, 64) + "'");
                    }

                    const BodyStateEntry beforeBody = *body;
                    std::string reason;
                    if(const Json* posJson = jsonFind(patch, "position"))
                    {
                        Vec3 pos;
                        if(!readVec3(*posJson, pos, reason))
                        {
                            return context.FailParam(itemPath + "/position", reason);
                        }
                        body->Position = pos;
                    }

                    const Json* rotJson = jsonFind(patch, "rotation");
                    const Json* angleJson = jsonFind(patch, "angle");
                    if(rotJson != nullptr)
                    {
                        Quat rot;
                        if(!readQuat(*rotJson, rot, reason))
                        {
                            return context.FailParam(itemPath + "/rotation", reason);
                        }
                        body->Rotation = rot;
                        if(target->Dimension == ModelDimension::PLANAR && angleJson == nullptr)
                        {
                            body->Angle = std::atan2(2.0 * (rot.w * rot.z + rot.x * rot.y), 1.0 - 2.0 * (rot.y * rot.y + rot.z * rot.z));
                        }
                    }
                    if(angleJson != nullptr)
                    {
                        double angle = 0.0;
                        if(!jsonToDouble(*angleJson, angle) || !std::isfinite(angle))
                        {
                            return context.FailParam(itemPath + "/angle", "expected a finite angle in radians");
                        }
                        body->Angle = angle;
                        if(target->Dimension == ModelDimension::PLANAR && rotJson == nullptr)
                        {
                            const double half = 0.5 * angle;
                            body->Rotation = Quat(std::cos(half), 0.0, 0.0, std::sin(half));
                        }
                    }
                    if(const Json* linJson = jsonFind(patch, "linear_velocity"))
                    {
                        Vec3 lin;
                        if(!readVec3(*linJson, lin, reason))
                        {
                            return context.FailParam(itemPath + "/linear_velocity", reason);
                        }
                        body->LinearVelocity = target->Dimension == ModelDimension::PLANAR ? Vec3(lin.x, lin.y, 0.0) : lin;
                        target->HasVelocities = true;
                    }
                    if(const Json* angJson = jsonFind(patch, "angular_velocity"))
                    {
                        Vec3 ang;
                        if(!readVec3(*angJson, ang, reason))
                        {
                            return context.FailParam(itemPath + "/angular_velocity", reason);
                        }
                        body->AngularVelocity = target->Dimension == ModelDimension::PLANAR ? Vec3(0.0, 0.0, ang.z) : ang;
                        target->HasVelocities = true;
                    }

                    if(*body != beforeBody)
                    {
                        physicsChanged = true;
                    }
                }
            }

            const bool changed = (*target != original);
            if(changed)
            {
                context.SetMergeTarget(target->Id.ToString());
                const bool affectsStart = (target->Id == before.StartState) && physicsChanged;
                if(!context.Apply(makeStatesEdit(before, after, affectsStart)))
                {
                    return false;
                }
            }

            Json& result = context.Result();
            result["id"] = target->Id.ToString();
            result["name"] = target->Name;
            result["changed"] = changed;
            return true;
        }

        bool stateDuplicate(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            if(scene.GetStates().size() >= MaxStateSnapshots)
            {
                return context.Fail("the document already holds the maximum of " + std::to_string(MaxStateSnapshots) + " simulation states");
            }

            Uuid sourceId;
            if(const Json* param = context.Find("state"))
            {
                if(!resolveStateParam(context, *param, "state", true, sourceId))
                {
                    return false;
                }
            }

            SimStateSnapshot copy;
            if(sourceId.IsNil())
            {
                copy = captureStateFromScene(scene, generateUniqueStateId(scene), ModelDefinitionStateName);
            }
            else
            {
                const SimStateSnapshot* found = scene.FindState(sourceId);
                if(found == nullptr)
                {
                    return context.FailParam("state", "simulation state not found");
                }
                copy = *found;
                copy.Id = generateUniqueStateId(scene);
            }

            if(context.Find("name") != nullptr)
            {
                const std::string requestedName = context.GetString("name");
                std::string reason;
                if(!isValidStateName(requestedName, reason))
                {
                    return context.FailParam("name", reason);
                }
                if(scene.FindStateByName(requestedName) != nullptr)
                {
                    return context.FailParam("name", "a simulation state named '" + requestedName + "' already exists");
                }
                copy.Name = requestedName;
            }
            else
            {
                const std::string base = sourceId.IsNil() ? std::string("Model copy") : (copy.Name + " copy");
                copy.Name = makeUniqueStateName(scene, base);
            }

            const SceneStates before = scene.GetSceneStates();
            SceneStates after = before;
            after.Items.push_back(copy);
            if(!context.Apply(makeStatesEdit(before, after, false)))
            {
                return false;
            }

            Json& result = context.Result();
            result["id"] = copy.Id.ToString();
            result["name"] = copy.Name;
            return true;
        }

        bool stateDelete(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            const Json* stateParam = context.Find("state");
            if(stateParam == nullptr)
            {
                return context.FailParam("state", "state is required");
            }
            std::string rawText;
            if(stateParam->is_null() || (jsonToString(*stateParam, rawText) && isBuiltInStateAlias(rawText)))
            {
                return context.FailParam("state", "Model definition cannot be deleted");
            }
            Uuid stateId;
            if(!resolveStateParam(context, *stateParam, "state", false, stateId))
            {
                return false;
            }

            const SceneStates before = scene.GetSceneStates();
            SceneStates after = before;
            bool removed = false;
            for(auto it = after.Items.begin(); it != after.Items.end(); ++it)
            {
                if(it->Id == stateId)
                {
                    after.Items.erase(it);
                    removed = true;
                    break;
                }
            }
            if(!removed)
            {
                return context.FailParam("state", "simulation state not found");
            }

            const bool resetStart = (after.StartState == stateId);
            if(resetStart)
            {
                after.StartState = Uuid();
            }

            if(!context.Apply(makeStatesEdit(before, after, resetStart)))
            {
                return false;
            }
            if(session.GetUi().States.SelectedState == stateId)
            {
                session.GetUi().States.SelectedState = Uuid();
                session.GetUi().States.PreviewInViewport = false;
            }

            Json& result = context.Result();
            result["deleted"] = stateId.ToString();
            result["reset_start"] = resetStart;
            return true;
        }

        bool stateSetStart(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Uuid targetId;
            if(!resolveStateParam(context, *context.Find("state"), "state", true, targetId))
            {
                return false;
            }

            std::string name = ModelDefinitionStateName;
            if(!targetId.IsNil())
            {
                const SimStateSnapshot* found = scene.FindState(targetId);
                if(found == nullptr)
                {
                    return context.FailParam("state", "simulation state not found");
                }
                if(found->Dimension != scene.GetSettings().Dimension)
                {
                    return context.FailParam("state", "start state dimension (" + std::string(dimensionName(found->Dimension)) + ") does not match model dimension (" + std::string(dimensionName(scene.GetSettings().Dimension)) + ")");
                }
                name = found->Name;
            }

            const bool changed = (scene.GetStartState() != targetId);
            if(changed)
            {
                const SceneStates before = scene.GetSceneStates();
                SceneStates after = before;
                after.StartState = targetId;
                if(!context.Apply(makeStatesEdit(before, after, true)))
                {
                    return false;
                }
            }

            Json& result = context.Result();
            result["start_state"] = targetId.IsNil() ? Json(nullptr) : Json(targetId.ToString());
            result["name"] = name;
            result["changed"] = changed;
            return true;
        }

        bool stateApplyToModel(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Uuid stateId;
            if(!resolveStateParam(context, *context.Find("state"), "state", false, stateId))
            {
                return false;
            }
            const SimStateSnapshot* found = scene.FindState(stateId);
            if(found == nullptr)
            {
                return context.FailParam("state", "simulation state not found");
            }
            if(found->Dimension != scene.GetSettings().Dimension)
            {
                return context.FailParam("state", "state dimension does not match model dimension");
            }

            const bool defaultApplyVel = (scene.GetSettings().Analysis == AnalysisType::DYNAMIC);
            const bool applyVelocities = getBool(context, "apply_velocities", defaultApplyVel);

            std::unique_ptr<Scene> posed = scene.Clone();
            StateMatchReport match;
            std::string applyError;
            if(!applyStateToScene(*posed, *found, applyVelocities, &match, applyError))
            {
                return context.Fail(std::move(applyError));
            }

            const ComponentInfo* transformInfo = findComponent("Transform");
            const ComponentInfo* bodyInfo = findComponent("Body");
            const FieldInfo* posField = findField(*transformInfo, "position");
            const FieldInfo* rotField = findField(*transformInfo, "rotation");
            const FieldInfo* useAngleField = findField(*bodyInfo, "use_angle");
            const FieldInfo* angleField = findField(*bodyInfo, "angle");
            const FieldInfo* linVelField = findField(*bodyInfo, "linear_velocity");
            const FieldInfo* angVelField = findField(*bodyInfo, "angular_velocity");

            bool anyChanged = false;
            for(Entity entity : scene.GetEntitiesInOrder())
            {
                const BodyComponent* origBody = scene.TryGet<BodyComponent>(entity);
                if(origBody == nullptr || origBody->Ground)
                {
                    continue;
                }
                const Uuid entityId = scene.GetId(entity);
                const Entity posedEntity = posed->FindEntity(entityId);
                if(posedEntity == NullEntity)
                {
                    continue;
                }
                const TransformComponent* posedTf = posed->TryGet<TransformComponent>(posedEntity);
                const BodyComponent* posedBody = posed->TryGet<BodyComponent>(posedEntity);
                if(posedTf == nullptr || posedBody == nullptr)
                {
                    continue;
                }

                bool changed = false;
                if(!applyFieldEdit(context, entityId, *transformInfo, *posField, posedTf->Position, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
                if(!applyFieldEdit(context, entityId, *transformInfo, *rotField, posedTf->Rotation, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
                if(!applyFieldEdit(context, entityId, *bodyInfo, *useAngleField, posedBody->UseAngle, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
                if(!applyFieldEdit(context, entityId, *bodyInfo, *angleField, posedBody->Angle, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
                if(!applyFieldEdit(context, entityId, *bodyInfo, *linVelField, posedBody->LinearVelocity, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
                if(!applyFieldEdit(context, entityId, *bodyInfo, *angVelField, posedBody->AngularVelocity, changed))
                {
                    return false;
                }
                anyChanged = anyChanged || changed;
            }

            Json& result = context.Result();
            result["changed"] = anyChanged;
            result["matched_by_id"] = match.MatchedById;
            result["matched_by_name"] = match.MatchedByName;
            result["missing_in_snapshot"] = stringListJson(match.MissingInSnapshot);
            result["extra_in_snapshot"] = stringListJson(match.ExtraInSnapshot);
            return true;
        }

        bool stateExport(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            Uuid stateId;
            if(const Json* param = context.Find("state"))
            {
                if(!resolveStateParam(context, *param, "state", true, stateId))
                {
                    return false;
                }
            }

            SimStateSnapshot snapshot;
            if(stateId.IsNil())
            {
                snapshot = captureStateFromScene(scene, Uuid::Generate(), "Model definition snapshot");
            }
            else
            {
                const SimStateSnapshot* found = scene.FindState(stateId);
                if(found == nullptr)
                {
                    return context.FailParam("state", "simulation state not found");
                }
                snapshot = *found;
            }

            const std::filesystem::path path = context.GetString("path");
            std::string error;
            if(!saveStateFile(path, snapshot, error))
            {
                return context.FailAt("path", ErrorFile, error);
            }

            Json& result = context.Result();
            result["path"] = path.string();
            result["name"] = snapshot.Name;
            result["body_count"] = static_cast<uint32_t>(snapshot.Bodies.size());
            return true;
        }

        bool stateImport(CommandContext& context)
        {
            const Scene& scene = context.GetScene();
            if(scene.GetStates().size() >= MaxStateSnapshots)
            {
                return context.Fail("the document already holds the maximum of " + std::to_string(MaxStateSnapshots) + " simulation states");
            }

            const std::filesystem::path path = context.GetString("path");
            SimStateSnapshot imported;
            std::string error;
            if(!loadStateFile(path, imported, error))
            {
                return context.FailAt("path", ErrorFile, error);
            }

            imported.Id = generateUniqueStateId(scene);
            if(context.Find("name") != nullptr)
            {
                const std::string requestedName = context.GetString("name");
                std::string reason;
                if(!isValidStateName(requestedName, reason))
                {
                    return context.FailParam("name", reason);
                }
                if(scene.FindStateByName(requestedName) != nullptr)
                {
                    return context.FailParam("name", "a simulation state named '" + requestedName + "' already exists");
                }
                imported.Name = requestedName;
            }
            else
            {
                imported.Name = makeUniqueStateName(scene, imported.Name);
            }

            const bool setAsStart = getBool(context, "set_as_start", false);
            if(setAsStart && imported.Dimension != scene.GetSettings().Dimension)
            {
                return context.FailParam("set_as_start", "cannot set an imported state whose dimension does not match the model as the start state");
            }

            StateMatchReport match;
            std::string matchError;
            std::unique_ptr<Scene> clone = scene.Clone();
            applyStateToScene(*clone, imported, false, &match, matchError);

            const SceneStates before = scene.GetSceneStates();
            SceneStates after = before;
            after.Items.push_back(imported);
            if(setAsStart)
            {
                after.StartState = imported.Id;
            }

            if(!context.Apply(makeStatesEdit(before, after, setAsStart)))
            {
                return false;
            }

            Json& result = context.Result();
            result["id"] = imported.Id.ToString();
            result["name"] = imported.Name;
            result["dimension_mismatch"] = match.DimensionMismatch;
            result["matched_by_id"] = match.MatchedById;
            result["matched_by_name"] = match.MatchedByName;
            result["missing_in_snapshot"] = stringListJson(match.MissingInSnapshot);
            result["extra_in_snapshot"] = stringListJson(match.ExtraInSnapshot);
            return true;
        }

        bool stateSetView(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            StatePanelView& view = session.GetUi().States;
            Uuid nextSelected = view.SelectedState;
            bool nextPreview = view.PreviewInViewport;

            if(const Json* selectedParam = context.Find("selected"))
            {
                if(!resolveStateParam(context, *selectedParam, "selected", true, nextSelected))
                {
                    return false;
                }
            }
            if(const Json* previewParam = context.Find("preview_in_viewport"))
            {
                jsonToBool(*previewParam, nextPreview);
            }

            const bool changed = (nextSelected != view.SelectedState) || (nextPreview != view.PreviewInViewport);
            view.SelectedState = nextSelected;
            view.PreviewInViewport = nextPreview;
            if(nextPreview)
            {
                session.GetPlayback().Active = false;
                session.GetPlayback().Playing = false;
            }

            Json& result = context.Result();
            result["selected"] = view.SelectedState.IsNil() ? Json(nullptr) : Json(view.SelectedState.ToString());
            result["preview_in_viewport"] = view.PreviewInViewport;
            result["changed"] = changed;
            return true;
        }
    }

    bool resolveStateParam(CommandContext& context, const Json& value, std::string_view paramPath, bool allowBuiltIn, Uuid& outId)
    {
        if(value.is_null())
        {
            if(allowBuiltIn)
            {
                outId = Uuid();
                return true;
            }
            return context.FailParam(paramPath, "Model definition cannot be modified by this command");
        }
        std::string text;
        if(!jsonToString(value, text))
        {
            return context.FailParam(paramPath, "expected a state identifier, state name, \"model\", or null");
        }
        if(isBuiltInStateAlias(text))
        {
            if(allowBuiltIn)
            {
                outId = Uuid();
                return true;
            }
            return context.FailParam(paramPath, "Model definition cannot be modified by this command");
        }
        const Scene& scene = context.GetScene();
        if(const std::optional<Uuid> parsed = Uuid::Parse(text))
        {
            if(parsed->IsNil())
            {
                if(allowBuiltIn)
                {
                    outId = Uuid();
                    return true;
                }
                return context.FailParam(paramPath, "Model definition cannot be modified by this command");
            }
            if(scene.FindState(*parsed) == nullptr)
            {
                return context.FailParam(paramPath, "no saved simulation state has identifier '" + text + "'");
            }
            outId = *parsed;
            return true;
        }
        if(const SimStateSnapshot* byName = scene.FindStateByName(text))
        {
            outId = byName->Id;
            return true;
        }
        return context.FailParam(paramPath, "no saved simulation state named '" + text.substr(0, 64) + "'");
    }

    void registerStateCommands(CommandRegistry& registry)
    {
        const Json stateSummary = objectSchema({{"id", anySchema("Snapshot UUID, or null for the built-in Model definition.")},
                                                {"name", stringSchema("Snapshot name.")},
                                                {"built_in", booleanSchema("True for the built-in Model definition entry.")},
                                                {"is_start", booleanSchema("True if simulations currently start from this state.")},
                                                {"dimension", enumSchema({"planar", "spatial"}, "Model dimension.")},
                                                {"analysis", enumSchema({"kinematic", "dynamic"}, "Analysis type.")},
                                                {"time", numberSchema("Captured simulation time (0 for Model definition).")},
                                                {"has_velocities", booleanSchema("True if the snapshot carries initial velocities.")},
                                                {"body_count", integerSchema("Number of non-ground bodies in the snapshot.")},
                                                {"notes", stringSchema("User notes.")}});

        const Json vec3Schema = arraySchema(numberSchema("Component."), "3-element vector [x, y, z].");
        const Json quatSchema = arraySchema(numberSchema("Component."), "4-element unit quaternion [w, x, y, z].");
        const Json bodyEntrySchema = objectSchema({{"entity", stringSchema("Body entity UUID.")},
                                                   {"name", stringSchema("Body entity name.")},
                                                   {"position", vec3Schema},
                                                   {"rotation", quatSchema},
                                                   {"angle", numberSchema("Planar angle in radians.")},
                                                   {"linear_velocity", vec3Schema},
                                                   {"angular_velocity", vec3Schema}});

        const Json bodyPatchSchema = objectSchema({{"entity", stringSchema("Body entity UUID or body name in the snapshot.")},
                                                   {"position", vec3Schema, false},
                                                   {"rotation", quatSchema, false},
                                                   {"angle", numberSchema("Planar angle in radians."), false},
                                                   {"linear_velocity", vec3Schema, false},
                                                   {"angular_velocity", vec3Schema, false}},
                                                  "Per-body pose and velocity overrides.");

        const Json assemblySchema = objectSchema({{"checked", booleanSchema("True if assembly was evaluated by building the simulation model.")},
                                                  {"valid", booleanSchema("True if the model builds cleanly at this state.")},
                                                  {"max_constraint_error", numberSchema("Infinity norm of constraint residuals ||C|| at t = 0.")},
                                                  {"max_velocity_error", numberSchema("Infinity norm of velocity constraint residuals ||Cq*qd + Ct|| at t = 0.")},
                                                  {"worst_constraint", stringSchema("Name of the most violated constraint, or empty.")},
                                                  {"message", stringSchema("Human-readable assembly summary.")},
                                                  {"matched_by_id", integerSchema("Model bodies matched by entity UUID.")},
                                                  {"matched_by_name", integerSchema("Model bodies matched by unique entity name.")},
                                                  {"missing_in_snapshot", arraySchema(stringSchema("Body name."), "Model bodies absent from the snapshot.")},
                                                  {"extra_in_snapshot", arraySchema(stringSchema("Body name."), "Snapshot bodies absent from the model.")},
                                                  {"dimension_mismatch", booleanSchema("True if snapshot dimension differs from model dimension.")}});

        registry.Register({"state.list",
                           "Lists all simulation state snapshots in the document, always starting with the built-in Model definition entry, and reports which state is selected as the start state.",
                           objectSchema({}),
                           objectSchema({{"start_state", anySchema("Active start state UUID, or null for Model definition.")},
                                         {"max_states", integerSchema("Maximum number of saved snapshots per document.")},
                                         {"states", arraySchema(stateSummary, "Simulation states, Model definition first.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           stateList});

        registry.Register({"state.get",
                           "Returns the full body poses, velocities, and live assembly check (||C|| and ||Cq*qd + Ct|| at t = 0) of a simulation state snapshot or the built-in Model definition.",
                           objectSchema({{"state", anySchema("Snapshot UUID, snapshot name, \"model\", or null (default \"model\")."), false}}),
                           objectSchema({{"id", anySchema("Snapshot UUID, or null for Model definition.")},
                                         {"name", stringSchema("Snapshot name.")},
                                         {"built_in", booleanSchema("True for Model definition.")},
                                         {"is_start", booleanSchema("True if this is the active start state.")},
                                         {"dimension", enumSchema({"planar", "spatial"}, "Model dimension.")},
                                         {"analysis", enumSchema({"kinematic", "dynamic"}, "Analysis type.")},
                                         {"time", numberSchema("Captured simulation time.")},
                                         {"has_velocities", booleanSchema("True if velocities are stored.")},
                                         {"notes", stringSchema("User notes.")},
                                         {"bodies", arraySchema(bodyEntrySchema, "Body poses and velocities.")},
                                         {"assembly", assemblySchema}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"state": "mid_run"})"),
                           stateGet});

        registry.Register({"state.capture",
                           "Captures a new named simulation state snapshot from the active recording sample or from the current model definition. When set_as_start is false, capturing does not mark existing simulation results stale.",
                           objectSchema({{"source", enumSchema({"recording", "model"}, "Where to capture poses from (default \"recording\")."), false},
                                         {"sample", integerSchema("Recording sample index (default: active playback sample or last sample)."), false},
                                         {"name", stringSchema("Unique snapshot name (auto-generated if omitted)."), false},
                                         {"notes", stringSchema("Optional notes (at most 1024 bytes)."), false},
                                         {"set_as_start", booleanSchema("True to immediately select the captured state as the start state (default false)."), false},
                                         {"select", booleanSchema("True to select the captured state in the States panel (default false)."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the newly captured snapshot.")},
                                         {"name", stringSchema("Name of the captured snapshot.")},
                                         {"time", numberSchema("Captured simulation time.")},
                                         {"body_count", integerSchema("Number of non-ground bodies captured.")},
                                         {"is_start", booleanSchema("True if set as the active start state.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"source": "recording", "sample": 10, "name": "captured_state"})"),
                           stateCapture});

        registry.Register({"state.update",
                           "Modifies a saved simulation state snapshot: rename, update notes, zero velocities, recapture from a recording sample, or patch individual body poses and velocities. Refuses the built-in Model definition.",
                           objectSchema({{"state", stringSchema("Saved snapshot UUID or name.")},
                                         {"name", stringSchema("New unique snapshot name."), false},
                                         {"notes", stringSchema("Updated notes (at most 1024 bytes)."), false},
                                         {"zero_velocities", booleanSchema("True to set all body linear and angular velocities to zero."), false},
                                         {"from_sample", integerSchema("Recapture body poses and velocities from this recording sample."), false},
                                         {"bodies", arraySchema(bodyPatchSchema, "Per-body pose and velocity patches."), false},
                                         {"merge", stringSchema(MergeDoc), false}}),
                           objectSchema({{"id", stringSchema("Snapshot UUID.")},
                                         {"name", stringSchema("Snapshot name.")},
                                         {"changed", booleanSchema("True if the snapshot was modified.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"state": "mid_run", "notes": "edited note", "zero_velocities": true})"),
                           stateUpdate});

        registry.Register({"state.duplicate",
                           "Creates an editable copy of a saved simulation state snapshot or of the built-in Model definition with a fresh identifier.",
                           objectSchema({{"state", anySchema("Source snapshot UUID, name, \"model\", or null (default \"model\")."), false},
                                         {"name", stringSchema("Unique name for the copy (auto-generated if omitted)."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the new copy.")},
                                         {"name", stringSchema("Name of the new copy.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"state": "mid_run", "name": "mid_run_copy"})"),
                           stateDuplicate});

        registry.Register({"state.delete",
                           "Deletes a saved simulation state snapshot. If it was the active start state, the start state resets atomically to Model definition. Refuses deleting Model definition.",
                           objectSchema({{"state", stringSchema("Saved snapshot UUID or name.")}}),
                           objectSchema({{"deleted", stringSchema("Identifier of the deleted snapshot.")},
                                         {"reset_start", booleanSchema("True if the active start state was reset to Model definition.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"state": "mid_run"})"),
                           stateDelete});

        registry.Register({"state.set_start",
                           "Selects which simulation state runs start from: a saved snapshot (by UUID or name) or the built-in Model definition (null or \"model\"). Refuses snapshots whose dimension does not match the model.",
                           objectSchema({{"state", anySchema("Snapshot UUID, name, \"model\", or null for Model definition.")}}),
                           objectSchema({{"start_state", anySchema("Active start state UUID, or null for Model definition.")},
                                         {"name", stringSchema("Name of the active start state.")},
                                         {"changed", booleanSchema("True if the start state changed.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"state": "mid_run"})"),
                           stateSetStart});

        registry.Register({"state.apply_to_model",
                           "Overwrites the model definition's body transforms and (optionally) initial velocities with a saved snapshot in one undoable step. Ground bodies are never moved.",
                           objectSchema({{"state", stringSchema("Saved snapshot UUID or name.")},
                                         {"apply_velocities", booleanSchema("True to also write linear and angular velocities onto bodies (default true for dynamic models)."), false}}),
                           objectSchema({{"changed", booleanSchema("True if any model field changed.")},
                                         {"matched_by_id", integerSchema("Bodies matched by entity UUID.")},
                                         {"matched_by_name", integerSchema("Bodies matched by unique entity name.")},
                                         {"missing_in_snapshot", arraySchema(stringSchema("Body name."), "Model bodies absent from the snapshot.")},
                                         {"extra_in_snapshot", arraySchema(stringSchema("Body name."), "Snapshot bodies absent from the model.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"state": "mid_run"})"),
                           stateApplyToModel});

        registry.Register({"state.export",
                           "Writes a simulation state snapshot (or the current Model definition) to a standalone .msimstate JSON file.",
                           objectSchema({{"path", pathSchema("Destination .msimstate file path.")},
                                         {"state", anySchema("Snapshot UUID, name, \"model\", or null (default \"model\")."), false}}),
                           objectSchema({{"path", stringSchema("Path that was written.")},
                                         {"name", stringSchema("Snapshot name.")},
                                         {"body_count", integerSchema("Number of bodies written.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "exported_state.msimstate", "state": "mid_run"})"),
                           stateExport});

        registry.Register({"state.import",
                           "Loads a standalone .msimstate file into the document as a new saved simulation state snapshot with a fresh identifier and reports how its bodies match the model.",
                           objectSchema({{"path", pathSchema("Source .msimstate file path.")},
                                         {"name", stringSchema("Optional explicit unique name (auto-uniquified if omitted)."), false},
                                         {"set_as_start", booleanSchema("True to select the imported snapshot as the start state (default false)."), false}}),
                           objectSchema({{"id", stringSchema("Identifier of the imported snapshot.")},
                                         {"name", stringSchema("Name of the imported snapshot.")},
                                         {"dimension_mismatch", booleanSchema("True if the imported snapshot has a different dimension than the model.")},
                                         {"matched_by_id", integerSchema("Model bodies matched by entity UUID.")},
                                         {"matched_by_name", integerSchema("Model bodies matched by unique name.")},
                                         {"missing_in_snapshot", arraySchema(stringSchema("Body name."), "Model bodies absent from the snapshot.")},
                                         {"extra_in_snapshot", arraySchema(stringSchema("Body name."), "Snapshot bodies absent from the model.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"path": "slider_crank.msimstate", "name": "imported_state"})"),
                           stateImport});

        registry.Register({"state.set_view",
                           "Sets the Simulation States panel selection and non-destructive viewport preview toggle without modifying the document.",
                           objectSchema({{"selected", anySchema("Snapshot UUID, name, \"model\", or null."), false},
                                         {"preview_in_viewport", booleanSchema("True to preview the selected state in the viewport while idle."), false}}),
                           objectSchema({{"selected", anySchema("Selected snapshot UUID, or null for Model definition.")},
                                         {"preview_in_viewport", booleanSchema("True if viewport preview is enabled.")},
                                         {"changed", booleanSchema("True if view state changed.")}}),
                           CommandEffect::SESSION,
                           example(R"({"selected": "mid_run", "preview_in_viewport": false})"),
                           stateSetView});
    }
}
