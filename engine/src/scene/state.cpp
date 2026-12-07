#include "state.h"

#include <cmath>
#include <optional>
#include <system_error>
#include <unordered_set>

#include "mse/core/fileio.h"

namespace mse
{
    namespace
    {
        constexpr uint32_t MaxBodyNameBytes = 256;
        constexpr double MinQuatNormSquared = 1e-24;
        constexpr double UnitQuatTolerance = 1e-12;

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

        Json vec3ToJson(const Vec3& v)
        {
            Json arr = Json::array();
            arr.push_back(v.x);
            arr.push_back(v.y);
            arr.push_back(v.z);
            return arr;
        }

        Json quatToJson(const Quat& q)
        {
            Json arr = Json::array();
            arr.push_back(q.w);
            arr.push_back(q.x);
            arr.push_back(q.y);
            arr.push_back(q.z);
            return arr;
        }

        bool vec3FromJson(const Json& json, Vec3& out, const char* fieldName, std::string& error)
        {
            if(!json.is_array() || json.size() != 3)
            {
                error = std::string("\"") + fieldName + "\" must be an array of 3 numbers";
                return false;
            }
            double values[3] = {};
            for(uint32_t i = 0; i < 3; ++i)
            {
                if(!jsonToDouble(json[i], values[i]) || !std::isfinite(values[i]))
                {
                    error = std::string("\"") + fieldName + "\" component " + std::to_string(i) + " must be a finite number";
                    return false;
                }
            }
            out = Vec3(values[0], values[1], values[2]);
            return true;
        }

        bool quatFromJson(const Json& json, Quat& out, const char* fieldName, std::string& error)
        {
            if(!json.is_array() || json.size() != 4)
            {
                error = std::string("\"") + fieldName + "\" must be an array of 4 numbers [w, x, y, z]";
                return false;
            }
            double values[4] = {};
            for(uint32_t i = 0; i < 4; ++i)
            {
                if(!jsonToDouble(json[i], values[i]) || !std::isfinite(values[i]))
                {
                    error = std::string("\"") + fieldName + "\" component " + std::to_string(i) + " must be a finite number";
                    return false;
                }
            }
            const double normSquared = values[0] * values[0] + values[1] * values[1] + values[2] * values[2] + values[3] * values[3];
            if(!std::isfinite(normSquared) || normSquared < MinQuatNormSquared)
            {
                error = std::string("\"") + fieldName + "\" quaternion is degenerate (length < 1e-12) or overflows";
                return false;
            }
            // Preserve unit quaternions within 1e-12 without renormalizing away last bits.
            if(std::fabs(normSquared - 1.0) > UnitQuatTolerance)
            {
                const double invNorm = 1.0 / std::sqrt(normSquared);
                values[0] *= invNorm;
                values[1] *= invNorm;
                values[2] *= invNorm;
                values[3] *= invNorm;
            }
            out = Quat(values[0], values[1], values[2], values[3]);
            return true;
        }

        const char* dimensionToString(ModelDimension dimension)
        {
            return dimension == ModelDimension::PLANAR ? "planar" : "spatial";
        }

        bool dimensionFromString(std::string_view text, ModelDimension& out)
        {
            if(text == "planar")
            {
                out = ModelDimension::PLANAR;
                return true;
            }
            if(text == "spatial")
            {
                out = ModelDimension::SPATIAL;
                return true;
            }
            return false;
        }

        const char* analysisToString(AnalysisType analysis)
        {
            return analysis == AnalysisType::KINEMATIC ? "kinematic" : "dynamic";
        }

        bool analysisFromString(std::string_view text, AnalysisType& out)
        {
            if(text == "kinematic")
            {
                out = AnalysisType::KINEMATIC;
                return true;
            }
            if(text == "dynamic")
            {
                out = AnalysisType::DYNAMIC;
                return true;
            }
            return false;
        }
    }

    bool isValidStateName(std::string_view name, std::string& reason)
    {
        if(!isValidUtf8(name))
        {
            reason = "state name is not valid UTF-8";
            return false;
        }
        if(name.size() > MaxStateNameBytes)
        {
            reason = "state name exceeds " + std::to_string(MaxStateNameBytes) + " bytes";
            return false;
        }
        for(char c : name)
        {
            const uint8_t b = static_cast<uint8_t>(c);
            if(b < 0x20u || b == 0x7Fu)
            {
                reason = "state name cannot contain ASCII control characters";
                return false;
            }
        }
        const std::string_view trimmed = trimAsciiWhitespace(name);
        if(trimmed.empty())
        {
            reason = "state name cannot be empty";
            return false;
        }
        if(equalsIgnoreCaseAscii(trimmed, ModelDefinitionStateName) || equalsIgnoreCaseAscii(trimmed, "model"))
        {
            reason = "state name is reserved for the built-in model definition";
            return false;
        }
        return true;
    }

    Json stateSnapshotToJson(const SimStateSnapshot& state)
    {
        Json obj = Json::object();
        obj["id"] = state.Id.ToString();
        obj["name"] = state.Name;
        obj["notes"] = state.Notes;
        obj["dimension"] = dimensionToString(state.Dimension);
        obj["analysis"] = analysisToString(state.Analysis);
        obj["time"] = state.Time;
        obj["has_velocities"] = state.HasVelocities;
        Json bodies = Json::array();
        for(const BodyStateEntry& body : state.Bodies)
        {
            Json entry = Json::object();
            entry["entity_id"] = body.EntityId.ToString();
            entry["name"] = body.Name;
            entry["position"] = vec3ToJson(body.Position);
            entry["rotation"] = quatToJson(body.Rotation);
            entry["angle"] = body.Angle;
            entry["linear_velocity"] = vec3ToJson(body.LinearVelocity);
            entry["angular_velocity"] = vec3ToJson(body.AngularVelocity);
            bodies.push_back(std::move(entry));
        }
        obj["bodies"] = std::move(bodies);
        return obj;
    }

    bool stateSnapshotFromJson(const Json& json, SimStateSnapshot& out, std::string& error)
    {
        if(!json.is_object())
        {
            error = "state snapshot must be a JSON object, found " + std::string(getJsonTypeName(json));
            return false;
        }

        SimStateSnapshot parsed;
        std::string idText;
        const Json* idJson = jsonFind(json, "id");
        const std::optional<Uuid> id = idJson != nullptr && jsonToString(*idJson, idText) ? Uuid::Parse(idText) : std::nullopt;
        if(!id || id->IsNil())
        {
            error = "state snapshot has missing or nil \"id\"";
            return false;
        }
        parsed.Id = *id;

        const Json* nameJson = jsonFind(json, "name");
        if(nameJson == nullptr || !jsonToString(*nameJson, parsed.Name))
        {
            error = "state snapshot has missing or non-string \"name\"";
            return false;
        }
        std::string nameReason;
        if(!isValidStateName(parsed.Name, nameReason))
        {
            error = nameReason;
            return false;
        }

        if(const Json* notesJson = jsonFind(json, "notes"))
        {
            if(!jsonToString(*notesJson, parsed.Notes))
            {
                error = "state snapshot \"notes\" must be a string";
                return false;
            }
            if(!isValidUtf8(parsed.Notes))
            {
                error = "state snapshot \"notes\" is not valid UTF-8";
                return false;
            }
            if(parsed.Notes.size() > MaxStateNotesBytes)
            {
                error = "state snapshot \"notes\" exceeds " + std::to_string(MaxStateNotesBytes) + " bytes";
                return false;
            }
        }

        std::string dimText;
        const Json* dimJson = jsonFind(json, "dimension");
        if(dimJson == nullptr || !jsonToString(*dimJson, dimText) || !dimensionFromString(dimText, parsed.Dimension))
        {
            error = "state snapshot \"dimension\" must be \"planar\" or \"spatial\"";
            return false;
        }

        std::string analysisText;
        const Json* analysisJson = jsonFind(json, "analysis");
        if(analysisJson == nullptr || !jsonToString(*analysisJson, analysisText) || !analysisFromString(analysisText, parsed.Analysis))
        {
            error = "state snapshot \"analysis\" must be \"kinematic\" or \"dynamic\"";
            return false;
        }

        const Json* timeJson = jsonFind(json, "time");
        if(timeJson == nullptr || !jsonToDouble(*timeJson, parsed.Time) || !std::isfinite(parsed.Time))
        {
            error = "state snapshot \"time\" must be a finite number";
            return false;
        }

        if(const Json* hasVelJson = jsonFind(json, "has_velocities"))
        {
            if(!jsonToBool(*hasVelJson, parsed.HasVelocities))
            {
                error = "state snapshot \"has_velocities\" must be a boolean";
                return false;
            }
        }

        const Json* bodiesJson = jsonFind(json, "bodies");
        if(bodiesJson == nullptr || !bodiesJson->is_array())
        {
            error = "state snapshot \"bodies\" must be an array";
            return false;
        }
        if(bodiesJson->size() > MaxStateBodies)
        {
            error = "state snapshot has more than " + std::to_string(MaxStateBodies) + " bodies";
            return false;
        }

        parsed.Bodies.reserve(bodiesJson->size());
        for(uint64_t i = 0; i < bodiesJson->size(); ++i)
        {
            const Json& bodyJson = (*bodiesJson)[i];
            if(!bodyJson.is_object())
            {
                error = "body entry " + std::to_string(i) + " must be an object";
                return false;
            }
            BodyStateEntry entry;
            if(const Json* entityIdJson = jsonFind(bodyJson, "entity_id"))
            {
                std::string entityIdText;
                const std::optional<Uuid> parsedEntityId = jsonToString(*entityIdJson, entityIdText) ? Uuid::Parse(entityIdText) : std::nullopt;
                if(!parsedEntityId)
                {
                    error = "body entry " + std::to_string(i) + " has invalid \"entity_id\"";
                    return false;
                }
                entry.EntityId = *parsedEntityId;
            }

            const Json* bodyNameJson = jsonFind(bodyJson, "name");
            if(bodyNameJson == nullptr || !jsonToString(*bodyNameJson, entry.Name) || !isValidUtf8(entry.Name) || entry.Name.size() > MaxBodyNameBytes)
            {
                error = "body entry " + std::to_string(i) + " has missing or invalid \"name\"";
                return false;
            }

            const Json* posJson = jsonFind(bodyJson, "position");
            if(posJson == nullptr || !vec3FromJson(*posJson, entry.Position, "position", error))
            {
                error = "body entry " + std::to_string(i) + ": " + (posJson == nullptr ? "missing \"position\"" : error);
                return false;
            }

            const Json* rotJson = jsonFind(bodyJson, "rotation");
            if(rotJson == nullptr || !quatFromJson(*rotJson, entry.Rotation, "rotation", error))
            {
                error = "body entry " + std::to_string(i) + ": " + (rotJson == nullptr ? "missing \"rotation\"" : error);
                return false;
            }

            if(const Json* angleJson = jsonFind(bodyJson, "angle"))
            {
                if(!jsonToDouble(*angleJson, entry.Angle) || !std::isfinite(entry.Angle))
                {
                    error = "body entry " + std::to_string(i) + ": \"angle\" must be a finite number";
                    return false;
                }
            }

            if(const Json* linVelJson = jsonFind(bodyJson, "linear_velocity"))
            {
                if(!vec3FromJson(*linVelJson, entry.LinearVelocity, "linear_velocity", error))
                {
                    error = "body entry " + std::to_string(i) + ": " + error;
                    return false;
                }
            }

            if(const Json* angVelJson = jsonFind(bodyJson, "angular_velocity"))
            {
                if(!vec3FromJson(*angVelJson, entry.AngularVelocity, "angular_velocity", error))
                {
                    error = "body entry " + std::to_string(i) + ": " + error;
                    return false;
                }
            }

            parsed.Bodies.push_back(std::move(entry));
        }

        out = std::move(parsed);
        return true;
    }

    Json sceneStatesToJson(const SceneStates& states)
    {
        Json obj = Json::object();
        if(!states.StartState.IsNil())
        {
            obj["start"] = states.StartState.ToString();
        }
        Json items = Json::array();
        for(const SimStateSnapshot& item : states.Items)
        {
            items.push_back(stateSnapshotToJson(item));
        }
        obj["items"] = std::move(items);
        return obj;
    }

    bool sceneStatesFromJson(const Json& json, SceneStates& out, std::string& error)
    {
        if(!json.is_object())
        {
            error = "\"states\" must be a JSON object, found " + std::string(getJsonTypeName(json));
            return false;
        }

        SceneStates parsed;
        if(const Json* startJson = jsonFind(json, "start"))
        {
            if(!startJson->is_null())
            {
                std::string startText;
                const std::optional<Uuid> startId = jsonToString(*startJson, startText) ? Uuid::Parse(startText) : std::nullopt;
                if(!startId)
                {
                    error = "\"states.start\" must be a valid UUID string";
                    return false;
                }
                // Preserve dangling start UUID as read (Rule 16).
                parsed.StartState = *startId;
            }
        }

        if(const Json* itemsJson = jsonFind(json, "items"))
        {
            if(!itemsJson->is_array())
            {
                error = "\"states.items\" must be an array";
                return false;
            }
            if(itemsJson->size() > MaxStateSnapshots)
            {
                error = "\"states.items\" exceeds the maximum of " + std::to_string(MaxStateSnapshots) + " snapshots";
                return false;
            }

            std::unordered_set<Uuid> seenIds;
            std::unordered_set<std::string> seenNames;
            parsed.Items.reserve(itemsJson->size());
            for(uint64_t i = 0; i < itemsJson->size(); ++i)
            {
                SimStateSnapshot item;
                std::string itemError;
                if(!stateSnapshotFromJson((*itemsJson)[i], item, itemError))
                {
                    error = "state " + std::to_string(i) + ": " + itemError;
                    return false;
                }
                if(!seenIds.insert(item.Id).second)
                {
                    error = "state " + std::to_string(i) + ": duplicate snapshot id " + item.Id.ToString();
                    return false;
                }
                if(!seenNames.insert(item.Name).second)
                {
                    error = "state " + std::to_string(i) + ": duplicate snapshot name '" + item.Name + "'";
                    return false;
                }
                parsed.Items.push_back(std::move(item));
            }
        }

        out = std::move(parsed);
        return true;
    }

    Json stateFileToJson(const SimStateSnapshot& state)
    {
        Json doc = Json::object();
        doc["format"] = "msim-state";
        doc["format_version"] = StateFileFormatVersion;
        doc["state"] = stateSnapshotToJson(state);
        return doc;
    }

    bool stateFileFromJson(const Json& json, SimStateSnapshot& out, std::string& error)
    {
        if(!json.is_object())
        {
            error = "state file must be a JSON object, found " + std::string(getJsonTypeName(json));
            return false;
        }
        std::string format;
        const Json* formatJson = jsonFind(json, "format");
        if(formatJson == nullptr || !jsonToString(*formatJson, format) || format != "msim-state")
        {
            error = "not a simulation state file: \"format\" is not \"msim-state\"";
            return false;
        }
        int64_t version = 0;
        const Json* versionJson = jsonFind(json, "format_version");
        if(versionJson == nullptr || !jsonToInt(*versionJson, version) || version < 1)
        {
            error = "\"format_version\" is missing or not a positive integer";
            return false;
        }
        if(static_cast<uint64_t>(version) > StateFileFormatVersion)
        {
            error = "the state file has format version " + std::to_string(version) + "; this program reads up to version " + std::to_string(StateFileFormatVersion);
            return false;
        }
        const Json* stateJson = jsonFind(json, "state");
        if(stateJson == nullptr)
        {
            error = "state file is missing \"state\"";
            return false;
        }
        return stateSnapshotFromJson(*stateJson, out, error);
    }

    bool saveStateFile(const std::filesystem::path& path, const SimStateSnapshot& state, std::string& error)
    {
        std::string text;
        if(!formatJson(stateFileToJson(state), JsonStyle::PRETTY, text))
        {
            error = "the state snapshot holds a value that cannot be serialized (non-finite number or invalid UTF-8)";
            return false;
        }
        if(text.size() > MaxStateFileBytes)
        {
            error = "the state file would exceed " + std::to_string(MaxStateFileBytes) + " bytes";
            return false;
        }
        if(!writeTextFile(path, text))
        {
            error = "cannot write state file '" + path.string() + "'";
            return false;
        }
        return true;
    }

    bool loadStateFile(const std::filesystem::path& path, SimStateSnapshot& out, std::string& error)
    {
        std::error_code code;
        const uint64_t size = std::filesystem::file_size(path, code);
        if(code)
        {
            error = "cannot read state file '" + path.string() + "': " + code.message();
            return false;
        }
        if(size > MaxStateFileBytes)
        {
            error = "state file '" + path.string() + "' is larger than " + std::to_string(MaxStateFileBytes) + " bytes";
            return false;
        }
        const std::optional<std::vector<uint8_t>> data = readBinaryFile(path);
        if(!data)
        {
            error = "cannot read state file '" + path.string() + "'";
            return false;
        }
        const std::optional<Json> doc = parseJson(std::string_view(reinterpret_cast<const char*>(data->data()), data->size()), error);
        if(!doc)
        {
            return false;
        }
        return stateFileFromJson(*doc, out, error);
    }
}
