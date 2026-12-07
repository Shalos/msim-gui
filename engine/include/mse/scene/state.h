#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/scene/components.h"

namespace mse
{
    // Bounds on simulation state snapshots (carried in .msim/.msimb and standalone .msimstate files).
    inline constexpr uint32_t MaxStateSnapshots = 64;
    inline constexpr uint32_t MaxStateBodies = 4096;
    inline constexpr uint32_t MaxStateNameBytes = 128;
    inline constexpr uint32_t MaxStateNotesBytes = 1024;
    inline constexpr uint64_t MaxStateFileBytes = 16ull * 1024ull * 1024ull;
    inline constexpr uint32_t StateFileFormatVersion = 1;
    inline constexpr const char* ModelDefinitionStateName = "Model definition";

    // Pose and velocity of one non-ground body captured in a simulation state snapshot.
    // AngularVelocity is body-local omega' in spatial (3D) models and (0, 0, omega_z) in planar (2D) models.
    struct BodyStateEntry
    {
        Uuid EntityId;
        std::string Name;
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        double Angle = 0.0;
        Vec3 LinearVelocity = Vec3(0.0);
        Vec3 AngularVelocity = Vec3(0.0);

        bool operator==(const BodyStateEntry&) const = default;
    };

    // One named simulation state snapshot belonging to a scene or standalone .msimstate file.
    // Id is always non-nil; nil is reserved for the built-in "Model definition" start state.
    struct SimStateSnapshot
    {
        Uuid Id;
        std::string Name;
        std::string Notes;
        ModelDimension Dimension = ModelDimension::PLANAR;
        AnalysisType Analysis = AnalysisType::DYNAMIC;
        double Time = 0.0;
        bool HasVelocities = true;
        std::vector<BodyStateEntry> Bodies;

        bool operator==(const SimStateSnapshot&) const = default;
    };

    // Simulation state snapshots stored on a Scene, together with the selected StartState (nil = "Model definition").
    struct SceneStates
    {
        Uuid StartState;
        std::vector<SimStateSnapshot> Items;

        bool IsEmpty() const
        {
            return StartState.IsNil() && Items.empty();
        }

        bool operator==(const SceneStates&) const = default;
    };

    // Checks that `name` is valid UTF-8, trimmed non-empty, <= MaxStateNameBytes, free of ASCII control characters,
    // and not reserved ("Model definition" or "model", case-insensitive).
    bool isValidStateName(std::string_view name, std::string& reason);

    Json stateSnapshotToJson(const SimStateSnapshot& state);
    bool stateSnapshotFromJson(const Json& json, SimStateSnapshot& out, std::string& error);

    Json sceneStatesToJson(const SceneStates& states);
    bool sceneStatesFromJson(const Json& json, SceneStates& out, std::string& error);

    Json stateFileToJson(const SimStateSnapshot& state);
    bool stateFileFromJson(const Json& json, SimStateSnapshot& out, std::string& error);
    bool saveStateFile(const std::filesystem::path& path, const SimStateSnapshot& state, std::string& error);
    bool loadStateFile(const std::filesystem::path& path, SimStateSnapshot& out, std::string& error);
}
