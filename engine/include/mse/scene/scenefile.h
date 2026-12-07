#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/checksum.h"
#include "mse/core/filesource.h"
#include "mse/core/json.h"
#include "mse/scene/scene.h"

// Scenes as files: the model file ".msim" (JSON text) and the compiled model ".msimb" (binary). Both hold the same
// document and are read under the same rules; docs/model-format.md describes them.
namespace mse
{
    // The version written into both formats. A reader refuses a newer one.
    inline constexpr uint32_t SceneFormatVersion = 1;
    // Largest file a reader accepts (64 MiB, some tens of thousands of entities as text). A reader builds the whole
    // document in memory, which takes a multiple of the file's size; the limit keeps that multiple harmless for
    // a file made to be as bad as possible.
    inline constexpr uint64_t MaxSceneFileBytes = 64ull * 1024 * 1024;
    // Most warnings a reader collects; if there are more, the last entry says so.
    inline constexpr uint32_t MaxLoadWarnings = 100;

    struct SceneLoadResult
    {
        // The scene, or nullptr with Error set.
        std::unique_ptr<Scene> Loaded;
        std::string Error;
        // What was skipped (unknown keys and components) and what validateScene finds in the loaded scene (for
        // example references to entities that do not exist). A scene with warnings is loaded as it is in the file.
        std::vector<std::string> Warnings;
        // True if the data was a compiled model (.msimb), false for model text.
        bool Binary = false;
    };

    // The document: {"format": "msim", "format_version": 1, "settings": {...}, "entities": [...]}, entities in
    // GetEntitiesInOrder order, components in table order, every field written except one marked OmittedAtDefault
    // that holds its default (a point field that is not set).
    Json sceneToJson(const Scene& scene);
    // Reading rules (the same for both file formats):
    //   - "format" must be "msim" and "format_version" between 1 and SceneFormatVersion;
    //   - a key, a component or a field the reader does not know is skipped with a warning (and so is lost when
    //     the scene is saved again); a field that is missing keeps its default;
    //   - a value of the wrong type, a number that is not finite, an unknown enumeration name, an entity without
    //     or with a repeated identifier, a parent that does not exist or a cycle of parents is an error;
    //   - numbers outside a field's range and references to entities that do not exist are loaded and reported as
    //     warnings.
    SceneLoadResult sceneFromJson(const Json& document);

    // One entity as it stands in the document: {"id": "...", "components": {...}}.
    Json entityToJson(const Scene& scene, Entity entity);
    // Adds the entity such an object describes to a scene, under the parent its Hierarchy component names (which
    // must exist in the scene, or be null) at sibling position `index`. Returns NullEntity, sets `error` and leaves
    // the scene as it was if the object is malformed or the identifier is in use.
    Entity entityFromJson(Scene& scene, const Json& json, uint32_t index, std::vector<std::string>& warnings, std::string& error);

    // ".msim": the document as pretty-printed JSON (formatJson). The same scene gives the same bytes. Returns false
    // and sets `error` if the scene holds something JSON cannot carry exactly (text that is not valid UTF-8).
    bool writeSceneText(const Scene& scene, std::string& text, std::string& error);
    SceneLoadResult readSceneText(std::string_view text);

    // ".msimb": a 32-byte header (magic, format version, payload size, CRC-32 of the payload, CRC-32 of the header)
    // and the document in a binary encoding with a string table, all little-endian. Doubles are stored as their bits.
    bool writeSceneBinary(const Scene& scene, std::vector<uint8_t>& data, std::string& error);
    // Errors: not a compiled model, a newer format version, a wrong size or checksum (the file is damaged), or a
    // payload that does not decode; then the rules of sceneFromJson.
    SceneLoadResult readSceneBinary(std::span<const uint8_t> data);
    // True if the data starts with the magic of a compiled model.
    bool isSceneBinary(std::span<const uint8_t> data);

    // Files. saveScene writes ".msim" text unless `binary`; loadScene reads either format, told apart by the magic.
    // Both report failures in the result (and saveScene by returning false with `error` set); nothing is thrown.
    bool saveScene(const Scene& scene, const std::filesystem::path& path, bool binary, std::string& error);
    SceneLoadResult loadScene(const std::filesystem::path& path);
    // The same from a file source (mse/core/filesource.h): the model `name` of a directory or of a pack.
    SceneLoadResult loadSceneFrom(const FileSource& files, std::string_view name);
}
