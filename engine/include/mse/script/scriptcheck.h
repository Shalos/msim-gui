#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"
#include "mse/script/scriptapi.h"
#include "mse/script/scripthost.h"

// Checks of script files that need no run.
namespace mse
{
    struct ScriptIssue
    {
        // the chunk or file name the check was given
        std::string File;
        // 0: the whole file
        uint32_t Line = 0;
        std::string Message;
    };

    // Most issues one check reports.
    inline constexpr uint32_t MaxScriptIssues = 1000;

    // Compiles the text (a syntax error is an issue with its line) and scans the source - comments and string
    // literals skipped - for uses `<table>.<name>` and `<table>:<name>` of the API's global tables (sim, vec3,
    // ...): a name that is not in the registry, or that is not available in `context`, is an issue with its line.
    // The scan knows nothing of local variables: a local that has the name of an API table is read as the table.
    // Appends to `issues`; returns true if it added none.
    bool checkScript(std::string_view text, std::string_view name, ScriptContext context, std::vector<ScriptIssue>& issues);
    // The same for a file (at most MaxScriptFileBytes; a file that cannot be read is an issue).
    bool checkScriptFile(const std::filesystem::path& path, ScriptContext context, std::vector<ScriptIssue>& issues);

    enum class ScriptPropertyKind : uint8_t
    {
        BOOLEAN,
        NUMBER,
        STRING
    };

    // "boolean", "number", "string".
    std::string_view getScriptPropertyKindName(ScriptPropertyKind kind);

    struct ScriptProperty
    {
        std::string Name;
        ScriptPropertyKind Kind = ScriptPropertyKind::NUMBER;
        // a boolean, a number or a string
        Json Default;
    };

    // Most properties a script class declares.
    inline constexpr uint32_t MaxScriptProperties = 256;

    struct ScriptDescription
    {
        // in the order of their names
        std::vector<ScriptProperty> Properties;
        // the callbacks the class defines, in the order of the lifecycle (on_create, on_start, ...)
        std::vector<std::string> Callbacks;
    };

    // The names of the callbacks of a Script component, in the order of the lifecycle.
    std::span<const char* const> getScriptCallbackNames();

    // Runs a script file (a path relative to the project directory) in a state of its own - RUN context, no
    // environment, so API calls that need a scene or a run fail while the file loads - and reads what the class
    // it returns declares. Returns false with `error` if the file does not load or does not return a class table.
    // `fence`: if not empty, no file outside that directory (links resolved) is read (the editor's --sandbox-dir).
    bool describeScript(const std::filesystem::path& relativePath, const std::filesystem::path& projectDirectory, const ScriptLimits& limits, ScriptDescription& description, ScriptError& error, const std::filesystem::path& fence = {});

    // Checks the Script components of a scene without a run, in scene order: every enabled Script names a file
    // (a warning if not: such a script does nothing), the file is found inside the project directory and loads
    // (describeScript; an error with formatScriptError's line, on the field "asset"), and every entry of
    // Script.fields that the script declares as a property has the declared kind (an error on the field
    // "fields"; an entry the script does not declare is passed to it as it is and is no issue). A file is
    // loaded once however many entities use it. At most MaxSceneIssues issues.
    std::vector<SceneIssue> checkSceneScripts(const Scene& scene, const std::filesystem::path& projectDirectory, const ScriptLimits& limits = ScriptLimits(), const std::filesystem::path& fence = {});
}
