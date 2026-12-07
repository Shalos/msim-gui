#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>

#include "mse/core/filesource.h"
#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/script/scriptapi.h"

// One sandboxed Lua state and what bounds it. Nothing here shows Lua's own types: only engine/src/script includes
// Lua's headers.
namespace mse
{
    class Scene;
    class SimRunner;
    class SimRecording;
    class Input;
    struct ScriptHostImpl;

    // The bounds of a state. Create brings values outside the stated ranges into them.
    inline constexpr uint64_t MinScriptMemoryBytes = 1ull << 20;
    inline constexpr uint64_t MaxScriptMemoryBytes = 1ull << 30;
    inline constexpr uint64_t MinScriptCallInstructions = 1000;
    inline constexpr uint64_t MaxScriptCallInstructions = 1ull << 40;
    // The count hook fires every so many instructions of the virtual machine: the grain of the budget and of the
    // counted instructions (a call shorter than this counts as none).
    inline constexpr uint32_t ScriptHookInterval = 1000;
    // Longest string string.rep builds (bytes).
    inline constexpr uint64_t MaxScriptStringBytes = 16ull << 20;
    // Longest range the table functions that loop in C work on (elements).
    inline constexpr uint64_t MaxScriptTableRange = 16777216;
    // Largest worst-case work of one pattern match (steps of Lua's backtracking matcher) and longest pattern.
    inline constexpr double MaxScriptPatternWork = 1e9;
    inline constexpr uint32_t MaxScriptPatternBytes = 256;
    // Log lines one call from the host into Lua may write; one more line says that the rest was dropped.
    inline constexpr uint32_t MaxScriptLogLinesPerCall = 1000;
    // Largest script file (bytes).
    inline constexpr uint64_t MaxScriptFileBytes = 1ull << 20;
    // A table that crosses the boundary as data (an argument of kind table, a chunk's return value): deepest
    // nesting and most values.
    inline constexpr uint32_t MaxScriptTableDepth = 32;
    inline constexpr uint32_t MaxScriptTableValues = 100000;
    // Most arguments of one API call (print takes any number up to this).
    inline constexpr uint32_t MaxScriptArguments = 64;
    // Most values the host keeps a handle to (classes, instances).
    inline constexpr uint32_t MaxScriptReferences = 65536;

    struct ScriptLimits
    {
        // Memory of the Lua state (MinScriptMemoryBytes ... MaxScriptMemoryBytes). Beyond it an allocation is
        // refused and the call ends with a MEMORY error.
        uint64_t MemoryBytes = 64ull << 20;
        // Instructions of the virtual machine one call from the host into Lua may execute (one callback, one
        // RunText); MinScriptCallInstructions ... MaxScriptCallInstructions. Beyond it the call ends with a BUDGET
        // error. Counted, not timed: the same script ends at the same place on every machine.
        uint64_t CallInstructions = 10000000;
        // Wall-clock bound of one call in seconds, 0 = none. Used only in the EDITOR context (a run's callbacks
        // must not depend on the machine's speed).
        double WallSeconds = 0.0;
    };

    enum class ScriptErrorKind : uint8_t
    {
        NONE,
        // the text is not Lua
        SYNTAX,
        // a file that is missing, too large, outside the project directory, or does not return what it must
        LOAD,
        // an error raised while the script ran
        RUNTIME,
        // an API function called with wrong arguments (not caught by the script)
        ARGUMENT,
        // the instruction budget or the wall-clock bound
        BUDGET,
        // the memory limit
        MEMORY
    };

    // "none", "syntax", "load", "runtime", "argument", "budget", "memory".
    std::string_view getScriptErrorKindName(ScriptErrorKind kind);

    struct ScriptError
    {
        ScriptErrorKind Kind = ScriptErrorKind::NONE;
        // The script file (relative to the project directory) or the chunk name the call was made for.
        std::string Script;
        // The callback's name, or "chunk".
        std::string Function;
        // The entity whose script failed (nil: none) and its name.
        Uuid Entity;
        std::string EntityName;
        // Where the error was raised: the position Lua puts in front of a message, or the position recorded when
        // the budget or the memory ran out. Empty and 0 if unknown.
        std::string File;
        uint32_t Line = 0;
        // The message without the position.
        std::string Message;
    };

    // One line: "controller.lua:12: attempt to index a nil value (field 'x') [script controller.lua, entity 'arm',
    // on_fixed_update]". Parts that are empty are left out.
    std::string formatScriptError(const ScriptError& error);

    class ScriptEditorBridge;

    // What the API functions of a state work on. A null member makes the functions that need it fail with a
    // message.
    struct ScriptEnvironment
    {
        ScriptContext Context = ScriptContext::RUN;
        // run: the run's copy of the scene; editor: nullptr (the document is changed through editor.exec)
        Scene* MutableScene = nullptr;
        // run: the same scene; editor: the document
        const Scene* ReadScene = nullptr;
        // nullptr: there is no run
        SimRunner* Runner = nullptr;
        std::shared_ptr<SimRecording> Results;
        const Input* Keys = nullptr;
        ScriptEditorBridge* Editor = nullptr;
    };

    // The editor as a script of the EDITOR context sees it. Implemented in the editor library.
    class ScriptEditorBridge
    {
        public:
        virtual ~ScriptEditorBridge() = default;

        // Executes a command. Returns false with `error` (one line) if it failed.
        virtual bool Exec(std::string_view name, const Json& params, Json& result, std::string& error) = 0;
        // Called before every API call in the editor context: brings the environment up to date (the document, the
        // session's run and results may have changed through Exec).
        virtual void Refresh(ScriptEnvironment& environment) = 0;
        // The arguments given to the script (--script FILE -- a b).
        virtual std::span<const std::string> GetArgs() const = 0;
    };

    struct ScriptHostOptions
    {
        ScriptContext Context = ScriptContext::RUN;
        ScriptLimits Limits;
        // The directory script files and modules are read from; nothing outside it is ever read. Empty: the state
        // reads no file at all.
        std::filesystem::path ProjectDirectory;
        // Where script files and modules are read from instead of the project directory, if given: the pack of an
        // exported program. Nothing but this source is then read.
        std::shared_ptr<const FileSource> Files;
        // Seed of math.random: the same seed gives the same numbers.
        uint64_t Seed = 1;
        ScriptEditorBridge* Editor = nullptr;
        // RunText and RunFile give null for a returned value that has no JSON form (a function, a class table)
        // instead of failing: for a caller that offers the value but does not need it (the command script.run).
        bool NullForUnconvertibleResult = false;
    };

    struct ScriptStats
    {
        // Instructions of the last call and of all calls (multiples of ScriptHookInterval).
        uint64_t Instructions = 0;
        uint64_t TotalInstructions = 0;
        // Memory of the Lua state now and at its highest.
        uint64_t MemoryBytes = 0;
        uint64_t MemoryPeak = 0;
        // Calls from the host into Lua.
        uint64_t Calls = 0;
    };

    // One sandboxed Lua state (docs/lua-api.md describes the sandbox). A call that fails - by an error of the
    // script, the budget or the memory limit - leaves the state usable. Not thread safe; one host is used from one
    // thread.
    class ScriptHost
    {
        public:
        // nullptr after logging the reason if the state cannot be created.
        static std::unique_ptr<ScriptHost> Create(const ScriptHostOptions& options);
        ~ScriptHost();
        ScriptHost(const ScriptHost&) = delete;
        ScriptHost& operator=(const ScriptHost&) = delete;

        // What the API functions work on from now on. The context stays that of Create; a null Editor keeps the
        // bridge of Create.
        void SetEnvironment(const ScriptEnvironment& environment);
        const ScriptEnvironment& GetEnvironment() const;
        ScriptContext GetContext() const;

        // Runs Lua text as a chunk called `chunkName` (it is what error positions name). With `result`, the
        // chunk's first return value as JSON: nil is null, a table of plain data an array or an object (within
        // MaxScriptTableDepth and MaxScriptTableValues; a Vec3 is an array of three numbers, a Quat of four in the
        // order w, x, y, z, an entity its identifier); a value without a JSON form is an error. Returns false and
        // fills `error` on failure.
        bool RunText(std::string_view text, std::string_view chunkName, Json* result, ScriptError& error);
        // The same for a file of the project directory (a path relative to it; the file is run every time).
        bool RunFile(const std::filesystem::path& relativePath, Json* result, ScriptError& error);

        const ScriptStats& GetStats() const;

        // For the script module's own files (engine/src/script/hostinternal.h has the entry points a run uses).
        ScriptHostImpl& GetImpl();

        private:
        ScriptHost();

        std::unique_ptr<ScriptHostImpl> mImpl;
    };
}
