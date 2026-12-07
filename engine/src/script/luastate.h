#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>

extern "C"
{
#include <lauxlib.h>
#include <lua.h>
#include <lualib.h>
}

#include "mse/core/filesource.h"
#include "mse/script/scripthost.h"

#include "binding.h"

// Keeps C++ helpers that hold non-trivially destructible locals out of line from functions that may raise a Lua
// longjmp (AGENTS.md rule 21), preventing MSVC /O2 from attaching C++ EH unwind frames across Lua longjmp calls.
#if defined(_MSC_VER)
    #define MSE_SCRIPT_NOINLINE __declspec(noinline)
#elif defined(__GNUC__) || defined(__clang__)
    #define MSE_SCRIPT_NOINLINE __attribute__((noinline))
#else
    #define MSE_SCRIPT_NOINLINE
#endif

// The sandboxed Lua state of a ScriptHost (private to engine/src/script): the allocator with its limit, the count
// hook with the budget of a call, the libraries a script gets, protected calls and what is kept of an error.
// Only files of engine/src/script include this header, and with it Lua's.
namespace mse
{
    struct ScriptRunState;
    struct ScriptResultsCache;

    // Everything a ScriptHost owns. A pointer to it is in the extra space of the Lua state and of every coroutine
    // (lua_getextraspace), where the allocator's callers, the hook and the trampoline find it.
    struct ScriptHostImpl
    {
        lua_State* State = nullptr;
        ScriptHostOptions Options;
        // where script files and modules are read from: the project directory, confined, or what the options gave
        // (a pack); nullptr: the state reads no file
        std::shared_ptr<const FileSource> Files;
        ScriptEnvironment Environment;
        ScriptStats Stats;

        // The allocator. MemoryLimit is Options.Limits.MemoryBytes unless a test narrowed it.
        uint64_t MemoryUsed = 0;
        uint64_t MemoryPeak = 0;
        uint64_t MemoryLimit = 0;
        // A request was refused during the current call, and where the main thread stood then (0: unknown).
        bool MemoryRefused = false;
        char MemoryFile[LUA_IDSIZE] = {};
        int32_t MemoryLine = 0;
        // The last refused request that grew a block: a second refusal of the same request is Lua's retry after
        // its emergency collection, and only then is it safe to look at the stack (luastate.cpp, allocate).
        void* RefusedBlock = nullptr;
        uint64_t RefusedOldSize = 0;
        uint64_t RefusedNewSize = 0;

        // The budget of the current call from the host.
        uint64_t CallInstructions = 0;
        bool BudgetExhausted = false;
        // the wall-clock bound ended the call, not the instruction budget
        bool TimeExhausted = false;
        char BudgetFile[LUA_IDSIZE] = {};
        int32_t BudgetLine = 0;
        bool HasDeadline = false;
        std::chrono::steady_clock::time_point Deadline;
        // a call from the host is running (calls do not nest)
        bool InCall = false;

        // log lines written during the current call
        uint32_t LogLines = 0;

        // The binding: the addresses of the metatables of the userdata types, the storage of API calls, the text
        // of the last argument error raised (an error that reaches the host with this text is of kind ARGUMENT).
        const void* MetaTables[ScriptUserTypeCount] = {};
        ScriptCallStorage Storage;
        std::string ArgumentError;

        // handles in use (ScriptRef)
        uint32_t ReferenceCount = 0;

        // The run this state belongs to (runstate.h): the Script instances, the script forces of the current
        // state, what waits for the flush. nullptr for a state that is not a run's (script.run, a check).
        ScriptRunState* Run = nullptr;
        // What the results functions keep between calls (runstate.h); made when first needed.
        std::shared_ptr<ScriptResultsCache> ResultsCache;
    };

    // The host of a state or of one of its coroutines.
    ScriptHostImpl& getScriptHost(lua_State* state);

    // Creates the state with its sandbox and the API. Returns false with `error` if that fails (the memory limit
    // is too small for the state itself); the host then holds no state.
    bool openScriptState(ScriptHostImpl& host, std::string& error);
    void closeScriptState(ScriptHostImpl& host);

    // Calls `function` under lua_pcall with `data` as its one argument (a light userdata), with a fresh budget.
    // `function` must be a C function that keeps to the rule of binding.cpp; what it leaves on the stack is
    // dropped. Returns false and fills Kind, File, Line and Message of `error` if the call failed, ran out of
    // budget or memory. The state is usable afterwards either way.
    bool callScriptProtected(ScriptHostImpl& host, lua_CFunction function, void* data, ScriptError& error);

    // Adds to the instruction count of the current call (what a C function did in place of instructions).
    void chargeScriptInstructions(ScriptHostImpl& host, uint64_t instructions);

    // The registry keys (addresses of these are used with lua_rawsetp).
    extern const char ScriptModuleCacheKey;
    extern const char ScriptReferenceTableKey;
    extern const char ScriptMetaTableKeys[ScriptUserTypeCount];

    // A path relative to the project directory -> the name by which the state's file source reads the file
    // (`sourceName`: the path as given) and the name it is known by: relative to the project directory with '/' and
    // every link resolved ("ai/controller.lua"), or the entry's name in a pack. The file is a regular file inside the
    // project directory - or an entry of the pack - of at most MaxScriptFileBytes. Returns false with `error`
    // otherwise ("... is outside the project directory", "... is not in the pack", ...).
    bool resolveScriptFile(const ScriptHostImpl& host, const std::filesystem::path& relativePath, std::string& sourceName, std::string& relativeName, std::string& error);
    // The file of a module name of require ("ai.controller" -> ai/controller.lua), checked before the file source
    // is asked.
    bool resolveScriptModule(const ScriptHostImpl& host, std::string_view name, std::string& sourceName, std::string& relativeName, std::string& error);
    // The text of a file resolveScriptFile found. False with `error` if it cannot be read.
    bool readScriptText(const ScriptHostImpl& host, const std::string& sourceName, const std::string& relativeName, std::string& text, std::string& error);

    // Splits "file:12: text" (the position Lua puts in front of a message) into its parts. Returns false and
    // leaves the outputs alone if the message has no such position.
    bool splitScriptPosition(std::string_view message, std::string& file, uint32_t& line, std::string& text);
}
