#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"

// The script API: every function, method and metamethod a Lua script can call, described once. The binding checks
// arguments against this table, the context of a state decides from it what exists there, docs/lua-api.md is
// generated from it, and the tests enumerate it.
namespace mse
{
    class ScriptCall;

    // Where a Lua state runs. RUN: the Script components of a run in the editor. EDITOR: a script that drives the
    // editor (script.run, --script). RUNTIME: the Script components of a run in the exported program.
    enum class ScriptContext : uint8_t
    {
        RUN,
        EDITOR,
        RUNTIME
    };

    // "run", "editor" or "runtime".
    std::string_view getScriptContextName(ScriptContext context);

    // Bits of ScriptApiFunction::Contexts.
    inline constexpr uint8_t ScriptInRun = 1;
    inline constexpr uint8_t ScriptInEditor = 2;
    inline constexpr uint8_t ScriptInRuntime = 4;
    inline constexpr uint8_t ScriptEverywhere = 7;

    // The bit of a context.
    constexpr uint8_t getScriptContextBit(ScriptContext context)
    {
        return static_cast<uint8_t>(1u << static_cast<uint8_t>(context));
    }

    // The kinds of values of the API; a parameter's Types is a combination of them (operator|).
    enum class ScriptValueType : uint32_t
    {
        NIL = 1,
        BOOLEAN = 2,
        // any number
        NUMBER = 4,
        // a number with an exact integer value
        INTEGER = 8,
        STRING = 16,
        // a table of plain data: converted to JSON when it is an argument (scripthost.h states the bounds)
        TABLE = 32,
        VEC3 = 64,
        QUAT = 128,
        ENTITY = 256,
        FUNCTION = 512,
        // every value, nil included
        ANY = 1024
    };

    constexpr uint32_t operator|(ScriptValueType a, ScriptValueType b)
    {
        return static_cast<uint32_t>(a) | static_cast<uint32_t>(b);
    }

    constexpr uint32_t operator|(uint32_t a, ScriptValueType b)
    {
        return a | static_cast<uint32_t>(b);
    }

    // "nil", "boolean", "number", "integer", "string", "table", "Vec3", "Quat", "Entity", "function", "any".
    std::string_view getScriptValueTypeName(ScriptValueType type);
    // The names of the bits of a mask joined with " or " ("Vec3 or number").
    std::string describeScriptValueTypes(uint32_t types);

    struct ScriptApiParam
    {
        const char* Name;
        // bits of ScriptValueType
        uint32_t Types;
        const char* Doc;
        // an argument that may be left out or nil
        bool Optional = false;

        constexpr ScriptApiParam(const char* name, uint32_t types, const char* doc, bool optional = false)
            : Name(name), Types(types), Doc(doc), Optional(optional)
        {
        }

        constexpr ScriptApiParam(const char* name, ScriptValueType type, const char* doc, bool optional = false)
            : Name(name), Types(static_cast<uint32_t>(type)), Doc(doc), Optional(optional)
        {
        }
    };

    struct ScriptApiFunction
    {
        // "sim.time" (a function of a global table), "print" (a global function), "Vec3:length" (a method: the
        // first parameter is self), "Vec3.__add" (a metamethod of a type).
        const char* Name;
        // sentences
        const char* Doc;
        std::vector<ScriptApiParam> Params;
        std::vector<ScriptApiParam> Returns;
        // Lua text, one or more statements, that runs (the tests run it).
        const char* Example;
        // bits ScriptInRun, ScriptInEditor, ScriptInRuntime
        uint8_t Contexts;
        // any number of further values of the last parameter's type (print only)
        bool Variadic = false;
        // The implementation: ordinary C++ that reads its arguments from the call and stores its results or its
        // error there (engine/src/script/binding.h). It never calls Lua.
        bool (*Run)(ScriptCall& call);
        // the implementation asks for file and line of the calling script (the log functions)
        bool WantsCaller = false;
    };

    // Every function of the API, in a fixed order: by file, as registered.
    std::span<const ScriptApiFunction> getScriptApi();
    // The entry of a name ("sim.time", "Vec3:length"), or nullptr.
    const ScriptApiFunction* findScriptApiFunction(std::string_view name);
    // "sim.add_force(entity: Entity, force: Vec3, point?: Vec3)", "Vec3:length() -> number",
    // "Quat:to_axis_angle() -> Vec3, number", "print(...: any)". A method's self is not written.
    std::string getScriptApiSignature(const ScriptApiFunction& function);
    // The names of the contexts of a mask joined with ", " ("run, runtime").
    std::string describeScriptContexts(uint8_t contexts);
    // The registry as JSON: an array of {name, signature, doc, params[], returns[], contexts[], example}; with a
    // name, that one entry or null. For the command script.api.
    Json scriptApiToJson(std::string_view name = {});
    // The whole of docs/lua-api.md: the sandbox, the limits, the types and the life of a script from constants, then
    // every function grouped by namespace.
    std::string generateScriptApiDocs();
}
