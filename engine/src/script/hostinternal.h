#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>

#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/scene/components.h"
#include "mse/script/scriptcheck.h"
#include "mse/script/scripthost.h"

#include "binding.h"

// What the run of a scene's Script components needs of a ScriptHost beyond running a chunk (private to
// engine/src/script; no header of Lua is needed to use it): classes loaded from files, instance tables, calls of
// their methods with typed arguments, handles to Lua values. Every function returns false and fills `error` on
// failure; the state stays usable.
namespace mse
{
    // A value handed to Lua as an argument. Made with the functions below; what Text and Value point at must
    // live until the call returns.
    struct ScriptValue
    {
        enum class Kind : uint8_t
        {
            NIL,
            BOOLEAN,
            NUMBER,
            INTEGER,
            STRING,
            VEC3,
            QUAT,
            // nil for the nil identifier
            ENTITY,
            // a JSON value as a table (an object), a sequence (an array) or a plain value
            TABLE,
            // the value of a handle
            REF,
            // a table of named members (Fields, FieldCount)
            RECORD
        };
        Kind Type = Kind::NIL;
        bool Boolean = false;
        double Number = 0.0;
        int64_t Integer = 0;
        std::string_view Text;
        Vec3 Vector = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        Uuid Entity;
        const Json* Value = nullptr;
        ScriptRef Ref;
        const ScriptRecordField* Fields = nullptr;
        uint32_t FieldCount = 0;
    };

    ScriptValue scriptNil();
    ScriptValue scriptBoolean(bool value);
    ScriptValue scriptNumber(double value);
    ScriptValue scriptInteger(int64_t value);
    ScriptValue scriptString(std::string_view value);
    ScriptValue scriptVec3(const Vec3& value);
    ScriptValue scriptQuat(const Quat& value);
    ScriptValue scriptEntity(const Uuid& value);
    ScriptValue scriptTable(const Json& value);
    ScriptValue scriptReference(ScriptRef value);
    ScriptValue scriptRecord(std::span<const ScriptRecordField> fields);

    // Runs a script file of the project directory (a path relative to it) the way require runs a module - once
    // per state and file; a second call gives the same value - and gives a handle to the class table it returns.
    // `relativeName` gets the file's name relative to the project directory ("ai/controller.lua"), which is what
    // error positions show. A file that does not return a table is a LOAD error.
    bool loadScriptClass(ScriptHost& host, const std::filesystem::path& relativePath, ScriptRef& classTable, std::string& relativeName, ScriptError& error);

    // Creates the instance table of a class for an entity: a new table whose metatable has __index = the class;
    // every member of the class's `properties` table (a boolean, a number or a string each) copied into it;
    // then every member of `fields` (a JSON object of booleans, numbers and strings, or null) - a field the class
    // declares must have the declared kind (a LOAD error naming the field otherwise), a field it does not declare
    // is set as it is; then `entity` = the Entity (so no property can replace it).
    bool createScriptInstance(ScriptHost& host, ScriptRef classTable, const Uuid& entity, const Json& fields, ScriptRef& instance, ScriptError& error);

    // What a class table declares (the properties in the order of their names, the callbacks it defines - looked
    // up as the instance would find them, through the class's own metatable too).
    bool describeScriptClass(ScriptHost& host, ScriptRef classTable, ScriptDescription& description, ScriptError& error);

    // The member `name` of a table (found as Lua finds it: through __index). `member` is a new handle to it, or
    // none if it is nil; `isFunction` says whether it can be called with callScriptFunction.
    bool getScriptMember(ScriptHost& host, ScriptRef table, std::string_view name, ScriptRef& member, bool& isFunction, ScriptError& error);

    // Calls a function with arguments, under the budget of one call. With `result`, its first return value as
    // JSON (as ScriptHost::RunText). An error of the script fills Kind, File, Line and Message of `error`; the
    // caller adds what it knows (Script, Function, Entity).
    bool callScriptFunction(ScriptHost& host, ScriptRef function, std::span<const ScriptValue> arguments, ScriptError& error, Json* result = nullptr);

    // Calls object:name(arguments...) - the callback of an instance. A member that is nil is not an error:
    // `called` is false then and nothing happens. A member that is neither nil nor a function is an error.
    bool callScriptMethod(ScriptHost& host, ScriptRef object, std::string_view name, std::span<const ScriptValue> arguments, ScriptError& error, bool* called = nullptr, Json* result = nullptr);

    // Compiles Lua text without running it. A SYNTAX error with its line otherwise.
    bool compileScriptText(ScriptHost& host, std::string_view text, std::string_view chunkName, ScriptError& error);

    // Sets a global variable (fixtures of tests; values a host hands to a script).
    bool setScriptGlobal(ScriptHost& host, std::string_view name, const ScriptValue& value, ScriptError& error);

    // Gives a handle back; the value may be collected. The handle is none afterwards.
    void releaseScriptRef(ScriptHost& host, ScriptRef& reference);
    // Handles in use.
    uint32_t getScriptRefCount(ScriptHost& host);

    // Narrows the memory limit to what the state uses now plus `headroom` bytes; 0 restores the limit of the
    // host's options. For tests that exercise allocation failures in every path.
    void setScriptMemoryHeadroom(ScriptHost& host, uint64_t headroom);
}
