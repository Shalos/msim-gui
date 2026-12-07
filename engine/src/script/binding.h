#pragma once

#include <cstdint>
#include <format>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/scene/components.h"
#include "mse/script/scriptapi.h"
#include "mse/script/scripthost.h"

// The binding between the API's implementations and Lua (private to engine/src/script): the call object an
// implementation works with, the storage its results wait in, and the registration of the API files. binding.cpp
// states the rule all of it follows (no C++ object with a destructor is alive where Lua can raise).
struct lua_State;

namespace mse
{
    // A handle to a Lua value the host keeps alive (a script class, an instance table). 0: none.
    struct ScriptRef
    {
        uint32_t Id = 0;
    };

    // One argument as phase A of the trampoline read it. Trivially constructible and destructible on purpose: an
    // array of them lives in a frame for every call and is not initialized.
    struct ScriptArgument
    {
        // What was passed: NIL (also: left out), BOOLEAN, NUMBER (a float), INTEGER, STRING, TABLE, VEC3, QUAT,
        // ENTITY, FUNCTION, or ANY for everything else (a coroutine, a foreign userdata).
        ScriptValueType Type;
        // TABLE: the index of the converted value in the call storage; -1 if the parameter did not ask for one
        int32_t Table;
        // NUMBER and INTEGER: [0]; VEC3: x, y, z; QUAT: w, x, y, z
        double Values[4];
        // INTEGER: the value; BOOLEAN: 0 or 1; ENTITY: the identifier's high half
        int64_t Integer;
        // STRING: the bytes (they belong to Lua and stay valid during the call)
        const char* Text;
        // STRING: the length; ENTITY: the identifier's low half
        uint64_t Size;
    };

    enum class ScriptResultKind : uint8_t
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
        // an array of entities
        ENTITY_LIST,
        NUMBER_ARRAY,
        STRING_ARRAY,
        // a JSON value as Lua data: an object a table, an array a sequence, null nil
        JSON,
        // the value of a handle (nil for none)
        REF,
        // Lua text to load and run once: the module of require (Text: the source, Name: the chunk name)
        CHUNK,
        // a table with named members of the API's types (Fields: all of them)
        RECORD,
        // an array of such tables (Fields: RecordSize members per table, one table after the other)
        RECORD_LIST
    };

    // One named member of a table that an API function returns or a callback receives (a contact, a hit). Plain
    // data: Name and Text point at string literals.
    struct ScriptRecordField
    {
        enum class Kind : uint8_t
        {
            NUMBER,
            INTEGER,
            TEXT,
            VEC3,
            // nil (the member is absent) for the nil identifier
            ENTITY
        };
        const char* Name = "";
        Kind Type = Kind::NUMBER;
        double Values[3] = {0.0, 0.0, 0.0};
        int64_t Integer = 0;
        const char* Text = "";
        Uuid Entity;
    };

    ScriptRecordField scriptRecordNumber(const char* name, double value);
    ScriptRecordField scriptRecordInteger(const char* name, int64_t value);
    ScriptRecordField scriptRecordText(const char* name, const char* text);
    ScriptRecordField scriptRecordVec3(const char* name, const Vec3& value);
    ScriptRecordField scriptRecordEntity(const char* name, const Uuid& value);

    // One result waiting for phase C. The strings and vectors keep their memory from call to call.
    struct ScriptResult
    {
        ScriptResultKind Kind = ScriptResultKind::NIL;
        bool Boolean = false;
        double Number = 0.0;
        int64_t Integer = 0;
        Vec3 Vector = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        Uuid Entity;
        uint32_t Ref = 0;
        std::string Text;
        std::string Name;
        std::vector<double> Numbers;
        std::vector<Uuid> Entities;
        std::vector<std::string> Strings;
        Json Value;
        std::vector<ScriptRecordField> Fields;
        uint32_t RecordSize = 0;
    };

    // Most values one API function returns.
    inline constexpr uint32_t MaxScriptResults = 8;

    // The storage of the host that the results (or the error text) of an API call wait in between the
    // implementation's return and the moment they are pushed. Reused by every call; never grows beyond the fixed
    // counts here and what one implementation returns.
    struct ScriptCallStorage
    {
        ScriptResult Results[MaxScriptResults];
        uint32_t ResultCount = 0;
        std::string Error;
        // table arguments converted to JSON
        std::vector<Json> Tables;
        uint32_t TableCount = 0;
        // file and line of the calling script (functions with WantsCaller)
        std::string CallerFile;
        uint32_t CallerLine = 0;
    };

    // What an implementation (ScriptApiFunction::Run) sees of its call. It reads arguments by position (0 is the
    // first parameter of the registry entry; for a method that is self), which were checked against the entry's
    // parameters before it was called, stores results in the order they are returned, or fails with a message.
    class ScriptCall
    {
        public:
        ScriptCall(ScriptHostImpl& host, const ScriptApiFunction& function);

        const ScriptApiFunction& GetFunction() const;
        ScriptHostImpl& GetHost();
        ScriptEnvironment& GetEnvironment();
        ScriptContext GetContext() const;

        uint32_t GetArgumentCount() const;
        // NIL for an argument that was left out or is nil.
        ScriptValueType GetType(uint32_t index) const;
        bool IsNil(uint32_t index) const;
        bool GetBoolean(uint32_t index) const;
        // a NUMBER or an INTEGER argument
        double GetNumber(uint32_t index) const;
        int64_t GetInteger(uint32_t index) const;
        std::string_view GetString(uint32_t index) const;
        Vec3 GetVec3(uint32_t index) const;
        Quat GetQuat(uint32_t index) const;
        Uuid GetEntity(uint32_t index) const;
        // a TABLE argument as JSON (an array, or an object for a table with string keys and for an empty table)
        const Json& GetTable(uint32_t index) const;
        // The value with a default for a NIL argument.
        double GetNumberOr(uint32_t index, double fallback) const;

        // Position of the calling script; empty and 0 unless the registry entry has WantsCaller.
        std::string_view GetCallerFile() const;
        uint32_t GetCallerLine() const;

        void ReturnNil();
        void ReturnBoolean(bool value);
        void ReturnNumber(double value);
        void ReturnInteger(int64_t value);
        void ReturnString(std::string_view value);
        void ReturnVec3(const Vec3& value);
        void ReturnQuat(const Quat& value);
        void ReturnEntity(const Uuid& value);
        void ReturnRef(ScriptRef value);
        // The containers to fill (empty when returned).
        std::vector<Uuid>& ReturnEntityList();
        std::vector<double>& ReturnNumberArray();
        std::vector<std::string>& ReturnStringArray();
        Json& ReturnJson();
        // One table: the members to fill (empty when returned).
        std::vector<ScriptRecordField>& ReturnRecord();
        // An array of tables of `fieldsPerRecord` members each (at least 1): the members of all tables, one table
        // after the other (empty when returned).
        std::vector<ScriptRecordField>& ReturnRecordList(uint32_t fieldsPerRecord);
        // A module: phase C loads `source` as the chunk `chunkName`, runs it once and caches its value under
        // `chunkName`. Must be the only result.
        void ReturnChunk(std::string_view source, std::string_view chunkName);

        // Stores the error and returns false: `return call.Fail("...")`. The text names the function
        // ("Vec3:normalized: ..."); the position of the calling script is put in front when it is raised.
        bool Fail(std::string_view message);
        template <typename... Args>
        bool Fail(std::format_string<Args...> format, Args&&... args)
        {
            return Fail(std::string_view(std::format(format, std::forward<Args>(args)...)));
        }

        // For the trampoline.
        ScriptArgument* GetArguments();
        void SetArgumentCount(uint32_t count);

        private:
        ScriptResult* AddResult(ScriptResultKind kind);

        ScriptHostImpl& mHost;
        const ScriptApiFunction& mFunction;
        uint32_t mCount = 0;
        ScriptArgument mArguments[MaxScriptArguments] = {};
    };

    // The API files: each appends its entries. scriptapi.cpp calls them in this order; a new file of functions is
    // one more line here and there.
    void registerScriptBaseApi(std::vector<ScriptApiFunction>& api);
    void registerScriptMathApi(std::vector<ScriptApiFunction>& api);
    void registerScriptLogApi(std::vector<ScriptApiFunction>& api);
    void registerScriptSceneApi(std::vector<ScriptApiFunction>& api);
    void registerScriptSimApi(std::vector<ScriptApiFunction>& api);
    void registerScriptResultsApi(std::vector<ScriptApiFunction>& api);
    void registerScriptPhysicsApi(std::vector<ScriptApiFunction>& api);
    void registerScriptInputApi(std::vector<ScriptApiFunction>& api);
    void registerScriptEditorApi(std::vector<ScriptApiFunction>& api);

    // The userdata types of the API.
    enum class ScriptUserType : uint8_t
    {
        VEC3,
        QUAT,
        ENTITY
    };
    inline constexpr uint32_t ScriptUserTypeCount = 3;

    // "1.5", "3.0", "nan", "inf": a number as the API's own texts write it (shortest form that reads back).
    std::string formatScriptNumber(double value);
    // "Vec3(1.0, 2.0, 3.0)", "Quat(1.0, 0.0, 0.0, 0.0)", "Entity(<identifier>)".
    std::string formatScriptVec3(const Vec3& value);
    std::string formatScriptQuat(const Quat& value);
    std::string formatScriptEntity(const Uuid& value);

    // Installs the API in a state: the metatables of the userdata types, the global tables, every registry
    // function that is available in the host's context and a stub for every other one. Raises Lua errors: called
    // inside a protected call.
    void installScriptApi(lua_State* state, ScriptHostImpl& host);

    // Lua value at `index` -> JSON, with raw access only (no metamethod runs, nothing raises). Returns false with
    // `error` for a value without a JSON form or beyond the bounds.
    bool scriptValueToJson(lua_State* state, ScriptHostImpl& host, int32_t index, Json& out, std::string& error);
    // JSON -> a Lua value on the stack. Raises Lua errors (memory): the caller holds nothing with a destructor.
    void pushScriptJson(lua_State* state, const Json& value, uint32_t depth = 0);
    // The value of a handle (nil for none). Raises memory errors.
    void pushScriptReference(lua_State* state, ScriptRef reference);
    // Loads Lua text as the chunk "@<name>" (text only), runs it once and leaves its value on the stack (true for
    // a module that returns nothing); a module that was loaded before is not run again (the cache of the state,
    // by name). Returns 1. Raises: syntax errors, the module's own errors, a cycle. `source` is not read after
    // the chunk was compiled. With `syntaxError`, that is set to true before a syntax error of this text is raised.
    int32_t loadScriptModule(lua_State* state, const char* source, uint64_t sourceSize, const char* name, uint64_t nameSize, bool* syntaxError = nullptr);
    // The signature of the registry entry of an index (computed once).
    const std::string& getScriptApiSignatureText(uint32_t index);
    // Pushes a userdata of the type. Raise memory errors.
    void pushScriptVec3(lua_State* state, const Vec3& value);
    void pushScriptQuat(lua_State* state, const Quat& value);
    // nil for the nil identifier
    void pushScriptEntity(lua_State* state, const Uuid& value);
    // A table of the members. Raises memory errors.
    void pushScriptRecord(lua_State* state, const ScriptRecordField* fields, uint32_t count);
}
