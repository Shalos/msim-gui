// THE RULE OF THIS MODULE: never a Lua error across a C++ frame that holds an object with a destructor.
//
// Lua is built as C. An error - a wrong argument, a failed allocation, the instruction budget - is a longjmp to
// the nearest protected call, and a longjmp runs no destructor: a std::string, a Json or a std::vector that is
// alive in a frame the jump passes is leaked, or worse, left half-built. So:
//
// 1. Every call from the host into Lua is lua_pcall of a C function without upvalues plus one light userdata
//    (neither push allocates, so neither can raise). Everything that can raise - pushing arguments, lua_getfield,
//    lua_call - happens inside that function, whose locals are trivially destructible (numbers, pointers).
//    callScriptProtected (luastate.cpp) is that call.
//
// 2. Every API function is entered through the one trampoline below, in three phases:
//    A  read and check the arguments, using only functions of Lua that cannot raise:
//         lua_gettop, lua_type, lua_typename, lua_toboolean, lua_isinteger, lua_tonumberx, lua_tointegerx,
//         lua_tolstring ONLY on a value whose lua_type is LUA_TSTRING (on a number it converts, allocates and can
//         raise), lua_touserdata, lua_topointer, lua_getmetatable, lua_rawequal, lua_rawlen, lua_rawgeti,
//         lua_rawget with a key that is already on the stack, lua_next, lua_pushvalue, lua_pushnil, lua_settop /
//         lua_pop, lua_checkstack (returns 0 instead of raising), lua_getstack, lua_getinfo with "Sl".
//       Never: lua_pushstring / lua_pushlstring / lua_pushfstring, lua_newtable, lua_newuserdatauv, lua_getfield,
//       lua_setfield, lua_gettable, lua_len, lua_concat, lua_call, anything luaL_check* or luaL_error.
//       The arguments end up in a ScriptCall: plain values, pointers into Lua strings that stay on the stack, and
//       tables converted to Json with raw access only.
//    B  call the implementation, bool (*)(ScriptCall&): ordinary C++ with destructors that makes NO Lua call at
//       all. Its results, or its error text, go into storage the host owns and reuses (ScriptCallStorage).
//    C  after A and B have returned and their frames are gone: push the results from the host's storage (a push
//       can raise a memory error; nothing with a destructor is alive), or raise the error.
//    Phases A and B are runApiCall, phase C is finishApiCall; the trampoline calls one after the other and has
//    only trivially destructible locals itself.
//
// 3. A function of this file that can raise says so in its comment and has only trivially destructible locals.
//    In such a function, values of the host (a std::string's bytes, a Json) are reached through pointers and
//    references to objects that live in the host, never through copies.
//
// 4. There are no finalizers (setmetatable refuses __gc, the API's userdata have none), so no script code runs
//    inside a push or a collection, and phase C of one call is never interrupted by another API call. The one
//    place where an API call runs script code is the module of require, which is run last, after the storage has
//    been read.
#include "binding.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "mse/core/asserts.h"

#include "luastate.h"

namespace mse
{
    ScriptCall::ScriptCall(ScriptHostImpl& host, const ScriptApiFunction& function)
        : mHost(host), mFunction(function)
    {
    }

    const ScriptApiFunction& ScriptCall::GetFunction() const
    {
        return mFunction;
    }

    ScriptHostImpl& ScriptCall::GetHost()
    {
        return mHost;
    }

    ScriptEnvironment& ScriptCall::GetEnvironment()
    {
        return mHost.Environment;
    }

    ScriptContext ScriptCall::GetContext() const
    {
        return mHost.Options.Context;
    }

    uint32_t ScriptCall::GetArgumentCount() const
    {
        return mCount;
    }

    ScriptValueType ScriptCall::GetType(uint32_t index) const
    {
        return index < mCount ? mArguments[index].Type : ScriptValueType::NIL;
    }

    bool ScriptCall::IsNil(uint32_t index) const
    {
        return GetType(index) == ScriptValueType::NIL;
    }

    bool ScriptCall::GetBoolean(uint32_t index) const
    {
        return GetType(index) == ScriptValueType::BOOLEAN && mArguments[index].Integer != 0;
    }

    double ScriptCall::GetNumber(uint32_t index) const
    {
        const ScriptValueType type = GetType(index);
        return type == ScriptValueType::NUMBER || type == ScriptValueType::INTEGER ? mArguments[index].Values[0] : 0.0;
    }

    double ScriptCall::GetNumberOr(uint32_t index, double fallback) const
    {
        return IsNil(index) ? fallback : GetNumber(index);
    }

    int64_t ScriptCall::GetInteger(uint32_t index) const
    {
        return GetType(index) == ScriptValueType::INTEGER ? mArguments[index].Integer : 0;
    }

    std::string_view ScriptCall::GetString(uint32_t index) const
    {
        return GetType(index) == ScriptValueType::STRING ? std::string_view(mArguments[index].Text, mArguments[index].Size) : std::string_view();
    }

    Vec3 ScriptCall::GetVec3(uint32_t index) const
    {
        if(GetType(index) != ScriptValueType::VEC3)
        {
            return Vec3(0.0);
        }
        const double* values = mArguments[index].Values;
        return Vec3(values[0], values[1], values[2]);
    }

    Quat ScriptCall::GetQuat(uint32_t index) const
    {
        if(GetType(index) != ScriptValueType::QUAT)
        {
            return Quat(1.0, 0.0, 0.0, 0.0);
        }
        const double* values = mArguments[index].Values;
        return Quat(values[0], values[1], values[2], values[3]);
    }

    Uuid ScriptCall::GetEntity(uint32_t index) const
    {
        if(GetType(index) != ScriptValueType::ENTITY)
        {
            return Uuid();
        }
        return Uuid(static_cast<uint64_t>(mArguments[index].Integer), mArguments[index].Size);
    }

    const Json& ScriptCall::GetTable(uint32_t index) const
    {
        static const Json empty = Json::object();
        if(GetType(index) != ScriptValueType::TABLE || mArguments[index].Table < 0)
        {
            return empty;
        }
        return mHost.Storage.Tables[static_cast<uint32_t>(mArguments[index].Table)];
    }

    std::string_view ScriptCall::GetCallerFile() const
    {
        return mHost.Storage.CallerFile;
    }

    uint32_t ScriptCall::GetCallerLine() const
    {
        return mHost.Storage.CallerLine;
    }

    ScriptResult* ScriptCall::AddResult(ScriptResultKind kind)
    {
        ScriptCallStorage& storage = mHost.Storage;
        MSE_ASSERT(storage.ResultCount < MaxScriptResults, "an API function returns more than MaxScriptResults values");
        // a fault of an implementation: the last result is replaced rather than written beyond the array
        const uint32_t slot = std::min(storage.ResultCount, MaxScriptResults - 1);
        storage.ResultCount = slot + 1;
        storage.Results[slot].Kind = kind;
        return &storage.Results[slot];
    }

    void ScriptCall::ReturnNil()
    {
        AddResult(ScriptResultKind::NIL);
    }

    void ScriptCall::ReturnBoolean(bool value)
    {
        AddResult(ScriptResultKind::BOOLEAN)->Boolean = value;
    }

    void ScriptCall::ReturnNumber(double value)
    {
        AddResult(ScriptResultKind::NUMBER)->Number = value;
    }

    void ScriptCall::ReturnInteger(int64_t value)
    {
        AddResult(ScriptResultKind::INTEGER)->Integer = value;
    }

    void ScriptCall::ReturnString(std::string_view value)
    {
        AddResult(ScriptResultKind::STRING)->Text.assign(value);
    }

    void ScriptCall::ReturnVec3(const Vec3& value)
    {
        AddResult(ScriptResultKind::VEC3)->Vector = value;
    }

    void ScriptCall::ReturnQuat(const Quat& value)
    {
        AddResult(ScriptResultKind::QUAT)->Rotation = value;
    }

    void ScriptCall::ReturnEntity(const Uuid& value)
    {
        AddResult(ScriptResultKind::ENTITY)->Entity = value;
    }

    void ScriptCall::ReturnRef(ScriptRef value)
    {
        AddResult(ScriptResultKind::REF)->Ref = value.Id;
    }

    std::vector<Uuid>& ScriptCall::ReturnEntityList()
    {
        ScriptResult* result = AddResult(ScriptResultKind::ENTITY_LIST);
        result->Entities.clear();
        return result->Entities;
    }

    std::vector<double>& ScriptCall::ReturnNumberArray()
    {
        ScriptResult* result = AddResult(ScriptResultKind::NUMBER_ARRAY);
        result->Numbers.clear();
        return result->Numbers;
    }

    std::vector<std::string>& ScriptCall::ReturnStringArray()
    {
        ScriptResult* result = AddResult(ScriptResultKind::STRING_ARRAY);
        result->Strings.clear();
        return result->Strings;
    }

    Json& ScriptCall::ReturnJson()
    {
        ScriptResult* result = AddResult(ScriptResultKind::JSON);
        result->Value = nullptr;
        return result->Value;
    }

    std::vector<ScriptRecordField>& ScriptCall::ReturnRecord()
    {
        ScriptResult* result = AddResult(ScriptResultKind::RECORD);
        result->Fields.clear();
        result->RecordSize = 0;
        return result->Fields;
    }

    std::vector<ScriptRecordField>& ScriptCall::ReturnRecordList(uint32_t fieldsPerRecord)
    {
        ScriptResult* result = AddResult(ScriptResultKind::RECORD_LIST);
        result->Fields.clear();
        result->RecordSize = std::max<uint32_t>(fieldsPerRecord, 1);
        return result->Fields;
    }

    ScriptRecordField scriptRecordNumber(const char* name, double value)
    {
        ScriptRecordField field;
        field.Name = name;
        field.Type = ScriptRecordField::Kind::NUMBER;
        field.Values[0] = value;
        return field;
    }

    ScriptRecordField scriptRecordInteger(const char* name, int64_t value)
    {
        ScriptRecordField field;
        field.Name = name;
        field.Type = ScriptRecordField::Kind::INTEGER;
        field.Integer = value;
        return field;
    }

    ScriptRecordField scriptRecordText(const char* name, const char* text)
    {
        ScriptRecordField field;
        field.Name = name;
        field.Type = ScriptRecordField::Kind::TEXT;
        field.Text = text;
        return field;
    }

    ScriptRecordField scriptRecordVec3(const char* name, const Vec3& value)
    {
        ScriptRecordField field;
        field.Name = name;
        field.Type = ScriptRecordField::Kind::VEC3;
        field.Values[0] = value.x;
        field.Values[1] = value.y;
        field.Values[2] = value.z;
        return field;
    }

    ScriptRecordField scriptRecordEntity(const char* name, const Uuid& value)
    {
        ScriptRecordField field;
        field.Name = name;
        field.Type = ScriptRecordField::Kind::ENTITY;
        field.Entity = value;
        return field;
    }

    void ScriptCall::ReturnChunk(std::string_view source, std::string_view chunkName)
    {
        ScriptResult* result = AddResult(ScriptResultKind::CHUNK);
        result->Text.assign(source);
        result->Name.assign(chunkName);
    }

    bool ScriptCall::Fail(std::string_view message)
    {
        mHost.Storage.Error.assign(message);
        return false;
    }

    ScriptArgument* ScriptCall::GetArguments()
    {
        return mArguments;
    }

    void ScriptCall::SetArgumentCount(uint32_t count)
    {
        mCount = count;
    }

    std::string formatScriptNumber(double value)
    {
        if(std::isnan(value))
        {
            return "nan";
        }
        if(std::isinf(value))
        {
            return value > 0.0 ? "inf" : "-inf";
        }
        return formatDouble(value);
    }

    std::string formatScriptVec3(const Vec3& value)
    {
        return std::format("Vec3({}, {}, {})", formatScriptNumber(value.x), formatScriptNumber(value.y), formatScriptNumber(value.z));
    }

    std::string formatScriptQuat(const Quat& value)
    {
        return std::format("Quat({}, {}, {}, {})", formatScriptNumber(value.w), formatScriptNumber(value.x), formatScriptNumber(value.y), formatScriptNumber(value.z));
    }

    std::string formatScriptEntity(const Uuid& value)
    {
        return std::format("Entity({})", value.ToString());
    }

    namespace
    {
        // What the userdata types hold: doubles (x, y, z / w, x, y, z) and the two halves of an identifier.
        constexpr uint64_t UserDataSizes[ScriptUserTypeCount] = {3 * sizeof(double), 4 * sizeof(double), 2 * sizeof(uint64_t)};
        constexpr const char* UserTypeNames[ScriptUserTypeCount] = {"Vec3", "Quat", "Entity"};
        constexpr const char* UserFieldNames[ScriptUserTypeCount] = {"xyz", "wxyz", ""};

        // The API type of the userdata at `index`, by the identity of its metatable; ANY for a foreign one.
        // Cannot raise; needs one free stack slot.
        ScriptValueType classifyUserdata(lua_State* state, const ScriptHostImpl& host, int32_t index)
        {
            if(lua_getmetatable(state, index) == 0)
            {
                return ScriptValueType::ANY;
            }
            const void* meta = lua_topointer(state, -1);
            lua_pop(state, 1);
            if(meta == host.MetaTables[0] && lua_rawlen(state, index) == UserDataSizes[0])
            {
                return ScriptValueType::VEC3;
            }
            if(meta == host.MetaTables[1] && lua_rawlen(state, index) == UserDataSizes[1])
            {
                return ScriptValueType::QUAT;
            }
            if(meta == host.MetaTables[2] && lua_rawlen(state, index) == UserDataSizes[2])
            {
                return ScriptValueType::ENTITY;
            }
            return ScriptValueType::ANY;
        }

        bool tableToJson(lua_State* state, const ScriptHostImpl& host, int32_t index, Json& out, uint32_t depth, uint32_t& values, std::string& error);

        // One Lua value as JSON. Raw access only: cannot raise. `index` is absolute.
        bool valueToJson(lua_State* state, const ScriptHostImpl& host, int32_t index, Json& out, uint32_t depth, uint32_t& values, std::string& error)
        {
            values++;
            if(values > MaxScriptTableValues)
            {
                error = std::format("more than {} values", MaxScriptTableValues);
                return false;
            }
            const int32_t type = lua_type(state, index);
            switch(type)
            {
            case LUA_TNIL:
                out = nullptr;
                return true;
            case LUA_TBOOLEAN:
                out = lua_toboolean(state, index) != 0;
                return true;
            case LUA_TNUMBER:
            {
                if(lua_isinteger(state, index) != 0)
                {
                    out = static_cast<int64_t>(lua_tointegerx(state, index, nullptr));
                    return true;
                }
                const double number = lua_tonumberx(state, index, nullptr);
                if(!std::isfinite(number))
                {
                    error = "a number that is not finite";
                    return false;
                }
                out = number;
                return true;
            }
            case LUA_TSTRING:
            {
                size_t size = 0;
                const char* text = lua_tolstring(state, index, &size);
                out = std::string(text, size);
                return true;
            }
            case LUA_TTABLE:
                return tableToJson(state, host, index, out, depth, values, error);
            case LUA_TUSERDATA:
            {
                const ScriptValueType userType = classifyUserdata(state, host, index);
                const void* data = lua_touserdata(state, index);
                if(userType == ScriptValueType::VEC3 || userType == ScriptValueType::QUAT)
                {
                    const double* numbers = static_cast<const double*>(data);
                    out = Json::array();
                    for(uint32_t i = 0; i < (userType == ScriptValueType::VEC3 ? 3u : 4u); i++)
                    {
                        out.push_back(numbers[i]);
                    }
                    return true;
                }
                if(userType == ScriptValueType::ENTITY)
                {
                    const uint64_t* halves = static_cast<const uint64_t*>(data);
                    out = Uuid(halves[0], halves[1]).ToString();
                    return true;
                }
                error = "a userdata value";
                return false;
            }
            default:
                error = std::format("a {} value", lua_typename(state, type));
                return false;
            }
        }

        // A table as a JSON array (the keys are exactly 1 ... n) or object (every key is a string; the members
        // sorted by key, so that the result does not depend on the table's history). An empty table is an empty
        // object.
        bool tableToJson(lua_State* state, const ScriptHostImpl& host, int32_t index, Json& out, uint32_t depth, uint32_t& values, std::string& error)
        {
            if(depth >= MaxScriptTableDepth)
            {
                error = std::format("tables nested deeper than {}", MaxScriptTableDepth);
                return false;
            }
            if(lua_checkstack(state, 4) == 0)
            {
                error = "no room on the Lua stack";
                return false;
            }
            const uint64_t length = lua_rawlen(state, index);
            if(length > MaxScriptTableValues)
            {
                error = std::format("more than {} values", MaxScriptTableValues);
                return false;
            }
            std::vector<Json> elements;
            std::vector<std::pair<std::string, Json>> members;
            uint64_t elementCount = 0;
            lua_pushnil(state);
            while(lua_next(state, index) != 0)
            {
                const int32_t key = lua_gettop(state) - 1;
                Json value;
                if(!valueToJson(state, host, key + 1, value, depth + 1, values, error))
                {
                    return false;
                }
                if(lua_type(state, key) == LUA_TSTRING)
                {
                    size_t size = 0;
                    const char* text = lua_tolstring(state, key, &size);
                    members.emplace_back(std::string(text, size), std::move(value));
                }
                else if(lua_isinteger(state, key) != 0 && lua_tointegerx(state, key, nullptr) >= 1 && static_cast<uint64_t>(lua_tointegerx(state, key, nullptr)) <= length)
                {
                    if(elements.empty())
                    {
                        elements.resize(length);
                    }
                    elements[static_cast<uint64_t>(lua_tointegerx(state, key, nullptr)) - 1] = std::move(value);
                    elementCount++;
                }
                else
                {
                    error = "a table with a key that is neither a string nor an index of its array (1 ... n)";
                    return false;
                }
                lua_pop(state, 1);
            }
            if(elementCount != 0 && !members.empty())
            {
                error = "a table that mixes array elements and named members";
                return false;
            }
            if(elementCount != 0)
            {
                if(elementCount != length)
                {
                    error = "an array with holes (nil elements)";
                    return false;
                }
                out = Json::array();
                for(Json& element : elements)
                {
                    out.push_back(std::move(element));
                }
                return true;
            }
            std::sort(members.begin(), members.end(), [](const std::pair<std::string, Json>& a, const std::pair<std::string, Json>& b)
                      {
                          return a.first < b.first;
                      });
            out = Json::object();
            for(std::pair<std::string, Json>& member : members)
            {
                out[member.first] = std::move(member.second);
            }
            return true;
        }

        // The name of what was passed, for "got ...".
        const char* describeGiven(lua_State* state, const ScriptArgument& argument, int32_t luaType)
        {
            switch(argument.Type)
            {
            case ScriptValueType::VEC3:
                return "Vec3";
            case ScriptValueType::QUAT:
                return "Quat";
            case ScriptValueType::ENTITY:
                return "Entity";
            default:
                return lua_typename(state, luaType);
            }
        }

        // Phase A for one argument: reads the value at stack position `index` into `argument` and checks it
        // against the parameter. Returns false with `given` (what was passed, for the message) if it does not
        // fit. Cannot raise.
        bool readArgument(lua_State* state, ScriptHostImpl& host, int32_t index, bool present, const ScriptApiParam& param, ScriptArgument& argument, std::string& given)
        {
            const uint32_t allowed = param.Types;
            const auto allows = [allowed](ScriptValueType type)
            {
                return (allowed & static_cast<uint32_t>(type)) != 0;
            };
            const bool any = allows(ScriptValueType::ANY);
            const int32_t type = present ? lua_type(state, index) : LUA_TNIL;
            argument.Table = -1;
            argument.Text = nullptr;
            argument.Size = 0;
            argument.Integer = 0;
            bool fits = false;
            switch(type)
            {
            case LUA_TNIL:
                argument.Type = ScriptValueType::NIL;
                fits = param.Optional || (present && (any || allows(ScriptValueType::NIL)));
                break;
            case LUA_TBOOLEAN:
                argument.Type = ScriptValueType::BOOLEAN;
                argument.Integer = lua_toboolean(state, index);
                fits = any || allows(ScriptValueType::BOOLEAN);
                break;
            case LUA_TNUMBER:
                if(lua_isinteger(state, index) != 0)
                {
                    argument.Type = ScriptValueType::INTEGER;
                    argument.Integer = static_cast<int64_t>(lua_tointegerx(state, index, nullptr));
                    argument.Values[0] = static_cast<double>(argument.Integer);
                    fits = any || allows(ScriptValueType::INTEGER) || allows(ScriptValueType::NUMBER);
                }
                else
                {
                    argument.Type = ScriptValueType::NUMBER;
                    argument.Values[0] = lua_tonumberx(state, index, nullptr);
                    fits = any || allows(ScriptValueType::NUMBER);
                    if(!fits && allows(ScriptValueType::INTEGER))
                    {
                        // a float with an exact integer value is an integer
                        int32_t exact = 0;
                        const lua_Integer integer = lua_tointegerx(state, index, &exact);
                        if(exact != 0)
                        {
                            argument.Type = ScriptValueType::INTEGER;
                            argument.Integer = static_cast<int64_t>(integer);
                            fits = true;
                        }
                        else
                        {
                            given = "a number without an integer value";
                            return false;
                        }
                    }
                }
                break;
            case LUA_TSTRING:
            {
                size_t size = 0;
                argument.Type = ScriptValueType::STRING;
                argument.Text = lua_tolstring(state, index, &size);
                argument.Size = size;
                fits = any || allows(ScriptValueType::STRING);
                break;
            }
            case LUA_TTABLE:
                argument.Type = ScriptValueType::TABLE;
                argument.Text = "table";
                if(allows(ScriptValueType::TABLE))
                {
                    ScriptCallStorage& storage = host.Storage;
                    if(storage.TableCount >= storage.Tables.size())
                    {
                        // at most one per argument: MaxScriptArguments
                        storage.Tables.emplace_back();
                    }
                    uint32_t values = 0;
                    std::string reason;
                    if(!tableToJson(state, host, index, storage.Tables[storage.TableCount], 0, values, reason))
                    {
                        given = "a table that is not plain data: " + reason;
                        return false;
                    }
                    argument.Table = static_cast<int32_t>(storage.TableCount);
                    storage.TableCount++;
                    fits = true;
                }
                else
                {
                    fits = any;
                }
                break;
            case LUA_TFUNCTION:
                argument.Type = ScriptValueType::FUNCTION;
                argument.Text = "function";
                fits = any || allows(ScriptValueType::FUNCTION);
                break;
            case LUA_TUSERDATA:
            {
                argument.Type = classifyUserdata(state, host, index);
                argument.Text = "userdata";
                const void* data = lua_touserdata(state, index);
                if(argument.Type == ScriptValueType::VEC3 || argument.Type == ScriptValueType::QUAT)
                {
                    std::memcpy(argument.Values, data, argument.Type == ScriptValueType::VEC3 ? UserDataSizes[0] : UserDataSizes[1]);
                }
                else if(argument.Type == ScriptValueType::ENTITY)
                {
                    const uint64_t* halves = static_cast<const uint64_t*>(data);
                    argument.Integer = static_cast<int64_t>(halves[0]);
                    argument.Size = halves[1];
                }
                fits = any || allows(argument.Type);
                break;
            }
            default:
                argument.Type = ScriptValueType::ANY;
                argument.Text = lua_typename(state, type);
                fits = any;
                break;
            }
            if(!fits)
            {
                given = present ? describeGiven(state, argument, type) : "no value";
            }
            return fits;
        }

        // Phase A: all arguments. On failure the error text is in the host's storage. Cannot raise.
        bool readArguments(lua_State* state, ScriptHostImpl& host, const ScriptApiFunction& function, uint32_t functionIndex, ScriptCall& call)
        {
            ScriptCallStorage& storage = host.Storage;
            const uint32_t given = static_cast<uint32_t>(lua_gettop(state));
            const uint32_t declared = static_cast<uint32_t>(function.Params.size());
            const bool method = std::strchr(function.Name, ':') != nullptr;
            if((given > declared && !function.Variadic) || given > MaxScriptArguments)
            {
                // self is not counted in what the script wrote
                const uint32_t offset = method ? 1 : 0;
                storage.Error = std::format("too many arguments to {} ({} expected at most, got {}); usage: {}", function.Name, (function.Variadic ? MaxScriptArguments : declared) - offset, given - std::min(given, offset), getScriptApiSignatureText(functionIndex));
                return false;
            }
            if(lua_checkstack(state, 8) == 0)
            {
                storage.Error = std::format("{}: no room on the Lua stack", function.Name);
                return false;
            }
            // every declared parameter (a missing one is read as "no value"), but of a variadic function only
            // the values that were passed in place of its last parameter
            const uint32_t count = std::max(given, function.Variadic ? declared - 1 : declared);
            ScriptArgument* arguments = call.GetArguments();
            std::string got;
            for(uint32_t i = 0; i < count; i++)
            {
                const ScriptApiParam& param = function.Params[std::min(i, declared - 1)];
                if(!readArgument(state, host, static_cast<int32_t>(i) + 1, i < given, param, arguments[i], got))
                {
                    if(method && i == 0)
                    {
                        storage.Error = std::format("bad self to {} ({} expected, got {}; call it as value:{}(...)); usage: {}", function.Name, describeScriptValueTypes(param.Types), got, std::strchr(function.Name, ':') + 1, getScriptApiSignatureText(functionIndex));
                    }
                    else
                    {
                        storage.Error = std::format("bad argument #{} '{}' to {} ({} expected, got {}); usage: {}", method ? i : i + 1, param.Name, function.Name, describeScriptValueTypes(param.Types), got, getScriptApiSignatureText(functionIndex));
                    }
                    return false;
                }
            }
            call.SetArgumentCount(count);
            if(function.WantsCaller)
            {
                storage.CallerFile.clear();
                storage.CallerLine = 0;
                lua_Debug frame;
                // level 0 is the API function itself, level 1 its caller
                if(lua_getstack(state, 1, &frame) != 0 && lua_getinfo(state, "Sl", &frame) != 0 && frame.currentline > 0)
                {
                    storage.CallerFile = frame.short_src;
                    storage.CallerLine = static_cast<uint32_t>(frame.currentline);
                }
            }
            return true;
        }

        // Phases A and B of an API call. Ordinary C++; calls only functions of Lua that cannot raise. Returns
        // false with the error text in the host's storage. Kept out of line so that finishApiCall's Lua longjmp
        // never unwinds its C++ locals.
        MSE_SCRIPT_NOINLINE bool runApiCall(lua_State* state, ScriptHostImpl& host, uint32_t functionIndex)
        {
            const ScriptApiFunction& function = getScriptApi()[functionIndex];
            ScriptCallStorage& storage = host.Storage;
            storage.ResultCount = 0;
            storage.TableCount = 0;
            storage.Error.clear();
            ScriptCall call(host, function);
            if(!readArguments(state, host, function, functionIndex, call))
            {
                host.ArgumentError = storage.Error;
                return false;
            }
            if(host.Options.Context == ScriptContext::EDITOR && host.Environment.Editor != nullptr)
            {
                host.Environment.Editor->Refresh(host.Environment);
            }
            if(!function.Run(call))
            {
                if(storage.Error.empty())
                {
                    storage.Error = std::format("{} failed", function.Name);
                }
                return false;
            }
            return true;
        }

        // Stores the message of a function that does not exist in the state's context. Kept out of line so that
        // apiStub's Lua longjmp never unwinds its C++ locals.
        MSE_SCRIPT_NOINLINE void describeUnavailable(ScriptHostImpl& host, uint32_t functionIndex)
        {
            const ScriptApiFunction& function = getScriptApi()[functionIndex];
            host.Storage.Error = std::format("{} is not available in the {} context (available in: {})", function.Name, getScriptContextName(host.Options.Context), describeScriptContexts(function.Contexts));
        }

        void pushMetaTable(lua_State* state, ScriptUserType type)
        {
            lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptMetaTableKeys[static_cast<uint32_t>(type)]);
        }

        // Pushes one result. Raises memory errors; only pointers and numbers are local.
        void pushResult(lua_State* state, const ScriptResult& result)
        {
            switch(result.Kind)
            {
            case ScriptResultKind::NIL:
            case ScriptResultKind::CHUNK:
                lua_pushnil(state);
                break;
            case ScriptResultKind::BOOLEAN:
                lua_pushboolean(state, result.Boolean ? 1 : 0);
                break;
            case ScriptResultKind::NUMBER:
                lua_pushnumber(state, result.Number);
                break;
            case ScriptResultKind::INTEGER:
                lua_pushinteger(state, static_cast<lua_Integer>(result.Integer));
                break;
            case ScriptResultKind::STRING:
                lua_pushlstring(state, result.Text.data(), result.Text.size());
                break;
            case ScriptResultKind::VEC3:
                pushScriptVec3(state, result.Vector);
                break;
            case ScriptResultKind::QUAT:
                pushScriptQuat(state, result.Rotation);
                break;
            case ScriptResultKind::ENTITY:
                pushScriptEntity(state, result.Entity);
                break;
            case ScriptResultKind::ENTITY_LIST:
            {
                const Uuid* entities = result.Entities.data();
                const uint64_t count = result.Entities.size();
                lua_createtable(state, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)), 0);
                for(uint64_t i = 0; i < count; i++)
                {
                    pushScriptEntity(state, entities[i]);
                    lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
                }
                break;
            }
            case ScriptResultKind::NUMBER_ARRAY:
            {
                const double* numbers = result.Numbers.data();
                const uint64_t count = result.Numbers.size();
                lua_createtable(state, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)), 0);
                for(uint64_t i = 0; i < count; i++)
                {
                    lua_pushnumber(state, numbers[i]);
                    lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
                }
                break;
            }
            case ScriptResultKind::STRING_ARRAY:
            {
                const std::string* strings = result.Strings.data();
                const uint64_t count = result.Strings.size();
                lua_createtable(state, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)), 0);
                for(uint64_t i = 0; i < count; i++)
                {
                    lua_pushlstring(state, strings[i].data(), strings[i].size());
                    lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
                }
                break;
            }
            case ScriptResultKind::JSON:
                pushScriptJson(state, result.Value);
                break;
            case ScriptResultKind::REF:
                pushScriptReference(state, ScriptRef{result.Ref});
                break;
            case ScriptResultKind::RECORD:
                pushScriptRecord(state, result.Fields.data(), static_cast<uint32_t>(std::min<uint64_t>(result.Fields.size(), UINT32_MAX)));
                break;
            case ScriptResultKind::RECORD_LIST:
            {
                const ScriptRecordField* fields = result.Fields.data();
                const uint32_t size = std::max<uint32_t>(result.RecordSize, 1);
                const uint64_t count = result.Fields.size() / size;
                lua_createtable(state, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)), 0);
                for(uint64_t i = 0; i < count; i++)
                {
                    pushScriptRecord(state, fields + i * size, size);
                    lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
                }
                break;
            }
            }
        }

        // Raises the error text of the host's storage with the position of the calling script in front.
        int32_t raiseStoredError(lua_State* state, const ScriptHostImpl& host)
        {
            luaL_where(state, 1);
            lua_pushlstring(state, host.Storage.Error.data(), host.Storage.Error.size());
            lua_concat(state, 2);
            return lua_error(state);
        }

        // Phase C: pushes the results or raises the error. Raises; only pointers and numbers are local.
        int32_t finishApiCall(lua_State* state, ScriptHostImpl& host, bool succeeded)
        {
            if(!succeeded)
            {
                return raiseStoredError(state, host);
            }
            const ScriptCallStorage& storage = host.Storage;
            const uint32_t count = storage.ResultCount;
            if(count == 1 && storage.Results[0].Kind == ScriptResultKind::CHUNK)
            {
                // runs script code, which calls the API again and reuses the storage: nothing of it is read
                // after the module was loaded
                return loadScriptModule(state, storage.Results[0].Text.data(), storage.Results[0].Text.size(), storage.Results[0].Name.data(), storage.Results[0].Name.size());
            }
            luaL_checkstack(state, static_cast<int32_t>(count) + 8, "too many results");
            for(uint32_t i = 0; i < count; i++)
            {
                pushResult(state, storage.Results[i]);
            }
            return static_cast<int32_t>(count);
        }

        // The one way into every API function. Upvalue 1: the function's index in the registry. Upvalue 2: the
        // number of arguments to keep (Lua calls a unary metamethod with its operand twice), 0 for all of them,
        // or -1 to drop the first (the function is the __call of its global table: vec3(1, 2, 3)).
        int apiTrampoline(lua_State* state)
        {
            ScriptHostImpl& host = getScriptHost(state);
            const uint32_t functionIndex = static_cast<uint32_t>(lua_tointegerx(state, lua_upvalueindex(1), nullptr));
            const int32_t keep = static_cast<int32_t>(lua_tointegerx(state, lua_upvalueindex(2), nullptr));
            if(keep > 0 && lua_gettop(state) > keep)
            {
                lua_settop(state, keep);
            }
            else if(keep < 0 && lua_gettop(state) > 0)
            {
                lua_remove(state, 1);
            }
            const bool succeeded = runApiCall(state, host, functionIndex);
            return finishApiCall(state, host, succeeded);
        }

        // What stands in for a function that the state's context does not have. Upvalue 1: the index.
        int apiStub(lua_State* state)
        {
            ScriptHostImpl& host = getScriptHost(state);
            describeUnavailable(host, static_cast<uint32_t>(lua_tointegerx(state, lua_upvalueindex(1), nullptr)));
            return raiseStoredError(state, host);
        }

        // __index of Vec3 and Quat: the components by name, then the methods. Upvalues: the methods table, the
        // component names (a light userdata: "xyz"), the type's name. Raises.
        int userdataIndex(lua_State* state)
        {
            const double* values = static_cast<const double*>(lua_touserdata(state, 1));
            const char* names = static_cast<const char*>(lua_touserdata(state, lua_upvalueindex(2)));
            if(values == nullptr || lua_type(state, 2) != LUA_TSTRING)
            {
                return luaL_error(state, "a %s is indexed with a %s value (its fields and methods have names)", lua_tostring(state, lua_upvalueindex(3)), luaL_typename(state, 2));
            }
            size_t size = 0;
            const char* key = lua_tolstring(state, 2, &size);
            if(size == 1)
            {
                for(uint32_t i = 0; names[i] != 0; i++)
                {
                    if(names[i] == key[0])
                    {
                        lua_pushnumber(state, values[i]);
                        return 1;
                    }
                }
            }
            lua_pushvalue(state, 2);
            lua_rawget(state, lua_upvalueindex(1));
            if(lua_isnil(state, -1))
            {
                return luaL_error(state, "a %s has no field or method '%s'", lua_tostring(state, lua_upvalueindex(3)), key);
            }
            return 1;
        }

        // __newindex of Vec3 and Quat: the components take numbers; nothing else can be set. Upvalues: the
        // component names, the type's name. Raises.
        int userdataNewIndex(lua_State* state)
        {
            double* values = static_cast<double*>(lua_touserdata(state, 1));
            const char* names = static_cast<const char*>(lua_touserdata(state, lua_upvalueindex(1)));
            if(values != nullptr && lua_type(state, 2) == LUA_TSTRING)
            {
                size_t size = 0;
                const char* key = lua_tolstring(state, 2, &size);
                for(uint32_t i = 0; size == 1 && names[i] != 0; i++)
                {
                    if(names[i] == key[0])
                    {
                        if(lua_type(state, 3) != LUA_TNUMBER)
                        {
                            return luaL_error(state, "field '%s' of a %s takes a number, not a %s value", key, lua_tostring(state, lua_upvalueindex(2)), luaL_typename(state, 3));
                        }
                        values[i] = lua_tonumberx(state, 3, nullptr);
                        return 0;
                    }
                }
            }
            return luaL_error(state, "a %s has only the fields %s to set", lua_tostring(state, lua_upvalueindex(2)), names);
        }

        // The userdata type a name starts with ("Vec3:length", "Quat.__mul"): its index, or -1.
        int32_t findUserType(const char* name, uint64_t size)
        {
            for(uint32_t type = 0; type < ScriptUserTypeCount; type++)
            {
                if(std::strlen(UserTypeNames[type]) == size && std::strncmp(UserTypeNames[type], name, size) == 0)
                {
                    return static_cast<int32_t>(type);
                }
            }
            return -1;
        }
    }

    void pushScriptVec3(lua_State* state, const Vec3& value)
    {
        double* data = static_cast<double*>(lua_newuserdatauv(state, UserDataSizes[0], 0));
        data[0] = value.x;
        data[1] = value.y;
        data[2] = value.z;
        pushMetaTable(state, ScriptUserType::VEC3);
        lua_setmetatable(state, -2);
    }

    void pushScriptQuat(lua_State* state, const Quat& value)
    {
        double* data = static_cast<double*>(lua_newuserdatauv(state, UserDataSizes[1], 0));
        data[0] = value.w;
        data[1] = value.x;
        data[2] = value.y;
        data[3] = value.z;
        pushMetaTable(state, ScriptUserType::QUAT);
        lua_setmetatable(state, -2);
    }

    void pushScriptEntity(lua_State* state, const Uuid& value)
    {
        if(value.IsNil())
        {
            lua_pushnil(state);
            return;
        }
        uint64_t* data = static_cast<uint64_t*>(lua_newuserdatauv(state, UserDataSizes[2], 0));
        data[0] = value.GetHigh();
        data[1] = value.GetLow();
        pushMetaTable(state, ScriptUserType::ENTITY);
        lua_setmetatable(state, -2);
    }

    void pushScriptRecord(lua_State* state, const ScriptRecordField* fields, uint32_t count)
    {
        luaL_checkstack(state, 6, "a table");
        lua_createtable(state, 0, static_cast<int32_t>(std::min<uint32_t>(count, INT32_MAX)));
        for(uint32_t i = 0; i < count; i++)
        {
            const ScriptRecordField& field = fields[i];
            switch(field.Type)
            {
            case ScriptRecordField::Kind::NUMBER:
                lua_pushnumber(state, field.Values[0]);
                break;
            case ScriptRecordField::Kind::INTEGER:
                lua_pushinteger(state, static_cast<lua_Integer>(field.Integer));
                break;
            case ScriptRecordField::Kind::TEXT:
                lua_pushstring(state, field.Text);
                break;
            case ScriptRecordField::Kind::VEC3:
            {
                // three doubles, not a Vec3 object: nothing here has a constructor that matters
                double* data = static_cast<double*>(lua_newuserdatauv(state, UserDataSizes[0], 0));
                data[0] = field.Values[0];
                data[1] = field.Values[1];
                data[2] = field.Values[2];
                pushMetaTable(state, ScriptUserType::VEC3);
                lua_setmetatable(state, -2);
                break;
            }
            case ScriptRecordField::Kind::ENTITY:
                pushScriptEntity(state, field.Entity);
                break;
            }
            lua_setfield(state, -2, field.Name);
        }
    }

    void pushScriptReference(lua_State* state, ScriptRef reference)
    {
        if(reference.Id == 0)
        {
            lua_pushnil(state);
            return;
        }
        lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);
        lua_rawgeti(state, -1, static_cast<lua_Integer>(reference.Id));
        lua_remove(state, -2);
    }

    void pushScriptJson(lua_State* state, const Json& value, uint32_t depth)
    {
        // The value is read through pointers to its parts: no iterator or copy of nlohmann's lives in this frame.
        if(const bool* boolean = value.get_ptr<const bool*>())
        {
            lua_pushboolean(state, *boolean ? 1 : 0);
        }
        else if(const Json::number_integer_t* integer = value.get_ptr<const Json::number_integer_t*>())
        {
            lua_pushinteger(state, static_cast<lua_Integer>(*integer));
        }
        else if(const Json::number_unsigned_t* number = value.get_ptr<const Json::number_unsigned_t*>())
        {
            if(*number <= static_cast<uint64_t>(INT64_MAX))
            {
                lua_pushinteger(state, static_cast<lua_Integer>(*number));
            }
            else
            {
                lua_pushnumber(state, static_cast<double>(*number));
            }
        }
        else if(const Json::number_float_t* real = value.get_ptr<const Json::number_float_t*>())
        {
            lua_pushnumber(state, *real);
        }
        else if(const std::string* text = value.get_ptr<const std::string*>())
        {
            lua_pushlstring(state, text->data(), text->size());
        }
        else if(const Json::array_t* array = value.get_ptr<const Json::array_t*>())
        {
            if(depth >= MaxJsonDepth)
            {
                luaL_error(state, "a value nested deeper than %I levels cannot become a table", static_cast<lua_Integer>(MaxJsonDepth));
            }
            luaL_checkstack(state, 4, "a value nested too deep");
            const Json* elements = array->data();
            const uint64_t count = array->size();
            lua_createtable(state, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)), 0);
            for(uint64_t i = 0; i < count; i++)
            {
                pushScriptJson(state, elements[i], depth + 1);
                lua_rawseti(state, -2, static_cast<lua_Integer>(i) + 1);
            }
        }
        else if(const Json::object_t* object = value.get_ptr<const Json::object_t*>())
        {
            if(depth >= MaxJsonDepth)
            {
                luaL_error(state, "a value nested deeper than %I levels cannot become a table", static_cast<lua_Integer>(MaxJsonDepth));
            }
            luaL_checkstack(state, 4, "a value nested too deep");
            // the ordered map is a vector of pairs
            const Json::object_t::value_type* members = object->data();
            const uint64_t count = object->size();
            lua_createtable(state, 0, static_cast<int32_t>(std::min<uint64_t>(count, INT32_MAX)));
            for(uint64_t i = 0; i < count; i++)
            {
                lua_pushlstring(state, members[i].first.data(), members[i].first.size());
                pushScriptJson(state, members[i].second, depth + 1);
                lua_rawset(state, -3);
            }
        }
        else
        {
            // null, and what has no Lua form (binary)
            lua_pushnil(state);
        }
    }

    bool scriptValueToJson(lua_State* state, ScriptHostImpl& host, int32_t index, Json& out, std::string& error)
    {
        if(lua_checkstack(state, 4) == 0)
        {
            error = "no room on the Lua stack";
            return false;
        }
        uint32_t values = 0;
        return valueToJson(state, host, lua_absindex(state, index), out, 0, values, error);
    }

    int32_t loadScriptModule(lua_State* state, const char* source, uint64_t sourceSize, const char* name, uint64_t nameSize, bool* syntaxError)
    {
        lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptModuleCacheKey);
        const int32_t cache = lua_gettop(state);
        lua_pushlstring(state, name, nameSize);
        const int32_t key = cache + 1;
        lua_pushvalue(state, key);
        lua_rawget(state, cache);
        if(lua_islightuserdata(state, -1))
        {
            return luaL_error(state, "module '%s' is required while it is being loaded (a cycle of require)", lua_tostring(state, key));
        }
        if(!lua_isnil(state, -1))
        {
            return 1;
        }
        lua_pop(state, 1);
        lua_pushfstring(state, "@%s", lua_tostring(state, key));
        // mode "t": text only
        if(luaL_loadbufferx(state, source, sourceSize, lua_tostring(state, -1), "t") != LUA_OK)
        {
            if(syntaxError != nullptr)
            {
                *syntaxError = true;
            }
            return lua_error(state);
        }
        // `source` is not used from here on: the module's code may call the API, which reuses the host's storage
        lua_pushvalue(state, key);
        lua_pushlightuserdata(state, const_cast<char*>(&ScriptModuleCacheKey));
        lua_rawset(state, cache);
        if(lua_pcall(state, 0, 1, 0) != LUA_OK)
        {
            // not loaded: a later require tries again
            lua_pushvalue(state, key);
            lua_pushnil(state);
            lua_rawset(state, cache);
            return lua_error(state);
        }
        if(lua_isnil(state, -1))
        {
            lua_pop(state, 1);
            lua_pushboolean(state, 1);
        }
        lua_pushvalue(state, key);
        lua_pushvalue(state, -2);
        lua_rawset(state, cache);
        return 1;
    }

    void installScriptApi(lua_State* state, ScriptHostImpl& host)
    {
        const std::span<const ScriptApiFunction> api = getScriptApi();
        const uint8_t contextBit = getScriptContextBit(host.Options.Context);
        luaL_checkstack(state, 24, "the API");

        // The userdata types: a metatable that scripts can neither read nor replace, and a table of methods.
        int32_t metas[ScriptUserTypeCount];
        int32_t methods[ScriptUserTypeCount];
        for(uint32_t type = 0; type < ScriptUserTypeCount; type++)
        {
            lua_newtable(state);
            metas[type] = lua_gettop(state);
            lua_newtable(state);
            methods[type] = lua_gettop(state);
            lua_pushstring(state, UserTypeNames[type]);
            lua_setfield(state, metas[type], "__name");
            lua_pushboolean(state, 0);
            lua_setfield(state, metas[type], "__metatable");
            if(UserFieldNames[type][0] != 0)
            {
                lua_pushvalue(state, methods[type]);
                lua_pushlightuserdata(state, const_cast<char*>(UserFieldNames[type]));
                lua_pushstring(state, UserTypeNames[type]);
                lua_pushcclosure(state, userdataIndex, 3);
                lua_setfield(state, metas[type], "__index");
                lua_pushlightuserdata(state, const_cast<char*>(UserFieldNames[type]));
                lua_pushstring(state, UserTypeNames[type]);
                lua_pushcclosure(state, userdataNewIndex, 2);
                lua_setfield(state, metas[type], "__newindex");
            }
            else
            {
                lua_pushvalue(state, methods[type]);
                lua_setfield(state, metas[type], "__index");
            }
            lua_pushvalue(state, metas[type]);
            lua_rawsetp(state, LUA_REGISTRYINDEX, &ScriptMetaTableKeys[type]);
            host.MetaTables[type] = lua_topointer(state, metas[type]);
        }

        // First the functions the context has, then stubs for the others - a stub only in a global table that
        // exists by then: a table none of whose functions is available (editor in a run) does not exist at all.
        for(uint32_t pass = 0; pass < 2; pass++)
        {
            for(uint32_t index = 0; index < api.size(); index++)
            {
                const ScriptApiFunction& function = api[index];
                const bool available = (function.Contexts & contextBit) != 0;
                if(available != (pass == 0))
                {
                    continue;
                }
                const char* name = function.Name;
                const char* colon = std::strchr(name, ':');
                const char* dot = std::strchr(name, '.');
                const int32_t methodType = colon != nullptr ? findUserType(name, static_cast<uint64_t>(colon - name)) : -1;
                const int32_t metaType = dot != nullptr && dot[1] == '_' && dot[2] == '_' ? findUserType(name, static_cast<uint64_t>(dot - name)) : -1;
                // unary metamethods get their operand twice
                const bool unary = metaType >= 0 && (std::strcmp(dot + 1, "__unm") == 0 || std::strcmp(dot + 1, "__tostring") == 0 || std::strcmp(dot + 1, "__len") == 0);
                lua_pushinteger(state, static_cast<lua_Integer>(index));
                if(available)
                {
                    lua_pushinteger(state, unary ? 1 : 0);
                    lua_pushcclosure(state, apiTrampoline, 2);
                }
                else
                {
                    lua_pushcclosure(state, apiStub, 1);
                }
                const int32_t closure = lua_gettop(state);
                if(methodType >= 0)
                {
                    lua_setfield(state, methods[methodType], colon + 1);
                }
                else if(metaType >= 0)
                {
                    lua_setfield(state, metas[metaType], dot + 1);
                }
                else if(dot != nullptr)
                {
                    // the global table the name's first part names
                    lua_pushglobaltable(state);
                    const int32_t globals = lua_gettop(state);
                    lua_pushlstring(state, name, static_cast<uint64_t>(dot - name));
                    const int32_t key = globals + 1;
                    lua_pushvalue(state, key);
                    lua_rawget(state, globals);
                    if(!lua_istable(state, -1) && available)
                    {
                        lua_pop(state, 1);
                        lua_newtable(state);
                        lua_pushvalue(state, key);
                        lua_pushvalue(state, -2);
                        lua_rawset(state, globals);
                    }
                    if(lua_istable(state, -1))
                    {
                        const int32_t table = lua_gettop(state);
                        lua_pushvalue(state, closure);
                        lua_setfield(state, table, dot + 1);
                        if(available && std::strcmp(dot + 1, "new") == 0)
                        {
                            // the table itself constructs: vec3(1, 2, 3)
                            lua_newtable(state);
                            lua_pushinteger(state, static_cast<lua_Integer>(index));
                            lua_pushinteger(state, -1);
                            lua_pushcclosure(state, apiTrampoline, 2);
                            lua_setfield(state, -2, "__call");
                            lua_pushboolean(state, 0);
                            lua_setfield(state, -2, "__metatable");
                            lua_setmetatable(state, table);
                        }
                    }
                }
                else
                {
                    lua_setglobal(state, name);
                }
                lua_settop(state, closure - 1);
            }
        }
        lua_settop(state, metas[0] - 1);
    }
}
