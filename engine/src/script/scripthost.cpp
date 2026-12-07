#include "scripthost.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <system_error>

#include "mse/core/fileio.h"
#include "mse/core/log.h"

#include "hostinternal.h"
#include "luastate.h"

// The host's calls into Lua. Each is a small struct of plain data (pointers to what the caller holds), a C
// function that lua_pcall runs with a pointer to the struct, and an ordinary C++ function around both. The C
// functions keep to the rule of binding.cpp: only trivially destructible locals where Lua can raise; C++ objects
// are built only in helpers that use functions of Lua that cannot raise.
namespace mse
{
    std::string_view getScriptErrorKindName(ScriptErrorKind kind)
    {
        switch(kind)
        {
        case ScriptErrorKind::NONE:
            return "none";
        case ScriptErrorKind::SYNTAX:
            return "syntax";
        case ScriptErrorKind::LOAD:
            return "load";
        case ScriptErrorKind::RUNTIME:
            return "runtime";
        case ScriptErrorKind::ARGUMENT:
            return "argument";
        case ScriptErrorKind::BUDGET:
            return "budget";
        case ScriptErrorKind::MEMORY:
            return "memory";
        }
        return "none";
    }

    std::string formatScriptError(const ScriptError& error)
    {
        std::string text;
        if(!error.File.empty())
        {
            text = error.Line != 0 ? std::format("{}:{}: ", error.File, error.Line) : std::format("{}: ", error.File);
        }
        text += error.Message;
        std::string context;
        const auto add = [&context](const std::string& part)
        {
            context += (context.empty() ? "" : ", ") + part;
        };
        if(!error.Script.empty())
        {
            add("script " + error.Script);
        }
        if(!error.EntityName.empty())
        {
            add("entity '" + error.EntityName + "'");
        }
        else if(!error.Entity.IsNil())
        {
            add("entity " + error.Entity.ToString());
        }
        if(!error.Function.empty())
        {
            add(error.Function);
        }
        if(!context.empty())
        {
            text += " [" + context + "]";
        }
        return text;
    }

    ScriptValue scriptNil()
    {
        return ScriptValue();
    }

    ScriptValue scriptBoolean(bool value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::BOOLEAN;
        result.Boolean = value;
        return result;
    }

    ScriptValue scriptNumber(double value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::NUMBER;
        result.Number = value;
        return result;
    }

    ScriptValue scriptInteger(int64_t value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::INTEGER;
        result.Integer = value;
        return result;
    }

    ScriptValue scriptString(std::string_view value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::STRING;
        result.Text = value;
        return result;
    }

    ScriptValue scriptVec3(const Vec3& value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::VEC3;
        result.Vector = value;
        return result;
    }

    ScriptValue scriptQuat(const Quat& value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::QUAT;
        result.Rotation = value;
        return result;
    }

    ScriptValue scriptEntity(const Uuid& value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::ENTITY;
        result.Entity = value;
        return result;
    }

    ScriptValue scriptTable(const Json& value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::TABLE;
        result.Value = &value;
        return result;
    }

    ScriptValue scriptReference(ScriptRef value)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::REF;
        result.Ref = value;
        return result;
    }

    ScriptValue scriptRecord(std::span<const ScriptRecordField> fields)
    {
        ScriptValue result;
        result.Type = ScriptValue::Kind::RECORD;
        result.Fields = fields.data();
        result.FieldCount = static_cast<uint32_t>(fields.size());
        return result;
    }

    namespace
    {
        // What one protected call works on. Plain data: the pointers are to objects of the calling C++ function.
        struct HostCall
        {
            ScriptHostImpl* Host = nullptr;
            // set before an error is raised that is not a plain runtime error
            ScriptErrorKind Kind = ScriptErrorKind::NONE;
            // text to load, or a name
            const char* Text = nullptr;
            uint64_t TextSize = 0;
            const char* Name = nullptr;
            uint64_t NameSize = 0;
            const ScriptValue* Arguments = nullptr;
            uint32_t ArgumentCount = 0;
            const ScriptValue* Value = nullptr;
            const Json* Fields = nullptr;
            Uuid Entity;
            uint32_t Reference = 0;
            // outputs
            Json* Result = nullptr;
            ScriptDescription* Description = nullptr;
            uint32_t NewReference = 0;
            bool Called = false;
            bool IsFunction = false;
            bool SyntaxError = false;
        };

        // Raises the text of the host's storage as it is (no position: it is not an error at a line of a script).
        int32_t raiseHostError(lua_State* state, HostCall& call, ScriptErrorKind kind)
        {
            call.Kind = kind;
            lua_pushlstring(state, call.Host->Storage.Error.data(), call.Host->Storage.Error.size());
            return lua_error(state);
        }

        // The value on top of the stack as the call's JSON result. Cannot raise; false with the reason in the
        // host's storage. Kept out of line so that a Lua longjmp in the caller never unwinds its C++ locals.
        MSE_SCRIPT_NOINLINE bool storeResult(lua_State* state, HostCall& call)
        {
            std::string reason;
            if(scriptValueToJson(state, *call.Host, -1, *call.Result, reason))
            {
                return true;
            }
            *call.Result = nullptr;
            if(call.Host->Options.NullForUnconvertibleResult)
            {
                return true;
            }
            call.Host->Storage.Error = "the returned value has no JSON form: it holds " + reason;
            return false;
        }

        // Pushes a value of the host. Raises memory errors.
        void pushValue(lua_State* state, const ScriptValue& value)
        {
            switch(value.Type)
            {
            case ScriptValue::Kind::NIL:
                lua_pushnil(state);
                break;
            case ScriptValue::Kind::BOOLEAN:
                lua_pushboolean(state, value.Boolean ? 1 : 0);
                break;
            case ScriptValue::Kind::NUMBER:
                lua_pushnumber(state, value.Number);
                break;
            case ScriptValue::Kind::INTEGER:
                lua_pushinteger(state, static_cast<lua_Integer>(value.Integer));
                break;
            case ScriptValue::Kind::STRING:
                lua_pushlstring(state, value.Text.data(), value.Text.size());
                break;
            case ScriptValue::Kind::VEC3:
                pushScriptVec3(state, value.Vector);
                break;
            case ScriptValue::Kind::QUAT:
                pushScriptQuat(state, value.Rotation);
                break;
            case ScriptValue::Kind::ENTITY:
                pushScriptEntity(state, value.Entity);
                break;
            case ScriptValue::Kind::TABLE:
                if(value.Value != nullptr)
                {
                    pushScriptJson(state, *value.Value);
                }
                else
                {
                    lua_pushnil(state);
                }
                break;
            case ScriptValue::Kind::REF:
                pushScriptReference(state, value.Ref);
                break;
            case ScriptValue::Kind::RECORD:
                pushScriptRecord(state, value.Fields, value.FieldCount);
                break;
            }
        }

        // Makes a handle of the value on top of the stack (popped). Raises.
        uint32_t makeReference(lua_State* state, HostCall& call)
        {
            if(call.Host->ReferenceCount >= MaxScriptReferences)
            {
                luaL_error(state, "more than %I values are held by the host", static_cast<lua_Integer>(MaxScriptReferences));
            }
            lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);
            lua_insert(state, -2);
            const int32_t reference = luaL_ref(state, -2);
            lua_pop(state, 1);
            call.Host->ReferenceCount++;
            return static_cast<uint32_t>(reference);
        }

        // Finishes a call of the function below its arguments on the stack: calls it and stores the result.
        void callAndStore(lua_State* state, HostCall& call, int32_t arguments)
        {
            lua_call(state, arguments, call.Result != nullptr ? 1 : 0);
            if(call.Result != nullptr && !storeResult(state, call))
            {
                raiseHostError(state, call, ScriptErrorKind::RUNTIME);
            }
        }

        int protectedRunChunk(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            // mode "t": text only
            if(luaL_loadbufferx(state, call.Text, call.TextSize, call.Name, "t") != LUA_OK)
            {
                call.Kind = ScriptErrorKind::SYNTAX;
                return lua_error(state);
            }
            callAndStore(state, call, 0);
            return 0;
        }

        int protectedCompile(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            if(luaL_loadbufferx(state, call.Text, call.TextSize, call.Name, "t") != LUA_OK)
            {
                call.Kind = ScriptErrorKind::SYNTAX;
                return lua_error(state);
            }
            return 0;
        }

        int protectedLoadClass(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            loadScriptModule(state, call.Text, call.TextSize, call.Name, call.NameSize, &call.SyntaxError);
            if(!lua_istable(state, -1))
            {
                call.Kind = ScriptErrorKind::LOAD;
                return luaL_error(state, "the script must return its class table (it returned a %s value)", luaL_typename(state, -1));
            }
            call.NewReference = makeReference(state, call);
            return 0;
        }

        // "boolean", "number" or "string" for a value a property can have, else nullptr. Cannot raise.
        const char* propertyKind(lua_State* state, int32_t index)
        {
            switch(lua_type(state, index))
            {
            case LUA_TBOOLEAN:
                return "boolean";
            case LUA_TNUMBER:
                return "number";
            case LUA_TSTRING:
                return "string";
            default:
                return nullptr;
            }
        }

        int protectedCreateInstance(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            luaL_checkstack(state, 16, "an instance");
            pushScriptReference(state, ScriptRef{call.Reference});
            const int32_t classTable = lua_gettop(state);
            if(!lua_istable(state, classTable))
            {
                return luaL_error(state, "the handle of the class does not name a table");
            }
            lua_newtable(state);
            const int32_t instance = lua_gettop(state);
            lua_createtable(state, 0, 1);
            lua_pushvalue(state, classTable);
            lua_setfield(state, -2, "__index");
            lua_setmetatable(state, instance);

            lua_pushliteral(state, "properties");
            lua_rawget(state, classTable);
            const int32_t properties = lua_gettop(state);
            if(lua_istable(state, properties))
            {
                lua_pushnil(state);
                while(lua_next(state, properties) != 0)
                {
                    if(lua_type(state, -2) != LUA_TSTRING)
                    {
                        call.Kind = ScriptErrorKind::LOAD;
                        return luaL_error(state, "the class's properties table has a key that is a %s value (the names of properties are strings)", luaL_typename(state, -2));
                    }
                    if(propertyKind(state, -1) == nullptr)
                    {
                        call.Kind = ScriptErrorKind::LOAD;
                        return luaL_error(state, "property '%s' has a default that is a %s value (a property is a boolean, a number or a string)", lua_tostring(state, -2), luaL_typename(state, -1));
                    }
                    lua_pushvalue(state, -2);
                    lua_insert(state, -2);
                    lua_rawset(state, instance);
                }
            }
            else if(!lua_isnil(state, properties))
            {
                call.Kind = ScriptErrorKind::LOAD;
                return luaL_error(state, "the class's member 'properties' is a %s value (it must be a table)", luaL_typename(state, properties));
            }

            // The component's fields. The object is read through pointers to its members.
            const Json::object_t* fields = call.Fields != nullptr ? call.Fields->get_ptr<const Json::object_t*>() : nullptr;
            const uint64_t fieldCount = fields != nullptr ? fields->size() : 0;
            for(uint64_t i = 0; i < fieldCount; i++)
            {
                const Json::object_t::value_type& member = fields->data()[i];
                lua_pushlstring(state, member.first.data(), member.first.size());
                const int32_t key = lua_gettop(state);
                if(member.second.get_ptr<const bool*>() == nullptr && member.second.get_ptr<const std::string*>() == nullptr && !member.second.is_number())
                {
                    call.Kind = ScriptErrorKind::LOAD;
                    return luaL_error(state, "field '%s' is neither a boolean, a number nor a string", lua_tostring(state, key));
                }
                pushScriptJson(state, member.second);
                if(lua_istable(state, properties))
                {
                    lua_pushvalue(state, key);
                    lua_rawget(state, properties);
                    if(!lua_isnil(state, -1) && lua_type(state, -1) != lua_type(state, -2))
                    {
                        call.Kind = ScriptErrorKind::LOAD;
                        return luaL_error(state, "field '%s' is a %s, but the script declares the property as a %s", lua_tostring(state, key), luaL_typename(state, -2), luaL_typename(state, -1));
                    }
                    lua_pop(state, 1);
                }
                lua_rawset(state, instance);
            }

            pushScriptEntity(state, call.Entity);
            lua_setfield(state, instance, "entity");
            lua_pushvalue(state, instance);
            call.NewReference = makeReference(state, call);
            return 0;
        }

        // Reads the properties table at `properties` (or nil) and the callback values above it on the stack
        // (`firstCallback` ...) into the description. Cannot raise; false with the reason in the host's storage.
        // Kept out of line so that a Lua longjmp in the caller never unwinds its C++ locals.
        MSE_SCRIPT_NOINLINE bool collectDescription(lua_State* state, HostCall& call, int32_t properties, int32_t firstCallback)
        {
            ScriptDescription& description = *call.Description;
            description.Properties.clear();
            description.Callbacks.clear();
            std::string& reason = call.Host->Storage.Error;
            if(lua_type(state, properties) == LUA_TTABLE)
            {
                lua_pushnil(state);
                while(lua_next(state, properties) != 0)
                {
                    if(lua_type(state, -2) != LUA_TSTRING)
                    {
                        reason = std::format("the class's properties table has a key that is a {} value (the names of properties are strings)", lua_typename(state, lua_type(state, -2)));
                        return false;
                    }
                    size_t size = 0;
                    const char* text = lua_tolstring(state, -2, &size);
                    ScriptProperty property;
                    property.Name.assign(text, size);
                    if(!isValidUtf8(property.Name))
                    {
                        reason = "the class's properties table has a name that is not UTF-8 text";
                        return false;
                    }
                    switch(lua_type(state, -1))
                    {
                    case LUA_TBOOLEAN:
                        property.Kind = ScriptPropertyKind::BOOLEAN;
                        property.Default = lua_toboolean(state, -1) != 0;
                        break;
                    case LUA_TNUMBER:
                        property.Kind = ScriptPropertyKind::NUMBER;
                        if(lua_isinteger(state, -1) != 0)
                        {
                            property.Default = static_cast<int64_t>(lua_tointegerx(state, -1, nullptr));
                        }
                        else if(std::isfinite(lua_tonumberx(state, -1, nullptr)))
                        {
                            property.Default = lua_tonumberx(state, -1, nullptr);
                        }
                        else
                        {
                            reason = std::format("property '{}' has a default that is not a finite number", property.Name);
                            return false;
                        }
                        break;
                    case LUA_TSTRING:
                    {
                        const char* value = lua_tolstring(state, -1, &size);
                        property.Kind = ScriptPropertyKind::STRING;
                        property.Default = std::string(value, size);
                        if(!isValidUtf8(std::string_view(value, size)))
                        {
                            reason = std::format("property '{}' has a default that is not UTF-8 text", property.Name);
                            return false;
                        }
                        break;
                    }
                    default:
                        reason = std::format("property '{}' has a default that is a {} value (a property is a boolean, a number or a string)", property.Name, lua_typename(state, lua_type(state, -1)));
                        return false;
                    }
                    if(description.Properties.size() >= MaxScriptProperties)
                    {
                        reason = std::format("the class declares more than {} properties", MaxScriptProperties);
                        return false;
                    }
                    description.Properties.push_back(std::move(property));
                    lua_pop(state, 1);
                }
            }
            else if(lua_type(state, properties) != LUA_TNIL)
            {
                reason = std::format("the class's member 'properties' is a {} value (it must be a table)", lua_typename(state, lua_type(state, properties)));
                return false;
            }
            std::sort(description.Properties.begin(), description.Properties.end(), [](const ScriptProperty& a, const ScriptProperty& b)
                      {
                          return a.Name < b.Name;
                      });
            const std::span<const char* const> callbacks = getScriptCallbackNames();
            for(uint32_t i = 0; i < callbacks.size(); i++)
            {
                const int32_t type = lua_type(state, firstCallback + static_cast<int32_t>(i));
                if(type == LUA_TFUNCTION)
                {
                    description.Callbacks.emplace_back(callbacks[i]);
                }
                else if(type != LUA_TNIL)
                {
                    reason = std::format("the class's member '{}' is a {} value (a callback is a function)", callbacks[i], lua_typename(state, type));
                    return false;
                }
            }
            return true;
        }

        int protectedDescribeClass(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            const std::span<const char* const> callbacks = getScriptCallbackNames();
            luaL_checkstack(state, static_cast<int32_t>(callbacks.size()) + 8, "a description");
            pushScriptReference(state, ScriptRef{call.Reference});
            const int32_t classTable = lua_gettop(state);
            if(!lua_istable(state, classTable))
            {
                return luaL_error(state, "the handle of the class does not name a table");
            }
            lua_pushliteral(state, "properties");
            lua_rawget(state, classTable);
            const int32_t properties = lua_gettop(state);
            // as an instance finds them: through the class's own metatable too
            for(uint32_t i = 0; i < callbacks.size(); i++)
            {
                lua_getfield(state, classTable, callbacks[i]);
            }
            if(!collectDescription(state, call, properties, properties + 1))
            {
                return raiseHostError(state, call, ScriptErrorKind::LOAD);
            }
            return 0;
        }

        int protectedGetMember(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            pushScriptReference(state, ScriptRef{call.Reference});
            lua_pushlstring(state, call.Name, call.NameSize);
            lua_gettable(state, -2);
            call.IsFunction = lua_isfunction(state, -1);
            if(!lua_isnil(state, -1))
            {
                call.NewReference = makeReference(state, call);
            }
            return 0;
        }

        int protectedCallFunction(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            luaL_checkstack(state, static_cast<int32_t>(call.ArgumentCount) + 8, "the arguments of a call");
            int32_t extra = 0;
            if(call.Name != nullptr)
            {
                // a method: object[name](object, ...)
                pushScriptReference(state, ScriptRef{call.Reference});
                lua_pushlstring(state, call.Name, call.NameSize);
                lua_gettable(state, -2);
                if(lua_isnil(state, -1))
                {
                    return 0;
                }
                if(!lua_isfunction(state, -1))
                {
                    return luaL_error(state, "member '%s' is a %s value (a callback is a function)", call.Name, luaL_typename(state, -1));
                }
                lua_insert(state, -2);
                extra = 1;
            }
            else
            {
                pushScriptReference(state, ScriptRef{call.Reference});
                if(!lua_isfunction(state, -1))
                {
                    return luaL_error(state, "the handle does not name a function (it is a %s value)", luaL_typename(state, -1));
                }
            }
            call.Called = true;
            for(uint32_t i = 0; i < call.ArgumentCount; i++)
            {
                pushValue(state, call.Arguments[i]);
            }
            callAndStore(state, call, static_cast<int32_t>(call.ArgumentCount) + extra);
            return 0;
        }

        int protectedSetGlobal(lua_State* state)
        {
            HostCall& call = *static_cast<HostCall*>(lua_touserdata(state, 1));
            pushValue(state, *call.Value);
            lua_setglobal(state, call.Name);
            return 0;
        }

        int protectedRelease(lua_State* state)
        {
            const uint32_t reference = *static_cast<const uint32_t*>(lua_touserdata(state, 1));
            lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);
            luaL_unref(state, -1, static_cast<int32_t>(reference));
            return 0;
        }

        // Runs one protected call and completes the error with what the C function said about its kind.
        bool run(ScriptHostImpl& host, lua_CFunction function, HostCall& call, ScriptError& error)
        {
            call.Host = &host;
            error = ScriptError();
            if(callScriptProtected(host, function, &call, error))
            {
                return true;
            }
            if(error.Kind == ScriptErrorKind::RUNTIME)
            {
                error.Kind = call.SyntaxError ? ScriptErrorKind::SYNTAX : (call.Kind != ScriptErrorKind::NONE ? call.Kind : error.Kind);
            }
            return false;
        }

        bool fail(ScriptError& error, ScriptErrorKind kind, std::string message)
        {
            error = ScriptError();
            error.Kind = kind;
            error.Message = std::move(message);
            return false;
        }

        // Reads a script file of the project directory. False with the reason.
        bool readScriptFile(const ScriptHostImpl& host, const std::filesystem::path& relativePath, std::string& text, std::string& relativeName, std::string& reason)
        {
            std::string sourceName;
            if(!resolveScriptFile(host, relativePath, sourceName, relativeName, reason))
            {
                return false;
            }
            if(!readScriptText(host, sourceName, relativeName, text, reason))
            {
                return false;
            }
            return true;
        }
    }

    ScriptHost::ScriptHost() = default;

    ScriptHost::~ScriptHost()
    {
        if(mImpl != nullptr)
        {
            closeScriptState(*mImpl);
        }
    }

    std::unique_ptr<ScriptHost> ScriptHost::Create(const ScriptHostOptions& options)
    {
        std::unique_ptr<ScriptHost> host(new ScriptHost());
        host->mImpl = std::make_unique<ScriptHostImpl>();
        ScriptHostImpl& impl = *host->mImpl;
        impl.Options = options;
        impl.Options.Limits.MemoryBytes = std::clamp(options.Limits.MemoryBytes, MinScriptMemoryBytes, MaxScriptMemoryBytes);
        impl.Options.Limits.CallInstructions = std::clamp(options.Limits.CallInstructions, MinScriptCallInstructions, MaxScriptCallInstructions);
        if(!(options.Limits.WallSeconds > 0.0) || !std::isfinite(options.Limits.WallSeconds))
        {
            impl.Options.Limits.WallSeconds = 0.0;
        }
        if(options.Files != nullptr)
        {
            impl.Files = options.Files;
        }
        else if(!options.ProjectDirectory.empty())
        {
            //nothing outside the project directory is ever read: the source is confined to it
            std::shared_ptr<DirectoryFileSource> directory = std::make_shared<DirectoryFileSource>(options.ProjectDirectory, true);
            if(directory->IsValid())
            {
                impl.Files = std::move(directory);
            }
            else
            {
                logWarn("script", "the project directory '{}' of a script state is not a directory: the state reads no files", options.ProjectDirectory.generic_string());
            }
        }
        impl.Environment.Context = options.Context;
        impl.Environment.Editor = options.Editor;
        std::string reason;
        if(!openScriptState(impl, reason))
        {
            logError("script", "cannot create a script state: {}", reason);
            return nullptr;
        }
        impl.Stats.MemoryBytes = impl.MemoryUsed;
        impl.Stats.MemoryPeak = impl.MemoryPeak;
        return host;
    }

    void ScriptHost::SetEnvironment(const ScriptEnvironment& environment)
    {
        mImpl->Environment = environment;
        mImpl->Environment.Context = mImpl->Options.Context;
        if(mImpl->Environment.Editor == nullptr)
        {
            mImpl->Environment.Editor = mImpl->Options.Editor;
        }
    }

    const ScriptEnvironment& ScriptHost::GetEnvironment() const
    {
        return mImpl->Environment;
    }

    ScriptContext ScriptHost::GetContext() const
    {
        return mImpl->Options.Context;
    }

    const ScriptStats& ScriptHost::GetStats() const
    {
        return mImpl->Stats;
    }

    ScriptHostImpl& ScriptHost::GetImpl()
    {
        return *mImpl;
    }

    bool ScriptHost::RunText(std::string_view text, std::string_view chunkName, Json* result, ScriptError& error)
    {
        // "=name": Lua shows the name as it is in positions
        const std::string name = "=" + std::string(chunkName.empty() ? std::string_view("chunk") : chunkName);
        if(result != nullptr)
        {
            *result = nullptr;
        }
        HostCall call;
        call.Text = text.data();
        call.TextSize = text.size();
        call.Name = name.c_str();
        call.Result = result;
        const bool succeeded = run(*mImpl, protectedRunChunk, call, error);
        error.Script = std::string(chunkName);
        error.Function = "chunk";
        if(succeeded)
        {
            error = ScriptError();
        }
        return succeeded;
    }

    bool ScriptHost::RunFile(const std::filesystem::path& relativePath, Json* result, ScriptError& error)
    {
        if(result != nullptr)
        {
            *result = nullptr;
        }
        std::string text;
        std::string relativeName;
        std::string reason;
        if(!readScriptFile(*mImpl, relativePath, text, relativeName, reason))
        {
            fail(error, ScriptErrorKind::LOAD, reason);
            error.Script = relativePath.generic_string();
            error.Function = "chunk";
            return false;
        }
        // "@name": a file
        const std::string name = "@" + relativeName;
        HostCall call;
        call.Text = text.data();
        call.TextSize = text.size();
        call.Name = name.c_str();
        call.Result = result;
        if(run(*mImpl, protectedRunChunk, call, error))
        {
            return true;
        }
        error.Script = relativeName;
        error.Function = "chunk";
        return false;
    }

    bool loadScriptClass(ScriptHost& host, const std::filesystem::path& relativePath, ScriptRef& classTable, std::string& relativeName, ScriptError& error)
    {
        ScriptHostImpl& impl = host.GetImpl();
        classTable = ScriptRef();
        std::string text;
        std::string reason;
        if(!readScriptFile(impl, relativePath, text, relativeName, reason))
        {
            relativeName = relativePath.generic_string();
            fail(error, ScriptErrorKind::LOAD, reason);
            error.Script = relativeName;
            return false;
        }
        HostCall call;
        call.Text = text.data();
        call.TextSize = text.size();
        call.Name = relativeName.data();
        call.NameSize = relativeName.size();
        const bool succeeded = run(impl, protectedLoadClass, call, error);
        if(succeeded)
        {
            classTable.Id = call.NewReference;
            return true;
        }
        error.Script = relativeName;
        error.Function = "chunk";
        return false;
    }

    bool createScriptInstance(ScriptHost& host, ScriptRef classTable, const Uuid& entity, const Json& fields, ScriptRef& instance, ScriptError& error)
    {
        instance = ScriptRef();
        if(!fields.is_null() && !fields.is_object())
        {
            return fail(error, ScriptErrorKind::LOAD, std::format("the fields of a script are {} (an object is needed)", getJsonTypeName(fields)));
        }
        HostCall call;
        call.Reference = classTable.Id;
        call.Entity = entity;
        call.Fields = &fields;
        if(!run(host.GetImpl(), protectedCreateInstance, call, error))
        {
            return false;
        }
        instance.Id = call.NewReference;
        return true;
    }

    bool describeScriptClass(ScriptHost& host, ScriptRef classTable, ScriptDescription& description, ScriptError& error)
    {
        HostCall call;
        call.Reference = classTable.Id;
        call.Description = &description;
        return run(host.GetImpl(), protectedDescribeClass, call, error);
    }

    bool getScriptMember(ScriptHost& host, ScriptRef table, std::string_view name, ScriptRef& member, bool& isFunction, ScriptError& error)
    {
        member = ScriptRef();
        isFunction = false;
        HostCall call;
        call.Reference = table.Id;
        call.Name = name.data();
        call.NameSize = name.size();
        if(!run(host.GetImpl(), protectedGetMember, call, error))
        {
            return false;
        }
        member.Id = call.NewReference;
        isFunction = call.IsFunction;
        return true;
    }

    bool callScriptFunction(ScriptHost& host, ScriptRef function, std::span<const ScriptValue> arguments, ScriptError& error, Json* result)
    {
        if(result != nullptr)
        {
            *result = nullptr;
        }
        if(arguments.size() > MaxScriptArguments)
        {
            return fail(error, ScriptErrorKind::RUNTIME, std::format("more than {} arguments", MaxScriptArguments));
        }
        HostCall call;
        call.Reference = function.Id;
        call.Arguments = arguments.data();
        call.ArgumentCount = static_cast<uint32_t>(arguments.size());
        call.Result = result;
        return run(host.GetImpl(), protectedCallFunction, call, error);
    }

    bool callScriptMethod(ScriptHost& host, ScriptRef object, std::string_view name, std::span<const ScriptValue> arguments, ScriptError& error, bool* called, Json* result)
    {
        if(result != nullptr)
        {
            *result = nullptr;
        }
        if(called != nullptr)
        {
            *called = false;
        }
        if(arguments.size() > MaxScriptArguments)
        {
            return fail(error, ScriptErrorKind::RUNTIME, std::format("more than {} arguments", MaxScriptArguments));
        }
        // a C string for Lua's messages
        const std::string method(name);
        HostCall call;
        call.Reference = object.Id;
        call.Name = method.c_str();
        call.NameSize = method.size();
        call.Arguments = arguments.data();
        call.ArgumentCount = static_cast<uint32_t>(arguments.size());
        call.Result = result;
        const bool succeeded = run(host.GetImpl(), protectedCallFunction, call, error);
        if(called != nullptr)
        {
            *called = call.Called;
        }
        if(!succeeded)
        {
            error.Function = method;
        }
        return succeeded;
    }

    bool compileScriptText(ScriptHost& host, std::string_view text, std::string_view chunkName, ScriptError& error)
    {
        const std::string name = "=" + std::string(chunkName.empty() ? std::string_view("chunk") : chunkName);
        HostCall call;
        call.Text = text.data();
        call.TextSize = text.size();
        call.Name = name.c_str();
        if(run(host.GetImpl(), protectedCompile, call, error))
        {
            return true;
        }
        error.Script = std::string(chunkName);
        return false;
    }

    bool setScriptGlobal(ScriptHost& host, std::string_view name, const ScriptValue& value, ScriptError& error)
    {
        const std::string global(name);
        HostCall call;
        call.Name = global.c_str();
        call.Value = &value;
        return run(host.GetImpl(), protectedSetGlobal, call, error);
    }

    void releaseScriptRef(ScriptHost& host, ScriptRef& reference)
    {
        ScriptHostImpl& impl = host.GetImpl();
        if(reference.Id == 0 || impl.InCall)
        {
            reference = ScriptRef();
            return;
        }
        // A protected call of its own, without the bookkeeping of a script call: no script code runs. The pushes
        // allocate nothing.
        lua_State* state = impl.State;
        uint32_t id = reference.Id;
        if(lua_checkstack(state, 4) != 0)
        {
            lua_pushcfunction(state, protectedRelease);
            lua_pushlightuserdata(state, &id);
            if(lua_pcall(state, 1, 0, 0) != LUA_OK)
            {
                lua_pop(state, 1);
            }
            else if(impl.ReferenceCount > 0)
            {
                impl.ReferenceCount--;
            }
        }
        reference = ScriptRef();
    }

    uint32_t getScriptRefCount(ScriptHost& host)
    {
        return host.GetImpl().ReferenceCount;
    }

    void setScriptMemoryHeadroom(ScriptHost& host, uint64_t headroom)
    {
        ScriptHostImpl& impl = host.GetImpl();
        impl.MemoryLimit = headroom == 0 ? impl.Options.Limits.MemoryBytes : impl.MemoryUsed + headroom;
    }
}
