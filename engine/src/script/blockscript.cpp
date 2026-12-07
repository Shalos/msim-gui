#include "blockscript.h"

#include <cmath>
#include <format>
#include <utility>

#include "mse/core/filesource.h"

#include "hostinternal.h"
#include "luastate.h"

// Follows the rule of binding.cpp (AGENTS.md rule 21): every protected C function called via callScriptProtected holds
// only trivially destructible locals so a Lua longjmp never skips a C++ destructor.
namespace mse
{
    namespace
    {
        constexpr const char* StrippedGlobals[] = {"sim", "scene", "physics", "results", "input", "editor"};

        struct BlockScriptCall
        {
            ScriptHostImpl* Host = nullptr;
            ScriptErrorKind Kind = ScriptErrorKind::NONE;
            const char* Text = nullptr;
            uint64_t TextSize = 0;
            const char* ChunkName = nullptr;
            bool CallInit = true;
            // Step inputs & outputs (raw pointers to caller storage)
            uint32_t StepRef = 0;
            uint32_t InitRef = 0;
            uint32_t StateRef = 0;
            double Time = 0.0;
            double Dt = 0.0;
            const std::span<const double>* Inputs = nullptr;
            uint32_t InputCount = 0;
            double* Output = nullptr;
            uint32_t OutputWidth = 1;
        };

        uint32_t storeRef(lua_State* state, ScriptHostImpl& host)
        {
            if(host.ReferenceCount >= MaxScriptReferences)
            {
                luaL_error(state, "more than %I values are held by the host", static_cast<lua_Integer>(MaxScriptReferences));
            }
            lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);
            lua_insert(state, -2);
            const int32_t ref = luaL_ref(state, -2);
            lua_pop(state, 1);
            host.ReferenceCount++;
            return static_cast<uint32_t>(ref);
        }

        void pushRef(lua_State* state, uint32_t ref)
        {
            lua_rawgetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);
            lua_rawgeti(state, -1, static_cast<lua_Integer>(ref));
            lua_remove(state, -2);
        }

        // Removes all scene/sim/editor/physics/results/input globals so signal script blocks are pure signal
        // processors with zero scene-mutation capability.
        int protectedStripGlobals(lua_State* state)
        {
            for(const char* name : StrippedGlobals)
            {
                lua_pushnil(state);
                lua_setglobal(state, name);
            }
            return 0;
        }

        // Loads one block's chunk into an isolated environment table backed by the stripped _G, verifies step (and
        // optional init), creates a fresh state table, stores registry refs, and optionally runs init(state).
        int protectedLoadBlock(lua_State* state)
        {
            BlockScriptCall& call = *static_cast<BlockScriptCall*>(lua_touserdata(state, 1));
            luaL_checkstack(state, 16, "block script load");

            // Isolated per-block environment: env = setmetatable({}, { __index = _G, __metatable = false })
            lua_newtable(state);
            const int32_t envIdx = lua_gettop(state);
            lua_createtable(state, 0, 2);
            lua_pushglobaltable(state);
            lua_setfield(state, -2, "__index");
            lua_pushboolean(state, 0);
            lua_setfield(state, -2, "__metatable");
            lua_setmetatable(state, envIdx);

            // Text-only compilation ("t" rejects binary chunks).
            if(luaL_loadbufferx(state, call.Text, call.TextSize, call.ChunkName, "t") != LUA_OK)
            {
                call.Kind = ScriptErrorKind::SYNTAX;
                return lua_error(state);
            }
            // Bind upvalue 1 (_ENV) to the isolated environment table.
            lua_pushvalue(state, envIdx);
            lua_setupvalue(state, -2, 1);

            // Execute top-level chunk, capturing an optional returned table.
            lua_call(state, 0, 1);
            const int32_t retIdx = lua_gettop(state);
            const bool returnedTable = lua_type(state, retIdx) == LUA_TTABLE;

            // Resolve step: returned table first (if a table with non-nil step), otherwise env.
            int32_t sourceIdx = envIdx;
            if(returnedTable)
            {
                lua_pushliteral(state, "step");
                lua_rawget(state, retIdx);
                const bool hasStepInReturn = !lua_isnil(state, -1);
                lua_pop(state, 1);
                if(hasStepInReturn)
                {
                    sourceIdx = retIdx;
                }
            }

            lua_pushliteral(state, "step");
            lua_rawget(state, sourceIdx);
            if(lua_type(state, -1) != LUA_TFUNCTION)
            {
                call.Kind = ScriptErrorKind::LOAD;
                return luaL_error(state, "script block must define a function 'step(t, dt, u, state)' (got %s)", luaL_typename(state, -1));
            }
            call.StepRef = storeRef(state, *call.Host);

            lua_pushliteral(state, "init");
            lua_rawget(state, sourceIdx);
            const int32_t initType = lua_type(state, -1);
            if(initType == LUA_TFUNCTION)
            {
                call.InitRef = storeRef(state, *call.Host);
            }
            else if(initType == LUA_TNIL)
            {
                lua_pop(state, 1);
                call.InitRef = 0;
            }
            else
            {
                call.Kind = ScriptErrorKind::LOAD;
                return luaL_error(state, "'init' must be a function (got %s)", luaL_typename(state, -1));
            }

            // Fresh persistent state table for this block.
            lua_newtable(state);
            call.StateRef = storeRef(state, *call.Host);

            if(call.CallInit && call.InitRef != 0)
            {
                pushRef(state, call.InitRef);
                pushRef(state, call.StateRef);
                lua_call(state, 1, 0);
            }
            return 0;
        }

        // Calls step(t, dt, u, state) for one block and extracts its OutputWidth finite numbers.
        int protectedStepBlock(lua_State* state)
        {
            BlockScriptCall& call = *static_cast<BlockScriptCall*>(lua_touserdata(state, 1));
            luaL_checkstack(state, 16, "block script step");

            pushRef(state, call.StepRef);
            lua_pushnumber(state, call.Time);
            lua_pushnumber(state, call.Dt);

            lua_createtable(state, static_cast<int32_t>(call.InputCount), 0);
            const int32_t uIdx = lua_gettop(state);
            for(uint32_t k = 0; k < call.InputCount; ++k)
            {
                const std::span<const double>& input = call.Inputs[k];
                if(input.size() == 1)
                {
                    lua_pushnumber(state, input[0]);
                    lua_rawseti(state, uIdx, static_cast<lua_Integer>(k + 1));
                }
                else
                {
                    lua_createtable(state, static_cast<int32_t>(input.size()), 0);
                    const int32_t vecIdx = lua_gettop(state);
                    for(uint32_t j = 0; j < input.size(); ++j)
                    {
                        lua_pushnumber(state, input[j]);
                        lua_rawseti(state, vecIdx, static_cast<lua_Integer>(j + 1));
                    }
                    lua_rawseti(state, uIdx, static_cast<lua_Integer>(k + 1));
                }
            }

            pushRef(state, call.StateRef);
            lua_call(state, 4, 1);

            const int32_t resIdx = lua_gettop(state);
            const int32_t resType = lua_type(state, resIdx);
            if(call.OutputWidth == 1)
            {
                if(resType == LUA_TNUMBER)
                {
                    call.Output[0] = lua_tonumberx(state, resIdx, nullptr);
                    return 0;
                }
                if(resType == LUA_TTABLE)
                {
                    const lua_Unsigned len = lua_rawlen(state, resIdx);
                    if(len != 1)
                    {
                        return luaL_error(state, "step must return a number or a 1-element table (got a table of length %I)", static_cast<lua_Integer>(len));
                    }
                    lua_rawgeti(state, resIdx, 1);
                    if(lua_type(state, -1) != LUA_TNUMBER)
                    {
                        return luaL_error(state, "output element #1 must be a number (got %s)", luaL_typename(state, -1));
                    }
                    call.Output[0] = lua_tonumberx(state, -1, nullptr);
                    return 0;
                }
                return luaL_error(state, "step must return a number (got %s)", luaL_typename(state, resIdx));
            }

            if(resType != LUA_TTABLE)
            {
                return luaL_error(state, "step must return a table of %I numbers (got %s)", static_cast<lua_Integer>(call.OutputWidth), luaL_typename(state, resIdx));
            }
            const lua_Unsigned len = lua_rawlen(state, resIdx);
            if(len != static_cast<lua_Unsigned>(call.OutputWidth))
            {
                return luaL_error(state, "step must return a table of %I numbers (got length %I)", static_cast<lua_Integer>(call.OutputWidth), static_cast<lua_Integer>(len));
            }
            for(uint32_t i = 0; i < call.OutputWidth; ++i)
            {
                lua_rawgeti(state, resIdx, static_cast<lua_Integer>(i + 1));
                if(lua_type(state, -1) != LUA_TNUMBER)
                {
                    return luaL_error(state, "output element #%I must be a number (got %s)", static_cast<lua_Integer>(i + 1), luaL_typename(state, -1));
                }
                call.Output[i] = lua_tonumberx(state, -1, nullptr);
                lua_pop(state, 1);
            }
            return 0;
        }

        bool runProtected(ScriptHost& host, lua_CFunction function, BlockScriptCall& call, ScriptError& error)
        {
            ScriptHostImpl& impl = host.GetImpl();
            call.Host = &impl;
            error = ScriptError();
            if(callScriptProtected(impl, function, &call, error))
            {
                return true;
            }
            if(error.Kind == ScriptErrorKind::RUNTIME && call.Kind != ScriptErrorKind::NONE)
            {
                error.Kind = call.Kind;
            }
            return false;
        }

        std::unique_ptr<ScriptHost> createBlockScriptHost(const ScriptRunOptions& options, std::string& error)
        {
            ScriptHostOptions hostOptions;
            hostOptions.Context = options.Context == ScriptContext::RUNTIME ? ScriptContext::RUNTIME : ScriptContext::RUN;
            hostOptions.Limits = options.Limits;
            // Rule 23: signal blocks must never depend on wall-clock speed; instruction budget only.
            hostOptions.Limits.WallSeconds = 0.0;
            hostOptions.ProjectDirectory = options.ProjectDirectory;
            hostOptions.Files = options.Files;
            hostOptions.Seed = options.Seed;

            std::unique_ptr<ScriptHost> host = ScriptHost::Create(hostOptions);
            if(host == nullptr)
            {
                error = "could not create a Lua state for script blocks";
                return nullptr;
            }
            host->SetEnvironment(ScriptEnvironment{});

            BlockScriptCall stripCall;
            ScriptError stripError;
            if(!runProtected(*host, protectedStripGlobals, stripCall, stripError))
            {
                error = formatScriptError(stripError);
                return nullptr;
            }
            return host;
        }

        bool resolveBlockSource(const ScriptHostImpl& hostImpl, const ScriptBlockBinding& binding, std::string& text, std::string& chunkName, std::string& displayScript, std::string& error)
        {
            if(!binding.ScriptAsset.empty())
            {
                std::string sourceName;
                std::string relativeName;
                std::string reason;
                if(!resolveScriptFile(hostImpl, std::filesystem::path(binding.ScriptAsset), sourceName, relativeName, reason))
                {
                    error = std::format("script block '{}': {}", binding.Name, reason);
                    return false;
                }
                if(!readScriptText(hostImpl, sourceName, relativeName, text, reason))
                {
                    error = std::format("script block '{}': {}", binding.Name, reason);
                    return false;
                }
                chunkName = "@" + relativeName;
                displayScript = relativeName;
                return true;
            }
            if(binding.ScriptCode.empty())
            {
                error = std::format("script block '{}' has neither script_code nor script_asset", binding.Name);
                return false;
            }
            text = binding.ScriptCode;
            chunkName = "=block:" + binding.Name;
            displayScript = binding.Name;
            return true;
        }
    }

    struct LuaBlockScriptEvaluator::Impl
    {
        struct LoadedBlock
        {
            uint32_t StepRef = 0;
            uint32_t InitRef = 0;
            uint32_t StateRef = 0;
            std::string DisplayScript;
        };

        ScriptRunOptions Options;
        std::vector<ScriptBlockBinding> Bindings;
        std::unique_ptr<ScriptHost> Host;
        std::vector<LoadedBlock> Loaded;
    };

    bool hasScriptBlock(const Scene& scene)
    {
        for(const auto [entity, block] : scene.GetRegistry().view<const BlockComponent>().each())
        {
            if(block.Kind == BlockKind::SCRIPT)
            {
                return true;
            }
        }
        return false;
    }

    LuaBlockScriptEvaluator::LuaBlockScriptEvaluator(const ScriptRunOptions& options)
        : mImpl(std::make_unique<Impl>())
    {
        mImpl->Options = options;
        mImpl->Options.Limits.WallSeconds = 0.0;
        if(mImpl->Options.Context == ScriptContext::EDITOR)
        {
            mImpl->Options.Context = ScriptContext::RUN;
        }
    }

    LuaBlockScriptEvaluator::~LuaBlockScriptEvaluator()
    {
        End();
    }

    bool LuaBlockScriptEvaluator::Prepare(const std::vector<ScriptBlockBinding>& bindings, ModelReport&)
    {
        End();
        mImpl->Bindings = bindings;
        return true;
    }

    bool LuaBlockScriptEvaluator::Reset(std::string& error)
    {
        End();
        if(mImpl->Bindings.empty())
        {
            return true;
        }
        mImpl->Host = createBlockScriptHost(mImpl->Options, error);
        if(mImpl->Host == nullptr)
        {
            return false;
        }
        mImpl->Loaded.clear();
        mImpl->Loaded.reserve(mImpl->Bindings.size());
        for(const ScriptBlockBinding& binding : mImpl->Bindings)
        {
            std::string text;
            std::string chunkName;
            std::string displayScript;
            if(!resolveBlockSource(mImpl->Host->GetImpl(), binding, text, chunkName, displayScript, error))
            {
                End();
                return false;
            }
            BlockScriptCall call;
            call.Text = text.data();
            call.TextSize = text.size();
            call.ChunkName = chunkName.c_str();
            call.CallInit = true;
            ScriptError scriptError;
            if(!runProtected(*mImpl->Host, protectedLoadBlock, call, scriptError))
            {
                scriptError.Script = displayScript;
                scriptError.Entity = binding.Id;
                scriptError.EntityName = binding.Name;
                scriptError.Function = call.StepRef != 0 ? "init" : "chunk";
                error = std::format("script block '{}': {}", binding.Name, formatScriptError(scriptError));
                End();
                return false;
            }
            Impl::LoadedBlock loaded;
            loaded.StepRef = call.StepRef;
            loaded.InitRef = call.InitRef;
            loaded.StateRef = call.StateRef;
            loaded.DisplayScript = std::move(displayScript);
            mImpl->Loaded.push_back(std::move(loaded));
        }
        return true;
    }

    bool LuaBlockScriptEvaluator::Step(uint32_t bindingIndex, double time, double dt, std::span<const std::span<const double>> inputs, std::span<double> output, std::string& error)
    {
        if(mImpl->Host == nullptr || bindingIndex >= mImpl->Loaded.size())
        {
            error = "script block evaluator is not initialized";
            return false;
        }
        const ScriptBlockBinding& binding = mImpl->Bindings[bindingIndex];
        const Impl::LoadedBlock& loaded = mImpl->Loaded[bindingIndex];
        if(output.size() != binding.OutputWidth)
        {
            error = std::format("script block '{}': internal output width mismatch", binding.Name);
            return false;
        }
        BlockScriptCall call;
        call.StepRef = loaded.StepRef;
        call.StateRef = loaded.StateRef;
        call.Time = time;
        call.Dt = dt;
        call.Inputs = inputs.data();
        call.InputCount = static_cast<uint32_t>(inputs.size());
        call.Output = output.data();
        call.OutputWidth = binding.OutputWidth;
        ScriptError scriptError;
        if(!runProtected(*mImpl->Host, protectedStepBlock, call, scriptError))
        {
            scriptError.Script = loaded.DisplayScript;
            scriptError.Entity = binding.Id;
            scriptError.EntityName = binding.Name;
            scriptError.Function = "step";
            error = std::format("script block '{}': {}", binding.Name, formatScriptError(scriptError));
            return false;
        }
        for(uint32_t i = 0; i < binding.OutputWidth; ++i)
        {
            if(!std::isfinite(output[i]))
            {
                error = std::format("script block '{}': output element {} is not finite", binding.Name, i + 1);
                return false;
            }
        }
        return true;
    }

    void LuaBlockScriptEvaluator::End()
    {
        mImpl->Loaded.clear();
        mImpl->Host.reset();
    }

    bool checkBlockScript(std::string_view code, std::string_view asset, std::string_view blockName, const std::filesystem::path& projectDirectory, const ScriptLimits& limits, std::string& error, const std::filesystem::path& fence)
    {
        error.clear();
        ScriptRunOptions options;
        options.Context = ScriptContext::RUN;
        options.Limits = limits;
        options.Limits.WallSeconds = 0.0;
        options.ProjectDirectory = projectDirectory;
        if(!fence.empty())
        {
            options.Files = std::make_shared<DirectoryFileSource>(projectDirectory, true, fence);
        }
        std::unique_ptr<ScriptHost> host = createBlockScriptHost(options, error);
        if(host == nullptr)
        {
            return false;
        }
        ScriptBlockBinding binding;
        binding.Name = std::string(blockName);
        binding.ScriptCode = std::string(code);
        binding.ScriptAsset = std::string(asset);
        std::string text;
        std::string chunkName;
        std::string displayScript;
        if(!resolveBlockSource(host->GetImpl(), binding, text, chunkName, displayScript, error))
        {
            return false;
        }
        BlockScriptCall call;
        call.Text = text.data();
        call.TextSize = text.size();
        call.ChunkName = chunkName.c_str();
        call.CallInit = false;
        ScriptError scriptError;
        if(!runProtected(*host, protectedLoadBlock, call, scriptError))
        {
            scriptError.Script = displayScript;
            scriptError.EntityName = binding.Name;
            scriptError.Function = "chunk";
            error = formatScriptError(scriptError);
            return false;
        }
        return true;
    }
}
