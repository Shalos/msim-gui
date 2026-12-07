#include "luastate.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <format>
#include <system_error>

#include "mse/core/log.h"

// (The functions Lua calls return `int` and Lua's string functions report lengths through `size_t*`: those
// signatures are Lua's. What they give is kept in <cstdint> types.)
// Everything in this file that Lua calls (the allocator, the hook, the wrappers of library functions, the set-up
// of the state) is written as C: plain data in every frame, nothing with a destructor, so that an error raised by
// Lua (a longjmp) crosses nothing that would need to run. The functions the host calls (callScriptProtected, the
// path functions) are ordinary C++ and never run with a Lua error able to pass through them: they call Lua only
// through lua_pcall and through functions that cannot raise.
namespace mse
{
    const char ScriptModuleCacheKey = 0;
    const char ScriptReferenceTableKey = 0;
    const char ScriptMetaTableKeys[ScriptUserTypeCount] = {};

    ScriptHostImpl& getScriptHost(lua_State* state)
    {
        return **static_cast<ScriptHostImpl**>(lua_getextraspace(state));
    }

    namespace
    {
        // Most frames looked at when the position of a refused allocation is recorded.
        constexpr int32_t MaxPositionLevels = 64;

        // What a collection is charged per byte of the state's memory, and a string or table function per byte or
        // element it works on, in instructions: one instruction for 16 bytes is about what the virtual machine
        // itself moves per instruction. It keeps a loop around a function that does much work in C inside the
        // budget's order of magnitude.
        constexpr uint64_t BytesPerChargedInstruction = 16;

        // Records where the main thread stands (the innermost frame that is Lua code). lua_getstack and
        // lua_getinfo with "Sl" allocate nothing.
        void recordMemoryPosition(ScriptHostImpl& host)
        {
            lua_Debug frame;
            for(int32_t level = 0; level < MaxPositionLevels && lua_getstack(host.State, level, &frame) != 0; level++)
            {
                if(lua_getinfo(host.State, "Sl", &frame) != 0 && frame.currentline > 0)
                {
                    std::memcpy(host.MemoryFile, frame.short_src, sizeof(host.MemoryFile));
                    host.MemoryLine = frame.currentline;
                    return;
                }
            }
        }

        // lua_Alloc (the signature is Lua's). Counts, and refuses what would go beyond the limit; Lua then collects
        // and asks once more, and raises its memory error if that is refused too.
        //
        // The position is recorded only where the state can be looked at. While Lua moves a thread's stack it
        // holds offsets in place of pointers, and a look at the stack would read garbage. That request grows an
        // existing block and is never repeated (Lua allows no emergency collection around it). So the position is
        // taken for a new block (no stack is being moved then), and for a grown block only when the same request
        // is refused a second time - which is the repeat after the emergency collection.
        void* allocate(void* userData, void* pointer, size_t oldSize, size_t newSize)
        {
            ScriptHostImpl& host = *static_cast<ScriptHostImpl*>(userData);
            const uint64_t before = pointer != nullptr ? oldSize : 0;
            if(newSize == 0)
            {
                std::free(pointer);
                host.MemoryUsed -= before;
                return nullptr;
            }
            if(newSize > before && host.MemoryUsed - before + newSize > host.MemoryLimit)
            {
                const bool repeated = pointer != nullptr && host.RefusedBlock == pointer && host.RefusedOldSize == oldSize && host.RefusedNewSize == newSize;
                if(host.State != nullptr && (pointer == nullptr || repeated))
                {
                    recordMemoryPosition(host);
                }
                host.RefusedBlock = pointer;
                host.RefusedOldSize = oldSize;
                host.RefusedNewSize = newSize;
                host.MemoryRefused = true;
                return nullptr;
            }
            void* result = std::realloc(pointer, newSize);
            if(result == nullptr)
            {
                // Lua relies on a block that shrinks never failing: the block is still good.
                return newSize <= before ? pointer : nullptr;
            }
            host.MemoryUsed = host.MemoryUsed - before + newSize;
            host.MemoryPeak = std::max(host.MemoryPeak, host.MemoryUsed);
            return result;
        }

        void countHook(lua_State* state, lua_Debug* frame);

        // Ends the current call from the host: records where (once), makes every further instruction of this
        // thread raise again - a pcall of the script catches the error, but the script cannot go on - and raises.
        // `frame` is the hook's; without it the caller of the running C function is looked up.
        [[noreturn]] void exhaustBudget(lua_State* state, ScriptHostImpl& host, lua_Debug* frame)
        {
            if(!host.BudgetExhausted)
            {
                host.BudgetExhausted = true;
                lua_Debug own;
                if(frame == nullptr && lua_getstack(state, 1, &own) != 0)
                {
                    frame = &own;
                }
                if(frame != nullptr && lua_getinfo(state, "Sl", frame) != 0 && frame->currentline > 0)
                {
                    std::memcpy(host.BudgetFile, frame->short_src, sizeof(host.BudgetFile));
                    host.BudgetLine = frame->currentline;
                }
            }
            lua_sethook(state, countHook, LUA_MASKCOUNT, 1);
            // the main thread too: when a coroutine spent the budget, its resumer does not go on either
            lua_sethook(host.State, countHook, LUA_MASKCOUNT, 1);
            lua_pushliteral(state, "instruction budget exceeded");
            lua_error(state);
            // lua_error does not return
            std::abort();
        }

        // The count hook: every ScriptHookInterval instructions of a thread (every instruction once the budget is
        // spent).
        void countHook(lua_State* state, lua_Debug* frame)
        {
            ScriptHostImpl& host = getScriptHost(state);
            if(!host.BudgetExhausted)
            {
                if(lua_gethookcount(state) != static_cast<int32_t>(ScriptHookInterval))
                {
                    // a coroutine that was left in every-instruction mode by an earlier call
                    lua_sethook(state, countHook, LUA_MASKCOUNT, static_cast<int32_t>(ScriptHookInterval));
                    host.CallInstructions += 1;
                }
                else
                {
                    host.CallInstructions += ScriptHookInterval;
                }
                bool spent = host.CallInstructions > host.Options.Limits.CallInstructions;
                if(!spent && host.HasDeadline && std::chrono::steady_clock::now() > host.Deadline)
                {
                    spent = true;
                    host.TimeExhausted = true;
                }
                if(!spent)
                {
                    return;
                }
            }
            exhaustBudget(state, host, frame);
        }

        // Charges work a C function is about to do, and ends the call if the budget is spent.
        void chargeAndCheck(lua_State* state, uint64_t instructions)
        {
            ScriptHostImpl& host = getScriptHost(state);
            host.CallInstructions += instructions;
            if(host.BudgetExhausted || host.CallInstructions > host.Options.Limits.CallInstructions)
            {
                exhaustBudget(state, host, nullptr);
            }
        }

        // Calls the wrapped function (upvalue 1) with the arguments on the stack and returns what it returns.
        int32_t callOriginal(lua_State* state)
        {
            const int32_t count = lua_gettop(state);
            lua_pushvalue(state, lua_upvalueindex(1));
            lua_insert(state, 1);
            lua_call(state, count, LUA_MULTRET);
            return lua_gettop(state);
        }

        // string.rep: Lua's own loops without a single instruction, and without end for string.rep("", 1e18).
        int boundedRep(lua_State* state)
        {
            size_t length = 0;
            size_t separator = 0;
            luaL_checklstring(state, 1, &length);
            const lua_Integer count = luaL_checkinteger(state, 2);
            luaL_optlstring(state, 3, "", &separator);
            const uint64_t unit = static_cast<uint64_t>(length) + separator;
            if(count <= 0 || unit == 0)
            {
                lua_pushliteral(state, "");
                return 1;
            }
            if(unit > MaxScriptStringBytes || static_cast<uint64_t>(count) > MaxScriptStringBytes / unit)
            {
                return luaL_error(state, "string.rep: the result would be longer than %I bytes (the limit of a string built in one call)", static_cast<lua_Integer>(MaxScriptStringBytes));
            }
            chargeAndCheck(state, static_cast<uint64_t>(count) * unit / BytesPerChargedInstruction);
            return callOriginal(state);
        }

        // The length of the table at argument 1, taken once and bounded. With `ownLength`, a table whose length is
        // computed by a __len metamethod is refused: the wrapped function asks for the length again, and a
        // metamethod may answer differently then.
        lua_Integer boundedLength(lua_State* state, const char* name, bool ownLength)
        {
            luaL_checktype(state, 1, LUA_TTABLE);
            if(ownLength && luaL_getmetafield(state, 1, "__len") != LUA_TNIL)
            {
                return luaL_error(state, "%s: a table with a __len metamethod is not accepted (its length cannot be bounded)", name);
            }
            const lua_Integer length = luaL_len(state, 1);
            if(length > static_cast<lua_Integer>(MaxScriptTableRange))
            {
                return luaL_error(state, "%s: the table's length %I is beyond the limit of %I elements", name, length, static_cast<lua_Integer>(MaxScriptTableRange));
            }
            return length;
        }

        void checkRange(lua_State* state, const char* name, lua_Integer first, lua_Integer last)
        {
            if(last >= first && static_cast<lua_Unsigned>(last) - static_cast<lua_Unsigned>(first) >= MaxScriptTableRange)
            {
                luaL_error(state, "%s: the range %I to %I is beyond the limit of %I elements", name, first, last, static_cast<lua_Integer>(MaxScriptTableRange));
            }
            if(last >= first)
            {
                chargeAndCheck(state, static_cast<lua_Unsigned>(last) - static_cast<lua_Unsigned>(first));
            }
        }

        int boundedInsert(lua_State* state)
        {
            const lua_Integer length = boundedLength(state, "table.insert", true);
            if(lua_gettop(state) >= 3)
            {
                // the elements from the position to the end move up
                chargeAndCheck(state, static_cast<uint64_t>(std::max<lua_Integer>(length, 0)));
            }
            return callOriginal(state);
        }

        int boundedRemove(lua_State* state)
        {
            const lua_Integer length = boundedLength(state, "table.remove", true);
            if(lua_gettop(state) >= 2)
            {
                chargeAndCheck(state, static_cast<uint64_t>(std::max<lua_Integer>(length, 0)));
            }
            return callOriginal(state);
        }

        int boundedSort(lua_State* state)
        {
            const lua_Integer length = boundedLength(state, "table.sort", true);
            // n log2 n comparisons
            uint64_t levels = 1;
            while(levels < 62 && (static_cast<lua_Integer>(1) << levels) < length)
            {
                levels++;
            }
            chargeAndCheck(state, static_cast<uint64_t>(std::max<lua_Integer>(length, 0)) * levels);
            //Lua's own sort is a quicksort that takes its pivots from clock() and time() once a partition is
            //uneven: the comparisons, the order of equal elements and the instructions counted differ from process
            //to process (rule 23), and with fixed pivots a prepared input makes it quadratic in C, where no
            //instruction is counted. A heap sort does at most about 2 n log2 n comparisons, the same on every
            //run. Like Lua's, it is not stable, reads and writes through the table's metamethods, and a comparator
            //that raises ends it.
            //(the lambdas below hold a pointer and a flag: nothing with a destructor is alive where Lua raises)
            const bool comparator = !lua_isnoneornil(state, 2);
            if(comparator)
            {
                luaL_checktype(state, 2, LUA_TFUNCTION);
            }
            luaL_checkstack(state, 8, "table.sort");
            const auto less = [state, comparator](lua_Integer i, lua_Integer j)
            {
                lua_geti(state, 1, i);
                lua_geti(state, 1, j);
                bool result = false;
                if(comparator)
                {
                    lua_pushvalue(state, 2);
                    lua_rotate(state, -3, 1);
                    lua_call(state, 2, 1);
                    result = lua_toboolean(state, -1) != 0;
                    lua_pop(state, 1);
                }
                else
                {
                    result = lua_compare(state, -2, -1, LUA_OPLT) != 0;
                    lua_pop(state, 2);
                }
                return result;
            };
            const auto swap = [state](lua_Integer i, lua_Integer j)
            {
                lua_geti(state, 1, i);
                lua_geti(state, 1, j);
                lua_seti(state, 1, i);
                lua_seti(state, 1, j);
            };
            const auto siftDown = [&less, &swap](lua_Integer root, lua_Integer end)
            {
                while(2 * root <= end)
                {
                    lua_Integer child = 2 * root;
                    if(child + 1 <= end && less(child, child + 1))
                    {
                        child++;
                    }
                    if(!less(root, child))
                    {
                        return;
                    }
                    swap(root, child);
                    root = child;
                }
            };
            for(lua_Integer start = length / 2; start >= 1; start--)
            {
                siftDown(start, length);
            }
            for(lua_Integer end = length; end >= 2; end--)
            {
                swap(1, end);
                siftDown(1, end - 1);
            }
            return 0;
        }

        int boundedConcat(lua_State* state)
        {
            const lua_Integer length = boundedLength(state, "table.concat", false);
            chargeAndCheck(state, static_cast<uint64_t>(std::max<lua_Integer>(length, 0)));
            return callOriginal(state);
        }

        int boundedUnpack(lua_State* state)
        {
            const lua_Integer first = luaL_optinteger(state, 2, 1);
            const lua_Integer last = lua_isnoneornil(state, 3) ? boundedLength(state, "table.unpack", false) : luaL_checkinteger(state, 3);
            checkRange(state, "table.unpack", first, last);
            return callOriginal(state);
        }

        int boundedMove(lua_State* state)
        {
            const lua_Integer first = luaL_checkinteger(state, 2);
            const lua_Integer last = luaL_checkinteger(state, 3);
            checkRange(state, "table.move", first, last);
            return callOriginal(state);
        }

        // string.upper, lower, reverse and byte: work in C in proportion to the length of their first
        // argument (a string), which no instruction counts. Charged by that length before the call.
        int chargedByLength(lua_State* state)
        {
            size_t size = 0;
            if(lua_type(state, 1) == LUA_TSTRING)
            {
                lua_tolstring(state, 1, &size);
            }
            chargeAndCheck(state, static_cast<uint64_t>(size) / BytesPerChargedInstruction);
            return callOriginal(state);
        }

        // The repetition items of a pattern: `*`, `+`, `-`, `?` after a character class. Counted with a small
        // scanner of Lua's pattern syntax (escapes with %, sets in brackets, %b with its two characters); where
        // the scanner is unsure it counts, so the result is never too small.
        uint32_t countRepetitions(const char* pattern, uint64_t size)
        {
            uint32_t count = 0;
            uint64_t i = 0;
            while(i < size)
            {
                if(pattern[i] == '%')
                {
                    //a back-reference (%1 to %9) compares up to the whole subject at each try: counted like a
                    //repetition item
                    if(i + 1 < size && pattern[i + 1] >= '1' && pattern[i + 1] <= '9')
                    {
                        count++;
                    }
                    i += (i + 1 < size && pattern[i + 1] == 'b') ? 4 : 2;
                }
                else if(pattern[i] == '[')
                {
                    i++;
                    if(i < size && pattern[i] == '^')
                    {
                        i++;
                    }
                    // the first character of a set is taken as it is, a ']' too
                    bool first = true;
                    while(i < size && (first || pattern[i] != ']'))
                    {
                        i += pattern[i] == '%' ? 2 : 1;
                        first = false;
                    }
                    i++;
                }
                else
                {
                    i++;
                }
                if(i < size && (pattern[i] == '*' || pattern[i] == '+' || pattern[i] == '-' || pattern[i] == '?'))
                {
                    count++;
                    i++;
                }
            }
            return count;
        }

        // string.find, match, gmatch, gsub (upvalue 2: 0, 1, 2, 3): Lua's matcher backtracks, and a pattern with
        // several repetitions can take time that grows with a power of the subject's length while no instruction
        // is counted. The worst case is bounded before the call: with q repetition items and a subject of n
        // bytes, each start position (n + 1 of them, one if the pattern is anchored) tries at most (n + 1)^q
        // combinations of repetition lengths.
        int boundedPattern(lua_State* state)
        {
            static const char* const names[] = {"string.find", "string.match", "string.gmatch", "string.gsub"};
            const lua_Integer kind = lua_tointegerx(state, lua_upvalueindex(2), nullptr);
            size_t subjectSize = 0;
            size_t patternSize = 0;
            luaL_checklstring(state, 1, &subjectSize);
            const char* pattern = luaL_checklstring(state, 2, &patternSize);
            if(kind == 0 && lua_toboolean(state, 4) != 0)
            {
                // a plain search compares the text at each of the n - m + 1 positions: up to (n - m + 1) m bytes
                const uint64_t positions = subjectSize >= patternSize ? subjectSize - patternSize + 1 : 0;
                chargeAndCheck(state, (positions * std::max<uint64_t>(patternSize, 1) + subjectSize) / BytesPerChargedInstruction);
                return callOriginal(state);
            }
            if(patternSize > MaxScriptPatternBytes)
            {
                return luaL_error(state, "%s: the pattern is longer than %I bytes", names[kind], static_cast<lua_Integer>(MaxScriptPatternBytes));
            }
            // gmatch has no anchor
            const bool anchored = kind != 2 && patternSize > 0 && pattern[0] == '^';
            const uint32_t repetitions = countRepetitions(pattern, patternSize);
            const double work = std::pow(static_cast<double>(subjectSize) + 1.0, static_cast<double>(repetitions + (anchored ? 0u : 1u)));
            if(work > MaxScriptPatternWork)
            {
                return luaL_error(state, "%s: this pattern (%I repetition items) on a subject of %I bytes could take more than %I steps of the matcher (the limit of one call); use a shorter subject, an anchored pattern or fewer of *, +, -, ?", names[kind], static_cast<lua_Integer>(repetitions), static_cast<lua_Integer>(subjectSize), static_cast<lua_Integer>(MaxScriptPatternWork));
            }
            chargeAndCheck(state, subjectSize / BytesPerChargedInstruction);
            return callOriginal(state);
        }

        // load: text only. The mode is always "t", whatever the script passes: a binary chunk is refused by Lua
        // ("attempt to load a binary chunk"), from a string and from a reader function alike.
        int loadText(lua_State* state)
        {
            luaL_checkany(state, 1);
            // the compiler reads the whole text in C: charged by its length
            if(lua_type(state, 1) == LUA_TSTRING)
            {
                size_t size = 0;
                lua_tolstring(state, 1, &size);
                chargeAndCheck(state, static_cast<uint64_t>(size) / BytesPerChargedInstruction);
            }
            // chunk, chunkname, mode, and env only if it was given (load tells "no env" from "env = nil")
            lua_settop(state, lua_gettop(state) >= 4 ? 4 : 3);
            lua_pushliteral(state, "t");
            lua_replace(state, 3);
            return callOriginal(state);
        }

        // collectgarbage: the collector cannot be stopped or tuned. A collection walks the whole state in C, so it
        // is charged.
        int restrictedCollect(lua_State* state)
        {
            const char* option = luaL_optstring(state, 1, "collect");
            if(std::strcmp(option, "count") != 0 && std::strcmp(option, "collect") != 0 && std::strcmp(option, "step") != 0)
            {
                return luaL_error(state, "collectgarbage: option '%s' is not available (count, collect and step are)", option);
            }
            if(std::strcmp(option, "count") != 0)
            {
                chargeAndCheck(state, getScriptHost(state).MemoryUsed / BytesPerChargedInstruction);
            }
            return callOriginal(state);
        }

        // setmetatable: no finalizers. Lua runs a __gc metamethod with hooks switched off, so its instructions
        // would not be counted and a loop in one could not be stopped. Lua marks an object for finalization only
        // if __gc is in the metatable when setmetatable is called, so refusing it here is enough.
        int guardedSetMetatable(lua_State* state)
        {
            // checked here as well, so that the message names the function (the wrapped one has no name)
            luaL_checktype(state, 1, LUA_TTABLE);
            if(lua_type(state, 2) == LUA_TTABLE)
            {
                lua_pushliteral(state, "__gc");
                lua_rawget(state, 2);
                if(!lua_isnil(state, -1))
                {
                    return luaL_error(state, "setmetatable: a metatable with __gc is not accepted (finalizers cannot run under the instruction budget)");
                }
                lua_pop(state, 1);
            }
            return callOriginal(state);
        }

        // math.randomseed: without an argument Lua seeds from the time and an address.
        int seedRequired(lua_State* state)
        {
            if(lua_isnoneornil(state, 1))
            {
                return luaL_error(state, "math.randomseed: a seed is required (the random numbers of a script must be repeatable)");
            }
            return callOriginal(state);
        }

        // HOOKS AND ERRORS. The count hook ends a call by raising an error from inside the hook, and Lua runs a
        // hook with further hooks switched off for that thread. Where the error is caught by a protected call of
        // the same thread, Lua switches them on again before anything else runs. Two things of stock Lua would
        // run script code before that, uncounted and so without end, and are replaced below:
        //   - the message handler of xpcall runs at the point of the error, inside the hook's frame;
        //   - a coroutine killed by the error keeps hooks off for good, and the to-be-closed variables it left
        //     are closed (their __close metamethods run in it) by coroutine.close and by a function of
        //     coroutine.wrap as soon as it sees the error.
        // The main thread never ends that way: the host's lua_pcall restores its hooks.

        // xpcall: the handler is called after the error was caught, as an ordinary function, not at the point of
        // the error. Without the debug library a handler can see nothing of the failed stack anyway.
        // The stack is [handler, results ...] after a success and [handler, message] after an error.
        int finishXpcall(lua_State* state, int status, lua_KContext)
        {
            if(status == LUA_OK || status == LUA_YIELD)
            {
                lua_pushboolean(state, 1);
                lua_replace(state, 1);
                return lua_gettop(state);
            }
            lua_call(state, 1, 1);
            lua_pushboolean(state, 0);
            lua_insert(state, 1);
            return 2;
        }

        int handledXpcall(lua_State* state)
        {
            const int32_t count = lua_gettop(state);
            luaL_checktype(state, 2, LUA_TFUNCTION);
            // [f, handler, arguments ...] -> [handler, f, arguments ...]
            lua_pushvalue(state, 1);
            lua_copy(state, 2, 1);
            lua_replace(state, 2);
            const int32_t status = lua_pcallk(state, count - 2, LUA_MULTRET, 0, 0, finishXpcall);
            return finishXpcall(state, status, 0);
        }

        // coroutine.create: a new coroutine starts with a full hook interval of its own, so each one is charged
        // an interval; otherwise instructions spread over many short coroutines would not be counted.
        int chargedCreate(lua_State* state)
        {
            chargeAndCheck(state, ScriptHookInterval);
            return callOriginal(state);
        }

        // coroutine.resume: no coroutine is entered once the budget is spent, and a resumer does not go on when
        // the budget was spent inside.
        int guardedResume(lua_State* state)
        {
            chargeAndCheck(state, 0);
            const int32_t results = callOriginal(state);
            chargeAndCheck(state, 0);
            return results;
        }

        // The function coroutine.wrap returns (upvalue 1: the coroutine). As Lua's, but a coroutine that ended
        // with an error is left as it is: its to-be-closed variables are not closed.
        int wrappedResume(lua_State* state)
        {
            lua_State* coroutine = lua_tothread(state, lua_upvalueindex(1));
            chargeAndCheck(state, 0);
            const int32_t arguments = lua_gettop(state);
            if(lua_checkstack(coroutine, arguments) == 0)
            {
                return luaL_error(state, "too many arguments to resume");
            }
            lua_xmove(state, coroutine, arguments);
            int32_t results = 0;
            const int32_t status = lua_resume(coroutine, state, arguments, &results);
            if(status == LUA_OK || status == LUA_YIELD)
            {
                if(lua_checkstack(state, results + 1) == 0)
                {
                    lua_pop(coroutine, results);
                    return luaL_error(state, "too many results to resume");
                }
                lua_xmove(coroutine, state, results);
                return results;
            }
            lua_xmove(coroutine, state, 1);
            chargeAndCheck(state, 0);
            if(lua_type(state, -1) == LUA_TSTRING)
            {
                // the position of the caller in front, as Lua's wrap writes it
                luaL_where(state, 1);
                lua_insert(state, -2);
                lua_concat(state, 2);
            }
            return lua_error(state);
        }

        // coroutine.wrap (upvalue 1: the original coroutine.create).
        int chargedWrap(lua_State* state)
        {
            chargeAndCheck(state, ScriptHookInterval);
            luaL_checktype(state, 1, LUA_TFUNCTION);
            lua_settop(state, 1);
            lua_pushvalue(state, lua_upvalueindex(1));
            lua_insert(state, 1);
            lua_call(state, 1, 1);
            lua_pushcclosure(state, wrappedResume, 1);
            return 1;
        }

        // coroutine.close: not for a coroutine that ended with an error (see above); such a coroutine is dead
        // already, and what it left to be closed stays unclosed.
        int guardedClose(lua_State* state)
        {
            lua_State* coroutine = lua_tothread(state, 1);
            luaL_argexpected(state, coroutine != nullptr, 1, "coroutine");
            const int32_t status = lua_status(coroutine);
            if(status != LUA_OK && status != LUA_YIELD)
            {
                lua_pushboolean(state, 0);
                lua_pushliteral(state, "the coroutine ended with an error; the variables it left to be closed are not closed");
                return 2;
            }
            return callOriginal(state);
        }

        // Replaces the field `name` of the table at `table` by `wrapper` with the original as upvalue 1.
        void wrapField(lua_State* state, int32_t table, const char* name, lua_CFunction wrapper)
        {
            lua_getfield(state, table, name);
            lua_pushcclosure(state, wrapper, 1);
            lua_setfield(state, table, name);
        }

        void removeField(lua_State* state, int32_t table, const char* name)
        {
            lua_pushnil(state);
            lua_setfield(state, table, name);
        }

        // Builds the sandbox. Runs protected; argument 1 is the host.
        int setupState(lua_State* state)
        {
            ScriptHostImpl& host = *static_cast<ScriptHostImpl*>(lua_touserdata(state, 1));
            lua_settop(state, 0);

            // The libraries a script gets. io, os, package and debug are not in the program at all.
            luaL_requiref(state, LUA_GNAME, luaopen_base, 1);
            const int32_t globals = lua_gettop(state);
            luaL_requiref(state, LUA_STRLIBNAME, luaopen_string, 1);
            const int32_t string = lua_gettop(state);
            luaL_requiref(state, LUA_TABLIBNAME, luaopen_table, 1);
            const int32_t table = lua_gettop(state);
            luaL_requiref(state, LUA_MATHLIBNAME, luaopen_math, 1);
            const int32_t math = lua_gettop(state);
            luaL_requiref(state, LUA_UTF8LIBNAME, luaopen_utf8, 1);
            luaL_requiref(state, LUA_COLIBNAME, luaopen_coroutine, 1);
            const int32_t coroutine = lua_gettop(state);

            removeField(state, globals, "dofile");
            removeField(state, globals, "loadfile");
            wrapField(state, globals, "load", loadText);
            wrapField(state, globals, "collectgarbage", restrictedCollect);
            wrapField(state, globals, "setmetatable", guardedSetMetatable);

            removeField(state, string, "dump");
            wrapField(state, string, "rep", boundedRep);
            for(const char* name : {"upper", "lower", "reverse", "byte"})
            {
                wrapField(state, string, name, chargedByLength);
            }
            static const char* const patternFunctions[] = {"find", "match", "gmatch", "gsub"};
            for(int32_t kind = 0; kind < 4; kind++)
            {
                lua_getfield(state, string, patternFunctions[kind]);
                lua_pushinteger(state, kind);
                lua_pushcclosure(state, boundedPattern, 2);
                lua_setfield(state, string, patternFunctions[kind]);
            }
            // the metatable of strings cannot be read or replaced; the functions stay reachable as s:rep(...)
            lua_pushliteral(state, "");
            lua_getmetatable(state, -1);
            lua_pushboolean(state, 0);
            lua_setfield(state, -2, "__metatable");
            lua_pop(state, 2);

            wrapField(state, table, "insert", boundedInsert);
            wrapField(state, table, "remove", boundedRemove);
            wrapField(state, table, "sort", boundedSort);
            wrapField(state, table, "concat", boundedConcat);
            wrapField(state, table, "unpack", boundedUnpack);
            wrapField(state, table, "move", boundedMove);

            // the host's seed in place of Lua's (time and addresses)
            lua_getfield(state, math, "randomseed");
            lua_pushinteger(state, static_cast<lua_Integer>(host.Options.Seed));
            lua_call(state, 1, 0);
            wrapField(state, math, "randomseed", seedRequired);

            // wrap is built on the original create, which is then wrapped itself
            lua_getfield(state, coroutine, "create");
            lua_pushcclosure(state, chargedWrap, 1);
            lua_setfield(state, coroutine, "wrap");
            wrapField(state, coroutine, "create", chargedCreate);
            wrapField(state, coroutine, "resume", guardedResume);
            wrapField(state, coroutine, "close", guardedClose);
            wrapField(state, globals, "xpcall", handledXpcall);

            lua_newtable(state);
            lua_rawsetp(state, LUA_REGISTRYINDEX, &ScriptModuleCacheKey);
            lua_newtable(state);
            lua_rawsetp(state, LUA_REGISTRYINDEX, &ScriptReferenceTableKey);

            lua_settop(state, 0);
            installScriptApi(state, host);
            return 0;
        }

        // Must be unreachable: every call into Lua that can raise is protected.
        int panic(lua_State* state)
        {
            const char* message = lua_type(state, -1) == LUA_TSTRING ? lua_tolstring(state, -1, nullptr) : "(no message)";
            Log::Write(LogLevel::ERROR, "script", std::string("unprotected Lua error (a fault of the script module): ") + message);
            std::abort();
        }
    }

    void chargeScriptInstructions(ScriptHostImpl& host, uint64_t instructions)
    {
        host.CallInstructions += instructions;
    }

    bool openScriptState(ScriptHostImpl& host, std::string& error)
    {
        host.MemoryLimit = host.Options.Limits.MemoryBytes;
        lua_State* state = lua_newstate(allocate, &host);
        if(state == nullptr)
        {
            error = "the Lua state could not be created";
            return false;
        }
        *static_cast<ScriptHostImpl**>(lua_getextraspace(state)) = &host;
        lua_atpanic(state, panic);
        host.State = state;
        // lua_pushcfunction and lua_pushlightuserdata allocate nothing; a new state has room for them
        lua_pushcfunction(state, setupState);
        lua_pushlightuserdata(state, &host);
        const int32_t status = lua_pcall(state, 1, 0, 0);
        if(status != LUA_OK)
        {
            error = lua_type(state, -1) == LUA_TSTRING ? lua_tolstring(state, -1, nullptr) : "the sandbox could not be set up";
            closeScriptState(host);
            return false;
        }
        lua_settop(state, 0);
        lua_sethook(state, countHook, LUA_MASKCOUNT, static_cast<int32_t>(ScriptHookInterval));
        return true;
    }

    void closeScriptState(ScriptHostImpl& host)
    {
        if(host.State != nullptr)
        {
            lua_State* state = host.State;
            // the allocator looks at no stack while the state is taken down
            host.State = nullptr;
            lua_close(state);
        }
    }

    bool splitScriptPosition(std::string_view message, std::string& file, uint32_t& line, std::string& text)
    {
        for(uint64_t colon = message.find(':'); colon != std::string_view::npos; colon = message.find(':', colon + 1))
        {
            uint64_t end = colon + 1;
            uint64_t number = 0;
            // nine digits at most: no line number is longer, and the value fits
            while(end < message.size() && end - colon <= 9 && message[end] >= '0' && message[end] <= '9')
            {
                number = number * 10 + static_cast<uint64_t>(message[end] - '0');
                end++;
            }
            if(end > colon + 1 && colon > 0 && end + 1 < message.size() && message[end] == ':' && message[end + 1] == ' ')
            {
                file = std::string(message.substr(0, colon));
                line = static_cast<uint32_t>(number);
                text = std::string(message.substr(end + 2));
                return true;
            }
        }
        return false;
    }

    bool callScriptProtected(ScriptHostImpl& host, lua_CFunction function, void* data, ScriptError& error)
    {
        lua_State* state = host.State;
        if(host.InCall)
        {
            error.Kind = ScriptErrorKind::RUNTIME;
            error.Message = "a call into this script state is already running";
            return false;
        }
        host.CallInstructions = 0;
        host.BudgetExhausted = false;
        host.TimeExhausted = false;
        host.BudgetFile[0] = 0;
        host.BudgetLine = 0;
        host.MemoryRefused = false;
        host.MemoryFile[0] = 0;
        host.MemoryLine = 0;
        host.RefusedBlock = nullptr;
        host.LogLines = 0;
        host.ArgumentError.clear();
        host.HasDeadline = host.Options.Context == ScriptContext::EDITOR && host.Options.Limits.WallSeconds > 0.0;
        if(host.HasDeadline)
        {
            host.Deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(host.Options.Limits.WallSeconds));
        }
        // also restarts the count of the main thread: a call's budget does not depend on the calls before it
        lua_sethook(state, countHook, LUA_MASKCOUNT, static_cast<int32_t>(ScriptHookInterval));

        const int32_t base = lua_gettop(state);
        int32_t status = LUA_ERRMEM;
        // lua_checkstack returns 0 instead of raising; the two pushes allocate nothing
        if(lua_checkstack(state, 4) != 0)
        {
            lua_pushcfunction(state, function);
            lua_pushlightuserdata(state, data);
            host.InCall = true;
            status = lua_pcall(state, 1, 0, 0);
            host.InCall = false;
        }
        // back from every-instruction mode
        lua_sethook(state, countHook, LUA_MASKCOUNT, static_cast<int32_t>(ScriptHookInterval));

        std::string message;
        if(status != LUA_OK && lua_gettop(state) > base)
        {
            if(lua_type(state, -1) == LUA_TSTRING)
            {
                size_t size = 0;
                const char* text = lua_tolstring(state, -1, &size);
                message.assign(text, size);
            }
            else
            {
                message = std::format("(the error value is a {} value)", lua_typename(state, lua_type(state, -1)));
            }
        }
        lua_settop(state, base);

        host.Stats.Calls++;
        host.Stats.Instructions = host.CallInstructions;
        host.Stats.TotalInstructions += host.CallInstructions;
        if(status == LUA_OK && !host.BudgetExhausted)
        {
            host.Stats.MemoryBytes = host.MemoryUsed;
            host.Stats.MemoryPeak = host.MemoryPeak;
            return true;
        }

        error.File.clear();
        error.Line = 0;
        if(host.BudgetExhausted)
        {
            // also when the script's own pcall swallowed the error and the chunk ended: the call is not a success
            error.Kind = ScriptErrorKind::BUDGET;
            error.File = host.BudgetFile;
            error.Line = static_cast<uint32_t>(std::max(host.BudgetLine, 0));
            error.Message = host.TimeExhausted ? std::format("time limit of {} seconds exceeded", host.Options.Limits.WallSeconds) : std::format("instruction budget of {} exceeded", host.Options.Limits.CallInstructions);
        }
        else if(status == LUA_ERRMEM || (host.MemoryRefused && message.ends_with("not enough memory")))
        {
            error.Kind = ScriptErrorKind::MEMORY;
            error.File = host.MemoryFile;
            error.Line = static_cast<uint32_t>(std::max(host.MemoryLine, 0));
            error.Message = std::format("memory limit of {} bytes exceeded", host.MemoryLimit);
            // What the failed call built is garbage now. A collection cannot raise: it runs no script code (there
            // are no finalizers) and only frees.
            lua_gc(state, LUA_GCCOLLECT, 0);
        }
        else
        {
            error.Kind = !host.ArgumentError.empty() && message.ends_with(host.ArgumentError) ? ScriptErrorKind::ARGUMENT : ScriptErrorKind::RUNTIME;
            if(!splitScriptPosition(message, error.File, error.Line, error.Message))
            {
                error.Message = message;
            }
            //error("") and error(utf8.char()) raise an empty text (after the position Lua puts in front): the
            //failure still says what it was
            if(error.Message.empty())
            {
                error.Message = "(the error value is an empty string)";
            }
        }
        host.Stats.MemoryBytes = host.MemoryUsed;
        host.Stats.MemoryPeak = host.MemoryPeak;
        return false;
    }

    bool resolveScriptFile(const ScriptHostImpl& host, const std::filesystem::path& relativePath, std::string& sourceName, std::string& relativeName, std::string& error)
    {
        const std::string shown = relativePath.generic_string();
        if(host.Files == nullptr)
        {
            error = std::format("'{}' cannot be read: the script state has no project directory", shown);
            return false;
        }
        if(shown.empty())
        {
            error = "the name of the script file is empty";
            return false;
        }
        const FileStat stat = host.Files->Stat(shown);
        switch(stat.Status)
        {
        case FileStatus::OK:
            break;
        case FileStatus::UNREADABLE:
            error = std::format("'{}' cannot be resolved: {}", shown, stat.Detail);
            return false;
        case FileStatus::OUTSIDE:
            error = std::format("'{}' is outside the project directory", shown);
            return false;
        case FileStatus::NOT_A_FILE:
            error = std::format("'{}' is not a file", shown);
            return false;
        case FileStatus::MISSING:
            //a pack holds the scripts that were found when it was made: a file that is asked for only at run time
            //(a require whose name is computed) is not among them unless the export was told to include it
            error = host.Files->IsPack() ? std::format("the script file '{}' is not in the pack", shown) : std::format("the script file '{}' does not exist", shown);
            return false;
        }
        if(stat.Size > MaxScriptFileBytes)
        {
            error = std::format("the script file '{}' is larger than {} bytes", shown, MaxScriptFileBytes);
            return false;
        }
        sourceName = shown;
        relativeName = stat.Name;
        return true;
    }

    bool readScriptText(const ScriptHostImpl& host, const std::string& sourceName, const std::string& relativeName, std::string& text, std::string& error)
    {
        std::string reason;
        const std::optional<std::vector<uint8_t>> data = host.Files->Read(sourceName, MaxScriptFileBytes, reason);
        if(!data.has_value())
        {
            error = host.Files->IsPack() ? std::format("the script file '{}' cannot be read: {}", relativeName, reason) : std::format("the script file '{}' cannot be read", relativeName);
            return false;
        }
        text.assign(reinterpret_cast<const char*>(data->data()), data->size());  // bytes as characters
        return true;
    }

    bool resolveScriptModule(const ScriptHostImpl& host, std::string_view name, std::string& sourceName, std::string& relativeName, std::string& error)
    {
        bool valid = !name.empty() && name.size() <= 256 && name.front() != '/' && name.front() != '.' && name.back() != '.' && name.back() != '/' && name.find("..") == std::string_view::npos;
        for(char c : name)
        {
            valid = valid && ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' || c == '.' || c == '/' || c == '-');
        }
        if(!valid)
        {
            error = "the module name is not valid (letters, digits, '_', '-', and '.' or '/' between the parts of a path inside the project directory)";
            return false;
        }
        std::string file(name);
        std::replace(file.begin(), file.end(), '.', '/');
        file += ".lua";
        return resolveScriptFile(host, std::filesystem::path(file), sourceName, relativeName, error);
    }
}
