#include <filesystem>
#include <optional>

#include "binding.h"
#include "luastate.h"

// The API functions that stand in for functions of Lua's own libraries. (The other changes to the libraries - what
// is removed, bounded or restricted - are wrappers in luastate.cpp; docs/lua-api.md lists them.)
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        bool runRequire(ScriptCall& call)
        {
            const std::string_view name = call.GetString(0);
            std::string sourceName;
            std::string relativeName;
            std::string reason;
            if(!resolveScriptModule(call.GetHost(), name, sourceName, relativeName, reason))
            {
                return call.Fail("require '{}': {}", name, reason);
            }
            // Read on every call, also for a module that is loaded already: whether it is, only the state knows,
            // and this function does not look into it. A module is required once per file as a rule.
            std::string text;
            if(!readScriptText(call.GetHost(), sourceName, relativeName, text, reason))
            {
                return call.Fail("require '{}': the file '{}' cannot be read", name, relativeName);
            }
            call.ReturnChunk(text, relativeName);
            return true;
        }
    }

    void registerScriptBaseApi(std::vector<ScriptApiFunction>& api)
    {
        api.push_back({.Name = "require",
                       .Doc = "Loads a module: the file `<name with / for .>.lua` of the project directory. The file is run once per state, as text; what it returns is the module (`true` if it returns nothing) and is returned by every later `require` of the same file. Only files inside the project directory can be loaded: a name that leads out of it, through `..`, an absolute path or a link, is refused, as is a file larger than 1 MiB. A module that requires itself, directly or through others, is an error.",
                       .Params = {{"name", T::STRING, "the module's name: letters, digits, `_` and `-`, with `.` or `/` between the parts of its path"}},
                       .Returns = {{"module", T::ANY, "what the file returned"}},
                       .Example = "local helpers = require(\"lib.helpers\")\nprint(helpers.clamp(5, 0, 1))",
                       .Contexts = ScriptEverywhere,
                       .Run = runRequire});
    }
}
