#include <cstdio>

#include "mse/core/log.h"

#include "binding.h"
#include "luastate.h"

// The log group of the script API: lines of category "script" in the program's log.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        // Longest line a script writes (bytes); a longer one is cut. Keeps a log sink that stores lines bounded.
        constexpr uint64_t MaxLogLineBytes = 4096;

        // Writes one line with the position of the calling script in front, within the bound of lines per call.
        void writeLine(ScriptCall& call, LogLevel level, std::string_view text)
        {
            ScriptHostImpl& host = call.GetHost();
            if(host.LogLines > MaxScriptLogLinesPerCall)
            {
                return;
            }
            host.LogLines++;
            if(host.LogLines > MaxScriptLogLinesPerCall)
            {
                Log::Write(LogLevel::WARN, "script", "further output of this call dropped");
                return;
            }
            std::string line;
            if(!call.GetCallerFile().empty())
            {
                line = std::format("{}:{}: ", call.GetCallerFile(), call.GetCallerLine());
            }
            line += text.substr(0, MaxLogLineBytes);
            if(text.size() > MaxLogLineBytes)
            {
                line += " ...";
            }
            Log::Write(level, "script", line);
        }

        bool runLogInfo(ScriptCall& call)
        {
            writeLine(call, LogLevel::INFO, call.GetString(0));
            return true;
        }

        bool runLogWarn(ScriptCall& call)
        {
            writeLine(call, LogLevel::WARN, call.GetString(0));
            return true;
        }

        bool runLogError(ScriptCall& call)
        {
            writeLine(call, LogLevel::ERROR, call.GetString(0));
            return true;
        }

        // A float as Lua's tostring writes it: "%.14g", with ".0" if that looks like an integer.
        std::string formatLuaFloat(double value)
        {
            char buffer[64];
            std::snprintf(buffer, sizeof(buffer), "%.14g", value);
            std::string text = buffer;
            if(text.find_first_not_of("-0123456789") == std::string::npos)
            {
                text += ".0";
            }
            return text;
        }

        bool runPrint(ScriptCall& call)
        {
            std::string line;
            for(uint32_t i = 0; i < call.GetArgumentCount() && line.size() <= MaxLogLineBytes; i++)
            {
                if(i > 0)
                {
                    line += '\t';
                }
                switch(call.GetType(i))
                {
                case T::NIL:
                    line += "nil";
                    break;
                case T::BOOLEAN:
                    line += call.GetBoolean(i) ? "true" : "false";
                    break;
                case T::INTEGER:
                    line += std::to_string(call.GetInteger(i));
                    break;
                case T::NUMBER:
                    line += formatLuaFloat(call.GetNumber(i));
                    break;
                case T::STRING:
                    line += call.GetString(i).substr(0, MaxLogLineBytes + 1);
                    break;
                case T::VEC3:
                    line += formatScriptVec3(call.GetVec3(i));
                    break;
                case T::QUAT:
                    line += formatScriptQuat(call.GetQuat(i));
                    break;
                case T::ENTITY:
                    line += formatScriptEntity(call.GetEntity(i));
                    break;
                case T::TABLE:
                case T::FUNCTION:
                case T::ANY:
                    // the name of the type; no metamethod is called
                    line += call.GetArguments()[i].Text;
                    break;
                }
            }
            writeLine(call, LogLevel::INFO, line);
            return true;
        }
    }

    void registerScriptLogApi(std::vector<ScriptApiFunction>& api)
    {
        api.push_back({.Name = "log.info",
                       .Doc = "Writes a line to the log (category `script`, level info) with file and line of the caller in front. A line longer than 4096 bytes is cut; one call from the host into a script writes at most 1000 lines, further ones are dropped.",
                       .Params = {{"message", T::STRING, "the text"}},
                       .Returns = {},
                       .Example = "log.info(\"the controller started\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runLogInfo,
                       .WantsCaller = true});
        api.push_back({.Name = "log.warn",
                       .Doc = "As `log.info`, at level warn.",
                       .Params = {{"message", T::STRING, "the text"}},
                       .Returns = {},
                       .Example = "log.warn(\"the target is out of reach\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runLogWarn,
                       .WantsCaller = true});
        api.push_back({.Name = "log.error",
                       .Doc = "As `log.info`, at level error. It only writes the line: to stop the script, call `error(message)`.",
                       .Params = {{"message", T::STRING, "the text"}},
                       .Returns = {},
                       .Example = "log.error(\"no body to control\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runLogError,
                       .WantsCaller = true});
        api.push_back({.Name = "print",
                       .Doc = "Writes its values, separated by tabs, as one line to the log (category `script`, level info) with file and line of the caller in front. Numbers, booleans, nil and strings are written as `tostring` writes them, a Vec3, a Quat and an entity in their own form, and every other value as the name of its type (`table`, `function`): no metamethod is called.",
                       .Params = {{"values", T::ANY, "any values", true}},
                       .Returns = {},
                       .Example = "print(\"position\", vec3(1, 2, 3), 0.5, true, nil)",
                       .Contexts = ScriptEverywhere,
                       .Variadic = true,
                       .Run = runPrint,
                       .WantsCaller = true});
    }
}
