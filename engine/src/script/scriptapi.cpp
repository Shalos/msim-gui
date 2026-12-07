#include "scriptapi.h"

#include <cstring>

#include "mse/core/asserts.h"

#include "binding.h"

namespace mse
{
    namespace
    {
        struct Registry
        {
            std::vector<ScriptApiFunction> Functions;
            std::vector<std::string> Signatures;
        };

        const Registry& getRegistry()
        {
            static const Registry registry = []()
            {
                Registry result;
                // The files of the API in the order of the documentation. A new file is one more line.
                registerScriptBaseApi(result.Functions);
                registerScriptMathApi(result.Functions);
                registerScriptLogApi(result.Functions);
                registerScriptSceneApi(result.Functions);
                registerScriptSimApi(result.Functions);
                registerScriptResultsApi(result.Functions);
                registerScriptPhysicsApi(result.Functions);
                registerScriptInputApi(result.Functions);
                registerScriptEditorApi(result.Functions);
                for(const ScriptApiFunction& function : result.Functions)
                {
                    MSE_ASSERT(function.Run != nullptr && function.Contexts != 0, "a script API function without an implementation or a context");
                    MSE_ASSERT(function.Params.size() <= MaxScriptArguments, "a script API function with too many parameters");
                    MSE_ASSERT(!function.Variadic || !function.Params.empty(), "a variadic script API function needs a parameter");
                    result.Signatures.push_back(getScriptApiSignature(function));
                }
                return result;
            }();
            return registry;
        }

        constexpr ScriptValueType AllTypes[] = {ScriptValueType::NIL, ScriptValueType::BOOLEAN, ScriptValueType::NUMBER, ScriptValueType::INTEGER, ScriptValueType::STRING, ScriptValueType::TABLE, ScriptValueType::VEC3, ScriptValueType::QUAT, ScriptValueType::ENTITY, ScriptValueType::FUNCTION, ScriptValueType::ANY};

        std::string describeParams(const std::vector<ScriptApiParam>& params, uint32_t first, bool variadic)
        {
            std::string text;
            for(uint32_t i = first; i < params.size(); i++)
            {
                const ScriptApiParam& param = params[i];
                if(i > first)
                {
                    text += ", ";
                }
                if(variadic && i + 1 == params.size())
                {
                    text += "...";
                }
                else
                {
                    text += param.Name;
                    if(param.Optional)
                    {
                        text += '?';
                    }
                }
                text += ": ";
                text += describeScriptValueTypes(param.Types);
            }
            return text;
        }
    }

    std::string_view getScriptContextName(ScriptContext context)
    {
        switch(context)
        {
        case ScriptContext::RUN:
            return "run";
        case ScriptContext::EDITOR:
            return "editor";
        case ScriptContext::RUNTIME:
            return "runtime";
        }
        return "run";
    }

    std::string_view getScriptValueTypeName(ScriptValueType type)
    {
        switch(type)
        {
        case ScriptValueType::NIL:
            return "nil";
        case ScriptValueType::BOOLEAN:
            return "boolean";
        case ScriptValueType::NUMBER:
            return "number";
        case ScriptValueType::INTEGER:
            return "integer";
        case ScriptValueType::STRING:
            return "string";
        case ScriptValueType::TABLE:
            return "table";
        case ScriptValueType::VEC3:
            return "Vec3";
        case ScriptValueType::QUAT:
            return "Quat";
        case ScriptValueType::ENTITY:
            return "Entity";
        case ScriptValueType::FUNCTION:
            return "function";
        case ScriptValueType::ANY:
            return "any";
        }
        return "any";
    }

    std::string describeScriptValueTypes(uint32_t types)
    {
        std::string text;
        for(ScriptValueType type : AllTypes)
        {
            if((types & static_cast<uint32_t>(type)) != 0)
            {
                text += text.empty() ? "" : " or ";
                text += getScriptValueTypeName(type);
            }
        }
        return text;
    }

    std::string describeScriptContexts(uint8_t contexts)
    {
        std::string text;
        for(ScriptContext context : {ScriptContext::RUN, ScriptContext::EDITOR, ScriptContext::RUNTIME})
        {
            if((contexts & getScriptContextBit(context)) != 0)
            {
                text += text.empty() ? "" : ", ";
                text += getScriptContextName(context);
            }
        }
        return text;
    }

    std::span<const ScriptApiFunction> getScriptApi()
    {
        return getRegistry().Functions;
    }

    const std::string& getScriptApiSignatureText(uint32_t index)
    {
        return getRegistry().Signatures[index];
    }

    const ScriptApiFunction* findScriptApiFunction(std::string_view name)
    {
        // some dozens of entries, looked up by checks and commands, never per call of a script
        for(const ScriptApiFunction& function : getRegistry().Functions)
        {
            if(name == function.Name)
            {
                return &function;
            }
        }
        return nullptr;
    }

    std::string getScriptApiSignature(const ScriptApiFunction& function)
    {
        // a method's self is not written
        const bool method = std::strchr(function.Name, ':') != nullptr;
        std::string text = std::string(function.Name) + "(" + describeParams(function.Params, method ? 1 : 0, function.Variadic) + ")";
        if(!function.Returns.empty())
        {
            text += " -> ";
            for(uint32_t i = 0; i < function.Returns.size(); i++)
            {
                text += i > 0 ? ", " : "";
                text += describeScriptValueTypes(function.Returns[i].Types);
            }
        }
        return text;
    }
}
