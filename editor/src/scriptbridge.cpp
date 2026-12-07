#include "scriptbridge.h"

namespace mse::editor
{
    ScriptBridge::ScriptBridge(const CommandRegistry& registry, EditorSession& session, std::vector<std::string> args)
        : mRegistry(registry), mSession(session), mArgs(std::move(args))
    {
    }

    bool ScriptBridge::Exec(std::string_view name, const Json& params, Json& result, std::string& error)
    {
        ++mExecCount;
        if(name == "script.run")
        {
            error = "a script cannot start another script (use require for code in other files)";
            return false;
        }
        if(name == "app.quit")
        {
            error = "a script cannot end the program: it ends by returning";
            return false;
        }
        CommandOutcome outcome = mRegistry.Execute(mSession, name, params);
        if(outcome.Status != CommandStatus::OK)
        {
            //the message names the parameter already where one is at fault
            error = std::move(outcome.Error);
            return false;
        }
        result = std::move(outcome.Result);
        return true;
    }

    void ScriptBridge::Refresh(ScriptEnvironment& environment)
    {
        //a command may have replaced the document, started or ended the run, or brought other results
        environment.Context = ScriptContext::EDITOR;
        environment.MutableScene = nullptr;
        environment.ReadScene = &mSession.GetScene();
        environment.Runner = mSession.GetSimRunner().GetState() != SimState::IDLE ? &mSession.GetSimRunner() : nullptr;
        if(environment.Results != mSession.GetResults())
        {
            environment.Results = mSession.GetResults();
        }
        environment.Keys = nullptr;
        environment.Editor = this;
    }

    std::span<const std::string> ScriptBridge::GetArgs() const
    {
        return mArgs;
    }

    uint64_t ScriptBridge::GetExecCount() const
    {
        return mExecCount;
    }
}
