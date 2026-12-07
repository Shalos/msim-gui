#include "binding.h"

// The editor group of the script API: what a script of the EDITOR context (script.run, --script) does to the
// editor. It does not exist in a run's state.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        bool runEditorExec(ScriptCall& call)
        {
            ScriptEditorBridge* editor = call.GetEnvironment().Editor;
            const std::string_view name = call.GetString(0);
            if(editor == nullptr)
            {
                return call.Fail("editor.exec {}: this script state is not connected to an editor", name);
            }
            static const Json noParams = Json::object();
            const Json& params = call.IsNil(1) ? noParams : call.GetTable(1);
            if(!params.is_object())
            {
                return call.Fail("editor.exec {}: the parameters must be a table with names (an object), not an array", name);
            }
            std::string reason;
            Json& result = call.ReturnJson();
            if(!editor->Exec(name, params, result, reason))
            {
                return call.Fail("editor.exec {}: {}", name, reason);
            }
            return true;
        }

        bool runEditorArgs(ScriptCall& call)
        {
            std::vector<std::string>& values = call.ReturnStringArray();
            if(const ScriptEditorBridge* editor = call.GetEnvironment().Editor)
            {
                const std::span<const std::string> arguments = editor->GetArgs();
                values.assign(arguments.begin(), arguments.end());
            }
            return true;
        }
    }

    void registerScriptEditorApi(std::vector<ScriptApiFunction>& api)
    {
        api.push_back({.Name = "editor.exec",
                       .Doc = "Executes a command of the editor (docs/commands.md) and returns its result as a table. This is the only way a script changes the document; every call is one step of undo. A command that fails raises an error with the command's message. A JSON null in a result is nil: a member with that value is absent from the table.",
                       .Params = {{"name", T::STRING, "the command's name"}, {"params", T::TABLE, "the command's parameters: a table with names; a Vec3 is an array of three numbers, a Quat of four (w, x, y, z), an entity its identifier", true}},
                       .Returns = {{"result", T::TABLE, "the command's result"}},
                       .Example = "local created = editor.exec(\"entity.create\", {name = \"probe\"})\nprint(created.id)",
                       .Contexts = ScriptInEditor,
                       .Run = runEditorExec});
        api.push_back({.Name = "editor.args",
                       .Doc = "The arguments the script was started with (`msim-editor --script FILE -- a b`, or the `args` of `script.run`).",
                       .Params = {},
                       .Returns = {{"args", T::TABLE, "an array of strings"}},
                       .Example = "for i, argument in ipairs(editor.args()) do\n    print(i, argument)\nend",
                       .Contexts = ScriptInEditor,
                       .Run = runEditorArgs});
    }
}
