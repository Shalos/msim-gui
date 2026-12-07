#pragma once

#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/editor/commandregistry.h"
#include "mse/editor/session.h"
#include "mse/script/scripthost.h"

// The editor as a script of the EDITOR context sees it (script.run, --script). Private to the editor library.
namespace mse::editor
{
    // Most arguments of a script and the longest of them (bytes).
    inline constexpr uint32_t MaxScriptArgs = 64;
    inline constexpr uint32_t MaxScriptArgBytes = 4096;

    // editor.exec executes a command of the registry on the session, as any other caller of commands does: each
    // call is checked against the command's schema and is its own step of undo. Refused from a script: script.run
    // (a script does not start another) and app.quit (a script ends by returning). The registry, the session and
    // the arguments must outlive the bridge.
    class ScriptBridge : public ScriptEditorBridge
    {
        public:
        ScriptBridge(const CommandRegistry& registry, EditorSession& session, std::vector<std::string> args);

        bool Exec(std::string_view name, const Json& params, Json& result, std::string& error) override;
        // The document as the scene that is read, the session's run (none while it is idle) and its results.
        void Refresh(ScriptEnvironment& environment) override;
        std::span<const std::string> GetArgs() const override;

        // Commands executed through Exec so far, the failed ones included.
        uint64_t GetExecCount() const;

        private:
        const CommandRegistry& mRegistry;
        EditorSession& mSession;
        std::vector<std::string> mArgs;
        uint64_t mExecCount = 0;
    };
}
