#pragma once

#include <cstdint>
#include <initializer_list>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"
#include "mse/editor/session.h"

// The command registry: the one way in which the document and the editor state change. The user interface, scripts
// and the agent transports all execute commands by name with JSON parameters; nothing else writes to the session.
// A command is registered with its name, documentation, parameter and result schemas, effect and an example, so
// the registry can list itself (command.list, command.describe, docs/commands.md) and tests can cover every command.
namespace mse::editor
{
    // --- schemas: the subset of JSON Schema that commands use ---
    // {"type": ..., "description": ...}; objects with "properties", "required" and "additionalProperties": false;
    // arrays with "items"; strings with "enum"; "type" may be a list of types; no "type" accepts any value.

    struct SchemaProperty
    {
        std::string Name;
        Json Schema;
        bool Required = true;
    };

    Json stringSchema(std::string_view description);
    Json numberSchema(std::string_view description);
    Json integerSchema(std::string_view description);
    Json booleanSchema(std::string_view description);
    // Any JSON value.
    Json anySchema(std::string_view description);
    // A string that names an entity: its identifier, or its name if exactly one entity has that name.
    Json entitySchema(std::string_view description);
    // A string that names a file, relative to the program's working directory unless absolute. With --sandbox-dir
    // the registry refuses a file outside that directory before the command runs (outside_sandbox).
    Json pathSchema(std::string_view description);
    // The same for a file that is named relative to the document's directory (a script, an asset; "primitive:..."
    // is no file).
    Json projectPathSchema(std::string_view description);
    // The same, or null.
    Json entityOrNullSchema(std::string_view description);
    // A string that is one of the values.
    Json enumSchema(std::initializer_list<std::string_view> values, std::string_view description);
    // The same for a list that a table of the program holds (getEventKinds).
    Json enumSchema(std::span<const std::string_view> values, std::string_view description);
    Json arraySchema(Json items, std::string_view description);
    // An object with exactly these members; unknown members are an error.
    Json objectSchema(std::initializer_list<SchemaProperty> properties, std::string_view description = {});
    // An object with any members (a map).
    Json mapSchema(std::string_view description);

    // Checks a value against a schema. Returns false, the path of the offending value ("entities[2]", "fields.mass";
    // empty for the value itself) and what is wrong with it.
    bool validateAgainstSchema(const Json& schema, const Json& value, std::string& path, std::string& error);
    // The same, and what the schema expects at that path in a few words ("integer", "one of: a, b").
    bool validateAgainstSchema(const Json& schema, const Json& value, std::string& path, std::string& error, std::string& expected);

    // The value a path of validateAgainstSchema's kind names inside `value` ("fields.mass", "entities[2].name"), or
    // nullptr if there is none (a required member that is missing; a member whose own name holds a '.' or a '[').
    const Json* findJsonPath(const Json& value, std::string_view path);

    // Longest text of a given value an error repeats (bytes of its compact JSON).
    inline constexpr uint64_t MaxGivenBytes = 200;
    // What an error says was given: the value itself if it is a scalar or small, a string cut to MaxGivenBytes, or
    // for a larger array or object a sentence with its size. Never more than a few hundred bytes.
    Json describeGivenValue(const Json& value);

    // --- error codes: stable, machine-readable; docs/commands.md lists them (getErrorCodeTable, rpcserver.h) ---
    inline constexpr std::string_view ErrorParse = "parse_error";
    inline constexpr std::string_view ErrorInvalidRequest = "invalid_request";
    inline constexpr std::string_view ErrorUnknownCommand = "unknown_command";
    inline constexpr std::string_view ErrorInvalidParams = "invalid_params";
    inline constexpr std::string_view ErrorCommandFailed = "command_failed";
    inline constexpr std::string_view ErrorInternal = "internal_error";
    // Refinements of command_failed that a caller can act on without reading the message.
    inline constexpr std::string_view ErrorUnsavedChanges = "unsaved_changes";
    inline constexpr std::string_view ErrorNoRun = "no_run";
    inline constexpr std::string_view ErrorRunFailed = "run_failed";
    inline constexpr std::string_view ErrorNoResults = "no_results";
    inline constexpr std::string_view ErrorNeedsFrames = "needs_frames";
    inline constexpr std::string_view ErrorFile = "file_error";
    inline constexpr std::string_view ErrorOutsideSandbox = "outside_sandbox";
    // A panel that the editor no longer has (ui.set_panel, ui.focus): the message says where its controls are.
    inline constexpr std::string_view ErrorPanelRemoved = "panel_removed";

    // --- commands ---

    enum class CommandEffect : uint8_t
    {
        // Changes nothing: a query.
        READ_ONLY,
        // Changes the document (scene, settings, selection); one step of undo.
        UNDOABLE,
        // Replaces the document by another (new, open, template); the history is emptied. Not undoable.
        REPLACES_DOCUMENT,
        // Changes the session outside the document (the history position, the file the document belongs to, the
        // request to quit) or writes a file. Not undoable.
        SESSION
    };

    // "read-only", "undoable", "replaces-document", "session"
    std::string_view getCommandEffectName(CommandEffect effect);

    enum class CommandStatus : uint8_t
    {
        OK,
        UNKNOWN_COMMAND,
        // The parameters do not fit the command's schema, or name something that does not exist. Path says which.
        INVALID_PARAMS,
        // The command could not do what was asked. The document is unchanged.
        FAILED,
        // A fault in the program (an exception caught at the boundary). The document is unchanged.
        INTERNAL_ERROR
    };

    struct CommandOutcome
    {
        CommandStatus Status = CommandStatus::OK;
        // The command's result object if OK.
        Json Result;
        std::string Error;
        // The parameter the error is about, as a path ("fields.mass"); may be empty. Always set for a value that
        // does not fit the schema; a command that fails over one parameter sets it too (FailParam, FailAt).
        std::string Path;
        // Not OK: one of the Error... codes above.
        std::string Code;
        // With a path: what was expected there, in words; and what was given (describeGivenValue), if the path
        // names a value of the parameters (HasGiven; a missing parameter has none).
        std::string Expected;
        Json Given;
        bool HasGiven = false;
    };

    class CommandRegistry;

    // What a command's function works with.
    class CommandContext
    {
        public:
        CommandContext(const CommandRegistry& registry, EditorSession& session, const Json& params);

        const CommandRegistry& GetRegistry() const;
        EditorSession& GetSession();
        Scene& GetScene();
        // The parameters, already checked against the command's schema.
        const Json& GetParams() const;
        // The member of the parameters, or nullptr if it was not given.
        const Json* Find(std::string_view key) const;
        // A string, number, integer or boolean parameter, or the default if it was not given.
        std::string GetString(std::string_view key, std::string_view defaultValue = {}) const;
        double GetNumber(std::string_view key, double defaultValue = 0.0) const;
        int64_t GetInteger(std::string_view key, int64_t defaultValue = 0) const;

        // The command's result object: the function fills it.
        Json& Result();

        // Applies an edit to the document now and records it for undo. Returns false with the error set if it
        // cannot be applied; the function then returns false too.
        bool Apply(SceneEdit edit);
        // Sets the error and returns false, for "return context.Fail(...)".
        bool Fail(std::string message);
        // The same for a problem with one parameter: the outcome is INVALID_PARAMS with its path.
        bool FailParam(std::string_view path, std::string message);
        // A failure with one of the refined codes (ErrorNoRun, ...): the outcome is FAILED with that code.
        bool FailCode(std::string_view code, std::string message);
        // A failure that one parameter caused although its value fits the command (a file that cannot be written,
        // a path outside the sandbox): FAILED with the code and the parameter's path.
        bool FailAt(std::string_view path, std::string_view code, std::string message);
        // For commands that take "merge": what the command acts on, so that only commands on the same target merge.
        void SetMergeTarget(std::string target);

        // Finds the entity a string parameter names: an identifier, or a name that exactly one entity has.
        // Returns false after FailParam(path) otherwise.
        bool ResolveEntity(const Json& value, std::string_view path, Entity& entity);
        // The same for the required parameter `key`.
        bool ResolveEntity(std::string_view key, Entity& entity);

        private:
        friend class CommandRegistry;

        const CommandRegistry& mRegistry;
        EditorSession& mSession;
        const Json& mParams;
        Json mResult = Json::object();
        std::vector<SceneEdit> mEdits;
        std::string mError;
        std::string mPath;
        std::string mCode;
        std::string mMergeTarget;
        bool mInvalidParams = false;
    };

    struct Command
    {
        // "<group>.<verb>", lower case with underscores.
        std::string Name;
        // What it does, in sentences.
        std::string Doc;
        // Schema of the parameters (objectSchema).
        Json Params;
        // Schema of the result (objectSchema).
        Json Result;
        CommandEffect Effect = CommandEffect::READ_ONLY;
        // Parameters that work on the scene of tests/scenes/slider_crank.jsonl: shown in the documentation and
        // executed by the tests. For the commands of the simulation the scene is simulated first: sim.* with a run
        // started and stepped, results.* and analysis.* with the results of the whole run, physics.* with colliders
        // and a run in which two of them touch (tests/unit/commandfixture.h).
        Json Example;
        // Returns true and fills context.Result(), or returns false after context.Fail or FailParam. Changes the
        // document only through context.Apply, so that a failure can be taken back and undo needs no code here.
        bool (*Run)(CommandContext& context) = nullptr;
    };

    class CommandRegistry
    {
        public:
        // Returns false (after an assertion) if a command of that name exists or the command is incomplete.
        bool Register(Command command);
        // nullptr if there is none.
        const Command* Find(std::string_view name) const;
        // In the order of registration.
        const std::vector<Command>& GetCommands() const;

        // Executes a command: checks the parameters against its schema, runs it, and on success adds its edits to
        // the history as one step (for an UNDOABLE command that changed something). If the command fails, what it
        // had changed is taken back. `params` may be null for "no parameters". A "merge" parameter (a string) lets
        // consecutive executions of the same command on the same target with the same string become one step.
        // Never throws: an exception from inside a command is caught and reported as INTERNAL_ERROR.
        CommandOutcome Execute(EditorSession& session, std::string_view name, const Json& params) const;

        private:
        CommandOutcome ExecuteCommand(EditorSession& session, std::string_view name, const Json& params) const;

        std::vector<Command> mCommands;
    };

    // Registers the editor's commands (docs/commands.md lists them).
    void registerCommands(CommandRegistry& registry);
}
