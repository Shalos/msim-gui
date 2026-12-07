#include "commandregistry.h"

#include <algorithm>
#include <exception>
#include <filesystem>

#include "mse/core/asserts.h"
#include "mse/core/log.h"

namespace mse::editor
{
    namespace
    {
        // Schemas are built by code a few levels deep; values are at most MaxJsonDepth deep.
        constexpr uint32_t MaxSchemaDepth = 16;

        Json typed(std::string_view type, std::string_view description)
        {
            Json schema = Json::object();
            schema["type"] = std::string(type);
            if(!description.empty())
            {
                schema["description"] = std::string(description);
            }
            return schema;
        }

        bool matchesType(std::string_view type, const Json& value)
        {
            if(type == "string")
            {
                return value.is_string();
            }
            if(type == "number")
            {
                return value.is_number();
            }
            if(type == "integer")
            {
                int64_t ignored = 0;
                return jsonToInt(value, ignored);
            }
            if(type == "boolean")
            {
                return value.is_boolean();
            }
            if(type == "object")
            {
                return value.is_object();
            }
            if(type == "array")
            {
                return value.is_array();
            }
            if(type == "null")
            {
                return value.is_null();
            }
            return false;
        }

        // `expected` is what the schema asks for at `path`, in words a caller can show next to what was given.
        bool validate(const Json& schema, const Json& value, uint32_t depth, std::string& path, std::string& error, std::string& expected)
        {
            if(depth > MaxSchemaDepth)
            {
                error = "nested too deeply";
                expected = "a value nested at most " + std::to_string(MaxSchemaDepth) + " levels deep";
                return false;
            }
            if(const Json* type = jsonFind(schema, "type"))
            {
                bool matches = false;
                expected.clear();
                std::string name;
                if(jsonToString(*type, name))
                {
                    matches = matchesType(name, value);
                    expected = name;
                }
                else if(type->is_array())
                {
                    for(const Json& alternative : *type)
                    {
                        if(jsonToString(alternative, name))
                        {
                            matches = matches || matchesType(name, value);
                            expected += (expected.empty() ? "" : " or ") + name;
                        }
                    }
                }
                if(!matches)
                {
                    error = "expected " + expected + ", found " + std::string(getJsonTypeName(value));
                    return false;
                }
            }
            if(const Json* values = jsonFind(schema, "enum"))
            {
                bool found = false;
                std::string names;
                for(const Json& allowed : *values)
                {
                    found = found || allowed == value;
                    std::string name;
                    if(jsonToString(allowed, name))
                    {
                        names += (names.empty() ? "" : ", ") + name;
                    }
                }
                if(!found)
                {
                    error = "must be one of: " + names;
                    expected = "one of: " + names;
                    return false;
                }
            }
            if(value.is_object())
            {
                const Json* properties = jsonFind(schema, "properties");
                if(const Json* required = jsonFind(schema, "required"))
                {
                    for(const Json& key : *required)
                    {
                        std::string name;
                        if(jsonToString(key, name) && jsonFind(value, name) == nullptr)
                        {
                            path = name;
                            error = "is required";
                            expected = "a value: the parameter is required";
                            return false;
                        }
                    }
                }
                bool closed = false;
                if(const Json* additional = jsonFind(schema, "additionalProperties"))
                {
                    bool allowed = true;
                    closed = jsonToBool(*additional, allowed) && !allowed;
                }
                for(auto member = value.begin(); member != value.end(); ++member)
                {
                    const Json* property = properties != nullptr ? jsonFind(*properties, member.key()) : nullptr;
                    if(property == nullptr)
                    {
                        if(closed)
                        {
                            path = member.key();
                            error = "is not a parameter of this command";
                            expected = "no such member";
                            return false;
                        }
                        continue;
                    }
                    std::string inner;
                    if(!validate(*property, member.value(), depth + 1, inner, error, expected))
                    {
                        path = member.key() + (inner.empty() || inner[0] == '[' ? "" : ".") + inner;
                        return false;
                    }
                }
            }
            if(value.is_array())
            {
                if(const Json* items = jsonFind(schema, "items"))
                {
                    for(uint64_t i = 0; i < value.size(); ++i)
                    {
                        std::string inner;
                        if(!validate(*items, value[i], depth + 1, inner, error, expected))
                        {
                            path = "[" + std::to_string(i) + "]" + (inner.empty() || inner[0] == '[' ? "" : ".") + inner;
                            return false;
                        }
                    }
                }
            }
            return true;
        }
    }

    Json stringSchema(std::string_view description)
    {
        return typed("string", description);
    }

    Json numberSchema(std::string_view description)
    {
        return typed("number", description);
    }

    Json integerSchema(std::string_view description)
    {
        return typed("integer", description);
    }

    Json booleanSchema(std::string_view description)
    {
        return typed("boolean", description);
    }

    Json anySchema(std::string_view description)
    {
        Json schema = Json::object();
        schema["description"] = std::string(description);
        return schema;
    }

    Json entitySchema(std::string_view description)
    {
        Json schema = typed("string", description);
        schema["format"] = "entity";
        return schema;
    }

    Json pathSchema(std::string_view description)
    {
        Json schema = typed("string", description);
        schema["format"] = "path";
        return schema;
    }

    Json projectPathSchema(std::string_view description)
    {
        Json schema = typed("string", description);
        schema["format"] = "project-path";
        return schema;
    }

    Json entityOrNullSchema(std::string_view description)
    {
        Json schema = Json::object();
        schema["type"] = Json::array({"string", "null"});
        schema["description"] = std::string(description);
        schema["format"] = "entity";
        return schema;
    }

    Json enumSchema(std::initializer_list<std::string_view> values, std::string_view description)
    {
        return enumSchema(std::span<const std::string_view>(values.begin(), values.size()), description);
    }

    Json enumSchema(std::span<const std::string_view> values, std::string_view description)
    {
        Json schema = typed("string", description);
        Json list = Json::array();
        for(std::string_view value : values)
        {
            list.push_back(std::string(value));
        }
        schema["enum"] = std::move(list);
        return schema;
    }

    Json arraySchema(Json items, std::string_view description)
    {
        Json schema = typed("array", description);
        schema["items"] = std::move(items);
        return schema;
    }

    Json objectSchema(std::initializer_list<SchemaProperty> properties, std::string_view description)
    {
        Json schema = typed("object", description);
        Json members = Json::object();
        Json required = Json::array();
        for(const SchemaProperty& property : properties)
        {
            members[property.Name] = property.Schema;
            if(property.Required)
            {
                required.push_back(property.Name);
            }
        }
        schema["properties"] = std::move(members);
        schema["required"] = std::move(required);
        schema["additionalProperties"] = false;
        return schema;
    }

    Json mapSchema(std::string_view description)
    {
        return typed("object", description);
    }

    bool validateAgainstSchema(const Json& schema, const Json& value, std::string& path, std::string& error)
    {
        std::string expected;
        return validateAgainstSchema(schema, value, path, error, expected);
    }

    bool validateAgainstSchema(const Json& schema, const Json& value, std::string& path, std::string& error, std::string& expected)
    {
        path.clear();
        expected.clear();
        return validate(schema, value, 0, path, error, expected);
    }

    const Json* findJsonPath(const Json& value, std::string_view path)
    {
        const Json* current = &value;
        uint64_t position = 0;
        while(position < path.size())
        {
            if(path[position] == '[')
            {
                const uint64_t close = path.find(']', position);
                if(close == std::string_view::npos || !current->is_array())
                {
                    return nullptr;
                }
                uint64_t index = 0;
                for(uint64_t i = position + 1; i < close; ++i)
                {
                    if(path[i] < '0' || path[i] > '9' || index > current->size())
                    {
                        return nullptr;
                    }
                    index = index * 10 + static_cast<uint64_t>(path[i] - '0');
                }
                if(close == position + 1 || index >= current->size())
                {
                    return nullptr;
                }
                current = &(*current)[index];
                position = close + 1;
            }
            else
            {
                if(path[position] == '.')
                {
                    ++position;
                }
                const uint64_t end = std::min(path.find_first_of(".[", position), path.size());
                current = jsonFind(*current, path.substr(position, end - position));
                if(current == nullptr)
                {
                    return nullptr;
                }
                position = end;
            }
        }
        return current;
    }

    Json describeGivenValue(const Json& value)
    {
        if(value.is_null() || value.is_boolean() || value.is_number())
        {
            return value;
        }
        std::string text;
        if(jsonToString(value, text))
        {
            if(text.size() <= MaxGivenBytes)
            {
                return value;
            }
            //cut at the start of a character, so that the text stays UTF-8
            uint64_t length = MaxGivenBytes;
            while(length > 0 && (static_cast<uint8_t>(text[length]) & 0xc0) == 0x80)
            {
                --length;
            }
            return text.substr(0, length) + "... (" + std::to_string(text.size()) + " bytes)";
        }
        formatJson(value, JsonStyle::COMPACT, text);
        if(text.size() <= MaxGivenBytes)
        {
            return value;
        }
        return std::string(value.is_array() ? "an array of " : "an object of ") + std::to_string(value.size()) + (value.is_array() ? " elements" : " members");
    }

    std::string_view getCommandEffectName(CommandEffect effect)
    {
        switch(effect)
        {
        case CommandEffect::READ_ONLY:
            return "read-only";
        case CommandEffect::UNDOABLE:
            return "undoable";
        case CommandEffect::REPLACES_DOCUMENT:
            return "replaces-document";
        case CommandEffect::SESSION:
            return "session";
        }
        return "unknown";
    }

    CommandContext::CommandContext(const CommandRegistry& registry, EditorSession& session, const Json& params)
        : mRegistry(registry),
          mSession(session),
          mParams(params)
    {
    }

    const CommandRegistry& CommandContext::GetRegistry() const
    {
        return mRegistry;
    }

    EditorSession& CommandContext::GetSession()
    {
        return mSession;
    }

    Scene& CommandContext::GetScene()
    {
        return mSession.GetScene();
    }

    const Json& CommandContext::GetParams() const
    {
        return mParams;
    }

    const Json* CommandContext::Find(std::string_view key) const
    {
        return jsonFind(mParams, key);
    }

    std::string CommandContext::GetString(std::string_view key, std::string_view defaultValue) const
    {
        std::string value(defaultValue);
        if(const Json* found = Find(key))
        {
            jsonToString(*found, value);
        }
        return value;
    }

    double CommandContext::GetNumber(std::string_view key, double defaultValue) const
    {
        double value = defaultValue;
        if(const Json* found = Find(key))
        {
            jsonToDouble(*found, value);
        }
        return value;
    }

    int64_t CommandContext::GetInteger(std::string_view key, int64_t defaultValue) const
    {
        int64_t value = defaultValue;
        if(const Json* found = Find(key))
        {
            jsonToInt(*found, value);
        }
        return value;
    }

    Json& CommandContext::Result()
    {
        return mResult;
    }

    bool CommandContext::Apply(SceneEdit edit)
    {
        std::string error;
        if(!applyEdit(mSession, edit, true, error))
        {
            return Fail(std::move(error));
        }
        mEdits.push_back(std::move(edit));
        return true;
    }

    bool CommandContext::Fail(std::string message)
    {
        mError = std::move(message);
        return false;
    }

    bool CommandContext::FailParam(std::string_view path, std::string message)
    {
        mInvalidParams = true;
        mPath = std::string(path);
        mError = std::move(message);
        mCode.clear();
        return false;
    }

    bool CommandContext::FailCode(std::string_view code, std::string message)
    {
        mCode = std::string(code);
        mError = std::move(message);
        return false;
    }

    bool CommandContext::FailAt(std::string_view path, std::string_view code, std::string message)
    {
        mInvalidParams = false;
        mPath = std::string(path);
        mCode = std::string(code);
        mError = std::move(message);
        return false;
    }

    void CommandContext::SetMergeTarget(std::string target)
    {
        mMergeTarget = std::move(target);
    }

    bool CommandContext::ResolveEntity(const Json& value, std::string_view path, Entity& entity)
    {
        std::string text;
        if(!jsonToString(value, text))
        {
            return FailParam(path, "expected the identifier or the name of an entity");
        }
        const Scene& scene = mSession.GetScene();
        if(const std::optional<Uuid> id = Uuid::Parse(text))
        {
            entity = scene.FindEntity(*id);
            return entity != NullEntity || FailParam(path, "there is no entity with the identifier " + text);
        }
        const std::vector<Entity> named = scene.FindEntitiesByName(text);
        if(named.size() != 1)
        {
            //the name came from the request: quote a bounded part of it
            const std::string quoted = "'" + text.substr(0, 64) + (text.size() > 64 ? "...'" : "'");
            return FailParam(path, named.empty() ? "there is no entity named " + quoted : std::to_string(named.size()) + " entities are named " + quoted + "; use the identifier");
        }
        entity = named.front();
        return true;
    }

    bool CommandContext::ResolveEntity(std::string_view key, Entity& entity)
    {
        const Json* value = Find(key);
        if(value == nullptr)
        {
            return FailParam(key, "is required");
        }
        return ResolveEntity(*value, key, entity);
    }

    bool CommandRegistry::Register(Command command)
    {
        const bool complete = !command.Name.empty() && !command.Doc.empty() && command.Run != nullptr && command.Params.is_object() && command.Result.is_object() && command.Example.is_object();
        MSE_ASSERT(complete, "a command needs a name, documentation, schemas, an example and a function");
        MSE_ASSERT(Find(command.Name) == nullptr, "a command of this name is registered already");
        if(!complete || Find(command.Name) != nullptr)
        {
            return false;
        }
        mCommands.push_back(std::move(command));
        return true;
    }

    const Command* CommandRegistry::Find(std::string_view name) const
    {
        for(const Command& command : mCommands)
        {
            if(command.Name == name)
            {
                return &command;
            }
        }
        return nullptr;
    }

    const std::vector<Command>& CommandRegistry::GetCommands() const
    {
        return mCommands;
    }

    CommandOutcome CommandRegistry::Execute(EditorSession& session, std::string_view name, const Json& params) const
    {
        //what the command changed of the run's state, the document and the script errors becomes events for
        //clients that poll; a command that fails changes nothing, and the comparison then finds nothing
        CommandOutcome outcome = ExecuteCommand(session, name, params);
        session.GetEvents().Observe(session);
        return outcome;
    }

    CommandOutcome CommandRegistry::ExecuteCommand(EditorSession& session, std::string_view name, const Json& params) const
    {
        CommandOutcome outcome;
        const Command* command = Find(name);
        if(command == nullptr)
        {
            outcome.Status = CommandStatus::UNKNOWN_COMMAND;
            outcome.Code = std::string(ErrorUnknownCommand);
            //the name came from the request: quote a bounded part of it
            outcome.Error = "there is no command '" + std::string(name.substr(0, 64)) + "'";
            return outcome;
        }
        const Json none = Json::object();
        const Json& given = params.is_null() ? none : params;
        if(!validateAgainstSchema(command->Params, given, outcome.Path, outcome.Error, outcome.Expected))
        {
            outcome.Status = CommandStatus::INVALID_PARAMS;
            outcome.Code = std::string(ErrorInvalidParams);
            if(const Json* offending = findJsonPath(given, outcome.Path))
            {
                outcome.HasGiven = true;
                outcome.Given = describeGivenValue(*offending);
            }
            outcome.Error = (outcome.Path.empty() ? "the parameters: " : "parameter '" + outcome.Path + "': ") + outcome.Error;
            return outcome;
        }

        outcome.Expected.clear();
        //with a sandbox directory no command is handed the name of a file outside it
        if(!session.GetSandboxDirectory().empty())
        {
            if(const Json* properties = jsonFind(command->Params, "properties"))
            {
                //a parameter that names a file, or an array of them (export's "include")
                const auto outside = [&session](const Json& schema, const Json& value)
                {
                    std::string format;
                    std::string file;
                    const Json* formatMember = jsonFind(schema, "format");
                    if(formatMember == nullptr || !jsonToString(*formatMember, format) || !jsonToString(value, file) || (format != "path" && format != "project-path"))
                    {
                        return false;
                    }
                    if(format == "project-path" && file.starts_with("primitive:"))
                    {
                        return false;
                    }
                    const std::filesystem::path path = format == "project-path" && std::filesystem::path(file).is_relative() ? session.GetProjectDirectory() / file : std::filesystem::path(file);
                    return !session.IsInsideSandbox(path);
                };
                for(auto property = properties->begin(); property != properties->end(); ++property)
                {
                    const Json* value = jsonFind(given, property.key());
                    if(value == nullptr)
                    {
                        continue;
                    }
                    std::string at;
                    const Json* offending = nullptr;
                    const Json* items = jsonFind(property.value(), "items");
                    if(value->is_array() && items != nullptr)
                    {
                        for(uint64_t i = 0; i < value->size() && offending == nullptr; ++i)
                        {
                            if(outside(*items, (*value)[i]))
                            {
                                offending = &(*value)[i];
                                at = property.key() + "[" + std::to_string(i) + "]";
                            }
                        }
                    }
                    else if(outside(property.value(), *value))
                    {
                        offending = value;
                        at = property.key();
                    }
                    if(offending != nullptr)
                    {
                        outcome.Status = CommandStatus::FAILED;
                        outcome.Code = std::string(ErrorOutsideSandbox);
                        outcome.Path = at;
                        outcome.Expected = "a file inside the sandbox directory '" + session.GetSandboxDirectory().string() + "'";
                        outcome.HasGiven = true;
                        outcome.Given = describeGivenValue(*offending);
                        outcome.Error = "parameter '" + outcome.Path + "': the file lies outside the sandbox directory '" + session.GetSandboxDirectory().string() + "' this program was started with (--sandbox-dir)";
                        return outcome;
                    }
                }
            }
        }

        CommandContext context(*this, session, given);
        bool ok = false;
        bool threw = false;
        //The boundary for third-party code: nothing in a command throws on purpose, but the JSON library and the
        //standard library can (a misuse that tests missed, or no memory).
        try
        {
            ok = command->Run(context);
        }
        catch(const std::exception& exception)
        {
            threw = true;
            context.mError = std::string("internal error: ") + exception.what();
        }
        catch(...)
        {
            threw = true;
            context.mError = "internal error";
        }
        if(!ok)
        {
            //take back what the command had changed before it failed
            for(uint64_t i = context.mEdits.size(); i > 0; --i)
            {
                std::string ignored;
                const bool restored = applyEdit(session, context.mEdits[i - 1], false, ignored);
                MSE_ASSERT(restored, "an edit of a failed command could not be taken back");
            }
            outcome.Status = threw ? CommandStatus::INTERNAL_ERROR : (context.mInvalidParams ? CommandStatus::INVALID_PARAMS : CommandStatus::FAILED);
            outcome.Path = context.mPath;
            outcome.Error = context.mError.empty() ? "the command failed" : context.mError;
            outcome.Code = threw ? std::string(ErrorInternal) : (context.mInvalidParams ? std::string(ErrorInvalidParams) : (context.mCode.empty() ? std::string(ErrorCommandFailed) : context.mCode));
            if(!threw && !context.mPath.empty())
            {
                if(context.mInvalidParams)
                {
                    //what the command says about the parameter is what it expected of it
                    outcome.Expected = outcome.Error;
                }
                if(const Json* offending = findJsonPath(given, context.mPath))
                {
                    outcome.HasGiven = true;
                    outcome.Given = describeGivenValue(*offending);
                }
            }
            if(context.mInvalidParams && !context.mPath.empty())
            {
                outcome.Error = "parameter '" + context.mPath + "': " + outcome.Error;
            }
            if(threw)
            {
                logError("editor", "command {}: {}", command->Name, outcome.Error);
            }
            return outcome;
        }
        if(command->Effect == CommandEffect::UNDOABLE && !context.mEdits.empty())
        {
            UndoRecord record;
            record.Command = command->Name;
            record.Edits = std::move(context.mEdits);
            std::string merge;
            if(const Json* token = jsonFind(given, "merge"))
            {
                if(jsonToString(*token, merge) && !merge.empty())
                {
                    record.MergeKey = command->Name + "\n" + merge + "\n" + context.mMergeTarget;
                }
            }
            session.GetUndoStack().Push(std::move(record));
        }
        else
        {
            MSE_ASSERT(context.mEdits.empty(), "only an UNDOABLE command may apply edits");
        }
        outcome.Result = std::move(context.mResult);
        return outcome;
    }
}
