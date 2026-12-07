#include "mcpserver.h"

#include "mse/core/log.h"
#include "mse/core/version.h"
#include "mse/editor/agentdocs.h"
#include "mse/editor/rpcserver.h"
#include "mse/scene/scenefile.h"

namespace mse::editor
{
    namespace
    {
        // The commands that are tools of their own in the compact set: what nearly every session uses, so that a
        // client need not go through "call" for them. One row per tool; the tool's description and input schema
        // are the command's.
        struct DirectTool
        {
            const char* Tool;
            const char* Command;
        };
        constexpr DirectTool DirectTools[] = {
            {"template_new", "template.new"},
            {"entity_create", "entity.create"},
            {"entity_destroy", "entity.destroy"},
            {"field_set", "field.set"},
            {"settings_set", "settings.set"},
            {"sim_validate", "sim.validate"},
            {"sim_run", "sim.run"},
            {"file_open", "file.open"},
            {"file_save", "file.save"},
            {"events_poll", "events.poll"},
        };

        Json makeError(const Json& id, int32_t code, std::string_view message, Json data)
        {
            Json error = Json::object();
            error["code"] = code;
            error["message"] = std::string(message);
            if(!data.is_null())
            {
                error["data"] = std::move(data);
            }
            Json response = Json::object();
            response["jsonrpc"] = "2.0";
            response["id"] = id;
            response["error"] = std::move(error);
            return response;
        }

        Json codeOnly(std::string_view code, std::string_view path = {}, std::string_view expected = {})
        {
            Json data = Json::object();
            data["code"] = std::string(code);
            if(!path.empty())
            {
                data["path"] = std::string(path);
                data["expected"] = std::string(expected);
            }
            return data;
        }

        std::string toLine(const Json& value)
        {
            std::string line;
            formatJson(value, JsonStyle::COMPACT, line);
            return line;
        }

        Json parsed(const char* text)
        {
            std::string error;
            std::optional<Json> value = parseJson(text, error);
            return value.has_value() ? std::move(*value) : Json::object();
        }

        // "entity.create" as a tool name: tool names hold letters, digits, '_' and '-' only.
        std::string toolNameOf(const std::string& command)
        {
            std::string name = command;
            for(char& c : name)
            {
                c = c == '.' ? '_' : c;
            }
            return name;
        }

        Json makeTool(std::string_view name, std::string_view title, std::string_view description, Json inputSchema, bool readOnly)
        {
            Json tool = Json::object();
            tool["name"] = std::string(name);
            tool["title"] = std::string(title);
            tool["description"] = std::string(description);
            tool["inputSchema"] = std::move(inputSchema);
            Json annotations = Json::object();
            annotations["readOnlyHint"] = readOnly;
            tool["annotations"] = std::move(annotations);
            return tool;
        }

        Json commandTool(const Command& command, const std::string& name)
        {
            return makeTool(name, command.Name, command.Doc, command.Params, command.Effect == CommandEffect::READ_ONLY);
        }

        Json textContent(std::string text)
        {
            Json content = Json::object();
            content["type"] = "text";
            content["text"] = std::move(text);
            return content;
        }

        // The result of a tool call for a command's outcome.
        Json toolResult(std::string_view command, const CommandOutcome& outcome, const char* textMember = nullptr)
        {
            Json result = Json::object();
            Json content = Json::array();
            if(outcome.Status != CommandStatus::OK)
            {
                //a failure of the command is a result the model can read and act on
                Json structured = makeErrorData(command, outcome);
                structured["message"] = outcome.Error;
                std::string text = "error (" + outcome.Code + ") in " + std::string(command.substr(0, 64)) + ": " + outcome.Error;
                if(!outcome.Expected.empty() && outcome.Error.find(outcome.Expected) == std::string::npos)
                {
                    text += "\nexpected at '" + outcome.Path + "': " + outcome.Expected;
                }
                if(outcome.HasGiven)
                {
                    text += "\ngiven: " + toLine(outcome.Given);
                }
                content.push_back(textContent(std::move(text)));
                result["content"] = std::move(content);
                result["structuredContent"] = std::move(structured);
                result["isError"] = true;
                return result;
            }
            Json structured = outcome.Result.is_object() ? outcome.Result : Json::object();
            //a picture travels as image content, not inside the structured result
            std::string data;
            std::string mime;
            const Json* dataMember = jsonFind(structured, "data");
            const Json* mimeMember = jsonFind(structured, "mime");
            if(dataMember != nullptr && mimeMember != nullptr && jsonToString(*dataMember, data) && jsonToString(*mimeMember, mime) && mime.rfind("image/", 0) == 0)
            {
                Json image = Json::object();
                image["type"] = "image";
                image["data"] = std::move(data);
                image["mimeType"] = mime;
                content.push_back(std::move(image));
                structured.erase("data");
            }
            std::string text;
            const Json* textValue = textMember != nullptr ? jsonFind(structured, textMember) : nullptr;
            if(textValue == nullptr || !jsonToString(*textValue, text))
            {
                text = toLine(structured);
            }
            if(text.size() > MaxMcpTextBytes)
            {
                text = "the result has " + std::to_string(text.size()) + " bytes of JSON, more than a text content carries (" + std::to_string(MaxMcpTextBytes) + "): it is in structuredContent. Ask for less where the command has a bound (max_points, max_signals, max).";
            }
            content.push_back(textContent(std::move(text)));
            result["content"] = std::move(content);
            result["structuredContent"] = std::move(structured);
            result["isError"] = false;
            return result;
        }

        Json resourceOf(std::string_view name, std::string_view title, std::string_view description, std::string_view mime)
        {
            Json resource = Json::object();
            resource["uri"] = "msim://" + std::string(name);
            resource["name"] = std::string(name);
            resource["title"] = std::string(title);
            resource["description"] = std::string(description);
            resource["mimeType"] = std::string(mime);
            return resource;
        }
    }

    McpServer::McpServer(const CommandRegistry& registry, EditorSession& session, McpToolMode mode)
        : mRegistry(registry),
          mSession(session),
          mMode(mode),
          mVersion(McpProtocolVersion)
    {
    }

    bool McpServer::IsInitialized() const
    {
        return mInitialized;
    }

    const std::string& McpServer::GetNegotiatedVersion() const
    {
        return mVersion;
    }

    Json McpServer::ListTools(McpToolMode mode) const
    {
        Json tools = Json::array();
        if(mode == McpToolMode::ALL)
        {
            for(const Command& command : mRegistry.GetCommands())
            {
                tools.push_back(commandTool(command, toolNameOf(command.Name)));
            }
            return tools;
        }
        tools.push_back(makeTool("list_commands", "List the editor's commands",
                                 "Lists the commands of the editor by group, one line each: name, effect and what it does. With a group: that group's commands with their parameters. Everything the editor can do is a command; use describe_command for one command's "
                                 "schema and call (or batch) to execute.",
                                 parsed(R"({"type":"object","properties":{"group":{"type":"string","description":"A group: the part of a command name before the dot (entity, field, sim, results, analysis, plot, ...)."}},"additionalProperties":false})"), true));
        tools.push_back(makeTool("describe_command", "Describe one command", "Returns one command in full: its documentation, the JSON schema of its parameters and of its result, and an example.",
                                 parsed(R"({"type":"object","properties":{"command":{"type":"string","description":"The command's name, as list_commands shows it: entity.create."}},"required":["command"],"additionalProperties":false})"), true));
        tools.push_back(makeTool("call", "Execute a command",
                                 "Executes one command of the editor and returns its result. A command that fails changes nothing; the error names the parameter at fault (path), what was expected and what was given.",
                                 parsed(R"({"type":"object","properties":{"command":{"type":"string","description":"The command's name: field.set."},"params":{"type":"object","description":"Its parameters."}},"required":["command"],"additionalProperties":false})"), false));
        tools.push_back(makeTool("batch", "Execute several commands",
                                 "Executes commands in order - at most 200 - and returns one entry per command: ok with its result, or the error. Stops at the first error unless continue_on_error is true (what was executed before stays executed; edit.undo takes "
                                 "steps back). Use it to build a model in one call.",
                                 parsed(R"({"type":"object","properties":{"commands":{"type":"array","description":"The commands in order.","items":{"type":"object","properties":{"command":{"type":"string","description":"The command's name."},"params":{"type":"object","description":"Its parameters."}},"required":["command"],"additionalProperties":false}},"continue_on_error":{"type":"boolean","description":"Go on after a command that failed (default false)."}},"required":["commands"],"additionalProperties":false})"),
                                 false));
        const auto direct = [&](const char* tool, const char* command, const char* title, const char* description)
        {
            const Command* registered = mRegistry.Find(command);
            if(registered != nullptr)
            {
                tools.push_back(makeTool(tool, title, description, registered->Params, registered->Effect == CommandEffect::READ_ONLY));
            }
        };
        direct("describe_scene", "agent.describe_scene", "Describe the model", "Describes the model compactly: settings, bodies, joints, drivers, spring-dampers, points, colliders, scripts, whether it can be simulated and its degrees of freedom. Read it before and after building.");
        direct("describe_results", "agent.describe_results", "Describe the results of a run",
               "Describes the results in numbers: for every signal start, end, minimum and maximum with their times; the energies and the drift of the energy balance; the run's state. The way to judge a run; a picture is for looking, not for numbers.");
        direct("screenshot", "agent.screenshot", "Take a picture", "Returns a picture as image content: the whole frame, the viewport, a plot (plot1 ... plot4) or a panel. The picture is at most 1024 pixels wide unless max_width says otherwise; path writes a file as well.");
        direct("run_script", "script.run", "Run a Lua script", "Runs a Lua script that drives the editor through editor.exec, when a loop or a computation is simpler than single commands. The resource msim://docs/lua-api has the functions.");
        for(const DirectTool& tool : DirectTools)
        {
            if(const Command* command = mRegistry.Find(tool.Command))
            {
                tools.push_back(commandTool(*command, tool.Tool));
            }
        }
        return tools;
    }

    Json McpServer::Initialize(const Json& params)
    {
        //the version the client asks for if this server knows it, otherwise this server's own
        std::string requested;
        const Json* version = jsonFind(params, "protocolVersion");
        mVersion = std::string(McpProtocolVersion);
        if(version != nullptr && jsonToString(*version, requested))
        {
            for(std::string_view accepted : McpAcceptedVersions)
            {
                if(accepted == requested)
                {
                    mVersion = requested;
                }
            }
        }
        mInitialized = true;
        Json result = Json::object();
        result["protocolVersion"] = mVersion;
        Json capabilities = Json::object();
        Json tools = Json::object();
        tools["listChanged"] = false;
        capabilities["tools"] = std::move(tools);
        Json resources = Json::object();
        resources["subscribe"] = false;
        resources["listChanged"] = false;
        capabilities["resources"] = std::move(resources);
        result["capabilities"] = std::move(capabilities);
        Json info = Json::object();
        info["name"] = "msim-editor";
        info["title"] = "msim editor for multibody simulations";
        info["version"] = getVersion();
        result["serverInfo"] = std::move(info);
        result["instructions"] = "This is the msim editor: it builds, simulates and analyses multibody models (bodies, joints, drivers, spring-dampers, colliders). Everything is a command. Work in this loop: describe_scene -> build with batch or call (template.new, "
                                 "entity.create, field.set, settings.set) -> sim_validate -> sim_run -> describe_results -> screenshot when a picture helps -> file_save. Read the resource msim://skills/mse-build-simulation/SKILL.md first: it explains the model's "
                                 "concepts and has worked examples. list_commands and describe_command are the reference. Errors name the parameter at fault. Never read numbers off a picture.";
        return result;
    }

    Json McpServer::CallTool(const Json& params, int32_t& code, std::string& error, Json& data)
    {
        std::string name;
        const Json* nameMember = jsonFind(params, "name");
        if(nameMember == nullptr || !jsonToString(*nameMember, name))
        {
            code = RpcInvalidParams;
            error = "tools/call needs \"name\": the name of a tool";
            data = codeOnly(ErrorInvalidParams, "name", "a string: the name of a tool");
            return nullptr;
        }
        const Json* arguments = jsonFind(params, "arguments");
        if(arguments != nullptr && !arguments->is_object() && !arguments->is_null())
        {
            code = RpcInvalidParams;
            error = "\"arguments\" must be an object";
            data = codeOnly(ErrorInvalidParams, "arguments", "an object");
            return nullptr;
        }
        const Json none = Json::object();
        const Json& given = arguments != nullptr && arguments->is_object() ? *arguments : none;
        const auto execute = [&](std::string_view command, const Json& commandParams, const char* textMember = nullptr)
        {
            return toolResult(command, mRegistry.Execute(mSession, command, commandParams), textMember);
        };

        if(mMode == McpToolMode::ALL)
        {
            for(const Command& command : mRegistry.GetCommands())
            {
                if(toolNameOf(command.Name) == name)
                {
                    return execute(command.Name, given);
                }
            }
        }
        else if(name == "list_commands")
        {
            Json commandParams = given;
            commandParams["format"] = "text";
            return execute("agent.describe_commands", commandParams, "text");
        }
        else if(name == "describe_command")
        {
            return execute("agent.describe_commands", given);
        }
        else if(name == "call" || name == "batch")
        {
            //the tool's own arguments are checked here, the command's by the registry
            Json list = Json::array();
            bool goOn = false;
            if(name == "call")
            {
                list.push_back(given);
            }
            else
            {
                const Json* commands = jsonFind(given, "commands");
                if(commands == nullptr || !commands->is_array() || commands->size() > MaxMcpBatch)
                {
                    CommandOutcome outcome;
                    outcome.Status = CommandStatus::INVALID_PARAMS;
                    outcome.Code = std::string(ErrorInvalidParams);
                    outcome.Path = "commands";
                    outcome.Expected = "an array of at most " + std::to_string(MaxMcpBatch) + " commands";
                    outcome.Error = "parameter 'commands': expected " + outcome.Expected;
                    return toolResult("batch", outcome);
                }
                list = *commands;
                if(const Json* flag = jsonFind(given, "continue_on_error"))
                {
                    jsonToBool(*flag, goOn);
                }
            }
            Json entries = Json::array();
            uint32_t failed = 0;
            CommandOutcome last;
            std::string lastCommand;
            for(uint64_t i = 0; i < list.size(); ++i)
            {
                std::string command;
                const Json* commandMember = jsonFind(list[i], "command");
                const Json* commandParams = jsonFind(list[i], "params");
                CommandOutcome outcome;
                if(commandMember == nullptr || !jsonToString(*commandMember, command) || (commandParams != nullptr && !commandParams->is_object() && !commandParams->is_null()))
                {
                    outcome.Status = CommandStatus::INVALID_PARAMS;
                    outcome.Code = std::string(ErrorInvalidParams);
                    outcome.Path = (name == "batch" ? "commands[" + std::to_string(i) + "]." : std::string()) + (commandMember == nullptr || !commandMember->is_string() ? "command" : "params");
                    outcome.Expected = commandMember == nullptr || !commandMember->is_string() ? "a string: the name of a command" : "an object: the command's parameters";
                    outcome.Error = "parameter '" + outcome.Path + "': expected " + outcome.Expected;
                }
                else
                {
                    outcome = mRegistry.Execute(mSession, command, commandParams != nullptr ? *commandParams : none);
                }
                if(name == "call")
                {
                    return toolResult(command.empty() ? "call" : command, outcome);
                }
                Json entry = Json::object();
                entry["command"] = command.substr(0, 64);
                entry["ok"] = outcome.Status == CommandStatus::OK;
                if(outcome.Status == CommandStatus::OK)
                {
                    entry["result"] = outcome.Result;
                }
                else
                {
                    Json failure = makeErrorData(command, outcome);
                    failure["message"] = outcome.Error;
                    entry["error"] = std::move(failure);
                    ++failed;
                    last = outcome;
                    lastCommand = command;
                }
                entries.push_back(std::move(entry));
                if(outcome.Status != CommandStatus::OK && !goOn)
                {
                    break;
                }
                if(mSession.IsQuitRequested())
                {
                    break;
                }
            }
            const uint64_t executed = entries.size();
            Json structured = Json::object();
            structured["executed"] = executed;
            structured["failed"] = failed;
            structured["of"] = list.size();
            structured["results"] = std::move(entries);
            std::string text = toLine(structured);
            if(text.size() > MaxMcpTextBytes)
            {
                text = std::to_string(executed) + " commands executed, " + std::to_string(failed) + " failed; the results are in structuredContent";
            }
            if(failed > 0)
            {
                text = "command " + std::to_string(executed) + " of " + std::to_string(list.size()) + " (" + lastCommand.substr(0, 64) + ") failed (" + last.Code + "): " + last.Error + "\n" + text;
            }
            Json result = Json::object();
            Json content = Json::array();
            content.push_back(textContent(std::move(text)));
            result["content"] = std::move(content);
            result["structuredContent"] = std::move(structured);
            result["isError"] = failed > 0;
            return result;
        }
        else if(name == "describe_scene")
        {
            return execute("agent.describe_scene", given, "text");
        }
        else if(name == "describe_results")
        {
            return execute("agent.describe_results", given, "text");
        }
        else if(name == "screenshot")
        {
            //in the answer, and of a size a client's context can take
            Json commandParams = given;
            commandParams["inline"] = true;
            if(jsonFind(given, "max_width") == nullptr && jsonFind(given, "max_height") == nullptr)
            {
                commandParams["max_width"] = DefaultMcpPictureWidth;
            }
            return execute("agent.screenshot", commandParams);
        }
        else if(name == "run_script")
        {
            return execute("script.run", given);
        }
        else
        {
            for(const DirectTool& tool : DirectTools)
            {
                if(name == tool.Tool)
                {
                    return execute(tool.Command, given);
                }
            }
        }
        code = RpcInvalidParams;
        error = "there is no tool '" + name.substr(0, 64) + "'; tools/list has them";
        data = codeOnly(ErrorInvalidParams, "name", "the name of a tool of tools/list");
        return nullptr;
    }

    Json McpServer::ReadResource(const Json& params, int32_t& code, std::string& error, Json& data)
    {
        std::string uri;
        const Json* uriMember = jsonFind(params, "uri");
        if(uriMember == nullptr || !jsonToString(*uriMember, uri))
        {
            code = RpcInvalidParams;
            error = "resources/read needs \"uri\"";
            data = codeOnly(ErrorInvalidParams, "uri", "a string: the uri of a resource");
            return nullptr;
        }
        std::string text;
        std::string mime;
        const std::string_view prefix = "msim://";
        const std::string name = uri.rfind(prefix, 0) == 0 ? uri.substr(prefix.size()) : std::string();
        if(name == "scene")
        {
            //the document as its model file would be written now
            std::string failure;
            if(!writeSceneText(mSession.GetScene(), text, failure))
            {
                code = RpcInternalError;
                error = "the scene cannot be written: " + failure;
                data = codeOnly(ErrorInternal);
                return nullptr;
            }
            mime = "application/json";
        }
        else
        {
            for(const AgentDocument& document : listAgentDocuments())
            {
                if(document.Name == name && readAgentDocument(mRegistry, name, text))
                {
                    mime = document.MimeType;
                }
            }
        }
        if(mime.empty())
        {
            code = McpResourceNotFound;
            error = "there is no resource '" + uri.substr(0, 128) + "'; resources/list has them";
            data = Json::object();
            data["code"] = "resource_not_found";
            data["uri"] = uri.substr(0, 128);
            return nullptr;
        }
        Json content = Json::object();
        content["uri"] = uri;
        content["mimeType"] = mime;
        content["text"] = std::move(text);
        Json contents = Json::array();
        contents.push_back(std::move(content));
        Json result = Json::object();
        result["contents"] = std::move(contents);
        return result;
    }

    Json McpServer::Dispatch(const std::string& method, const Json& params, int32_t& code, std::string& error, Json& data)
    {
        if(method == "initialize")
        {
            return Initialize(params);
        }
        if(method == "ping")
        {
            return Json::object();
        }
        if(method == "tools/list" || method == "resources/list" || method == "resources/templates/list")
        {
            //everything fits one page: a cursor can only be one this server never gave
            if(const Json* cursor = jsonFind(params, "cursor"))
            {
                if(!cursor->is_null())
                {
                    code = RpcInvalidParams;
                    error = "there is no such cursor: the list has one page";
                    data = codeOnly(ErrorInvalidParams, "cursor", "no cursor: the list has one page");
                    return nullptr;
                }
            }
            Json result = Json::object();
            if(method == "tools/list")
            {
                result["tools"] = ListTools(mMode);
            }
            else if(method == "resources/list")
            {
                Json resources = Json::array();
                resources.push_back(resourceOf("scene", "The model", "The document as its model file (.msim) would be written now: JSON.", "application/json"));
                for(const AgentDocument& document : listAgentDocuments())
                {
                    resources.push_back(resourceOf(document.Name, document.Title, document.Description, document.MimeType));
                }
                result["resources"] = std::move(resources);
            }
            else
            {
                result["resourceTemplates"] = Json::array();
            }
            return result;
        }
        if(method == "tools/call")
        {
            return CallTool(params, code, error, data);
        }
        if(method == "resources/read")
        {
            return ReadResource(params, code, error, data);
        }
        code = RpcMethodNotFound;
        error = "there is no method '" + method.substr(0, 64) + "' (this server has initialize, ping, tools/list, tools/call, resources/list, resources/templates/list, resources/read)";
        data = codeOnly(ErrorUnknownCommand);
        return nullptr;
    }

    Json McpServer::HandleOne(const Json& message)
    {
        if(!message.is_object())
        {
            return makeError(nullptr, RpcInvalidRequest, "a message must be a JSON object", codeOnly(ErrorInvalidRequest));
        }
        Json id = nullptr;
        const Json* idMember = jsonFind(message, "id");
        const bool hasId = idMember != nullptr;
        if(hasId)
        {
            if(!idMember->is_string() && !idMember->is_number() && !idMember->is_null())
            {
                return makeError(nullptr, RpcInvalidRequest, "\"id\" must be a string or a number", codeOnly(ErrorInvalidRequest, "id", "a string or a number"));
            }
            id = *idMember;
        }
        std::string version;
        const Json* versionMember = jsonFind(message, "jsonrpc");
        if(versionMember == nullptr || !jsonToString(*versionMember, version) || version != "2.0")
        {
            return makeError(id, RpcInvalidRequest, "\"jsonrpc\" must be \"2.0\"", codeOnly(ErrorInvalidRequest, "jsonrpc", "the string \"2.0\""));
        }
        const Json* methodMember = jsonFind(message, "method");
        if(methodMember == nullptr && hasId && (jsonFind(message, "result") != nullptr || jsonFind(message, "error") != nullptr))
        {
            //a response: this server sends no requests, so there is nothing it answers
            return nullptr;
        }
        std::string method;
        if(methodMember == nullptr || !jsonToString(*methodMember, method))
        {
            return makeError(id, RpcInvalidRequest, "\"method\" must be a string", codeOnly(ErrorInvalidRequest, "method", "a string"));
        }
        const Json* params = jsonFind(message, "params");
        if(params != nullptr && !params->is_object() && !params->is_null())
        {
            return makeError(id, RpcInvalidRequest, "\"params\" must be an object", codeOnly(ErrorInvalidRequest, "params", "an object"));
        }
        if(!hasId)
        {
            //a notification: initialized, cancelled, progress and whatever else - nothing is answered, and none
            //of them makes this server do anything (a request is done before a cancellation can arrive)
            return nullptr;
        }
        const Json none = Json::object();
        int32_t code = 0;
        std::string error;
        Json data = nullptr;
        Json result = Dispatch(method, params != nullptr && params->is_object() ? *params : none, code, error, data);
        if(code != 0)
        {
            return makeError(id, code, error, std::move(data));
        }
        Json response = Json::object();
        response["jsonrpc"] = "2.0";
        response["id"] = id;
        response["result"] = std::move(result);
        return response;
    }

    std::string McpServer::HandleMessage(std::string_view message)
    {
        std::string error;
        const std::optional<Json> value = parseJson(message, error);
        if(!value)
        {
            return makeRpcError(RpcParseError, error, ErrorParse);
        }
        if(!value->is_array())
        {
            const Json response = HandleOne(*value);
            return response.is_null() ? std::string() : toLine(response);
        }
        if(value->empty())
        {
            return makeRpcError(RpcInvalidRequest, "a batch must not be empty", ErrorInvalidRequest);
        }
        if(value->size() > MaxRpcBatch)
        {
            return makeRpcError(RpcInvalidRequest, "a batch has at most " + std::to_string(MaxRpcBatch) + " messages", ErrorInvalidRequest);
        }
        Json responses = Json::array();
        for(const Json& element : *value)
        {
            Json response = HandleOne(element);
            if(!response.is_null())
            {
                responses.push_back(std::move(response));
            }
            if(mSession.IsQuitRequested())
            {
                break;
            }
        }
        return responses.empty() ? std::string() : toLine(responses);
    }
}
