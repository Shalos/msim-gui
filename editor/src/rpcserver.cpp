#include "rpcserver.h"

#include <istream>
#include <ostream>

namespace mse::editor
{
    namespace
    {
        Json makeError(const Json& id, int32_t code, std::string_view message, Json data = nullptr)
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

        // The "data" of an error that no command produced: the code, and the member of the request at fault.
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

        std::string toLine(const Json& response)
        {
            std::string line;
            //a value that is not finite or text that is not UTF-8 is written as null or U+FFFD: still a valid line
            formatJson(response, JsonStyle::COMPACT, line);
            return line;
        }
    }

    RpcServer::RpcServer(const CommandRegistry& registry, EditorSession& session)
        : mRegistry(registry),
          mSession(session)
    {
    }

    Json RpcServer::HandleRequest(const Json& request)
    {
        if(!request.is_object())
        {
            return makeError(nullptr, RpcInvalidRequest, "a request must be a JSON object", codeOnly(ErrorInvalidRequest));
        }
        //the id is echoed even in an error response, if it is one
        Json id = nullptr;
        const Json* idMember = jsonFind(request, "id");
        const bool hasId = idMember != nullptr;
        if(hasId)
        {
            if(!idMember->is_string() && !idMember->is_number() && !idMember->is_null())
            {
                return makeError(nullptr, RpcInvalidRequest, "\"id\" must be a string, a number or null", codeOnly(ErrorInvalidRequest, "id", "a string, a number or null"));
            }
            id = *idMember;
        }
        std::string version;
        const Json* versionMember = jsonFind(request, "jsonrpc");
        if(versionMember == nullptr || !jsonToString(*versionMember, version) || version != "2.0")
        {
            return makeError(id, RpcInvalidRequest, "\"jsonrpc\" must be \"2.0\"", codeOnly(ErrorInvalidRequest, "jsonrpc", "the string \"2.0\""));
        }
        std::string method;
        const Json* methodMember = jsonFind(request, "method");
        if(methodMember == nullptr || !jsonToString(*methodMember, method))
        {
            return makeError(id, RpcInvalidRequest, "\"method\" must be a string: the name of a command", codeOnly(ErrorInvalidRequest, "method", "a string: the name of a command"));
        }
        const Json* params = jsonFind(request, "params");
        const Json none = nullptr;
        if(params != nullptr && !params->is_object() && !params->is_null())
        {
            return makeError(id, RpcInvalidRequest, "\"params\" must be an object of named parameters", codeOnly(ErrorInvalidRequest, "params", "an object of named parameters"));
        }

        const CommandOutcome outcome = mRegistry.Execute(mSession, method, params != nullptr ? *params : none);
        if(!hasId)
        {
            //a notification: executed, never answered
            return nullptr;
        }
        Json data = makeErrorData(method, outcome);
        switch(outcome.Status)
        {
        case CommandStatus::OK:
        {
            Json response = Json::object();
            response["jsonrpc"] = "2.0";
            response["id"] = id;
            response["result"] = outcome.Result;
            return response;
        }
        case CommandStatus::UNKNOWN_COMMAND:
            return makeError(id, RpcMethodNotFound, outcome.Error, std::move(data));
        case CommandStatus::INVALID_PARAMS:
            return makeError(id, RpcInvalidParams, outcome.Error, std::move(data));
        case CommandStatus::FAILED:
            return makeError(id, RpcCommandFailed, outcome.Error, std::move(data));
        case CommandStatus::INTERNAL_ERROR:
            break;
        }
        return makeError(id, RpcInternalError, outcome.Error, std::move(data));
    }

    std::string RpcServer::HandleMessage(std::string_view message)
    {
        std::string error;
        const std::optional<Json> parsed = parseJson(message, error);
        if(!parsed)
        {
            return makeRpcError(RpcParseError, error, ErrorParse);
        }
        if(!parsed->is_array())
        {
            const Json response = HandleRequest(*parsed);
            return response.is_null() ? std::string() : toLine(response);
        }
        if(parsed->empty())
        {
            return makeRpcError(RpcInvalidRequest, "a batch must not be empty", ErrorInvalidRequest);
        }
        if(parsed->size() > MaxRpcBatch)
        {
            return makeRpcError(RpcInvalidRequest, "a batch has at most " + std::to_string(MaxRpcBatch) + " requests", ErrorInvalidRequest);
        }
        Json responses = Json::array();
        for(const Json& request : *parsed)
        {
            Json response = HandleRequest(request);
            if(!response.is_null())
            {
                responses.push_back(std::move(response));
            }
            if(mSession.IsQuitRequested())
            {
                //the rest of the batch is not executed after a request to quit
                break;
            }
        }
        return responses.empty() ? std::string() : toLine(responses);
    }

    std::string makeRpcError(int32_t code, std::string_view message, std::string_view errorCode)
    {
        return toLine(makeError(nullptr, code, message, codeOnly(errorCode)));
    }

    Json makeErrorData(std::string_view command, const CommandOutcome& outcome)
    {
        Json data = Json::object();
        //the name came from the request: echo a bounded part of it
        data["command"] = std::string(command.substr(0, 64));
        data["code"] = outcome.Code;
        if(!outcome.Path.empty() || outcome.Status == CommandStatus::INVALID_PARAMS)
        {
            data["path"] = outcome.Path;
        }
        if(!outcome.Expected.empty())
        {
            data["expected"] = outcome.Expected;
        }
        if(outcome.HasGiven)
        {
            data["given"] = outcome.Given;
        }
        return data;
    }

    const std::vector<ErrorCodeInfo>& getErrorCodeTable()
    {
        static const std::vector<ErrorCodeInfo> table = {
            {ErrorParse, RpcParseError, "The line is not JSON (or not UTF-8, or nested deeper than 128 levels). The response's id is null."},
            {ErrorInvalidRequest, RpcInvalidRequest, "The message is JSON but no request: not an object, \"jsonrpc\" is not \"2.0\", \"method\" is not a string, \"id\" is not a string, number or null, \"params\" is not an object, an empty batch or one of more than 1000 requests. `path` names the member where one is at fault."},
            {ErrorMessageTooLarge, RpcInvalidRequest, "The line is longer than the transport takes (16 MiB). It was not stored; the next line is read as usual."},
            {ErrorTooManyClients, RpcServerBusy, "The socket has its 8 clients. The connection is closed after this response."},
            {ErrorUnknownCommand, RpcMethodNotFound, "There is no command of that name. `command.list` and `agent.describe_commands` list them."},
            {ErrorInvalidParams, RpcInvalidParams, "A parameter does not fit the command: a wrong type, a value outside its range, a name of something that does not exist, a member the command does not have, a required one that is missing. `path` names the parameter, `expected` says what the command takes there, `given` repeats what was sent (absent for a missing parameter). Nothing was changed."},
            {ErrorCommandFailed, RpcCommandFailed, "The command could not do what was asked; the message says why. Nothing was changed."},
            {ErrorUnsavedChanges, RpcCommandFailed, "The document has unsaved changes and the command would lose them: save first, or send \"discard\": true."},
            {ErrorNoRun, RpcCommandFailed, "The command needs a simulation run and there is none: `sim.start` or `sim.run` begins one."},
            {ErrorRunFailed, RpcCommandFailed, "The run has failed and cannot continue: `sim.status` has the reason; `sim.reset` or `sim.start` begins again."},
            {ErrorNoResults, RpcCommandFailed, "The command reads results and there are none: run a simulation or `results.load` a file."},
            {ErrorNeedsFrames, RpcCommandFailed, "The command draws frames and the program cannot: there is no graphics device, or the command was sent from inside a frame."},
            {ErrorFile, RpcCommandFailed, "A file could not be read or written. `path` names the parameter that holds the file's name."},
            {ErrorOutsideSandbox, RpcCommandFailed, "The program was started with --sandbox-dir and the file the parameter at `path` names lies outside that directory."},
            {ErrorPanelRemoved, RpcCommandFailed, "The panel at `path` was removed from the editor (the run strip: its controls are in the main toolbar and the status bar). The message says where its controls are now. Nothing was changed."},
            {ErrorInternal, RpcInternalError, "A fault inside the program (an exception caught at the boundary). Nothing was changed; the log has the details."},
        };
        return table;
    }

    uint64_t serveLines(RpcServer& server, const EditorSession& session, std::istream& input, std::ostream& output, uint64_t maxLineBytes)
    {
        uint64_t handled = 0;
        std::string line;
        std::streambuf* buffer = input.rdbuf();
        bool ended = buffer == nullptr;
        while(!ended && !session.IsQuitRequested())
        {
            //one line, without storing more than the limit: the rest of a longer line is read and dropped
            line.clear();
            bool tooLong = false;
            while(true)
            {
                const std::streambuf::int_type next = buffer->sbumpc();
                if(std::streambuf::traits_type::eq_int_type(next, std::streambuf::traits_type::eof()))
                {
                    ended = true;
                    break;
                }
                const char character = std::streambuf::traits_type::to_char_type(next);
                if(character == '\n')
                {
                    break;
                }
                if(line.size() < maxLineBytes)
                {
                    line += character;
                }
                else
                {
                    tooLong = true;
                }
            }
            if(!line.empty() && line.back() == '\r')
            {
                line.pop_back();
            }
            if(line.find_first_not_of(" \t") == std::string::npos && !tooLong)
            {
                continue;
            }
            const std::string response = tooLong ? makeRpcError(RpcInvalidRequest, "the line is longer than " + std::to_string(maxLineBytes) + " bytes", ErrorMessageTooLarge) : server.HandleMessage(line);
            handled++;
            if(!response.empty())
            {
                output << response << '\n';
                output.flush();
            }
        }
        return handled;
    }
}
