// msimctl: talks to an editor that listens on a Unix domain socket (msim-editor --listen).
// One request per line of JSON-RPC 2.0 goes out, one response comes back; every wait has a bound (--timeout).
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
    #include <cstdio>
    #include <fcntl.h>
    #include <filesystem>
    #include <io.h>
    #include <system_error>

    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
    #include <windows.h>
    #include <shellapi.h>
    #undef ERROR
    #undef DELETE
#else
    #include <unistd.h>
#endif

#include "mse/core/json.h"
#include "mse/protocol/base64.h"
#include "mse/protocol/unixsocket.h"

#ifndef MSIMCTL_VERSION
    #define MSIMCTL_VERSION "unknown"
#endif

namespace
{
    using mse::Json;
#ifdef _WIN32
    std::wstring utf8ToWide(std::string_view text);
#endif

    // Exit statuses: what a script tests.
    constexpr int32_t ExitOk = 0;
    // The editor answered with an error: the command failed or was refused (or the run failed, for wait-for-run).
    constexpr int32_t ExitCommandError = 1;
    // The command line was wrong.
    constexpr int32_t ExitUsage = 2;
    // No editor could be reached, or the connection broke.
    constexpr int32_t ExitConnection = 3;
    // The time given with --timeout passed.
    constexpr int32_t ExitTimeout = 4;

    // Seconds a request may take unless --timeout says otherwise.
    constexpr double DefaultTimeoutSeconds = 60.0;
    // The longest single wait sent to the editor by wait-for-run (the editor's own bound is 60 s): short enough
    // that the client's timeout is kept to a few seconds.
    constexpr double WaitSliceSeconds = 5.0;
    // Pause between two polls of "events --follow" and between two tries of wait-ready (seconds).
    constexpr double PollSeconds = 0.2;

    const char* Usage = R"(usage: msimctl [options] <command> [arguments]

Talks to a running editor (msim-editor --listen PATH, or msimctl serve).

commands:
  call <method> [JSON | key=value ...]   execute one command; parameters as a JSON object or as key=value pairs
                                         (a value is JSON if it parses as JSON, otherwise a string; a.b=1 nests)
  list [group]                           the commands, one line each; with a group: with their parameters
  describe <method>                      one command in full: documentation, schemas, example
  batch <file.jsonl | ->                 execute the requests of a file, one per line: {"method": ..., "params": ...};
                                         one response per line; stops at the first error unless --keep-going
  describe-scene                         the model in one answer
  describe-results [object]              the results in numbers
  screenshot <target> <file>             a picture: frame, viewport, plot1 ... plot4, or an item's name
  wait-for-run                           wait until the run has finished (status 1 if it failed, 4 at the timeout)
  events [--after N] [--kinds a,b] [--follow]   what happened; --follow keeps asking until the timeout
  docs [name]                            the documents the editor serves; without a name: their list
  serve [editor options]                 start a headless editor on the socket (in the foreground: add & in a shell)
  wait-ready                             wait until an editor answers on the socket
  stop                                   end the editor (unsaved changes are lost)

options:
  --socket PATH      the socket file (default: $MSIMCTL_SOCKET, else the per-user socket the editor's
                     "--listen default" uses)
  --timeout SECONDS  longest wait for an answer, and for wait-for-run, wait-ready and events --follow (default 60)
  --json             print results as one line of JSON (default: text where the result has one, else indented JSON)
  --keep-going       batch: go on after an error
  --max-width N      screenshot: largest width in pixels
  --editor PATH      serve: the msim-editor program (default: $MSIM_EDITOR, else the one next to msimctl)
  --version, --help

exit status: 0 ok; 1 the editor answered with an error; 2 wrong command line; 3 no connection; 4 timeout
)";

    struct Options
    {
        std::string Socket;
        double Timeout = DefaultTimeoutSeconds;
        bool JsonOutput = false;
        bool KeepGoing = false;
        bool Follow = false;
        int64_t After = -1;
        int64_t MaxWidth = 0;
        std::string Kinds;
        std::string Editor;
        std::vector<std::string> Arguments;
    };

    double secondsSince(std::chrono::steady_clock::time_point start)
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }

    std::string compact(const Json& value)
    {
        std::string text;
        mse::formatJson(value, mse::JsonStyle::COMPACT, text);
        return text;
    }

    // One connection to the editor and the requests on it.
    class Session
    {
        public:
        explicit Session(const Options& options)
            : mOptions(options), mStart(std::chrono::steady_clock::now())
        {
        }

        // Returns ExitOk, or the status to end with after printing why.
        int32_t Connect()
        {
            std::string path = mOptions.Socket;
            std::string error;
            if(path.empty() && !mse::protocol::getDefaultSocketPath(false, path, error))
            {
                std::cerr << "msimctl: " << error << std::endl;
                return ExitConnection;
            }
            mPath = path;
            // a busy editor may not accept at once: the wait is part of --timeout
            bool timedOut = false;
            if(!mClient.Connect(path, error, std::max(GetRemaining(), 0.1), &timedOut))
            {
                std::cerr << "msimctl: " << error << std::endl;
                return timedOut ? ExitTimeout : ExitConnection;
            }
            return ExitOk;
        }

        const std::string& GetPath() const
        {
            return mPath;
        }

        // Seconds left of --timeout, counted from the start of the program.
        double GetRemaining() const
        {
            return mOptions.Timeout - secondsSince(mStart);
        }

        // Sends a request and waits for its response. Returns ExitOk with `result`, ExitCommandError with `error`
        // (the response's error object), or ExitConnection / ExitTimeout after printing why.
        int32_t Request(const std::string& method, const Json& params, Json& result, Json& error)
        {
            Json request = Json::object();
            request["jsonrpc"] = "2.0";
            request["id"] = ++mNextId;
            request["method"] = method;
            request["params"] = params.is_null() ? Json::object() : params;
            const double remaining = std::max(GetRemaining(), 0.0);
            // an editor that refuses the connection (too many clients) writes its error line and closes: the send
            // may fail, and the line is still there to read
            const bool sent = mClient.SendLine(compact(request), remaining);
            while(true)
            {
                std::string line;
                const mse::protocol::ReceiveStatus status = mClient.ReceiveLine(line, sent ? std::max(GetRemaining(), 0.0) : std::min(std::max(GetRemaining(), 0.0), 1.0));
                if(!sent && status != mse::protocol::ReceiveStatus::LINE)
                {
                    std::cerr << "msimctl: the request could not be sent: the editor does not take it, or the connection is gone" << std::endl;
                    return ExitConnection;
                }
                if(status == mse::protocol::ReceiveStatus::TIMEOUT)
                {
                    std::cerr << "msimctl: no answer within " << mOptions.Timeout << " s (--timeout)" << std::endl;
                    return ExitTimeout;
                }
                if(status != mse::protocol::ReceiveStatus::LINE)
                {
                    std::cerr << "msimctl: " << (status == mse::protocol::ReceiveStatus::CLOSED ? "the editor closed the connection" : status == mse::protocol::ReceiveStatus::TOO_LONG ? "the answer is longer than this program takes"
                                                                                                                                                                                        : "the connection failed")
                              << std::endl;
                    return ExitConnection;
                }
                std::string parseError;
                const std::optional<Json> response = mse::parseJson(line, parseError);
                if(!response.has_value())
                {
                    std::cerr << "msimctl: the editor's answer is not JSON: " << parseError << std::endl;
                    return ExitConnection;
                }
                const Json* id = mse::jsonFind(*response, "id");
                int64_t number = 0;
                if(const Json* failure = mse::jsonFind(*response, "error"))
                {
                    //an error without this request's id is about the connection (too many clients)
                    error = *failure;
                    return ExitCommandError;
                }
                if(id == nullptr || !mse::jsonToInt(*id, number) || number != mNextId)
                {
                    //not the answer to this request: ignored
                    continue;
                }
                const Json* value = mse::jsonFind(*response, "result");
                result = value != nullptr ? *value : Json::object();
                return ExitOk;
            }
        }

        private:
        const Options& mOptions;
        std::chrono::steady_clock::time_point mStart;
        mse::protocol::LineClient mClient;
        std::string mPath;
        int64_t mNextId = 0;
    };

    void printError(const std::string& method, const Json& error, bool json)
    {
        if(json)
        {
            Json wrapped = Json::object();
            wrapped["error"] = error;
            std::cout << compact(wrapped) << std::endl;
        }
        std::string message;
        std::string code;
        std::string path;
        std::string expected;
        if(const Json* member = mse::jsonFind(error, "message"))
        {
            mse::jsonToString(*member, message);
        }
        const Json* data = mse::jsonFind(error, "data");
        if(data != nullptr)
        {
            if(const Json* member = mse::jsonFind(*data, "code"))
            {
                mse::jsonToString(*member, code);
            }
            if(const Json* member = mse::jsonFind(*data, "path"))
            {
                mse::jsonToString(*member, path);
            }
            if(const Json* member = mse::jsonFind(*data, "expected"))
            {
                mse::jsonToString(*member, expected);
            }
        }
        std::cerr << "msimctl: " << method << ": error" << (code.empty() ? "" : " (" + code + ")") << ": " << message << std::endl;
        if(!path.empty())
        {
            std::cerr << "  parameter: " << path << std::endl;
        }
        if(!expected.empty() && message.find(expected) == std::string::npos)
        {
            std::cerr << "  expected: " << expected << std::endl;
        }
        if(data != nullptr)
        {
            if(const Json* given = mse::jsonFind(*data, "given"))
            {
                std::cerr << "  given: " << compact(*given) << std::endl;
            }
        }
    }

    void printResult(const Json& result, bool json)
    {
        if(json)
        {
            std::cout << compact(result) << std::endl;
            return;
        }
        std::string text;
        const Json* member = mse::jsonFind(result, "text");
        if(member != nullptr && mse::jsonToString(*member, text))
        {
            std::cout << text;
            if(text.empty() || text.back() != '\n')
            {
                std::cout << std::endl;
            }
            return;
        }
        mse::formatJson(result, mse::JsonStyle::PRETTY, text);
        std::cout << text;
        std::cout.flush();
    }

    // Parameters from the command line: one JSON object, or key=value pairs. Returns false with the reason.
    bool readParams(const std::vector<std::string>& arguments, uint64_t first, Json& params, std::string& error)
    {
        params = Json::object();
        if(first >= arguments.size())
        {
            return true;
        }
        if(arguments.size() == first + 1 && !arguments[first].empty() && arguments[first][0] == '{')
        {
            std::optional<Json> value = mse::parseJson(arguments[first], error);
            if(!value.has_value() || !value->is_object())
            {
                error = "the parameters are not a JSON object: " + (error.empty() ? arguments[first] : error);
                return false;
            }
            params = std::move(*value);
            return true;
        }
        for(uint64_t i = first; i < arguments.size(); ++i)
        {
            const uint64_t equals = arguments[i].find('=');
            if(equals == std::string::npos || equals == 0)
            {
                error = "'" + arguments[i] + "' is not key=value (or give all parameters as one JSON object)";
                return false;
            }
            const std::string text = arguments[i].substr(equals + 1);
            std::string ignored;
            std::optional<Json> value = mse::parseJson(text, ignored);
            Json parsed = value.has_value() ? std::move(*value) : Json(text);
            //a.b=1 is {"a": {"b": 1}}
            Json* target = &params;
            std::string key = arguments[i].substr(0, equals);
            uint64_t dot = key.find('.');
            while(dot != std::string::npos)
            {
                const std::string part = key.substr(0, dot);
                if(mse::jsonFind(*target, part) == nullptr || !(*target)[part].is_object())
                {
                    (*target)[part] = Json::object();
                }
                target = &(*target)[part];
                key = key.substr(dot + 1);
                dot = key.find('.');
            }
            (*target)[key] = std::move(parsed);
        }
        return true;
    }

    int32_t usageError(const std::string& message)
    {
        std::cerr << "msimctl: " << message << std::endl
                  << "Try 'msimctl --help'." << std::endl;
        return ExitUsage;
    }

    // call, and the commands that are one call with fixed parameters.
    int32_t callAndPrint(const Options& options, const std::string& method, const Json& params)
    {
        Session session(options);
        int32_t status = session.Connect();
        if(status != ExitOk)
        {
            return status;
        }
        Json result;
        Json error;
        status = session.Request(method, params, result, error);
        if(status == ExitCommandError)
        {
            printError(method, error, options.JsonOutput);
        }
        else if(status == ExitOk)
        {
            printResult(result, options.JsonOutput);
        }
        return status;
    }

    int32_t runBatch(const Options& options, const std::string& file)
    {
        std::ifstream opened;
        if(file != "-")
        {
#ifdef _WIN32
            opened.open(std::filesystem::path(utf8ToWide(file)));
#else
            opened.open(file);
#endif
            if(!opened)
            {
                std::cerr << "msimctl: cannot read '" << file << "'" << std::endl;
                return ExitUsage;
            }
        }
        std::istream& input = file == "-" ? std::cin : opened;
        Session session(options);
        int32_t status = session.Connect();
        if(status != ExitOk)
        {
            return status;
        }
        int32_t worst = ExitOk;
        std::string line;
        uint64_t number = 0;
        while(std::getline(input, line))
        {
            ++number;
            if(line.find_first_not_of(" \t\r") == std::string::npos || line[line.find_first_not_of(" \t")] == '#')
            {
                continue;
            }
            std::string parseError;
            const std::optional<Json> request = mse::parseJson(line, parseError);
            std::string method;
            const Json* methodMember = request.has_value() ? mse::jsonFind(*request, "method") : nullptr;
            if(!request.has_value() || methodMember == nullptr || !mse::jsonToString(*methodMember, method))
            {
                std::cerr << "msimctl: " << file << ":" << number << ": not a request ({\"method\": ..., \"params\": ...})" << (parseError.empty() ? "" : ": " + parseError) << std::endl;
                return ExitUsage;
            }
            const Json* params = mse::jsonFind(*request, "params");
            Json result;
            Json error;
            status = session.Request(method, params != nullptr ? *params : Json::object(), result, error);
            if(status == ExitConnection || status == ExitTimeout)
            {
                return status;
            }
            if(status == ExitCommandError)
            {
                std::cerr << "msimctl: " << file << ":" << number << ":" << std::endl;
                printError(method, error, true);
                worst = ExitCommandError;
                if(!options.KeepGoing)
                {
                    return worst;
                }
                continue;
            }
            //one line per request, whatever the output mode: a batch's output is read by programs
            std::cout << compact(result) << std::endl;
        }
        return worst;
    }

    int32_t takeScreenshot(const Options& options, const std::string& target, const std::string& file)
    {
        Session session(options);
        int32_t status = session.Connect();
        if(status != ExitOk)
        {
            return status;
        }
        //the picture comes in the answer and is written here: the editor may run in another directory
        Json params = Json::object();
        params["target"] = target;
        params["inline"] = true;
        if(options.MaxWidth > 0)
        {
            params["max_width"] = options.MaxWidth;
        }
        Json result;
        Json error;
        status = session.Request("agent.screenshot", params, result, error);
        if(status == ExitCommandError)
        {
            printError("agent.screenshot", error, options.JsonOutput);
        }
        if(status != ExitOk)
        {
            return status;
        }
        std::string data;
        std::vector<uint8_t> bytes;
        const Json* member = mse::jsonFind(result, "data");
        if(member == nullptr || !mse::jsonToString(*member, data) || !mse::protocol::decodeBase64(data, bytes))
        {
            std::cerr << "msimctl: the editor's answer holds no picture" << std::endl;
            return ExitConnection;
        }
#ifdef _WIN32
        std::ofstream output(std::filesystem::path(utf8ToWide(file)), std::ios::binary);
#else
        std::ofstream output(file, std::ios::binary);
#endif
        output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));  // bytes as characters
        output.close();
        if(!output)
        {
            std::cerr << "msimctl: cannot write '" << file << "'" << std::endl;
            return ExitCommandError;
        }
        result.erase("data");
        result["path"] = file;
        printResult(result, options.JsonOutput);
        return ExitOk;
    }

    int32_t waitForRun(const Options& options)
    {
        Session session(options);
        int32_t status = session.Connect();
        if(status != ExitOk)
        {
            return status;
        }
        while(true)
        {
            const double remaining = session.GetRemaining();
            if(remaining <= 0.05)
            {
                std::cerr << "msimctl: the run did not finish within " << options.Timeout << " s (--timeout)" << std::endl;
                return ExitTimeout;
            }
            Json params = Json::object();
            //half of what is left, so that the editor's answer comes before this program's own timeout
            params["max_seconds"] = std::clamp(remaining / 2.0, 0.01, WaitSliceSeconds);
            Json result;
            Json error;
            status = session.Request("sim.wait", params, result, error);
            if(status == ExitCommandError)
            {
                printError("sim.wait", error, options.JsonOutput);
            }
            if(status != ExitOk)
            {
                return status;
            }
            std::string state;
            bool timedOut = false;
            if(const Json* member = mse::jsonFind(result, "state"))
            {
                mse::jsonToString(*member, state);
            }
            if(const Json* member = mse::jsonFind(result, "timed_out"))
            {
                mse::jsonToBool(*member, timedOut);
            }
            if(timedOut || state == "running")
            {
                continue;
            }
            printResult(result, options.JsonOutput);
            if(state == "finished")
            {
                return ExitOk;
            }
            std::cerr << "msimctl: the run is " << state << ", not finished" << std::endl;
            return ExitCommandError;
        }
    }

    int32_t showEvents(const Options& options)
    {
        Session session(options);
        int32_t status = session.Connect();
        if(status != ExitOk)
        {
            return status;
        }
        int64_t after = std::max<int64_t>(options.After, 0);
        while(true)
        {
            Json params = Json::object();
            params["after"] = after;
            if(!options.Kinds.empty())
            {
                Json kinds = Json::array();
                uint64_t start = 0;
                while(start <= options.Kinds.size())
                {
                    const uint64_t comma = std::min(options.Kinds.find(',', start), options.Kinds.size());
                    kinds.push_back(options.Kinds.substr(start, comma - start));
                    start = comma + 1;
                }
                params["kinds"] = std::move(kinds);
            }
            Json result;
            Json error;
            status = session.Request("events.poll", params, result, error);
            if(status == ExitCommandError)
            {
                printError("events.poll", error, options.JsonOutput);
            }
            if(status != ExitOk)
            {
                return status;
            }
            bool more = false;
            if(const Json* member = mse::jsonFind(result, "more"))
            {
                mse::jsonToBool(*member, more);
            }
            if(const Json* member = mse::jsonFind(result, "next"))
            {
                mse::jsonToInt(*member, after);
            }
            int64_t dropped = 0;
            if(const Json* member = mse::jsonFind(result, "dropped"))
            {
                mse::jsonToInt(*member, dropped);
            }
            if(dropped > 0)
            {
                std::cerr << "msimctl: " << dropped << " events were lost (older than the editor keeps)" << std::endl;
            }
            if(const Json* events = mse::jsonFind(result, "events"))
            {
                //one event per line
                for(const Json& event : *events)
                {
                    std::cout << compact(event) << std::endl;
                }
            }
            if(more)
            {
                continue;
            }
            if(!options.Follow)
            {
                return ExitOk;
            }
            if(session.GetRemaining() <= PollSeconds)
            {
                //following ends at the timeout: that is its bound, not a failure
                return ExitOk;
            }
            std::this_thread::sleep_for(std::chrono::duration<double>(PollSeconds));
        }
    }

    int32_t waitReady(const Options& options)
    {
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        std::string path = options.Socket;
        std::string error;
        while(true)
        {
            if(!options.Socket.empty() || mse::protocol::getDefaultSocketPath(false, path, error))
            {
                mse::protocol::LineClient client;
                std::string line;
                if(client.Connect(path, error, std::max(options.Timeout - secondsSince(start), 0.1)) && client.SendLine(R"({"jsonrpc":"2.0","id":1,"method":"app.version"})", 1.0) && client.ReceiveLine(line, std::max(options.Timeout - secondsSince(start), 0.1)) == mse::protocol::ReceiveStatus::LINE)
                {
                    if(!options.JsonOutput)
                    {
                        std::cout << "ready: " << path << std::endl;
                    }
                    else
                    {
                        std::cout << line << std::endl;
                    }
                    return ExitOk;
                }
            }
            if(secondsSince(start) + PollSeconds >= options.Timeout)
            {
                std::cerr << "msimctl: no editor answered on '" << path << "' within " << options.Timeout << " s: " << error << std::endl;
                return ExitTimeout;
            }
            std::this_thread::sleep_for(std::chrono::duration<double>(PollSeconds));
        }
    }

#ifdef _WIN32
    std::wstring utf8ToWide(std::string_view text)
    {
        if(text.empty())
        {
            return {};
        }
        const int length = static_cast<int>(text.size());
        int32_t needed = static_cast<int32_t>(::MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text.data(), length, nullptr, 0));
        uint32_t codePage = CP_UTF8;
        uint32_t flags = MB_ERR_INVALID_CHARS;
        if(needed <= 0 && ::GetLastError() == ERROR_NO_UNICODE_TRANSLATION)
        {
            codePage = CP_ACP;
            flags = 0;
            needed = static_cast<int32_t>(::MultiByteToWideChar(codePage, flags, text.data(), length, nullptr, 0));
        }
        if(needed <= 0)
        {
            return {};
        }
        std::wstring wide(static_cast<uint64_t>(needed), L'\0');
        if(::MultiByteToWideChar(codePage, flags, text.data(), length, wide.data(), needed) <= 0)
        {
            return {};
        }
        return wide;
    }

    std::string wideToUtf8(std::wstring_view wide)
    {
        if(wide.empty())
        {
            return {};
        }
        const int length = static_cast<int>(wide.size());
        const int32_t needed = static_cast<int32_t>(::WideCharToMultiByte(CP_UTF8, 0, wide.data(), length, nullptr, 0, nullptr, nullptr));
        if(needed <= 0)
        {
            return {};
        }
        std::string utf8(static_cast<uint64_t>(needed), '\0');
        if(::WideCharToMultiByte(CP_UTF8, 0, wide.data(), length, utf8.data(), needed, nullptr, nullptr) <= 0)
        {
            return {};
        }
        return utf8;
    }

    std::string getEnvUtf8(const wchar_t* name)
    {
        const wchar_t* value = ::_wgetenv(name);
        return value != nullptr ? wideToUtf8(value) : std::string();
    }

    std::vector<std::string> getCommandLineUtf8(int argc, char** argv)
    {
        std::vector<std::string> args;
        int wideCount = 0;
        LPWSTR* wideArgs = ::CommandLineToArgvW(::GetCommandLineW(), &wideCount);
        if(wideArgs != nullptr && wideCount > 0)
        {
            args.reserve(static_cast<uint64_t>(wideCount));
            for(int32_t i = 0; i < static_cast<int32_t>(wideCount); ++i)
            {
                args.push_back(wideToUtf8(wideArgs[i]));
            }
            ::LocalFree(wideArgs);
            return args;
        }
        if(wideArgs != nullptr)
        {
            ::LocalFree(wideArgs);
        }
        args.reserve(static_cast<uint64_t>(std::max(argc, 0)));
        for(int32_t i = 0; i < static_cast<int32_t>(argc); ++i)
        {
            args.push_back(wideToUtf8(utf8ToWide(argv[i])));
        }
        return args;
    }

    std::filesystem::path getSelfExecutablePath()
    {
        std::wstring buffer(260, L'\0');
        while(true)
        {
            const DWORD length = ::GetModuleFileNameW(nullptr, buffer.data(), static_cast<DWORD>(buffer.size()));
            if(length == 0)
            {
                return {};
            }
            if(length < buffer.size())
            {
                buffer.resize(length);
                return std::filesystem::path(buffer);
            }
            if(buffer.size() >= 32768)
            {
                return {};
            }
            buffer.resize(buffer.size() * 2);
        }
    }

    // Quotes one argument according to Windows CommandLineToArgvW / CRT parsing rules.
    std::string quoteWindowsArg(const std::string& argument)
    {
        if(!argument.empty() && argument.find_first_of(" \t\n\v\"") == std::string::npos)
        {
            return argument;
        }
        std::string quoted;
        quoted.push_back('"');
        uint64_t backslashes = 0;
        for(const char c : argument)
        {
            if(c == '\\')
            {
                ++backslashes;
            }
            else if(c == '"')
            {
                quoted.append(backslashes * 2 + 1, '\\');
                quoted.push_back('"');
                backslashes = 0;
            }
            else
            {
                quoted.append(backslashes, '\\');
                quoted.push_back(c);
                backslashes = 0;
            }
        }
        quoted.append(backslashes * 2, '\\');
        quoted.push_back('"');
        return quoted;
    }

    // While waiting on the child msim-editor in `msimctl serve`, ignore Ctrl-C / Ctrl-Break in this wrapper so
    // msim-editor can shut down cleanly, remove its socket file, and let us propagate its exit code.
    BOOL WINAPI onServeConsoleCtrl(DWORD ctrlType)
    {
        return ctrlType == CTRL_C_EVENT || ctrlType == CTRL_BREAK_EVENT ? TRUE : FALSE;
    }
#endif

    // serve: this process becomes the editor (or runs it to completion on Windows).
    int32_t serve(const Options& options, const std::string& self)
    {
        std::string editor = options.Editor;
        if(editor.empty())
        {
#ifdef _WIN32
            editor = getEnvUtf8(L"MSIM_EDITOR");
#else
            const char* named = std::getenv("MSIM_EDITOR");
            editor = named != nullptr ? named : "";
#endif
        }
#ifdef _WIN32
        if(editor.empty())
        {
            std::filesystem::path selfPath = getSelfExecutablePath();
            if(selfPath.empty() && !self.empty())
            {
                selfPath = std::filesystem::path(utf8ToWide(self));
            }
            const std::filesystem::path directory = selfPath.parent_path();
            std::error_code ec;
            for(const std::filesystem::path& candidate : {directory / L"msim-editor.exe", directory / L".." / L"editor" / L"msim-editor.exe"})
            {
                if(std::filesystem::is_regular_file(candidate, ec))
                {
                    editor = wideToUtf8(candidate.wstring());
                    break;
                }
            }
        }
        if(editor.empty())
        {
            editor = "msim-editor.exe";
        }
        std::vector<std::string> arguments = {editor, "--headless", "--listen", options.Socket.empty() ? "default" : options.Socket};
        for(uint64_t i = 1; i < options.Arguments.size(); ++i)
        {
            arguments.push_back(options.Arguments[i]);
        }
        std::string commandLine;
        for(uint64_t i = 0; i < arguments.size(); ++i)
        {
            if(i > 0)
            {
                commandLine.push_back(' ');
            }
            commandLine += quoteWindowsArg(arguments[i]);
        }
        std::wstring wideCommandLine = utf8ToWide(commandLine);
        STARTUPINFOW startup = {};
        startup.cb = sizeof(startup);
        PROCESS_INFORMATION process = {};
        if(::CreateProcessW(nullptr, wideCommandLine.data(), nullptr, nullptr, TRUE, 0, nullptr, nullptr, &startup, &process) == 0)
        {
            std::cerr << "msimctl: cannot start '" << editor << "' (--editor PATH or MSIM_EDITOR names the program)" << std::endl;
            return ExitConnection;
        }
        const BOOL ctrlInstalled = ::SetConsoleCtrlHandler(onServeConsoleCtrl, TRUE);
        ::WaitForSingleObject(process.hProcess, INFINITE);
        if(ctrlInstalled != 0)
        {
            ::SetConsoleCtrlHandler(onServeConsoleCtrl, FALSE);
        }
        DWORD exitCode = static_cast<DWORD>(ExitConnection);
        ::GetExitCodeProcess(process.hProcess, &exitCode);
        ::CloseHandle(process.hThread);
        ::CloseHandle(process.hProcess);
        return static_cast<int32_t>(exitCode);
#else
        if(editor.empty())
        {
            //next to this program, or where a build directory has it
            char buffer[4096];
            const int64_t length = ::readlink("/proc/self/exe", buffer, sizeof(buffer) - 1);
            std::string directory = length > 0 ? std::string(buffer, static_cast<uint64_t>(length)) : self;
            directory = directory.substr(0, directory.find_last_of('/') == std::string::npos ? 0 : directory.find_last_of('/'));
            for(const std::string& candidate : {directory + "/msim-editor", directory + "/../editor/msim-editor"})
            {
                if(::access(candidate.c_str(), X_OK) == 0)
                {
                    editor = candidate;
                    break;
                }
            }
        }
        if(editor.empty())
        {
            editor = "msim-editor";
        }
        std::vector<std::string> arguments = {editor, "--headless", "--listen", options.Socket.empty() ? "default" : options.Socket};
        for(uint64_t i = 1; i < options.Arguments.size(); ++i)
        {
            arguments.push_back(options.Arguments[i]);
        }
        std::vector<char*> pointers;
        pointers.reserve(arguments.size() + 1);
        for(std::string& argument : arguments)
        {
            pointers.push_back(argument.data());
        }
        pointers.push_back(nullptr);
        ::execvp(editor.c_str(), pointers.data());
        std::cerr << "msimctl: cannot start '" << editor << "' (--editor PATH or MSIM_EDITOR names the program)" << std::endl;
        return ExitConnection;
#endif
    }
}

int main(int argc, char** argv)
{
#ifdef _WIN32
    ::_setmode(::_fileno(stdin), _O_BINARY);
    ::_setmode(::_fileno(stdout), _O_BINARY);
    const std::vector<std::string> rawArgs = getCommandLineUtf8(argc, argv);
#else
    std::vector<std::string> rawArgs;
    rawArgs.reserve(static_cast<uint64_t>(std::max(argc, 0)));
    for(int32_t i = 0; i < static_cast<int32_t>(argc); ++i)
    {
        rawArgs.emplace_back(argv[i]);
    }
#endif
    mse::protocol::ignoreBrokenPipes();
    Options options;
#ifdef _WIN32
    options.Socket = getEnvUtf8(L"MSIMCTL_SOCKET");
#else
    const char* socket = std::getenv("MSIMCTL_SOCKET");
    options.Socket = socket != nullptr ? socket : "";
#endif
    bool serving = false;
    for(uint64_t i = 1; i < rawArgs.size(); ++i)
    {
        const std::string& argument = rawArgs[i];
        const auto value = [&](std::string& target)
        {
            if(i + 1 >= rawArgs.size())
            {
                return false;
            }
            target = rawArgs[++i];
            return true;
        };
        std::string text;
        if(serving && argument != "--socket" && argument != "--editor")
        {
            //everything after "serve" goes to the editor
            options.Arguments.push_back(argument);
        }
        else if(argument == "--help")
        {
            std::cout << Usage;
            return ExitOk;
        }
        else if(argument == "--version")
        {
            std::cout << "msimctl " << MSIMCTL_VERSION << std::endl;
            return ExitOk;
        }
        else if(argument == "--socket")
        {
            if(!value(options.Socket))
            {
                return usageError("--socket needs a path");
            }
        }
        else if(argument == "--editor")
        {
            if(!value(options.Editor))
            {
                return usageError("--editor needs a path");
            }
        }
        else if(argument == "--timeout" || argument == "--after" || argument == "--max-width")
        {
            char* end = nullptr;
            if(!value(text))
            {
                return usageError(argument + " needs a number");
            }
            const double number = std::strtod(text.c_str(), &end);
            if(end == text.c_str() || *end != '\0' || !(number >= 0.0) || number > 1.0e9)
            {
                return usageError(argument + " needs a number that is not negative");
            }
            if(argument == "--timeout")
            {
                if(!(number > 0.0) || number > 86400.0)
                {
                    return usageError("--timeout must be greater than 0 and at most 86400 seconds");
                }
                options.Timeout = number;
            }
            else if(argument == "--after")
            {
                options.After = static_cast<int64_t>(number);
            }
            else
            {
                options.MaxWidth = static_cast<int64_t>(number);
            }
        }
        else if(argument == "--kinds")
        {
            if(!value(options.Kinds))
            {
                return usageError("--kinds needs a list: log,run,script_error,document");
            }
        }
        else if(argument == "--json")
        {
            options.JsonOutput = true;
        }
        else if(argument == "--keep-going")
        {
            options.KeepGoing = true;
        }
        else if(argument == "--follow")
        {
            options.Follow = true;
        }
        else if(argument.size() > 2 && argument.rfind("--", 0) == 0 && options.Arguments.empty())
        {
            return usageError("there is no option '" + argument + "'");
        }
        else
        {
            options.Arguments.push_back(argument);
            serving = options.Arguments.size() == 1 && argument == "serve";
        }
    }
    if(options.Arguments.empty())
    {
        return usageError("a command is needed: call, list, describe, batch, describe-scene, describe-results, screenshot, wait-for-run, events, docs, serve, wait-ready, stop");
    }
    const std::string& command = options.Arguments[0];
    const uint64_t count = options.Arguments.size() - 1;
    Json params = Json::object();
    std::string error;
    if(command == "call")
    {
        if(count < 1)
        {
            return usageError("call needs the name of a command: msimctl call entity.list");
        }
        if(!readParams(options.Arguments, 2, params, error))
        {
            return usageError(error);
        }
        return callAndPrint(options, options.Arguments[1], params);
    }
    if(command == "list")
    {
        if(count > 1)
        {
            return usageError("list takes at most a group");
        }
        params["format"] = options.JsonOutput ? "json" : "text";
        if(count == 1)
        {
            params["group"] = options.Arguments[1];
        }
        return callAndPrint(options, "agent.describe_commands", params);
    }
    if(command == "describe")
    {
        if(count != 1)
        {
            return usageError("describe needs the name of a command: msimctl describe field.set");
        }
        params["command"] = options.Arguments[1];
        return callAndPrint(options, "agent.describe_commands", params);
    }
    if(command == "batch")
    {
        if(count != 1)
        {
            return usageError("batch needs a file of requests, or - for standard input");
        }
        return runBatch(options, options.Arguments[1]);
    }
    if(command == "describe-scene")
    {
        if(count != 0)
        {
            return usageError("describe-scene takes no arguments");
        }
        params["format"] = options.JsonOutput ? "json" : "text";
        return callAndPrint(options, "agent.describe_scene", params);
    }
    if(command == "describe-results")
    {
        if(count > 1)
        {
            return usageError("describe-results takes at most the name of an object");
        }
        params["format"] = options.JsonOutput ? "json" : "text";
        if(count == 1)
        {
            params["object"] = options.Arguments[1];
        }
        return callAndPrint(options, "agent.describe_results", params);
    }
    if(command == "screenshot")
    {
        if(count != 2)
        {
            return usageError("screenshot needs a target and a file: msimctl screenshot viewport picture.png");
        }
        return takeScreenshot(options, options.Arguments[1], options.Arguments[2]);
    }
    if(command == "wait-for-run")
    {
        return count == 0 ? waitForRun(options) : usageError("wait-for-run takes no arguments");
    }
    if(command == "events")
    {
        return count == 0 ? showEvents(options) : usageError("events takes only options: --after N, --kinds a,b, --follow");
    }
    if(command == "docs")
    {
        if(count > 1)
        {
            return usageError("docs takes at most the name of a document");
        }
        if(count == 1)
        {
            params["name"] = options.Arguments[1];
        }
        return callAndPrint(options, "agent.read_document", params);
    }
    if(command == "serve")
    {
        return serve(options, rawArgs.empty() ? std::string() : rawArgs[0]);
    }
    if(command == "wait-ready")
    {
        return count == 0 ? waitReady(options) : usageError("wait-ready takes no arguments");
    }
    if(command == "stop")
    {
        if(count != 0)
        {
            return usageError("stop takes no arguments");
        }
        params["discard"] = true;
        return callAndPrint(options, "app.quit", params);
    }
    return usageError("there is no command '" + command + "'");
}
