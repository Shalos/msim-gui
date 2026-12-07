#include "eventlog.h"

#include <algorithm>
#include <cmath>

#include "mse/editor/session.h"

namespace mse::editor
{
    namespace
    {
        Json scriptErrorData(const ScriptError& error, std::string_view source)
        {
            Json data = Json::object();
            data["source"] = std::string(source);
            //not "kind": events.poll writes the event's own members beside the event's kind
            data["error_kind"] = std::string(getScriptErrorKindName(error.Kind));
            data["script"] = cutText(error.Script, 256);
            data["entity_name"] = cutText(error.EntityName, 256);
            data["function"] = cutText(error.Function, 256);
            data["file"] = cutText(error.File, 256);
            data["line"] = error.Line;
            data["message"] = cutText(error.Message, EventLog::MaxTextBytes);
            return data;
        }
    }

    std::span<const std::string_view> getEventKinds()
    {
        static constexpr std::string_view Kinds[] = {EventKindLog, EventKindRun, EventKindScriptError, EventKindDocument};
        return Kinds;
    }

    std::string cutText(std::string_view text, uint64_t bytes)
    {
        if(text.size() <= bytes)
        {
            return std::string(text);
        }
        uint64_t length = bytes;
        while(length > 0 && (static_cast<uint8_t>(text[length]) & 0xc0) == 0x80)
        {
            --length;
        }
        return std::string(text.substr(0, length)) + "... (" + std::to_string(text.size()) + " bytes)";
    }

    void EventLog::Add(std::string_view kind, Json data)
    {
        const std::lock_guard<std::mutex> lock(mMutex);
        EditorEvent event;
        event.Sequence = mNext++;
        event.Kind = std::string(kind);
        event.Data = std::move(data);
        if(mEvents.size() >= Capacity)
        {
            mEvents.pop_front();
        }
        mEvents.push_back(std::move(event));
    }

    void EventLog::Observe(const EditorSession& session)
    {
        const SimRunner& runner = session.GetSimRunner();
        const std::string runState(getSimStateName(runner.GetState()));
        const uint64_t documentSerial = session.GetUndoStack().GetDocumentSerial();
        const std::string path = session.GetPath().string();
        const bool modified = session.IsModified();
        const ScriptError& scriptError = session.GetScriptError();
        const std::string scriptText = scriptError.Kind == ScriptErrorKind::NONE ? std::string() : formatScriptError(scriptError);
        const std::shared_ptr<ScriptRun>& scripts = session.GetScriptRun();
        const std::string runScriptText = scripts != nullptr && scripts->GetError().Kind != ScriptErrorKind::NONE ? formatScriptError(scripts->GetError()) : std::string();
        if(!mObserved)
        {
            //the state the program starts with is no event
            mObserved = true;
            mRunState = runState;
            mDocumentSerial = documentSerial;
            mPath = path;
            mModified = modified;
            mScriptError = scriptText;
            mRunScriptError = runScriptText;
            return;
        }
        if(runState != mRunState)
        {
            Json data = Json::object();
            data["state"] = runState;
            data["previous"] = mRunState;
            data["time"] = std::isfinite(runner.GetTime()) ? Json(runner.GetTime()) : Json(nullptr);
            data["steps"] = runner.GetStepCount();
            data["failure"] = runner.GetError().empty() ? Json(nullptr) : Json(cutText(runner.GetError(), MaxTextBytes));
            mRunState = runState;
            Add(EventKindRun, std::move(data));
        }
        if(runScriptText != mRunScriptError)
        {
            mRunScriptError = runScriptText;
            if(!runScriptText.empty())
            {
                Add(EventKindScriptError, scriptErrorData(scripts->GetError(), "run"));
            }
        }
        if(scriptText != mScriptError)
        {
            mScriptError = scriptText;
            if(!scriptText.empty())
            {
                Add(EventKindScriptError, scriptErrorData(scriptError, "script.run"));
            }
        }
        if(documentSerial != mDocumentSerial || path != mPath || modified != mModified)
        {
            Json data = Json::object();
            data["path"] = path.empty() ? Json(nullptr) : Json(cutText(path, 1024));
            data["modified"] = modified;
            data["entities"] = session.GetScene().GetEntityCount();
            //what changed: the content (an edit, undo, redo, another document), the file it belongs to, or only
            //whether it is saved
            data["content_changed"] = documentSerial != mDocumentSerial;
            data["file_changed"] = path != mPath;
            mDocumentSerial = documentSerial;
            mPath = path;
            mModified = modified;
            Add(EventKindDocument, std::move(data));
        }
    }

    uint64_t EventLog::GetNextSequence() const
    {
        const std::lock_guard<std::mutex> lock(mMutex);
        return mNext;
    }

    uint64_t EventLog::GetOldestSequence() const
    {
        const std::lock_guard<std::mutex> lock(mMutex);
        return mEvents.empty() ? mNext : mEvents.front().Sequence;
    }

    std::vector<EditorEvent> EventLog::Read(uint64_t after, uint32_t max, const std::vector<std::string>& kinds, uint64_t& last, uint64_t& dropped) const
    {
        const std::lock_guard<std::mutex> lock(mMutex);
        std::vector<EditorEvent> events;
        const uint64_t oldest = mEvents.empty() ? mNext : mEvents.front().Sequence;
        //a number from the future (another program's, or a mistake) reads nothing and is put right by `last`
        after = std::min(after, mNext - 1);
        dropped = after + 1 < oldest ? oldest - after - 1 : 0;
        last = std::max(after, oldest - 1);
        for(const EditorEvent& event : mEvents)
        {
            if(event.Sequence <= after)
            {
                continue;
            }
            if(events.size() >= max)
            {
                break;
            }
            last = event.Sequence;
            bool wanted = kinds.empty();
            for(const std::string& kind : kinds)
            {
                wanted = wanted || kind == event.Kind;
            }
            if(wanted)
            {
                events.push_back(event);
            }
        }
        return events;
    }

    EventLogSink::EventLogSink(EventLog& log)
        : mLog(log)
    {
    }

    void EventLogSink::Write(const LogMessage& message)
    {
        Json data = Json::object();
        data["level"] = std::string(getLogLevelName(message.Level));
        data["category"] = cutText(message.Category, 64);
        data["message"] = cutText(message.Text, EventLog::MaxTextBytes);
        mLog.Add(EventKindLog, std::move(data));
    }
}
