#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>

#include "mse/core/json.h"
#include "mse/core/log.h"

// Events for agents: what happened in the editor since a client last asked - log lines, changes of the run's state,
// script errors, changes of the document. A client polls (the command events.poll with the number of the last event
// it has seen); the editor never sends anything on its own. Polling was chosen over notifications pushed to a
// connection because a client that does not read can then never hold anything up, a response is the only thing a
// transport ever writes (one mechanism to bound, on the socket, on standard output and under the Model Context
// Protocol alike), and a client that was away sees from the numbers exactly how many events it lost.
namespace mse::editor
{
    class EditorSession;

    // The kinds of events: a log line, a change of the run's state, a failure of a script, a change of the document.
    inline constexpr std::string_view EventKindLog = "log";
    inline constexpr std::string_view EventKindRun = "run";
    inline constexpr std::string_view EventKindScriptError = "script_error";
    inline constexpr std::string_view EventKindDocument = "document";
    // Every kind, in that order: what events.poll's schema offers and the tests enumerate.
    std::span<const std::string_view> getEventKinds();

    struct EditorEvent
    {
        // Counts from 1 in the order the events happened; never reused.
        uint64_t Sequence = 0;
        // One of getEventKinds.
        std::string Kind;
        // The event's own members (an object).
        Json Data;
    };

    class EventLog
    {
        public:
        // Events kept; when one more happens the oldest goes (and counts as dropped for whoever had not read it).
        static constexpr uint32_t Capacity = 4096;
        // Longest text of one event (a log line, a message), in bytes: longer text is cut.
        static constexpr uint32_t MaxTextBytes = 2000;

        // Adds an event. Thread-safe (a log line may come from any thread).
        void Add(std::string_view kind, Json data);
        // Compares the session with what was seen at the last call and adds an event for each difference: the
        // run's state ("run"), a failure of a script ("script_error"), the document or its file ("document").
        // The registry calls it after every command, so every change has its event - states that came and went
        // inside one command are seen as their outcome.
        void Observe(const EditorSession& session);

        // The number the next event gets; one more than the newest.
        uint64_t GetNextSequence() const;
        // The number of the oldest event kept (GetNextSequence if none is kept).
        uint64_t GetOldestSequence() const;
        // Copies the events with a number above `after`, oldest first, at most `max`, only those of the kinds named
        // if `kinds` is not empty. `last`: the number of the last event looked at (returned or filtered out), to be
        // passed as `after` next time. `dropped`: events above `after` that are gone.
        std::vector<EditorEvent> Read(uint64_t after, uint32_t max, const std::vector<std::string>& kinds, uint64_t& last, uint64_t& dropped) const;

        private:
        mutable std::mutex mMutex;
        std::deque<EditorEvent> mEvents;  // bounded by Capacity
        uint64_t mNext = 1;
        // What Observe saw last.
        bool mObserved = false;
        std::string mRunState;
        uint64_t mDocumentSerial = 0;
        std::string mPath;
        bool mModified = false;
        std::string mScriptError;
        std::string mRunScriptError;
    };

    // Cuts text to at most `bytes` bytes at the start of a character and marks the cut.
    std::string cutText(std::string_view text, uint64_t bytes);

    // A log sink that turns every log line into an event of kind "log" (level, category, message).
    class EventLogSink : public LogSink
    {
        public:
        // The log must outlive the sink's time in Log's list.
        explicit EventLogSink(EventLog& log);
        void Write(const LogMessage& message) override;

        private:
        EventLog& mLog;
    };
}
