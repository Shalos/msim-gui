#pragma once

#include <cstdint>
#include <format>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace mse
{
    enum class LogLevel : uint8_t
    {
        TRACE,
        DEBUG,
        INFO,
        WARN,
        ERROR,
        OFF
    };

    // Name of a level as written by the sinks: "trace", "debug", "info", "warn", "error", "off".
    std::string_view getLogLevelName(LogLevel level);

    struct LogMessage
    {
        LogLevel Level = LogLevel::INFO;
        std::string Category;
        std::string Text;
        // Seconds since the first use of the log (with Log::SetFixedClock: the message's position in thousandths of a
        // second), and the position of the message in the order of all messages.
        double Seconds = 0.0;
        uint64_t Sequence = 0;
    };

    // "[   1.234] warn  category: text"
    std::string formatLogMessage(const LogMessage& message);

    // Receives every message at or above the log level. Write is called with the log locked: one call at a time.
    class LogSink
    {
        public:
        virtual ~LogSink() = default;

        virtual void Write(const LogMessage& message) = 0;
    };

    // Writes formatted messages to standard error.
    class ConsoleLogSink : public LogSink
    {
        public:
        void Write(const LogMessage& message) override;
    };

    // Keeps the newest messages in memory: the editor's console panel reads it, and tests use it to capture output.
    class MemoryLogSink : public LogSink
    {
        public:
        explicit MemoryLogSink(uint32_t capacity = 4096);

        void Write(const LogMessage& message) override;

        // Copies of the stored messages, oldest first.
        std::vector<LogMessage> GetMessages() const;
        uint32_t GetCount() const;
        // Number of stored messages of one level.
        uint32_t GetCount(LogLevel level) const;
        // Total number of messages received, including those dropped because the capacity was reached.
        uint64_t GetTotalCount() const;
        // True if a stored message contains the text.
        bool Contains(std::string_view text) const;
        void Clear();

        private:
        mutable std::mutex mMutex;
        std::vector<LogMessage> mMessages;
        uint32_t mCapacity;
        uint32_t mStart = 0;
        uint64_t mTotalCount = 0;
    };

    // Appends formatted messages to a text file. IsOpen reports whether the file could be opened.
    class FileLogSink : public LogSink
    {
        public:
        explicit FileLogSink(const std::string& path);
        ~FileLogSink() override;

        bool IsOpen() const;
        void Write(const LogMessage& message) override;

        private:
        struct Impl;
        std::unique_ptr<Impl> mImpl;
    };

    // The process-wide log. With no sink added, messages go to standard error, so early errors are never lost.
    class Log
    {
        public:
        static void SetLevel(LogLevel level);
        static LogLevel GetLevel();

        static void AddSink(std::shared_ptr<LogSink> sink);
        static void RemoveSink(const std::shared_ptr<LogSink>& sink);
        static void RemoveAllSinks();

        static void Write(LogLevel level, std::string_view category, std::string_view text);

        // A clock that does not depend on the time a run takes: every message's Seconds is its Sequence / 1000. For
        // runs whose output must be the same every time (the pictures of the documentation: msim-editor
        // --fixed-log-clock); off by default.
        static void SetFixedClock(bool fixed);
        static bool IsFixedClock();

        // Number of messages written at WARN and at ERROR level since the start of the process.
        static uint64_t GetWarningCount();
        static uint64_t GetErrorCount();
    };

    template <typename... Args>
    void logTrace(std::string_view category, std::format_string<Args...> format, Args&&... args)
    {
        if(Log::GetLevel() <= LogLevel::TRACE)
        {
            Log::Write(LogLevel::TRACE, category, std::format(format, std::forward<Args>(args)...));
        }
    }

    template <typename... Args>
    void logDebug(std::string_view category, std::format_string<Args...> format, Args&&... args)
    {
        if(Log::GetLevel() <= LogLevel::DEBUG)
        {
            Log::Write(LogLevel::DEBUG, category, std::format(format, std::forward<Args>(args)...));
        }
    }

    template <typename... Args>
    void logInfo(std::string_view category, std::format_string<Args...> format, Args&&... args)
    {
        if(Log::GetLevel() <= LogLevel::INFO)
        {
            Log::Write(LogLevel::INFO, category, std::format(format, std::forward<Args>(args)...));
        }
    }

    template <typename... Args>
    void logWarn(std::string_view category, std::format_string<Args...> format, Args&&... args)
    {
        if(Log::GetLevel() <= LogLevel::WARN)
        {
            Log::Write(LogLevel::WARN, category, std::format(format, std::forward<Args>(args)...));
        }
    }

    template <typename... Args>
    void logError(std::string_view category, std::format_string<Args...> format, Args&&... args)
    {
        if(Log::GetLevel() <= LogLevel::ERROR)
        {
            Log::Write(LogLevel::ERROR, category, std::format(format, std::forward<Args>(args)...));
        }
    }
}
