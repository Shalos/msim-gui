#include "log.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>

namespace mse
{
    namespace
    {
        struct LogState
        {
            std::mutex Mutex;
            std::vector<std::shared_ptr<LogSink>> Sinks;
            std::atomic<LogLevel> Level = LogLevel::INFO;
            std::atomic<uint64_t> WarningCount = 0;
            std::atomic<uint64_t> ErrorCount = 0;
            std::atomic<bool> FixedClock = false;
            uint64_t Sequence = 0;
            std::chrono::steady_clock::time_point Start = std::chrono::steady_clock::now();
        };

        // Function-local so that logging works during the construction and destruction of other statics.
        LogState& getState()
        {
            static LogState* state = new LogState();
            return *state;
        }

        void writeToStandardError(const LogMessage& message)
        {
            const std::string line = formatLogMessage(message) + "\n";
            std::fwrite(line.data(), 1, line.size(), stderr);
            std::fflush(stderr);
        }
    }

    std::string_view getLogLevelName(LogLevel level)
    {
        switch(level)
        {
        case LogLevel::TRACE:
            return "trace";
        case LogLevel::DEBUG:
            return "debug";
        case LogLevel::INFO:
            return "info";
        case LogLevel::WARN:
            return "warn";
        case LogLevel::ERROR:
            return "error";
        case LogLevel::OFF:
            return "off";
        }
        return "unknown";
    }

    std::string formatLogMessage(const LogMessage& message)
    {
        return std::format("[{:9.3f}] {:<5} {}: {}", message.Seconds, getLogLevelName(message.Level), message.Category, message.Text);
    }

    void ConsoleLogSink::Write(const LogMessage& message)
    {
        writeToStandardError(message);
    }

    MemoryLogSink::MemoryLogSink(uint32_t capacity) : mCapacity(std::max<uint32_t>(capacity, 1))
    {
    }

    void MemoryLogSink::Write(const LogMessage& message)
    {
        std::lock_guard<std::mutex> lock(mMutex);
        if(mMessages.size() < mCapacity)
        {
            mMessages.push_back(message);
        }
        else
        {
            mMessages[mStart] = message;
            mStart = (mStart + 1) % mCapacity;
        }
        ++mTotalCount;
    }

    std::vector<LogMessage> MemoryLogSink::GetMessages() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        std::vector<LogMessage> messages;
        messages.reserve(mMessages.size());
        for(uint32_t i = 0; i < mMessages.size(); ++i)
        {
            messages.push_back(mMessages[(mStart + i) % mMessages.size()]);
        }
        return messages;
    }

    uint32_t MemoryLogSink::GetCount() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return static_cast<uint32_t>(mMessages.size());
    }

    uint32_t MemoryLogSink::GetCount(LogLevel level) const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return static_cast<uint32_t>(std::count_if(mMessages.begin(), mMessages.end(), [level](const LogMessage& message)
                                                   {
                                                       return message.Level == level;
                                                   }));
    }

    uint64_t MemoryLogSink::GetTotalCount() const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return mTotalCount;
    }

    bool MemoryLogSink::Contains(std::string_view text) const
    {
        std::lock_guard<std::mutex> lock(mMutex);
        return std::any_of(mMessages.begin(), mMessages.end(), [text](const LogMessage& message)
                           {
                               return message.Text.find(text) != std::string::npos;
                           });
    }

    void MemoryLogSink::Clear()
    {
        std::lock_guard<std::mutex> lock(mMutex);
        mMessages.clear();
        mStart = 0;
    }

    struct FileLogSink::Impl
    {
        std::ofstream Stream;
    };

    FileLogSink::FileLogSink(const std::string& path) : mImpl(std::make_unique<Impl>())
    {
        mImpl->Stream.open(path, std::ios::out | std::ios::app | std::ios::binary);
    }

    FileLogSink::~FileLogSink() = default;

    bool FileLogSink::IsOpen() const
    {
        return mImpl->Stream.is_open();
    }

    void FileLogSink::Write(const LogMessage& message)
    {
        if(mImpl->Stream.is_open())
        {
            mImpl->Stream << formatLogMessage(message) << '\n';
            mImpl->Stream.flush();
        }
    }

    void Log::SetLevel(LogLevel level)
    {
        getState().Level = level;
    }

    LogLevel Log::GetLevel()
    {
        return getState().Level;
    }

    void Log::AddSink(std::shared_ptr<LogSink> sink)
    {
        if(!sink)
        {
            return;
        }
        LogState& state = getState();
        std::lock_guard<std::mutex> lock(state.Mutex);
        state.Sinks.push_back(std::move(sink));
    }

    void Log::RemoveSink(const std::shared_ptr<LogSink>& sink)
    {
        LogState& state = getState();
        std::lock_guard<std::mutex> lock(state.Mutex);
        std::erase(state.Sinks, sink);
    }

    void Log::RemoveAllSinks()
    {
        LogState& state = getState();
        std::lock_guard<std::mutex> lock(state.Mutex);
        state.Sinks.clear();
    }

    void Log::Write(LogLevel level, std::string_view category, std::string_view text)
    {
        LogState& state = getState();
        if(level == LogLevel::OFF || level < state.Level)
        {
            return;
        }
        if(level == LogLevel::WARN)
        {
            ++state.WarningCount;
        }
        else if(level == LogLevel::ERROR)
        {
            ++state.ErrorCount;
        }

        LogMessage message;
        message.Level = level;
        message.Category = std::string(category);
        message.Text = std::string(text);

        std::lock_guard<std::mutex> lock(state.Mutex);
        message.Sequence = state.Sequence++;
        message.Seconds = state.FixedClock ? static_cast<double>(message.Sequence) / 1000.0 : std::chrono::duration<double>(std::chrono::steady_clock::now() - state.Start).count();
        if(state.Sinks.empty())
        {
            writeToStandardError(message);
            return;
        }
        for(const std::shared_ptr<LogSink>& sink : state.Sinks)
        {
            sink->Write(message);
        }
    }

    uint64_t Log::GetWarningCount()
    {
        return getState().WarningCount;
    }

    uint64_t Log::GetErrorCount()
    {
        return getState().ErrorCount;
    }

    void Log::SetFixedClock(bool fixed)
    {
        getState().FixedClock = fixed;
    }

    bool Log::IsFixedClock()
    {
        return getState().FixedClock;
    }
}
