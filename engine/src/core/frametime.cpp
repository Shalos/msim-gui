#include "frametime.h"

#include <chrono>

namespace mse
{
    double getMonotonicSeconds()
    {
        static const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    }

    void FrameTimer::SetFixedDelta(double step)
    {
        mFixedDelta = step > 0.0 ? step : 0.0;
    }

    double FrameTimer::GetFixedDelta() const
    {
        return mFixedDelta;
    }

    const FrameTime& FrameTimer::Tick()
    {
        if(!mStarted)
        {
            mStarted = true;
            mStartSeconds = getMonotonicSeconds();
            mFrameTime.Seconds = 0.0;
            mFrameTime.DeltaSeconds = mFixedDelta;
            mFrameTime.FrameIndex = 0;
            return mFrameTime;
        }

        ++mFrameTime.FrameIndex;
        if(mFixedDelta > 0.0)
        {
            mFrameTime.DeltaSeconds = mFixedDelta;
            mFrameTime.Seconds = static_cast<double>(mFrameTime.FrameIndex) * mFixedDelta;
        }
        else
        {
            const double seconds = getMonotonicSeconds() - mStartSeconds;
            mFrameTime.DeltaSeconds = seconds - mFrameTime.Seconds;
            mFrameTime.Seconds = seconds;
        }
        return mFrameTime;
    }

    const FrameTime& FrameTimer::GetFrameTime() const
    {
        return mFrameTime;
    }

    void FrameTimer::Reset()
    {
        mFrameTime = FrameTime();
        mStarted = false;
    }
}
