#pragma once

#include <cstdint>

namespace mse
{
    // Seconds on the monotonic clock since the first call in the process.
    double getMonotonicSeconds();

    struct FrameTime
    {
        // Time since the first frame and length of the last frame, in seconds; number of frames completed before.
        double Seconds = 0.0;
        double DeltaSeconds = 0.0;
        uint64_t FrameIndex = 0;
    };

    // Produces the FrameTime of each frame: from the monotonic clock, or advanced by a fixed step per frame. The fixed
    // step makes headless runs repeat exactly (animation and ImGui timing do not depend on how fast frames render).
    class FrameTimer
    {
        public:
        // step > 0: every frame advances by step seconds. step == 0: use the monotonic clock.
        void SetFixedDelta(double step);
        double GetFixedDelta() const;

        // Starts the next frame and returns its time. The first frame has DeltaSeconds == fixed step, or 0 on the clock.
        const FrameTime& Tick();
        const FrameTime& GetFrameTime() const;
        void Reset();

        private:
        FrameTime mFrameTime;
        double mFixedDelta = 0.0;
        double mStartSeconds = 0.0;
        bool mStarted = false;
    };
}
