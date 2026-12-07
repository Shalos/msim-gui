#pragma once

#include <cstdint>
#include <string>

#include "mse/core/events.h"
#include "mse/core/input.h"
#include "mse/core/uuid.h"
#include "mse/render/image.h"

namespace mse::editor
{
    // Most frames one request may ask for, and the longest it may take: every wait of a command for frames is
    // bounded by both (a faulty frame loop must not keep a request from being answered).
    inline constexpr uint32_t MaxFramesPerRequest = 600;
    inline constexpr double MaxFrameSecondsPerRequest = 60.0;

    // What a pick found under a pixel of the viewport.
    struct PickResult
    {
        // False: nothing there (the background, the grid).
        bool Hit = false;
        // The entity whose mesh or glyph is under the pixel.
        Uuid Entity;
    };

    // What commands need from the program that draws frames: the commands that inject input, list what a frame
    // showed, take screenshots or pick in the viewport run frames through it and are answered after them. A
    // session without one (a program without a graphics device, a unit test) refuses those commands with a clear
    // message; everything else works without it.
    //
    // Frames are run between requests, never from inside a frame: every function that draws returns false with
    // the reason when it is called while a frame is being built (from a panel).
    class FrameHost
    {
        public:
        virtual ~FrameHost() = default;

        // Draws `count` frames now (at most MaxFramesPerRequest, and no longer than MaxFrameSecondsPerRequest:
        // then it returns false). Events posted before are handled by the first of them.
        virtual bool RunFrames(uint32_t count, std::string& error) = 0;
        // Queues an input event for the next frame, as if the window had produced it.
        virtual void PostEvent(const Event& event) = 0;
        // Draws one frame and returns its finished picture (the whole frame with the user interface).
        virtual bool CaptureFrame(Image& image, std::string& error) = 0;
        // The viewport's picture of the scene as the last frame drew it, without the user interface.
        virtual bool CaptureViewport(Image& image, std::string& error) = 0;
        // What is under the pixel (x, y) of the viewport's picture (origin top left) in the last frame.
        virtual bool Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error) = 0;
        // The layout of the windows as text (Dear ImGui's settings), for the preferences.
        virtual std::string GetLayout() = 0;
        // The keyboard and mouse state of the frames, for the scripts of a run (input.*); nullptr if there is none
        // (no frame was drawn yet, or the host draws none). It lives as long as the host: the session ends a run
        // that reads it before its frame host goes (EditorSession::SetFrameHost).
        virtual const Input* GetInput()
        {
            return nullptr;
        }
        // True for a program that draws frames all the time (a window): a playing run advances there without any
        // request. False where frames are drawn only when a command asks for them.
        virtual bool DrawsOwnFrames() const
        {
            return false;
        }
        // The sample counts of multisampling the graphics device offers (VkSampleCountFlags: the bit of a count is the
        // count; DeviceManager::GetSampleCounts); 0 where there is no device.
        virtual uint32_t GetSampleCounts() const
        {
            return 0;
        }
    };
}
