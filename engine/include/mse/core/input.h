#pragma once

#include <array>
#include <cstdint>

#include "mse/core/events.h"
#include "mse/core/keycodes.h"

namespace mse
{
    // Current state of keyboard and mouse, built from the events of each frame. The application calls BeginFrame and
    // then OnEvent for every event of the frame; layers query the state in OnUpdate.
    class Input
    {
        public:
        // Forgets what happened during the last frame (pressed/released edges, scroll and mouse movement).
        void BeginFrame();
        void OnEvent(const Event& event);
        // Releases everything, e.g. when the window loses focus.
        void Reset();

        bool IsKeyDown(KeyCode key) const;
        // True during the frame in which the key went down / up.
        bool WasKeyPressed(KeyCode key) const;
        bool WasKeyReleased(KeyCode key) const;

        bool IsMouseButtonDown(MouseButton button) const;
        bool WasMouseButtonPressed(MouseButton button) const;
        bool WasMouseButtonReleased(MouseButton button) const;

        // Cursor position in framebuffer pixels, its change during this frame, and the scroll offset of this frame.
        float GetMouseX() const;
        float GetMouseY() const;
        float GetMouseDeltaX() const;
        float GetMouseDeltaY() const;
        float GetScrollX() const;
        float GetScrollY() const;

        private:
        std::array<bool, KeyCodeCount> mKeyDown = {};
        std::array<bool, KeyCodeCount> mKeyPressed = {};
        std::array<bool, KeyCodeCount> mKeyReleased = {};
        std::array<bool, MouseButtonCount> mButtonDown = {};
        std::array<bool, MouseButtonCount> mButtonPressed = {};
        std::array<bool, MouseButtonCount> mButtonReleased = {};
        float mMouseX = 0.0f;
        float mMouseY = 0.0f;
        float mMouseDeltaX = 0.0f;
        float mMouseDeltaY = 0.0f;
        float mScrollX = 0.0f;
        float mScrollY = 0.0f;
        bool mHasMousePosition = false;
    };
}
