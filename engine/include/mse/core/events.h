#pragma once

#include <cstdint>
#include <deque>

#include "mse/core/keycodes.h"

namespace mse
{
    enum class EventType : uint8_t
    {
        NONE,
        WINDOW_CLOSE,
        // Width, Height: new framebuffer size in pixels.
        WINDOW_RESIZE,
        // Focused.
        WINDOW_FOCUS,
        // Key, Pressed, Repeat, Modifiers.
        KEY,
        // Codepoint: one Unicode character of text input.
        TEXT,
        // X, Y: cursor position in framebuffer pixels, origin top left.
        MOUSE_MOVE,
        // Button, Pressed, Modifiers.
        MOUSE_BUTTON,
        // X, Y: scroll offset (Y > 0 scrolls up).
        MOUSE_SCROLL
    };

    // One input or window event. Which fields are meaningful depends on Type (see EventType). Events from the window
    // and events injected in headless mode are the same objects and take the same path through the application.
    struct Event
    {
        EventType Type = EventType::NONE;
        // Set by a layer to stop the event from reaching the layers below it.
        bool Handled = false;
        bool Pressed = false;
        bool Repeat = false;
        bool Focused = false;
        uint8_t Modifiers = 0;
        KeyCode Key = KeyCode::UNKNOWN;
        MouseButton Button = MouseButton::LEFT;
        uint32_t Codepoint = 0;
        uint32_t Width = 0;
        uint32_t Height = 0;
        float X = 0.0f;
        float Y = 0.0f;

        static Event WindowClose();
        static Event WindowResize(uint32_t width, uint32_t height);
        static Event WindowFocus(bool focused);
        static Event KeyChange(KeyCode key, bool pressed, uint8_t modifiers = 0, bool repeat = false);
        static Event Text(uint32_t codepoint);
        static Event MouseMove(float x, float y);
        static Event MouseButtonChange(MouseButton button, bool pressed, uint8_t modifiers = 0);
        static Event MouseScroll(float x, float y);
    };

    // First-in first-out queue of events waiting for the next frame.
    class EventQueue
    {
        public:
        void Push(const Event& event);
        // Removes the oldest event into `event`. Returns false if the queue is empty.
        bool Pop(Event& event);
        uint32_t GetCount() const;
        void Clear();

        private:
        std::deque<Event> mEvents;
    };
}
