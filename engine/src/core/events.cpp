#include "events.h"

namespace mse
{
    Event Event::WindowClose()
    {
        Event event;
        event.Type = EventType::WINDOW_CLOSE;
        return event;
    }

    Event Event::WindowResize(uint32_t width, uint32_t height)
    {
        Event event;
        event.Type = EventType::WINDOW_RESIZE;
        event.Width = width;
        event.Height = height;
        return event;
    }

    Event Event::WindowFocus(bool focused)
    {
        Event event;
        event.Type = EventType::WINDOW_FOCUS;
        event.Focused = focused;
        return event;
    }

    Event Event::KeyChange(KeyCode key, bool pressed, uint8_t modifiers, bool repeat)
    {
        Event event;
        event.Type = EventType::KEY;
        event.Key = key;
        event.Pressed = pressed;
        event.Modifiers = modifiers;
        event.Repeat = repeat;
        return event;
    }

    Event Event::Text(uint32_t codepoint)
    {
        Event event;
        event.Type = EventType::TEXT;
        event.Codepoint = codepoint;
        return event;
    }

    Event Event::MouseMove(float x, float y)
    {
        Event event;
        event.Type = EventType::MOUSE_MOVE;
        event.X = x;
        event.Y = y;
        return event;
    }

    Event Event::MouseButtonChange(MouseButton button, bool pressed, uint8_t modifiers)
    {
        Event event;
        event.Type = EventType::MOUSE_BUTTON;
        event.Button = button;
        event.Pressed = pressed;
        event.Modifiers = modifiers;
        return event;
    }

    Event Event::MouseScroll(float x, float y)
    {
        Event event;
        event.Type = EventType::MOUSE_SCROLL;
        event.X = x;
        event.Y = y;
        return event;
    }

    void EventQueue::Push(const Event& event)
    {
        mEvents.push_back(event);
    }

    bool EventQueue::Pop(Event& event)
    {
        if(mEvents.empty())
        {
            return false;
        }
        event = mEvents.front();
        mEvents.pop_front();
        return true;
    }

    uint32_t EventQueue::GetCount() const
    {
        return static_cast<uint32_t>(mEvents.size());
    }

    void EventQueue::Clear()
    {
        mEvents.clear();
    }
}
