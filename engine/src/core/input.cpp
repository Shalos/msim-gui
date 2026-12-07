#include "input.h"

namespace mse
{
    namespace
    {
        // Index of a key in the state tables, or KeyCodeCount if the key has no entry.
        uint32_t getKeyIndex(KeyCode key)
        {
            const uint32_t index = static_cast<uint32_t>(key);
            return index > 0 && index < KeyCodeCount ? index : KeyCodeCount;
        }

        uint32_t getButtonIndex(MouseButton button)
        {
            const uint32_t index = static_cast<uint32_t>(button);
            return index < MouseButtonCount ? index : MouseButtonCount;
        }
    }

    void Input::BeginFrame()
    {
        mKeyPressed.fill(false);
        mKeyReleased.fill(false);
        mButtonPressed.fill(false);
        mButtonReleased.fill(false);
        mMouseDeltaX = 0.0f;
        mMouseDeltaY = 0.0f;
        mScrollX = 0.0f;
        mScrollY = 0.0f;
    }

    void Input::OnEvent(const Event& event)
    {
        switch(event.Type)
        {
        case EventType::KEY:
        {
            const uint32_t index = getKeyIndex(event.Key);
            if(index == KeyCodeCount)
            {
                break;
            }
            if(event.Pressed && !mKeyDown[index])
            {
                mKeyPressed[index] = true;
            }
            if(!event.Pressed && mKeyDown[index])
            {
                mKeyReleased[index] = true;
            }
            mKeyDown[index] = event.Pressed;
            break;
        }
        case EventType::MOUSE_BUTTON:
        {
            const uint32_t index = getButtonIndex(event.Button);
            if(index == MouseButtonCount)
            {
                break;
            }
            if(event.Pressed && !mButtonDown[index])
            {
                mButtonPressed[index] = true;
            }
            if(!event.Pressed && mButtonDown[index])
            {
                mButtonReleased[index] = true;
            }
            mButtonDown[index] = event.Pressed;
            break;
        }
        case EventType::MOUSE_MOVE:
        {
            if(mHasMousePosition)
            {
                mMouseDeltaX += event.X - mMouseX;
                mMouseDeltaY += event.Y - mMouseY;
            }
            mMouseX = event.X;
            mMouseY = event.Y;
            mHasMousePosition = true;
            break;
        }
        case EventType::MOUSE_SCROLL:
        {
            mScrollX += event.X;
            mScrollY += event.Y;
            break;
        }
        case EventType::WINDOW_FOCUS:
        {
            if(!event.Focused)
            {
                Reset();
            }
            break;
        }
        default:
            break;
        }
    }

    void Input::Reset()
    {
        for(uint32_t i = 0; i < KeyCodeCount; ++i)
        {
            if(mKeyDown[i])
            {
                mKeyReleased[i] = true;
            }
        }
        for(uint32_t i = 0; i < MouseButtonCount; ++i)
        {
            if(mButtonDown[i])
            {
                mButtonReleased[i] = true;
            }
        }
        mKeyDown.fill(false);
        mButtonDown.fill(false);
    }

    bool Input::IsKeyDown(KeyCode key) const
    {
        const uint32_t index = getKeyIndex(key);
        return index != KeyCodeCount && mKeyDown[index];
    }

    bool Input::WasKeyPressed(KeyCode key) const
    {
        const uint32_t index = getKeyIndex(key);
        return index != KeyCodeCount && mKeyPressed[index];
    }

    bool Input::WasKeyReleased(KeyCode key) const
    {
        const uint32_t index = getKeyIndex(key);
        return index != KeyCodeCount && mKeyReleased[index];
    }

    bool Input::IsMouseButtonDown(MouseButton button) const
    {
        const uint32_t index = getButtonIndex(button);
        return index != MouseButtonCount && mButtonDown[index];
    }

    bool Input::WasMouseButtonPressed(MouseButton button) const
    {
        const uint32_t index = getButtonIndex(button);
        return index != MouseButtonCount && mButtonPressed[index];
    }

    bool Input::WasMouseButtonReleased(MouseButton button) const
    {
        const uint32_t index = getButtonIndex(button);
        return index != MouseButtonCount && mButtonReleased[index];
    }

    float Input::GetMouseX() const
    {
        return mMouseX;
    }

    float Input::GetMouseY() const
    {
        return mMouseY;
    }

    float Input::GetMouseDeltaX() const
    {
        return mMouseDeltaX;
    }

    float Input::GetMouseDeltaY() const
    {
        return mMouseDeltaY;
    }

    float Input::GetScrollX() const
    {
        return mScrollX;
    }

    float Input::GetScrollY() const
    {
        return mScrollY;
    }
}
