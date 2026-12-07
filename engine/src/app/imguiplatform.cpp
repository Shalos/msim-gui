#include "imguiplatform.h"

namespace mse
{
    namespace
    {
        const char* getClipboardText(ImGuiContext*)
        {
            ImGuiPlatform* platform = static_cast<ImGuiPlatform*>(ImGui::GetPlatformIO().Platform_ClipboardUserData);
            return platform != nullptr ? platform->GetClipboardText().c_str() : "";
        }

        void setClipboardText(ImGuiContext*, const char* text)
        {
            ImGuiPlatform* platform = static_cast<ImGuiPlatform*>(ImGui::GetPlatformIO().Platform_ClipboardUserData);
            if(platform != nullptr)
            {
                platform->SetClipboardText(text != nullptr ? text : "");
            }
        }

        CursorShape toCursorShape(ImGuiMouseCursor cursor)
        {
            switch(cursor)
            {
            case ImGuiMouseCursor_TextInput:
                return CursorShape::TEXT_INPUT;
            case ImGuiMouseCursor_ResizeAll:
                return CursorShape::RESIZE_ALL;
            case ImGuiMouseCursor_ResizeNS:
                return CursorShape::RESIZE_NS;
            case ImGuiMouseCursor_ResizeEW:
                return CursorShape::RESIZE_EW;
            case ImGuiMouseCursor_ResizeNESW:
                return CursorShape::RESIZE_NESW;
            case ImGuiMouseCursor_ResizeNWSE:
                return CursorShape::RESIZE_NWSE;
            case ImGuiMouseCursor_Hand:
                return CursorShape::HAND;
            case ImGuiMouseCursor_NotAllowed:
                return CursorShape::NOT_ALLOWED;
            case ImGuiMouseCursor_None:
                return CursorShape::HIDDEN;
            default:
                return CursorShape::ARROW;
            }
        }
    }

    ImGuiKey toImGuiKey(KeyCode key)
    {
        const uint32_t code = static_cast<uint32_t>(key);
        // The three contiguous ranges of both enumerations.
        if(key >= KeyCode::A && key <= KeyCode::Z)
        {
            return static_cast<ImGuiKey>(ImGuiKey_A + static_cast<int32_t>(code - static_cast<uint32_t>(KeyCode::A)));
        }
        if(key >= KeyCode::D0 && key <= KeyCode::D9)
        {
            return static_cast<ImGuiKey>(ImGuiKey_0 + static_cast<int32_t>(code - static_cast<uint32_t>(KeyCode::D0)));
        }
        if(key >= KeyCode::F1 && key <= KeyCode::F12)
        {
            return static_cast<ImGuiKey>(ImGuiKey_F1 + static_cast<int32_t>(code - static_cast<uint32_t>(KeyCode::F1)));
        }
        if(key >= KeyCode::KP_0 && key <= KeyCode::KP_9)
        {
            return static_cast<ImGuiKey>(ImGuiKey_Keypad0 + static_cast<int32_t>(code - static_cast<uint32_t>(KeyCode::KP_0)));
        }
        switch(key)
        {
        case KeyCode::SPACE:
            return ImGuiKey_Space;
        case KeyCode::APOSTROPHE:
            return ImGuiKey_Apostrophe;
        case KeyCode::COMMA:
            return ImGuiKey_Comma;
        case KeyCode::MINUS:
            return ImGuiKey_Minus;
        case KeyCode::PERIOD:
            return ImGuiKey_Period;
        case KeyCode::SLASH:
            return ImGuiKey_Slash;
        case KeyCode::SEMICOLON:
            return ImGuiKey_Semicolon;
        case KeyCode::EQUAL:
            return ImGuiKey_Equal;
        case KeyCode::LEFT_BRACKET:
            return ImGuiKey_LeftBracket;
        case KeyCode::BACKSLASH:
            return ImGuiKey_Backslash;
        case KeyCode::RIGHT_BRACKET:
            return ImGuiKey_RightBracket;
        case KeyCode::GRAVE_ACCENT:
            return ImGuiKey_GraveAccent;
        case KeyCode::ESCAPE:
            return ImGuiKey_Escape;
        case KeyCode::ENTER:
            return ImGuiKey_Enter;
        case KeyCode::TAB:
            return ImGuiKey_Tab;
        case KeyCode::BACKSPACE:
            return ImGuiKey_Backspace;
        case KeyCode::INSERT:
            return ImGuiKey_Insert;
        case KeyCode::DELETE:
            return ImGuiKey_Delete;
        case KeyCode::RIGHT:
            return ImGuiKey_RightArrow;
        case KeyCode::LEFT:
            return ImGuiKey_LeftArrow;
        case KeyCode::DOWN:
            return ImGuiKey_DownArrow;
        case KeyCode::UP:
            return ImGuiKey_UpArrow;
        case KeyCode::PAGE_UP:
            return ImGuiKey_PageUp;
        case KeyCode::PAGE_DOWN:
            return ImGuiKey_PageDown;
        case KeyCode::HOME:
            return ImGuiKey_Home;
        case KeyCode::END:
            return ImGuiKey_End;
        case KeyCode::CAPS_LOCK:
            return ImGuiKey_CapsLock;
        case KeyCode::SCROLL_LOCK:
            return ImGuiKey_ScrollLock;
        case KeyCode::NUM_LOCK:
            return ImGuiKey_NumLock;
        case KeyCode::PRINT_SCREEN:
            return ImGuiKey_PrintScreen;
        case KeyCode::PAUSE:
            return ImGuiKey_Pause;
        case KeyCode::KP_DECIMAL:
            return ImGuiKey_KeypadDecimal;
        case KeyCode::KP_DIVIDE:
            return ImGuiKey_KeypadDivide;
        case KeyCode::KP_MULTIPLY:
            return ImGuiKey_KeypadMultiply;
        case KeyCode::KP_SUBTRACT:
            return ImGuiKey_KeypadSubtract;
        case KeyCode::KP_ADD:
            return ImGuiKey_KeypadAdd;
        case KeyCode::KP_ENTER:
            return ImGuiKey_KeypadEnter;
        case KeyCode::KP_EQUAL:
            return ImGuiKey_KeypadEqual;
        case KeyCode::LEFT_SHIFT:
            return ImGuiKey_LeftShift;
        case KeyCode::LEFT_CONTROL:
            return ImGuiKey_LeftCtrl;
        case KeyCode::LEFT_ALT:
            return ImGuiKey_LeftAlt;
        case KeyCode::LEFT_SUPER:
            return ImGuiKey_LeftSuper;
        case KeyCode::RIGHT_SHIFT:
            return ImGuiKey_RightShift;
        case KeyCode::RIGHT_CONTROL:
            return ImGuiKey_RightCtrl;
        case KeyCode::RIGHT_ALT:
            return ImGuiKey_RightAlt;
        case KeyCode::RIGHT_SUPER:
            return ImGuiKey_RightSuper;
        case KeyCode::MENU:
            return ImGuiKey_Menu;
        default:
            return ImGuiKey_None;
        }
    }

    ImGuiPlatform::ImGuiPlatform(Window* window)
        : mWindow(window)
    {
        ImGuiIO& io = ImGui::GetIO();
        io.BackendPlatformName = window != nullptr ? "mse window" : "mse headless";
        if(window != nullptr)
        {
            io.BackendFlags |= ImGuiBackendFlags_HasMouseCursors;
        }
        ImGuiPlatformIO& platformIo = ImGui::GetPlatformIO();
        platformIo.Platform_ClipboardUserData = this;
        platformIo.Platform_GetClipboardTextFn = &getClipboardText;
        platformIo.Platform_SetClipboardTextFn = &setClipboardText;
    }

    ImGuiPlatform::~ImGuiPlatform()
    {
        if(ImGui::GetCurrentContext() == nullptr)
        {
            return;
        }
        ImGuiIO& io = ImGui::GetIO();
        io.BackendPlatformName = nullptr;
        io.BackendFlags &= ~ImGuiBackendFlags_HasMouseCursors;
        ImGuiPlatformIO& platformIo = ImGui::GetPlatformIO();
        platformIo.Platform_ClipboardUserData = nullptr;
        platformIo.Platform_GetClipboardTextFn = nullptr;
        platformIo.Platform_SetClipboardTextFn = nullptr;
    }

    void ImGuiPlatform::OnEvent(const Event& event)
    {
        ImGuiIO& io = ImGui::GetIO();
        switch(event.Type)
        {
        case EventType::WINDOW_FOCUS:
            io.AddFocusEvent(event.Focused);
            break;
        case EventType::KEY:
        {
            // The modifier state follows the modifier keys themselves. The Modifiers field of other keys is added,
            // so an injected "S with control" works without separate control key events.
            bool isModifier = true;
            switch(event.Key)
            {
            case KeyCode::LEFT_CONTROL:
                mControlDown[0] = event.Pressed;
                break;
            case KeyCode::RIGHT_CONTROL:
                mControlDown[1] = event.Pressed;
                break;
            case KeyCode::LEFT_SHIFT:
                mShiftDown[0] = event.Pressed;
                break;
            case KeyCode::RIGHT_SHIFT:
                mShiftDown[1] = event.Pressed;
                break;
            case KeyCode::LEFT_ALT:
                mAltDown[0] = event.Pressed;
                break;
            case KeyCode::RIGHT_ALT:
                mAltDown[1] = event.Pressed;
                break;
            case KeyCode::LEFT_SUPER:
                mSuperDown[0] = event.Pressed;
                break;
            case KeyCode::RIGHT_SUPER:
                mSuperDown[1] = event.Pressed;
                break;
            default:
                isModifier = false;
                break;
            }
            const uint8_t extra = isModifier ? uint8_t{0} : event.Modifiers;
            io.AddKeyEvent(ImGuiMod_Ctrl, mControlDown[0] || mControlDown[1] || (extra & ModifierControl) != 0);
            io.AddKeyEvent(ImGuiMod_Shift, mShiftDown[0] || mShiftDown[1] || (extra & ModifierShift) != 0);
            io.AddKeyEvent(ImGuiMod_Alt, mAltDown[0] || mAltDown[1] || (extra & ModifierAlt) != 0);
            io.AddKeyEvent(ImGuiMod_Super, mSuperDown[0] || mSuperDown[1] || (extra & ModifierSuper) != 0);
            const ImGuiKey key = toImGuiKey(event.Key);
            if(key != ImGuiKey_None)
            {
                io.AddKeyEvent(key, event.Pressed);
            }
            break;
        }
        case EventType::TEXT:
            io.AddInputCharacter(event.Codepoint);
            break;
        case EventType::MOUSE_MOVE:
            io.AddMousePosEvent(event.X, event.Y);
            break;
        case EventType::MOUSE_BUTTON:
            io.AddMouseButtonEvent(static_cast<int32_t>(event.Button), event.Pressed);
            break;
        case EventType::MOUSE_SCROLL:
            io.AddMouseWheelEvent(event.X, event.Y);
            break;
        default:
            break;
        }
    }

    void ImGuiPlatform::BeginFrame(uint32_t width, uint32_t height, double deltaSeconds)
    {
        ImGuiIO& io = ImGui::GetIO();
        io.DisplaySize = ImVec2(static_cast<float>(width), static_cast<float>(height));
        io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);
        io.DeltaTime = deltaSeconds > 0.0 ? static_cast<float>(deltaSeconds) : 1.0f / 60.0f;
    }

    void ImGuiPlatform::UpdateCursor()
    {
        const ImGuiIO& io = ImGui::GetIO();
        if(mWindow == nullptr || (io.ConfigFlags & ImGuiConfigFlags_NoMouseCursorChange) != 0)
        {
            return;
        }
        mWindow->SetCursorShape(io.MouseDrawCursor ? CursorShape::HIDDEN : toCursorShape(ImGui::GetMouseCursor()));
    }

    const std::string& ImGuiPlatform::GetClipboardText()
    {
        if(mWindow != nullptr)
        {
            mClipboard = mWindow->GetClipboardText();
        }
        return mClipboard;
    }

    void ImGuiPlatform::SetClipboardText(const std::string& text)
    {
        mClipboard = text;
        if(mWindow != nullptr)
        {
            mWindow->SetClipboardText(text);
        }
    }
}
