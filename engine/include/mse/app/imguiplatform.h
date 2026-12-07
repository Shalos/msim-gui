#pragma once

#include <cstdint>
#include <string>

#include <imgui.h>

#include "mse/core/events.h"
#include "mse/core/keycodes.h"
#include "mse/core/window.h"

namespace mse
{
    // The ImGui key for a key code; ImGuiKey_None for KeyCode::UNKNOWN.
    ImGuiKey toImGuiKey(KeyCode key);

    // Dear ImGui platform back end of the application: it passes the application's events to ImGui and gives ImGui
    // the display size, the time step, the mouse cursor and the clipboard. It works on events only, so a windowed
    // and a headless application drive ImGui the same way. Without a window the clipboard is a string in memory and
    // the cursor is not shown.
    class ImGuiPlatform
    {
        public:
        // Needs a current ImGui context. window is nullptr in headless mode.
        explicit ImGuiPlatform(Window* window);
        ~ImGuiPlatform();
        ImGuiPlatform(const ImGuiPlatform&) = delete;
        ImGuiPlatform& operator=(const ImGuiPlatform&) = delete;

        void OnEvent(const Event& event);
        // Sets the display size in pixels and the time step of the frame; call before ImGui::NewFrame. A time step
        // that is not positive is replaced by 1/60 s (ImGui requires a positive one).
        void BeginFrame(uint32_t width, uint32_t height, double deltaSeconds);
        // Shows the mouse cursor ImGui asks for; call after ImGui::Render.
        void UpdateCursor();

        // The system clipboard with a window; otherwise what SetClipboardText stored.
        const std::string& GetClipboardText();
        void SetClipboardText(const std::string& text);

        private:
        Window* mWindow;
        // Clipboard of headless mode, and the buffer that keeps the text returned to ImGui alive.
        std::string mClipboard;
        bool mControlDown[2] = {};
        bool mShiftDown[2] = {};
        bool mAltDown[2] = {};
        bool mSuperDown[2] = {};
    };
}
