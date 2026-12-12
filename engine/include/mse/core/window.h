#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "mse/core/events.h"

struct GLFWwindow;
struct GLFWcursor;

namespace mse
{
    struct WindowDesc
    {
        std::string Title = "mse";
        // Requested size in screen coordinates. The framebuffer can be larger on scaled displays.
        uint32_t Width = 1600;
        uint32_t Height = 900;
        bool Resizable = true;
        // Opens borderless fullscreen on the primary monitor when true (ignored in headless mode).
        bool Fullscreen = false;
    };

    enum class CursorShape : uint8_t
    {
        ARROW,
        TEXT_INPUT,
        RESIZE_ALL,
        RESIZE_NS,
        RESIZE_EW,
        RESIZE_NESW,
        RESIZE_NWSE,
        HAND,
        NOT_ALLOWED,
        HIDDEN
    };

    inline constexpr uint32_t CursorShapeCount = 10;

    // An operating system window (GLFW, X11 or Wayland) that turns its input into events. Only the windowed
    // application creates one; headless mode never touches GLFW or a display. One window at a time.
    class Window
    {
        public:
        // Opens the window. Its events are pushed into `events` during PollEvents. Returns nullptr (and logs the
        // reason) if no display is available or the window cannot be created.
        static std::unique_ptr<Window> Create(const WindowDesc& desc, EventQueue& events);
        ~Window();
        Window(const Window&) = delete;
        Window& operator=(const Window&) = delete;

        // Collects pending input. With `wait`, blocks until an event arrives (used while the window is minimized).
        void PollEvents(bool wait = false);

        // Framebuffer size in pixels: the size of the swapchain. Zero while the window is minimized.
        uint32_t GetFramebufferWidth() const;
        uint32_t GetFramebufferHeight() const;
        // Ratio of framebuffer pixels to the size the user interface was designed for (1 on a standard display).
        float GetContentScale() const;

        void SetTitle(const std::string& title);
        // Asks the window system for a new size in screen coordinates. The change arrives later as a WINDOW_RESIZE
        // event (a window manager may also refuse or alter it).
        void SetSize(uint32_t width, uint32_t height);
        void SetCursorShape(CursorShape shape);
        void SetClipboardText(const std::string& text);
        std::string GetClipboardText() const;

        // Vulkan instance extensions needed to create a surface for this window.
        std::vector<std::string> GetRequiredInstanceExtensions() const;
        // Creates a VkSurfaceKHR for the window. instance is a VkInstance; the return value is the surface handle, or 0
        // on failure. The types are opaque so that this header does not depend on Vulkan.
        uint64_t CreateSurface(void* instance);

        private:
        Window() = default;
        void UpdatePixelRatio();

        GLFWwindow* mWindow = nullptr;
        EventQueue* mEvents = nullptr;
        GLFWcursor* mCursors[CursorShapeCount] = {};
        CursorShape mCursorShape = CursorShape::ARROW;
        // Ratio of framebuffer pixels to screen coordinates, used to report cursor positions in pixels.
        float mPixelRatioX = 1.0f;
        float mPixelRatioY = 1.0f;
    };
}
