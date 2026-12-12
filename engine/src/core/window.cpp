#include "window.h"

#ifdef _WIN32
    #include <cstring>
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #ifndef NOGDI
        #define NOGDI
    #endif
#endif

#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>

#ifdef _WIN32
    #undef ERROR
    #undef DELETE
#endif

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#ifdef _WIN32
    #define GLFW_EXPOSE_NATIVE_WIN32
    #include <GLFW/glfw3native.h>
#endif

#include "mse/core/log.h"

namespace mse
{
    namespace
    {
        uint32_t WindowCount = 0;

#ifdef _WIN32
        // Applies Windows 10/11 dark title bar styling through DWM so the window chrome matches the dark theme
        // (BgRaised #24272C caption, TextPrimary #E4E6EA title text, BorderSubtle #2B2E34 border). Loaded dynamically
        // so builds need no extra import library and older Windows builds degrade cleanly.
        void applyWin32DarkTitleBar(GLFWwindow* handle)
        {
            const HWND hwnd = glfwGetWin32Window(handle);
            if(hwnd == nullptr)
            {
                return;
            }
            const HMODULE dwm = LoadLibraryW(L"dwmapi.dll");
            if(dwm == nullptr)
            {
                return;
            }
            using SetAttributeFn = HRESULT(WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
            const FARPROC symbol = GetProcAddress(dwm, "DwmSetWindowAttribute");
            SetAttributeFn setAttribute = nullptr;
            if(symbol != nullptr)
            {
                std::memcpy(&setAttribute, &symbol, sizeof(setAttribute));
            }
            if(setAttribute != nullptr)
            {
                // DWMWA_USE_IMMERSIVE_DARK_MODE (20 on Windows 10 20H1+ / Windows 11; 19 on earlier Windows 10 builds).
                constexpr DWORD ImmersiveDarkMode = 20;
                constexpr DWORD ImmersiveDarkModeLegacy = 19;
                constexpr DWORD BorderColorAttr = 34;
                constexpr DWORD CaptionColorAttr = 35;
                constexpr DWORD TextColorAttr = 36;
                // Win32 COLORREF is 0x00BBGGRR, matching engine/src/app/theme.cpp (BgRaised, TextPrimary, BorderSubtle).
                constexpr uint32_t CaptionColor = 0x002C2724u;
                constexpr uint32_t TextColor = 0x00EAE6E4u;
                constexpr uint32_t BorderColor = 0x00342E2Bu;

                const BOOL dark = TRUE;
                if(FAILED(setAttribute(hwnd, ImmersiveDarkMode, &dark, sizeof(dark))))
                {
                    setAttribute(hwnd, ImmersiveDarkModeLegacy, &dark, sizeof(dark));
                }
                // Windows 11 22000+ custom caption/text/border colors; ignored on Windows 10.
                setAttribute(hwnd, CaptionColorAttr, &CaptionColor, sizeof(CaptionColor));
                setAttribute(hwnd, TextColorAttr, &TextColor, sizeof(TextColor));
                setAttribute(hwnd, BorderColorAttr, &BorderColor, sizeof(BorderColor));
            }
            FreeLibrary(dwm);
        }
#endif

        void onGlfwError(int code, const char* description)
        {
            const char* text = description != nullptr ? description : "";
            if(code == GLFW_CURSOR_UNAVAILABLE)
            {
                // The cursor theme lacks a shape (usual on a bare X server): SetCursorShape then shows the arrow.
                logDebug("window", "GLFW: {}", text);
                return;
            }
            logError("window", "GLFW error {}: {}", code, text);
        }

        uint8_t toModifiers(int mods)
        {
            uint8_t modifiers = 0;
            if((mods & GLFW_MOD_SHIFT) != 0)
            {
                modifiers |= ModifierShift;
            }
            if((mods & GLFW_MOD_CONTROL) != 0)
            {
                modifiers |= ModifierControl;
            }
            if((mods & GLFW_MOD_ALT) != 0)
            {
                modifiers |= ModifierAlt;
            }
            if((mods & GLFW_MOD_SUPER) != 0)
            {
                modifiers |= ModifierSuper;
            }
            return modifiers;
        }
    }

    std::unique_ptr<Window> Window::Create(const WindowDesc& desc, EventQueue& events)
    {
        if(WindowCount != 0)
        {
            logError("window", "only one window can be open at a time");
            return nullptr;
        }

        glfwSetErrorCallback(&onGlfwError);
        if(glfwInit() != GLFW_TRUE)
        {
            logError("window", "cannot initialize GLFW: no display available? (use --headless to run without one)");
            return nullptr;
        }

        glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
        glfwWindowHint(GLFW_RESIZABLE, desc.Resizable ? GLFW_TRUE : GLFW_FALSE);
#ifdef _WIN32
        // Create hidden first so DWM dark title bar attributes apply before the first paint (no white title bar flash).
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
#endif
        GLFWmonitor* monitor = nullptr;
        int createWidth = static_cast<int>(desc.Width);
        int createHeight = static_cast<int>(desc.Height);
        if(desc.Fullscreen)
        {
            monitor = glfwGetPrimaryMonitor();
            if(monitor != nullptr)
            {
                const GLFWvidmode* mode = glfwGetVideoMode(monitor);
                if(mode != nullptr)
                {
                    glfwWindowHint(GLFW_RED_BITS, mode->redBits);
                    glfwWindowHint(GLFW_GREEN_BITS, mode->greenBits);
                    glfwWindowHint(GLFW_BLUE_BITS, mode->blueBits);
                    glfwWindowHint(GLFW_REFRESH_RATE, mode->refreshRate);
                    createWidth = mode->width;
                    createHeight = mode->height;
                }
            }
        }
        GLFWwindow* handle = glfwCreateWindow(createWidth, createHeight, desc.Title.c_str(), monitor, nullptr);
        if(handle == nullptr)
        {
            logError("window", "cannot create a {}x{} window", desc.Width, desc.Height);
            glfwTerminate();
            return nullptr;
        }
#ifdef _WIN32
        applyWin32DarkTitleBar(handle);
        glfwShowWindow(handle);
#endif

        std::unique_ptr<Window> window(new Window());
        window->mWindow = handle;
        window->mEvents = &events;
        ++WindowCount;
        glfwSetWindowUserPointer(handle, window.get());
        window->UpdatePixelRatio();

        window->mCursors[static_cast<uint32_t>(CursorShape::ARROW)] = glfwCreateStandardCursor(GLFW_ARROW_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::TEXT_INPUT)] = glfwCreateStandardCursor(GLFW_IBEAM_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::RESIZE_ALL)] = glfwCreateStandardCursor(GLFW_RESIZE_ALL_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::RESIZE_NS)] = glfwCreateStandardCursor(GLFW_RESIZE_NS_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::RESIZE_EW)] = glfwCreateStandardCursor(GLFW_RESIZE_EW_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::RESIZE_NESW)] = glfwCreateStandardCursor(GLFW_RESIZE_NESW_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::RESIZE_NWSE)] = glfwCreateStandardCursor(GLFW_RESIZE_NWSE_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::HAND)] = glfwCreateStandardCursor(GLFW_POINTING_HAND_CURSOR);
        window->mCursors[static_cast<uint32_t>(CursorShape::NOT_ALLOWED)] = glfwCreateStandardCursor(GLFW_NOT_ALLOWED_CURSOR);

        // The callbacks find the Window through the GLFW user pointer.
        glfwSetWindowCloseCallback(handle, [](GLFWwindow* glfwWindow)
                                   {
                                       static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::WindowClose());
                                   });
        glfwSetFramebufferSizeCallback(handle, [](GLFWwindow* glfwWindow, int width, int height)
                                       {
                                           Window* self = static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow));
                                           self->UpdatePixelRatio();
                                           self->mEvents->Push(Event::WindowResize(static_cast<uint32_t>(width > 0 ? width : 0), static_cast<uint32_t>(height > 0 ? height : 0)));
                                       });
        glfwSetWindowFocusCallback(handle, [](GLFWwindow* glfwWindow, int focused)
                                   {
                                       static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::WindowFocus(focused == GLFW_TRUE));
                                   });
        glfwSetKeyCallback(handle, [](GLFWwindow* glfwWindow, int key, int, int action, int mods)
                           {
                               if(key < 0 || static_cast<uint32_t>(key) >= KeyCodeCount)
                               {
                                   return;
                               }
                               static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::KeyChange(static_cast<KeyCode>(key), action != GLFW_RELEASE, toModifiers(mods), action == GLFW_REPEAT));
                           });
        glfwSetCharCallback(handle, [](GLFWwindow* glfwWindow, unsigned int codepoint)
                            {
                                static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::Text(static_cast<uint32_t>(codepoint)));
                            });
        glfwSetCursorPosCallback(handle, [](GLFWwindow* glfwWindow, double x, double y)
                                 {
                                     Window* self = static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow));
                                     self->mEvents->Push(Event::MouseMove(static_cast<float>(x) * self->mPixelRatioX, static_cast<float>(y) * self->mPixelRatioY));
                                 });
        glfwSetMouseButtonCallback(handle, [](GLFWwindow* glfwWindow, int button, int action, int mods)
                                   {
                                       if(button < 0 || static_cast<uint32_t>(button) >= MouseButtonCount)
                                       {
                                           return;
                                       }
                                       static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::MouseButtonChange(static_cast<MouseButton>(button), action != GLFW_RELEASE, toModifiers(mods)));
                                   });
        glfwSetScrollCallback(handle, [](GLFWwindow* glfwWindow, double x, double y)
                              {
                                  static_cast<Window*>(glfwGetWindowUserPointer(glfwWindow))->mEvents->Push(Event::MouseScroll(static_cast<float>(x), static_cast<float>(y)));
                              });

        const char* platformName = "X11";
        const int32_t platform = static_cast<int32_t>(glfwGetPlatform());
        if(platform == GLFW_PLATFORM_WAYLAND)
        {
            platformName = "Wayland";
        }
        else if(platform == GLFW_PLATFORM_WIN32)
        {
            platformName = "Win32";
        }
        logInfo("window", "window {}x{} (framebuffer {}x{}, content scale {:.2f}, platform {})", desc.Width, desc.Height,
                window->GetFramebufferWidth(), window->GetFramebufferHeight(), window->GetContentScale(), platformName);
        return window;
    }

    Window::~Window()
    {
        if(mWindow != nullptr)
        {
            for(GLFWcursor* cursor : mCursors)
            {
                if(cursor != nullptr)
                {
                    glfwDestroyCursor(cursor);
                }
            }
            glfwDestroyWindow(mWindow);
            glfwTerminate();
            --WindowCount;
        }
    }

    void Window::PollEvents(bool wait)
    {
        if(wait)
        {
            glfwWaitEvents();
        }
        else
        {
            glfwPollEvents();
        }
    }

    uint32_t Window::GetFramebufferWidth() const
    {
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(mWindow, &width, &height);
        return static_cast<uint32_t>(width > 0 ? width : 0);
    }

    uint32_t Window::GetFramebufferHeight() const
    {
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(mWindow, &width, &height);
        return static_cast<uint32_t>(height > 0 ? height : 0);
    }

    float Window::GetContentScale() const
    {
        float scaleX = 1.0f;
        float scaleY = 1.0f;
        glfwGetWindowContentScale(mWindow, &scaleX, &scaleY);
        return scaleX > 0.0f ? scaleX : 1.0f;
    }

    void Window::SetTitle(const std::string& title)
    {
        glfwSetWindowTitle(mWindow, title.c_str());
    }

    void Window::SetSize(uint32_t width, uint32_t height)
    {
        if(width == 0 || height == 0)
        {
            return;
        }
        glfwSetWindowSize(mWindow, static_cast<int>(width), static_cast<int>(height));
    }

    void Window::SetCursorShape(CursorShape shape)
    {
        if(shape == mCursorShape)
        {
            return;
        }
        mCursorShape = shape;
        if(shape == CursorShape::HIDDEN)
        {
            glfwSetInputMode(mWindow, GLFW_CURSOR, GLFW_CURSOR_HIDDEN);
            return;
        }
        GLFWcursor* cursor = mCursors[static_cast<uint32_t>(shape)];
        glfwSetCursor(mWindow, cursor != nullptr ? cursor : mCursors[static_cast<uint32_t>(CursorShape::ARROW)]);
        glfwSetInputMode(mWindow, GLFW_CURSOR, GLFW_CURSOR_NORMAL);
    }

    void Window::SetClipboardText(const std::string& text)
    {
        glfwSetClipboardString(mWindow, text.c_str());
    }

    std::string Window::GetClipboardText() const
    {
        const char* text = glfwGetClipboardString(mWindow);
        return text != nullptr ? std::string(text) : std::string();
    }

    std::vector<std::string> Window::GetRequiredInstanceExtensions() const
    {
        std::vector<std::string> extensions;
        uint32_t count = 0;
        const char** names = glfwGetRequiredInstanceExtensions(&count);
        for(uint32_t i = 0; names != nullptr && i < count; ++i)
        {
            extensions.emplace_back(names[i]);
        }
        return extensions;
    }

    uint64_t Window::CreateSurface(void* instance)
    {
        // GLFW opens the Vulkan loader (libvulkan.so.1) by itself; it is the same library the device manager opened.
        VkSurfaceKHR surface = VK_NULL_HANDLE;
        const VkResult result = glfwCreateWindowSurface(static_cast<VkInstance>(instance), mWindow, nullptr, &surface);
        if(result != VK_SUCCESS)
        {
            logError("window", "cannot create a Vulkan surface for the window (VkResult {})", static_cast<int32_t>(result));
            return 0;
        }
        return reinterpret_cast<uint64_t>(surface);  // the Vulkan surface handle as a number
    }

    void Window::UpdatePixelRatio()
    {
        int width = 0;
        int height = 0;
        int framebufferWidth = 0;
        int framebufferHeight = 0;
        glfwGetWindowSize(mWindow, &width, &height);
        glfwGetFramebufferSize(mWindow, &framebufferWidth, &framebufferHeight);
        if(width > 0 && height > 0)
        {
            mPixelRatioX = static_cast<float>(framebufferWidth) / static_cast<float>(width);
            mPixelRatioY = static_cast<float>(framebufferHeight) / static_cast<float>(height);
        }
    }
}
