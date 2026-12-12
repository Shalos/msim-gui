#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>

#include <nvrhi/nvrhi.h>

#include "mse/core/events.h"
#include "mse/core/frametime.h"
#include "mse/core/input.h"
#include "mse/core/layer.h"
#include "mse/core/window.h"
#include "mse/render/devicemanager.h"
#include "mse/render/image.h"
#include "mse/render/shaderlibrary.h"

namespace mse
{
    struct ApplicationDesc
    {
        // Window title and the application name given to Vulkan.
        std::string Name = "mse";
        // Without window and swapchain: frames are rendered into an offscreen target. Needs no display.
        bool Headless = false;
        // Window size in screen coordinates, or the size of the offscreen target in pixels.
        uint32_t Width = 1600;
        uint32_t Height = 900;
        bool Fullscreen = false;
        bool VSync = true;
        // Passed through resolveValidationRequest (render/devicemanager.h).
        bool EnableValidation = false;
        // Run returns after this many frames. 0: run until closed.
        uint32_t FrameLimit = 0;
        // Time step of every frame in seconds. 0: 1/60 s in headless mode (so runs repeat exactly), the clock with a window.
        double FixedDeltaSeconds = 0.0;
        // File in which ImGui keeps window positions and the dock layout. Empty: nothing is loaded or saved.
        std::string ImGuiIniPath;
        std::array<float, 4> ClearColor = {0.06f, 0.06f, 0.07f, 1.0f};
    };

    // The program's frame loop: it owns the window (unless headless), the device, the ImGui context and the layers.
    // One application exists at a time.
    //
    // A frame: collect events (from the window, and those posted with PostEvent) and pass each one to ImGui, the input
    // state and the layers (top first) - update the layers - ImGui frame (Layer::OnImGui) - clear the framebuffer, let
    // the layers render, render ImGui on top - capture if requested - present. Headless and windowed frames differ
    // only in the first and the last step. Whether ImGui wants the mouse or the keyboard (ImGuiIO::WantCaptureMouse,
    // WantCaptureKeyboard) is for the layers to ask; the application does not hold events back.
    class Application
    {
        public:
        // Returns nullptr (and logs the reason) if the window or the device cannot be created.
        static std::unique_ptr<Application> Create(const ApplicationDesc& desc);
        ~Application();
        Application(const Application&) = delete;
        Application& operator=(const Application&) = delete;

        Layer* PushLayer(std::unique_ptr<Layer> layer);
        Layer* PushOverlay(std::unique_ptr<Layer> layer);

        // Runs frames until the application is closed or the frame limit is reached. Returns false if a frame failed.
        bool Run();
        // Runs one frame. Returns false (and logs the reason) if rendering failed. A frame that is skipped because the
        // window is minimized or its swapchain is being replaced succeeds and does not count; if no swapchain image
        // can be acquired for 300 frames in a row, that is a failure.
        bool RunFrame();
        void RequestClose();
        bool IsCloseRequested() const;
        // Takes a request to close back (the window's close button with unsaved work: the program asks first).
        void CancelClose();

        // Queues an event for the next frame, as if the window had produced it. This is how input is injected in
        // headless mode; a WINDOW_RESIZE event resizes the offscreen target.
        void PostEvent(const Event& event);
        // Headless only: resizes the offscreen target now. Returns false with a window, or if the size is zero.
        bool Resize(uint32_t width, uint32_t height);

        // At most `framesPerSecond` frames a second with a window (0: no cap): RunFrame sleeps, before it polls the
        // events, until a frame's time has passed since the one before (a frame that came late starts the count
        // again; nothing is caught up). Headless frames are never capped: tests and agents draw as fast as they can.
        void SetFrameCap(uint32_t framesPerSecond);
        uint32_t GetFrameCap() const;

        // Asks the next frame to keep a copy of its finished image (after ImGui was drawn).
        void RequestCapture();
        // The image of the last frame that was asked to capture; nullptr if there is none.
        const Image* GetCapture() const;

        bool IsHeadless() const;
        // Size of the framebuffer in pixels.
        uint32_t GetWidth() const;
        uint32_t GetHeight() const;
        // The display's scale of the user interface (the window's content scale; 1 headless): the theme's sizes
        // and the text are multiplied by it.
        float GetContentScale() const;
        // Number of frames completed.
        uint64_t GetFrameCount() const;
        const FrameTime& GetFrameTime() const;
        const Input& GetInput() const;
        DeviceManager& GetDeviceManager();
        nvrhi::IDevice* GetDevice();
        ShaderLibrary& GetShaderLibrary();
        // nullptr in headless mode.
        Window* GetWindow();

        // For Layer::OnRender: the open command list of the frame and the framebuffer to draw into. nullptr outside
        // OnRender.
        nvrhi::ICommandList* GetCommandList();
        nvrhi::IFramebuffer* GetFramebuffer();

        private:
        struct Impl;

        Application();

        std::unique_ptr<Impl> mImpl;
    };
}
