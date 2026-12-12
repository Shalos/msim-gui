#include "application.h"

#include <chrono>
#include <optional>
#include <thread>

#include <imgui.h>

#include "imguiplatform.h"
#include "theme.h"
#include "uifont.h"
#include "mse/core/asserts.h"
#include "mse/core/layerstack.h"
#include "mse/core/log.h"
#include "mse/render/imguirenderer.h"
#include "mse/render/readback.h"
#include "mse/render/rendertarget.h"

namespace mse
{
    namespace
    {
        // Time step of headless frames unless the description sets another one.
        constexpr double HeadlessDeltaSeconds = 1.0 / 60.0;

        // Windowed frames in a row for which no swapchain image could be acquired although the window has a size,
        // before RunFrame reports a failure. A swapchain that is out of date for a frame or two during a resize is
        // normal; one that never comes back must not keep the loop spinning forever.
        constexpr uint32_t MaxSkippedFrames = 300;

        uint32_t ApplicationCount = 0;
    }

    // The members are destroyed in reverse order: everything that uses the device before the device, the device (which
    // owns the window's surface) before the window.
    struct Application::Impl
    {
        bool ResizeTarget(uint32_t width, uint32_t height);
        void HandleEvents();
        void Shutdown();

        ApplicationDesc Desc;
        EventQueue Events;
        Input InputState;
        FrameTimer Timer;
        uint64_t FrameCount = 0;
        bool CloseRequested = false;
        bool CaptureRequested = false;
        std::optional<Image> Capture;
        // Windowed: the framebuffer size the window reported last, to be applied to the swapchain.
        bool SwapchainResizePending = false;
        uint32_t PendingWidth = 0;
        uint32_t PendingHeight = 0;
        // Windowed: frames in a row that were skipped because no swapchain image could be acquired.
        uint32_t SkippedFrames = 0;
        // The frame cap (SetFrameCap) and when the next frame may start.
        uint32_t FrameCap = 0;
        std::chrono::steady_clock::time_point NextFrame;

        std::unique_ptr<Window> WindowHandle;
        std::unique_ptr<DeviceManager> Devices;
        std::unique_ptr<ShaderLibrary> Shaders;
        std::unique_ptr<RenderTarget> Target;
        nvrhi::CommandListHandle CommandList;
        bool HasImGuiContext = false;
        std::unique_ptr<ImGuiPlatform> Platform;
        std::unique_ptr<ImGuiRenderer> Renderer;
        LayerStack Layers;
        // Set while the layers render.
        nvrhi::IFramebuffer* CurrentFramebuffer = nullptr;
    };

    bool Application::Impl::ResizeTarget(uint32_t width, uint32_t height)
    {
        if(Target == nullptr || width == 0 || height == 0)
        {
            return false;
        }
        // Resources of the old size may still be in use by the frame submitted last.
        Devices->WaitIdle();
        if(!Target->Resize(width, height))
        {
            return false;
        }
        Devices->GetDevice()->runGarbageCollection();
        return true;
    }

    void Application::Impl::HandleEvents()
    {
        InputState.BeginFrame();
        Event event;
        while(Events.Pop(event))
        {
            if(event.Type == EventType::WINDOW_CLOSE)
            {
                CloseRequested = true;
            }
            else if(event.Type == EventType::WINDOW_RESIZE)
            {
                if(Desc.Headless)
                {
                    ResizeTarget(event.Width, event.Height);
                }
                else
                {
                    SwapchainResizePending = true;
                    PendingWidth = event.Width;
                    PendingHeight = event.Height;
                }
            }
            else if(event.Type == EventType::WINDOW_FOCUS && !event.Focused)
            {
                InputState.Reset();
            }
            Platform->OnEvent(event);
            InputState.OnEvent(event);
            Layers.DispatchEvent(event);
        }
    }

    void Application::Impl::Shutdown()
    {
        if(Devices != nullptr)
        {
            Devices->WaitIdle();
        }
        Layers.Clear();
        Renderer.reset();
        Platform.reset();
        if(HasImGuiContext)
        {
            ImGui::DestroyContext();
            HasImGuiContext = false;
        }
        CommandList = nullptr;
        Target.reset();
        Shaders.reset();
        Devices.reset();
        WindowHandle.reset();
    }

    Application::Application()
        : mImpl(std::make_unique<Impl>())
    {
        ++ApplicationCount;
    }

    Application::~Application()
    {
        mImpl->Shutdown();
        --ApplicationCount;
    }

    std::unique_ptr<Application> Application::Create(const ApplicationDesc& desc)
    {
        if(ApplicationCount != 0)
        {
            logError("app", "only one application can exist at a time");
            return nullptr;
        }
        if(desc.Width == 0 || desc.Height == 0)
        {
            logError("app", "an application cannot have the size {}x{}", desc.Width, desc.Height);
            return nullptr;
        }
        std::unique_ptr<Application> application(new Application());
        Impl& impl = *application->mImpl;
        impl.Desc = desc;

        DeviceDesc deviceDesc;
        deviceDesc.ApplicationName = desc.Name;
        deviceDesc.EnableValidation = resolveValidationRequest(desc.EnableValidation);
        deviceDesc.EnableSwapchain = !desc.Headless;
        if(!desc.Headless)
        {
            WindowDesc windowDesc;
            windowDesc.Title = desc.Name;
            windowDesc.Width = desc.Width;
            windowDesc.Height = desc.Height;
            windowDesc.Fullscreen = desc.Fullscreen;
            impl.WindowHandle = Window::Create(windowDesc, impl.Events);
            if(impl.WindowHandle == nullptr)
            {
                return nullptr;
            }
            deviceDesc.InstanceExtensions = impl.WindowHandle->GetRequiredInstanceExtensions();
        }

        impl.Devices = DeviceManager::Create(deviceDesc);
        if(impl.Devices == nullptr)
        {
            return nullptr;
        }
        nvrhi::IDevice* device = impl.Devices->GetDevice();
        if(desc.Headless)
        {
            RenderTargetDesc targetDesc;
            targetDesc.Width = desc.Width;
            targetDesc.Height = desc.Height;
            targetDesc.DebugName = "application";
            impl.Target = RenderTarget::Create(device, targetDesc);
            if(impl.Target == nullptr)
            {
                return nullptr;
            }
        }
        else
        {
            const uint64_t surface = impl.WindowHandle->CreateSurface(impl.Devices->GetInstanceHandle());
            if(surface == 0 || !impl.Devices->CreateSwapchain(surface, impl.WindowHandle->GetFramebufferWidth(), impl.WindowHandle->GetFramebufferHeight(), desc.VSync))
            {
                return nullptr;
            }
        }

        impl.Shaders = std::make_unique<ShaderLibrary>(device);
        impl.CommandList = device->createCommandList();
        if(impl.CommandList == nullptr)
        {
            logError("app", "cannot create the command list");
            return nullptr;
        }

        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        impl.HasImGuiContext = true;
        ImGuiIO& io = ImGui::GetIO();
        io.ConfigFlags |= ImGuiConfigFlags_DockingEnable | ImGuiConfigFlags_NavEnableKeyboard;
        // impl.Desc outlives the context, so the pointer into its string stays valid.
        io.IniFilename = impl.Desc.ImGuiIniPath.empty() ? nullptr : impl.Desc.ImGuiIniPath.c_str();
        io.LogFilename = nullptr;
        //the user interface's own fonts, from the program's data; before the first frame builds the atlas
        addUiFonts(DefaultUiFontSize);
        //the theme's colours and sizes, at the display's scale
        applyTheme(application->GetContentScale());
        impl.Platform = std::make_unique<ImGuiPlatform>(impl.WindowHandle.get());
        impl.Renderer = ImGuiRenderer::Create(device, *impl.Shaders);
        if(impl.Renderer == nullptr)
        {
            return nullptr;
        }

        impl.Timer.SetFixedDelta(desc.FixedDeltaSeconds > 0.0 ? desc.FixedDeltaSeconds : (desc.Headless ? HeadlessDeltaSeconds : 0.0));
        logInfo("app", "{} started ({}, {}x{})", desc.Name, desc.Headless ? "headless" : "windowed", application->GetWidth(), application->GetHeight());
        return application;
    }

    Layer* Application::PushLayer(std::unique_ptr<Layer> layer)
    {
        return mImpl->Layers.PushLayer(std::move(layer));
    }

    Layer* Application::PushOverlay(std::unique_ptr<Layer> layer)
    {
        return mImpl->Layers.PushOverlay(std::move(layer));
    }

    bool Application::Run()
    {
        Impl& impl = *mImpl;
        while(!impl.CloseRequested && (impl.Desc.FrameLimit == 0 || impl.FrameCount < impl.Desc.FrameLimit))
        {
            if(!RunFrame())
            {
                return false;
            }
        }
        return true;
    }

    bool Application::RunFrame()
    {
        Impl& impl = *mImpl;
        nvrhi::IDevice* device = impl.Devices->GetDevice();

        if(impl.WindowHandle != nullptr && impl.FrameCap != 0)
        {
            // The cap: wait until a frame's time after the previous frame's start. A frame that starts late (the
            // previous one took longer) is not made up for: the next deadline counts from now.
            const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
            const std::chrono::steady_clock::duration period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1.0 / static_cast<double>(impl.FrameCap)));
            if(now < impl.NextFrame)
            {
                std::this_thread::sleep_until(impl.NextFrame);
                impl.NextFrame += period;
            }
            else
            {
                impl.NextFrame = now + period;
            }
        }
        if(impl.WindowHandle != nullptr)
        {
            // A minimized window has no framebuffer: wait for the next event instead of spinning.
            const bool minimized = impl.WindowHandle->GetFramebufferWidth() == 0 || impl.WindowHandle->GetFramebufferHeight() == 0;
            impl.WindowHandle->PollEvents(minimized);
        }
        impl.HandleEvents();

        nvrhi::IFramebuffer* framebuffer = nullptr;
        nvrhi::ITexture* colorTexture = nullptr;
        if(impl.Desc.Headless)
        {
            framebuffer = impl.Target->GetFramebuffer();
            colorTexture = impl.Target->GetColorTexture();
        }
        else
        {
            if(impl.SwapchainResizePending)
            {
                impl.SwapchainResizePending = false;
                if(!impl.Devices->ResizeSwapchain(impl.PendingWidth, impl.PendingHeight))
                {
                    return false;
                }
            }
            if(impl.WindowHandle->GetFramebufferWidth() == 0 || impl.WindowHandle->GetFramebufferHeight() == 0)
            {
                // Minimized: nothing to draw into, and nothing is wrong.
                impl.SkippedFrames = 0;
                return true;
            }
            if(!impl.Devices->BeginFrame())
            {
                // The swapchain is being replaced: skip the frame, but not forever.
                ++impl.SkippedFrames;
                if(impl.SkippedFrames > MaxSkippedFrames)
                {
                    logError("app", "no swapchain image could be acquired for {} frames in a row", impl.SkippedFrames);
                    return false;
                }
                return true;
            }
            impl.SkippedFrames = 0;
            framebuffer = impl.Devices->GetCurrentFramebuffer();
            colorTexture = impl.Devices->GetCurrentBackBuffer();
        }

        const FrameTime& frameTime = impl.Timer.Tick();
        impl.Layers.Update(frameTime);

        impl.Platform->BeginFrame(GetWidth(), GetHeight(), frameTime.DeltaSeconds);
        ImGui::NewFrame();
        impl.Layers.ImGui();
        ImGui::Render();
        impl.Platform->UpdateCursor();

        impl.CommandList->open();
        const std::array<float, 4>& clear = impl.Desc.ClearColor;
        impl.CommandList->clearTextureFloat(colorTexture, nvrhi::AllSubresources, nvrhi::Color(clear[0], clear[1], clear[2], clear[3]));
        impl.CurrentFramebuffer = framebuffer;
        impl.Layers.Render();
        impl.CurrentFramebuffer = nullptr;
        const bool rendered = impl.Renderer->Render(ImGui::GetDrawData(), impl.CommandList, framebuffer);
        impl.CommandList->close();
        device->executeCommandList(impl.CommandList);

        bool ok = rendered;
        if(impl.CaptureRequested)
        {
            impl.CaptureRequested = false;
            impl.Capture = readTexture(device, colorTexture);
            ok = ok && impl.Capture.has_value();
        }
        if(impl.Desc.Headless)
        {
            // No display paces the loop: this keeps it from running ahead of the device.
            impl.Devices->CompleteFrame();
        }
        else
        {
            ok = impl.Devices->Present() && ok;
        }
        ++impl.FrameCount;
        if(!ok)
        {
            logError("app", "frame {} failed", impl.FrameCount - 1);
        }
        return ok;
    }

    void Application::RequestClose()
    {
        mImpl->CloseRequested = true;
    }

    bool Application::IsCloseRequested() const
    {
        return mImpl->CloseRequested;
    }

    void Application::CancelClose()
    {
        mImpl->CloseRequested = false;
    }

    void Application::PostEvent(const Event& event)
    {
        mImpl->Events.Push(event);
    }

    bool Application::Resize(uint32_t width, uint32_t height)
    {
        return mImpl->Desc.Headless && mImpl->ResizeTarget(width, height);
    }

    void Application::SetFrameCap(uint32_t framesPerSecond)
    {
        if(framesPerSecond != mImpl->FrameCap)
        {
            mImpl->FrameCap = framesPerSecond;
            mImpl->NextFrame = std::chrono::steady_clock::time_point();
        }
    }

    uint32_t Application::GetFrameCap() const
    {
        return mImpl->FrameCap;
    }

    void Application::RequestCapture()
    {
        mImpl->CaptureRequested = true;
    }

    const Image* Application::GetCapture() const
    {
        return mImpl->Capture.has_value() ? &*mImpl->Capture : nullptr;
    }

    bool Application::IsHeadless() const
    {
        return mImpl->Desc.Headless;
    }

    uint32_t Application::GetWidth() const
    {
        return mImpl->Target != nullptr ? mImpl->Target->GetWidth() : mImpl->Devices->GetSwapchainWidth();
    }

    uint32_t Application::GetHeight() const
    {
        return mImpl->Target != nullptr ? mImpl->Target->GetHeight() : mImpl->Devices->GetSwapchainHeight();
    }

    float Application::GetContentScale() const
    {
        return mImpl->WindowHandle != nullptr ? mImpl->WindowHandle->GetContentScale() : 1.0f;
    }

    uint64_t Application::GetFrameCount() const
    {
        return mImpl->FrameCount;
    }

    const FrameTime& Application::GetFrameTime() const
    {
        return mImpl->Timer.GetFrameTime();
    }

    const Input& Application::GetInput() const
    {
        return mImpl->InputState;
    }

    DeviceManager& Application::GetDeviceManager()
    {
        return *mImpl->Devices;
    }

    nvrhi::IDevice* Application::GetDevice()
    {
        return mImpl->Devices->GetDevice();
    }

    ShaderLibrary& Application::GetShaderLibrary()
    {
        return *mImpl->Shaders;
    }

    Window* Application::GetWindow()
    {
        return mImpl->WindowHandle.get();
    }

    nvrhi::ICommandList* Application::GetCommandList()
    {
        return mImpl->CurrentFramebuffer != nullptr ? mImpl->CommandList.Get() : nullptr;
    }

    nvrhi::IFramebuffer* Application::GetFramebuffer()
    {
        return mImpl->CurrentFramebuffer;
    }
}
