#include "editorhost.h"

#include <chrono>

#include <imgui.h>

#include "mse/editor/editorapp.h"

namespace mse::editor
{
    EditorHost::EditorHost(EditorSession& session)
        : mSession(session)
    {
    }

    EditorHost::~EditorHost()
    {
        if(mSession.GetFrameHost() == this)
        {
            mSession.SetFrameHost(nullptr);
        }
    }

    std::unique_ptr<EditorHost> EditorHost::Create(const EditorHostDesc& desc, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log)
    {
        ApplicationDesc applicationDesc;
        applicationDesc.Name = "msim-editor";
        applicationDesc.Headless = desc.Headless;
        applicationDesc.Width = desc.Width;
        applicationDesc.Height = desc.Height;
        applicationDesc.EnableValidation = desc.Validation;
        applicationDesc.ClearColor = EditorClearColor;
        applicationDesc.VSync = session.GetUi().Quality.VSync;
        std::unique_ptr<EditorHost> host(new EditorHost(session));
        host->mHeadless = desc.Headless;
        host->mApplication = Application::Create(applicationDesc);
        if(host->mApplication == nullptr)
        {
            return nullptr;
        }
        // The layout the preferences kept; without one the layer builds the default in its first frame.
        if(!desc.Layout.empty())
        {
            ImGui::LoadIniSettingsFromMemory(desc.Layout.data(), desc.Layout.size());
        }
        host->mLayer = static_cast<EditorLayer*>(host->mApplication->PushLayer(std::make_unique<EditorLayer>(*host->mApplication, session, registry, std::move(log))));
        return host;
    }

    bool EditorHost::RunFrame()
    {
        if(mInFrame)
        {
            return false;
        }
        mInFrame = true;
        // the window's part of the graphics quality (a preference): the frame cap (never headless: Application) and
        // vsync, which makes the swapchain again when it changes
        const RenderQuality& quality = mSession.GetUi().Quality;
        mApplication->SetFrameCap(quality.FrameCap);
        if(!mHeadless)
        {
            mApplication->GetDeviceManager().SetVSync(quality.VSync);
        }
        const bool ok = mApplication->RunFrame();
        mInFrame = false;
        // What the frame's panels asked to be done between frames (commands that draw frames themselves).
        mLayer->ExecuteDeferred();
        // The window's close button: with unsaved changes the layer asks first, and the request is taken back.
        if(mApplication->IsCloseRequested() && !mSession.IsQuitRequested() && !mLayer->RequestClose())
        {
            mApplication->CancelClose();
        }
        return ok;
    }

    bool EditorHost::IsCloseRequested() const
    {
        return mApplication->IsCloseRequested() || mSession.IsQuitRequested();
    }

    bool EditorHost::RunFrames(uint32_t count, std::string& error)
    {
        if(mInFrame)
        {
            error = "frames cannot be drawn from inside a frame: this command is for requests between frames, not for a panel";
            return false;
        }
        if(count > MaxFramesPerRequest)
        {
            error = "a request draws at most " + std::to_string(MaxFramesPerRequest) + " frames";
            return false;
        }
        const std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        for(uint32_t i = 0; i < count; ++i)
        {
            if(!RunFrame())
            {
                error = "a frame could not be drawn (the log says why)";
                return false;
            }
            if(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() > MaxFrameSecondsPerRequest)
            {
                error = "the frames took longer than " + std::to_string(static_cast<uint32_t>(MaxFrameSecondsPerRequest)) + " s: " + std::to_string(i + 1) + " of " + std::to_string(count) + " were drawn";
                return false;
            }
        }
        return true;
    }

    void EditorHost::PostEvent(const Event& event)
    {
        mApplication->PostEvent(event);
    }

    bool EditorHost::CaptureFrame(Image& image, std::string& error)
    {
        if(mInFrame)
        {
            error = "a frame cannot be captured from inside a frame";
            return false;
        }
        mApplication->RequestCapture();
        if(!RunFrame())
        {
            error = "the frame could not be drawn (the log says why)";
            return false;
        }
        const Image* capture = mApplication->GetCapture();
        if(capture == nullptr || !capture->IsValid())
        {
            error = "the frame could not be read back";
            return false;
        }
        image = *capture;
        return true;
    }

    bool EditorHost::CaptureViewport(Image& image, std::string& error)
    {
        if(mInFrame)
        {
            error = "the viewport cannot be captured from inside a frame";
            return false;
        }
        return mLayer->CaptureViewport(image, error);
    }

    bool EditorHost::Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error)
    {
        if(mInFrame)
        {
            error = "the viewport cannot be read from inside a frame";
            return false;
        }
        return mLayer->Pick(x, y, result, error);
    }

    std::string EditorHost::GetLayout()
    {
        size_t size = 0;
        const char* text = ImGui::SaveIniSettingsToMemory(&size);
        return text != nullptr ? std::string(text, size) : std::string();
    }

    const Input* EditorHost::GetInput()
    {
        return &mApplication->GetInput();
    }

    bool EditorHost::DrawsOwnFrames() const
    {
        return !mHeadless;
    }

    uint32_t EditorHost::GetSampleCounts() const
    {
        return mApplication->GetDeviceManager().GetSampleCounts();
    }

    Application& EditorHost::GetApplication()
    {
        return *mApplication;
    }

    EditorLayer& EditorHost::GetLayer()
    {
        return *mLayer;
    }

    uint64_t EditorHost::GetFrameCount() const
    {
        return mApplication->GetFrameCount();
    }
}
