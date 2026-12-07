#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "mse/app/application.h"
#include "mse/core/log.h"
#include "mse/editor/commandregistry.h"
#include "mse/editor/editorlayer.h"
#include "mse/editor/framehost.h"
#include "mse/editor/session.h"

namespace mse::editor
{
    struct EditorHostDesc
    {
        // Without a window: frames are drawn offscreen, only when asked for, each with a time step of 1/60 s.
        bool Headless = true;
        uint32_t Width = 1600;
        uint32_t Height = 900;
        // Ask for Vulkan validation.
        bool Validation = false;
        // The layout of the windows as the preferences kept it (Dear ImGui's settings text); empty: the default.
        std::string Layout;
    };

    // The editor with its frames: the application (window or offscreen target, device, Dear ImGui) and the
    // editor's layer on it, and the FrameHost that the commands which need frames use.
    //
    // Requests and frames interleave: a request is executed between two frames, on the thread that draws them,
    // and a command that needs frames (injected input, a screenshot, a pick) draws them through RunFrames and is
    // answered after them. In a headless program no frame is drawn unless a command asks for one, so a file of
    // requests gives the same frames on every run; a windowed program draws frames all the time (RunFrame) and
    // executes requests between them.
    class EditorHost : public FrameHost
    {
        public:
        // Returns nullptr (and logs the reason) if the window or the device cannot be created. The session, the
        // registry and the log sink must outlive the host. The session's frame host is not set: the caller does.
        static std::unique_ptr<EditorHost> Create(const EditorHostDesc& desc, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log);
        ~EditorHost() override;

        bool RunFrames(uint32_t count, std::string& error) override;
        void PostEvent(const Event& event) override;
        bool CaptureFrame(Image& image, std::string& error) override;
        bool CaptureViewport(Image& image, std::string& error) override;
        bool Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error) override;
        std::string GetLayout() override;
        const Input* GetInput() override;
        bool DrawsOwnFrames() const override;
        uint32_t GetSampleCounts() const override;

        // One frame of the program's own loop. A request to close the window with unsaved changes is held back
        // and the user is asked. Returns false if the frame failed.
        bool RunFrame();
        // The window was closed (and the user let it), or app.quit was executed.
        bool IsCloseRequested() const;

        Application& GetApplication();
        EditorLayer& GetLayer();
        // Frames drawn so far.
        uint64_t GetFrameCount() const;

        private:
        EditorHost(EditorSession& session);

        EditorSession& mSession;
        std::unique_ptr<Application> mApplication;
        EditorLayer* mLayer = nullptr;
        // Set while a frame is being built: commands executed from inside it cannot draw frames.
        bool mInFrame = false;
        bool mHeadless = true;
    };
}
