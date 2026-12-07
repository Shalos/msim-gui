#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "mse/app/application.h"
#include "mse/core/layer.h"
#include "mse/core/log.h"
#include "mse/editor/commandregistry.h"
#include "mse/editor/framehost.h"
#include "mse/editor/session.h"
#include "mse/render/scenerenderer.h"

namespace mse::editor
{
    // The editor's user interface: the menu bar, the main toolbar, the status bar, a dock space over the rest of the
    // window, the panels docked into it (model tree, properties, viewport, diagram, timeline, console, plots, ...),
    // the dialogs and the command palette. It reads the session and executes registered commands; nothing else
    // changes the document or the editor's state. Every frame it records what it showed under stable names
    // (UiState::Items), which is what injected input and tests aim at.
    //
    // A frame: OnUpdate advances a playing simulation (the command sim.advance with the frame's time step);
    // OnImGui draws the panels and then executes the commands they asked for; OnRender draws the scene into the
    // viewport's picture.
    class EditorLayer : public Layer
    {
        public:
        // The default layout (docs/architecture.md, "The look: theme, fonts, icons, kit"): the model tree on the left (the whole height; the settings are its
        // rows, shown in Properties) and Properties on the right, each a part of the window's width within a minimum and a maximum in pixels
        // (times the UI scale), together at most MaxSideShare of the width. The column between them holds, from the
        // top: the viewport with the diagram as a tab behind it, the timeline in a strip (the theme's transport
        // height), and the bottom dock (console, plots, spectrum, sensors, history, assets), which takes
        // BottomFraction of the height between the toolbar and the status bar, at least MinBottomHeight pixels: a
        // plot keeps readable axes at 1280 x 720.
        static constexpr float LeftFraction = 0.19f;
        static constexpr float MinLeftWidth = 240.0f;
        static constexpr float MaxLeftWidth = 360.0f;
        static constexpr float RightFraction = 0.24f;
        static constexpr float MinRightWidth = 300.0f;
        static constexpr float MaxRightWidth = 440.0f;
        static constexpr float MaxSideShare = 0.6f;
        static constexpr float BottomFraction = 0.36f;
        static constexpr float MinBottomHeight = 220.0f;

        // All three must outlive the layer.
        EditorLayer(Application& application, EditorSession& session, const CommandRegistry& registry, std::shared_ptr<MemoryLogSink> log);
        ~EditorLayer() override;

        void OnDetach() override;
        void OnUpdate(const FrameTime& frameTime) override;
        void OnImGui() override;
        void OnRender() override;

        // The viewport's picture of the scene as the last frame drew it, without the user interface.
        bool CaptureViewport(Image& image, std::string& error);
        // What the viewport's picture shows at a pixel of it.
        bool Pick(uint32_t x, uint32_t y, PickResult& result, std::string& error);
        // Number of frames in which the viewport drew the scene (it skips frames in which nothing changed).
        uint64_t GetViewportFrames() const;
        // True: the viewport draws the scene in every frame, also when nothing it shows has changed (for
        // measurements, and for tests that change the scene or the renderer's settings behind the commands).
        void SetContinuousRendering(bool continuous);
        // Executes the commands the panels asked for that draw frames themselves (the picture of a plot); the
        // host calls it between two frames.
        void ExecuteDeferred();
        // Points the plot panel `index` drew in the last frame (tests watch the bound).
        uint32_t GetPlotDrawnPoints(uint32_t index) const;
        // The viewport's renderer; nullptr until it has drawn.
        SceneRenderer* GetSceneRenderer();
        // Number of messages the console drew the last time it was visible.
        uint32_t GetConsoleShownCount() const;
        // Number of commands the panels have executed.
        uint64_t GetExecutedCount() const;

        // The window was asked to close. Returns true if the program may end now; with unsaved changes it returns
        // false and asks the user (save, discard or cancel) - app.quit follows if the user lets it.
        bool RequestClose();

        private:
        struct Impl;

        std::unique_ptr<Impl> mImpl;
    };
}
