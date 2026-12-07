#pragma once

#include <string>

#include "mse/core/events.h"
#include "mse/core/frametime.h"

namespace mse
{
    // A part of the program that takes part in the frame: the editor user interface, later the scene view and the
    // runtime. The application calls the functions in this order every frame: OnEvent for each pending event (top layer
    // first), OnUpdate, OnImGui (between ImGui::NewFrame and ImGui::Render), OnRender (draw into the application's
    // framebuffer; the ImGui draw data is rendered after all layers). A layer that needs the application takes a
    // reference to it in its constructor.
    class Layer
    {
        public:
        explicit Layer(std::string name);
        virtual ~Layer() = default;

        const std::string& GetName() const;

        virtual void OnAttach();
        virtual void OnDetach();
        virtual void OnEvent(Event& event);
        virtual void OnUpdate(const FrameTime& frameTime);
        virtual void OnImGui();
        virtual void OnRender();

        private:
        std::string mName;
    };
}
