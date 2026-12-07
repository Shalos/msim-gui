#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "mse/core/layer.h"

namespace mse
{
    // Ordered list of layers: normal layers first, overlays after them. Updates and rendering run from the bottom
    // (index 0) to the top; events run from the top to the bottom until a layer marks the event handled.
    class LayerStack
    {
        public:
        LayerStack() = default;
        ~LayerStack();
        LayerStack(const LayerStack&) = delete;
        LayerStack& operator=(const LayerStack&) = delete;

        // Adds a layer above the other normal layers (below all overlays) and calls OnAttach. Returns the layer.
        Layer* PushLayer(std::unique_ptr<Layer> layer);
        // Adds a layer on top of everything and calls OnAttach. Returns the layer.
        Layer* PushOverlay(std::unique_ptr<Layer> layer);
        // Calls OnDetach and removes the layer. Returns false if the layer is not in the stack.
        bool PopLayer(Layer* layer);
        // Detaches and removes all layers, top first.
        void Clear();

        uint32_t GetCount() const;
        Layer* GetLayer(uint32_t index) const;

        void DispatchEvent(Event& event);
        void Update(const FrameTime& frameTime);
        void ImGui();
        void Render();

        private:
        std::vector<std::unique_ptr<Layer>> mLayers;
        uint32_t mOverlayStart = 0;
    };
}
