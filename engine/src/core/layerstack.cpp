#include "layerstack.h"

#include <utility>

#include "mse/core/asserts.h"

namespace mse
{
    LayerStack::~LayerStack()
    {
        Clear();
    }

    Layer* LayerStack::PushLayer(std::unique_ptr<Layer> layer)
    {
        MSE_ASSERT(layer != nullptr, "PushLayer needs a layer");
        if(!layer)
        {
            return nullptr;
        }
        Layer* added = layer.get();
        mLayers.insert(mLayers.begin() + mOverlayStart, std::move(layer));
        ++mOverlayStart;
        added->OnAttach();
        return added;
    }

    Layer* LayerStack::PushOverlay(std::unique_ptr<Layer> layer)
    {
        MSE_ASSERT(layer != nullptr, "PushOverlay needs a layer");
        if(!layer)
        {
            return nullptr;
        }
        Layer* added = layer.get();
        mLayers.push_back(std::move(layer));
        added->OnAttach();
        return added;
    }

    bool LayerStack::PopLayer(Layer* layer)
    {
        for(uint32_t i = 0; i < mLayers.size(); ++i)
        {
            if(mLayers[i].get() == layer)
            {
                layer->OnDetach();
                mLayers.erase(mLayers.begin() + i);
                if(i < mOverlayStart)
                {
                    --mOverlayStart;
                }
                return true;
            }
        }
        return false;
    }

    void LayerStack::Clear()
    {
        while(!mLayers.empty())
        {
            mLayers.back()->OnDetach();
            mLayers.pop_back();
        }
        mOverlayStart = 0;
    }

    uint32_t LayerStack::GetCount() const
    {
        return static_cast<uint32_t>(mLayers.size());
    }

    Layer* LayerStack::GetLayer(uint32_t index) const
    {
        return index < mLayers.size() ? mLayers[index].get() : nullptr;
    }

    void LayerStack::DispatchEvent(Event& event)
    {
        for(uint32_t i = GetCount(); i > 0 && !event.Handled; --i)
        {
            mLayers[i - 1]->OnEvent(event);
        }
    }

    void LayerStack::Update(const FrameTime& frameTime)
    {
        for(const std::unique_ptr<Layer>& layer : mLayers)
        {
            layer->OnUpdate(frameTime);
        }
    }

    void LayerStack::ImGui()
    {
        for(const std::unique_ptr<Layer>& layer : mLayers)
        {
            layer->OnImGui();
        }
    }

    void LayerStack::Render()
    {
        for(const std::unique_ptr<Layer>& layer : mLayers)
        {
            layer->OnRender();
        }
    }
}
