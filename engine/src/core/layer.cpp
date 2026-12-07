#include "layer.h"

#include <utility>

namespace mse
{
    Layer::Layer(std::string name) : mName(std::move(name))
    {
    }

    const std::string& Layer::GetName() const
    {
        return mName;
    }

    void Layer::OnAttach()
    {
    }

    void Layer::OnDetach()
    {
    }

    void Layer::OnEvent(Event&)
    {
    }

    void Layer::OnUpdate(const FrameTime&)
    {
    }

    void Layer::OnImGui()
    {
    }

    void Layer::OnRender()
    {
    }
}
