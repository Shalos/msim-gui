#include "bindings.h"

#include <cmath>

#include "mse/scene/fieldbinding.h"

namespace mse
{
    uint32_t applyBindings(Scene& scene)
    {
        uint32_t written = 0;
        const SimSettings& settings = scene.GetSettings();
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
            if(bindings == nullptr)
            {
                continue;
            }
            for(const Property& property : bindings->Fields)
            {
                BindingKey key;
                std::string ignored;
                const std::string* parameter = std::get_if<std::string>(&property.Value);
                double value = 0.0;
                if(parameter == nullptr || !parseBindingKey(property.Name, key, ignored) || !findNumberParameter(settings, *parameter, value))
                {
                    continue;
                }
                void* instance = scene.GetComponent(entity, *key.Component);
                if(instance == nullptr)
                {
                    continue;
                }
                key.Field->Set(instance, getBoundValue(key, key.Field->Get(instance), value));
                written++;
            }
        }
        return written;
    }

    bool setRunParameter(SimModel& model, std::string_view name, double value, ParameterChange& change, std::string& error)
    {
        double current = 0.0;
        if(!model.GetParameter(name, current))
        {
            error = "the settings have no parameter '" + std::string(name.substr(0, 64)) + "'";
            return false;
        }
        if(!std::isfinite(value))
        {
            error = "the value is not finite";
            return false;
        }
        //every bound field must take the value before anything changes
        if(!model.CheckBindings(name, value, error) || !model.SetParameter(name, value, error))
        {
            return false;
        }
        change.Applied = model.ApplyBindings(name);
        change.AtStart = model.GetStartBindingCount(name);
        return true;
    }
}
