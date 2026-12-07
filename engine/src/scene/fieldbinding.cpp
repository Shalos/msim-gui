#include "fieldbinding.h"

namespace mse
{
    namespace
    {
        constexpr const char* AxisNames[3] = {"x", "y", "z"};

        // What an error repeats of a key or a name from outside (AGENTS.md rule 9: 200 bytes).
        std::string quoteText(std::string_view text)
        {
            return "'" + std::string(text.substr(0, 128)) + "'";
        }

        bool checkRange(const FieldInfo& field, double value, std::string& error)
        {
            //the range of a DOUBLE and of every component of a VEC3 is the field's (checkFieldValue)
            return checkFieldValue(field, field.Type == FieldType::VEC3 ? FieldValue(Vec3(value)) : FieldValue(value), true, error);
        }
    }

    bool parseBindingKey(std::string_view key, BindingKey& parsed, std::string& error)
    {
        parsed = BindingKey();
        const uint64_t dot = key.find('.');
        if(dot == std::string_view::npos)
        {
            error = "the key " + quoteText(key) + " is no field: a key is \"<Component>.<field>\" or \"<Component>.<field>.<x|y|z>\"";
            return false;
        }
        const ComponentInfo* component = findComponent(key.substr(0, dot));
        if(component == nullptr || component->Singleton)
        {
            error = "there is no component " + quoteText(key.substr(0, dot));
            return false;
        }
        std::string_view rest = key.substr(dot + 1);
        int32_t axis = -1;
        const uint64_t second = rest.find('.');
        if(second != std::string_view::npos)
        {
            const std::string_view axisName = rest.substr(second + 1);
            for(int32_t i = 0; i < 3; ++i)
            {
                axis = axisName == AxisNames[i] ? i : axis;
            }
            rest = rest.substr(0, second);
            if(axis < 0)
            {
                error = "the key " + quoteText(key) + " names the component " + quoteText(axisName) + " of a vector: it is x, y or z";
                return false;
            }
        }
        const FieldInfo* field = findField(*component, rest);
        if(field == nullptr)
        {
            error = std::string(component->Name) + " has no field " + quoteText(rest);
            return false;
        }
        if(field->Type != FieldType::DOUBLE && field->Type != FieldType::VEC3)
        {
            error = std::string(component->Name) + "." + field->Name + " is no number: only a number or a vector of numbers can be bound";
            return false;
        }
        if(axis >= 0 && field->Type != FieldType::VEC3)
        {
            error = std::string(component->Name) + "." + field->Name + " is a number, not a vector: it has no component " + AxisNames[axis];
            return false;
        }
        if(field->Binding == FieldBinding::NONE)
        {
            error = std::string(component->Name) + "." + field->Name + " cannot be bound to a parameter (docs/components.md lists the fields that can)";
            return false;
        }
        parsed.Component = component;
        parsed.Field = field;
        parsed.Axis = axis;
        return true;
    }

    std::string makeBindingKey(const ComponentInfo& component, const FieldInfo& field, int32_t axis)
    {
        std::string key = std::string(component.Name) + "." + field.Name;
        if(axis >= 0 && axis < 3)
        {
            key += std::string(".") + AxisNames[axis];
        }
        return key;
    }

    const std::string* findBinding(const BindingsComponent& bindings, std::string_view key)
    {
        for(const Property& property : bindings.Fields)
        {
            if(property.Name == key)
            {
                return std::get_if<std::string>(&property.Value);
            }
        }
        return nullptr;
    }

    const std::string* findFieldBinding(const Scene& scene, Entity entity, const ComponentInfo& component, const FieldInfo& field, int32_t axis)
    {
        const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
        if(bindings == nullptr)
        {
            return nullptr;
        }
        if(const std::string* whole = findBinding(*bindings, makeBindingKey(component, field)))
        {
            return whole;
        }
        return axis >= 0 ? findBinding(*bindings, makeBindingKey(component, field, axis)) : nullptr;
    }

    bool isFieldBound(const BindingsComponent& bindings, const ComponentInfo& component, const FieldInfo& field)
    {
        for(int32_t axis = -1; axis < (field.Type == FieldType::VEC3 ? 3 : 0); ++axis)
        {
            for(const Property& property : bindings.Fields)
            {
                if(property.Name == makeBindingKey(component, field, axis))
                {
                    return true;
                }
            }
        }
        return false;
    }

    bool findNumberParameter(const SimSettings& settings, std::string_view name, double& value)
    {
        for(const Property& property : settings.Parameters)
        {
            if(property.Name == name)
            {
                if(const double* number = std::get_if<double>(&property.Value))
                {
                    value = *number;
                    return true;
                }
                return false;
            }
        }
        return false;
    }

    FieldValue getBoundValue(const BindingKey& key, const FieldValue& current, double parameter)
    {
        if(key.Field->Type == FieldType::DOUBLE)
        {
            return parameter;
        }
        Vec3 vector = std::get<Vec3>(current);
        if(key.Axis < 0)
        {
            vector = Vec3(parameter, parameter, parameter);
        }
        else
        {
            vector[key.Axis] = parameter;
        }
        return vector;
    }

    std::vector<BindingIssue> checkBindings(const Scene& scene, Entity entity, const BindingsComponent& bindings)
    {
        std::vector<BindingIssue> issues;
        const SimSettings& settings = scene.GetSettings();
        for(const Property& property : bindings.Fields)
        {
            BindingKey key;
            std::string error;
            if(!parseBindingKey(property.Name, key, error))
            {
                issues.push_back({property.Name, error});
                continue;
            }
            const std::string name = std::string(key.Component->Name) + "." + key.Field->Name;
            if(!scene.HasComponent(entity, *key.Component))
            {
                issues.push_back({property.Name, "the entity has no " + std::string(key.Component->Name) + " component: " + name + " cannot be bound here"});
                continue;
            }
            if(key.Axis >= 0 && findBinding(bindings, makeBindingKey(*key.Component, *key.Field)) != nullptr)
            {
                issues.push_back({property.Name, name + " is bound as a whole and by component: keep one of the two"});
                continue;
            }
            const std::string* parameter = std::get_if<std::string>(&property.Value);
            if(parameter == nullptr)
            {
                issues.push_back({property.Name, "the value must be the name of a parameter of the settings, as a string"});
                continue;
            }
            double value = 0.0;
            if(!findNumberParameter(settings, *parameter, value))
            {
                issues.push_back({property.Name, "the settings have no number parameter " + quoteText(*parameter) + ": SimSettings.parameters lists them"});
                continue;
            }
            if(!checkRange(*key.Field, value, error))
            {
                issues.push_back({property.Name, "the parameter " + quoteText(*parameter) + " is " + formatDouble(value) + ", outside the range of " + name + ": " + error});
            }
        }
        return issues;
    }
}
