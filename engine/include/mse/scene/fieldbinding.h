#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mse/scene/reflection.h"
#include "mse/scene/scene.h"

// Bindings of fields to parameters (the Bindings component, docs/architecture.md, "Parameter bindings: storage and fields"): what a key
// names, whether a binding is valid, and how a parameter's value is written into a field. The scene's validation,
// the run (mse/sim/bindings.h), the commands and the node editor read the keys only through this.
namespace mse
{
    // The field a key names: "<Component>.<field>" (Axis -1: the whole field; a vector gets the value in every
    // component) or "<Component>.<field>.<x|y|z>" (Axis 0, 1, 2: one component of a VEC3).
    struct BindingKey
    {
        const ComponentInfo* Component = nullptr;
        const FieldInfo* Field = nullptr;
        int32_t Axis = -1;
    };

    // Reads a key: the component and the field exist in the reflection table, the field is DOUBLE or VEC3 and
    // bindable (FieldInfo::Binding), an axis only on a VEC3. Returns false and the reason.
    bool parseBindingKey(std::string_view key, BindingKey& parsed, std::string& error);
    // "<Component>.<field>" or "<Component>.<field>.<axis>".
    std::string makeBindingKey(const ComponentInfo& component, const FieldInfo& field, int32_t axis = -1);

    // The parameter a key is bound to in a Bindings component; nullptr if it is not bound (or not to a name).
    const std::string* findBinding(const BindingsComponent& bindings, std::string_view key);
    // The binding of a field of an entity, by component and field, and for a VEC3 by axis: a binding of the whole
    // field counts for every axis. nullptr if none.
    const std::string* findFieldBinding(const Scene& scene, Entity entity, const ComponentInfo& component, const FieldInfo& field, int32_t axis = -1);
    // True if the key or (for a VEC3) the whole field or one of its axes is bound: a key "Body.force.x" is taken
    // while "Body.force" is bound, and the other way round.
    bool isFieldBound(const BindingsComponent& bindings, const ComponentInfo& component, const FieldInfo& field);

    // The number parameter of the settings of that name; false if there is none (or it is no number).
    bool findNumberParameter(const SimSettings& settings, std::string_view name, double& value);

    // The value a bound field gets: the field's value with the parameter's value written into it (into every
    // component of a whole VEC3, into one component of an axis key). The same function gives a run's start values
    // and its changes during a run, so the two are the same doubles.
    FieldValue getBoundValue(const BindingKey& key, const FieldValue& current, double parameter);

    // One problem of a Bindings component: the key it is about (empty: the component as a whole) and the message.
    struct BindingIssue
    {
        std::string Key;
        std::string Message;
    };

    // Checks the Bindings component of an entity against the scene: every key is valid (parseBindingKey), its
    // component is on the entity, its value is the name of a number parameter of the settings whose value is
    // within the field's range, and no VEC3 is bound whole and by component. One issue per key that fails.
    std::vector<BindingIssue> checkBindings(const Scene& scene, Entity entity, const BindingsComponent& bindings);
}
