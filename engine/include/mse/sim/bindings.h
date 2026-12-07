#pragma once

#include <cstdint>
#include <string>
#include <string_view>

#include "mse/scene/scene.h"
#include "mse/sim/modelbuild.h"

// Parameter bindings in a run (the Bindings component; docs/architecture.md, "Parameter bindings: storage and fields"). A run works on a
// copy of the scene: applyBindings writes the parameters' values into the bound fields of that copy before the
// model is built (SimRunner::Start), so the model's plan, check and build read plain values and a bound model is
// the model with those values typed, bit for bit. During a run, setRunParameter changes a parameter and the fields
// bound to it that msim-core can change between steps. The editor and the exported program use these functions
// alike (both start runs through SimRunner).
namespace mse
{
    // Writes, for every binding of every Bindings component of the scene, the value of its parameter into the field
    // it names (mse/scene/fieldbinding.h, getBoundValue), in scene order and in the order of each component's keys.
    // A binding that checkBindings refuses (an unknown key, a parameter that is missing or no number, a component
    // the entity lacks) writes nothing: the scene's validation reports it, and a model is not built from it.
    // Returns the number of fields written.
    uint32_t applyBindings(Scene& scene);

    // What a change of a parameter during a run did: the fields bound to it that follow (FieldBinding::RUN) and
    // those that keep their start value (FieldBinding::START: a mass, an initial velocity, a joint's length).
    struct ParameterChange
    {
        uint32_t Applied = 0;
        uint32_t AtStart = 0;
    };

    // Changes a parameter of a run's model - every driver's expression uses the new value from the next step on
    // (SimModel::SetParameter) - and writes it into the fields bound to it that can change between steps
    // (SimModel::ApplyBindings). Refused, with nothing changed, for a parameter the model does not have, a value
    // that is not finite and a value that would put a bound field out of its range.
    bool setRunParameter(SimModel& model, std::string_view name, double value, ParameterChange& change, std::string& error);
}
