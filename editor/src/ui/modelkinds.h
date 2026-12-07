#pragma once

#include <cstdint>
#include <string>

#include "icons.h"

#include "mse/scene/components.h"

// What the model tree and the diagram both say about a thing of the model: the icon of a joint's type and of a
// block's kind, a block's detail line, a short number, an enumeration value's name. Private to the editor library.
namespace mse::editor::ui
{
    // Default runnable Lua template pre-populated when creating a BlockKind::SCRIPT block from the UI.
    inline constexpr const char* DefaultScriptBlockCode = "function step(t, dt, u, state)\n    return u[1] or 0\nend";

    Icon jointIcon(JointType type);
    Icon forceIcon(ForceType type);
    Icon blockIcon(BlockKind kind);
    // A force's detail: its kind and key value ("9.80665 m/s²", "k 10", "Cd 0.47").
    std::string forceDetail(const ForceComponent& force, const SimSettings& settings);
    // A block's detail: its kind and its key value ("gain -40", "sum + - +").
    std::string blockDetail(const BlockComponent& block);
    // The shortest text that reads back as the same double ("0.5", "1e-06").
    std::string shortNumber(double value);
    // The name of an enumeration value of a field, by the reflection table ("?" if there is none).
    std::string enumName(const char* component, const char* field, int64_t index);
}
