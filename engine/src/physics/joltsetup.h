#pragma once

#include <cstdint>

// The one-time preparation of the collision library (Jolt Physics) for this process.
namespace mse
{
    // Installs the counting allocation functions, the trace and assert callbacks, the factory and the shape types.
    // The first call does the work, later calls return at once. Nothing is undone before the process ends: the
    // shapes of every world refer to what is registered here. Not thread-safe, like the rest of the module.
    void ensureJoltReady();
}
