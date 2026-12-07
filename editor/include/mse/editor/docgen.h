#pragma once

#include <string>

#include "mse/editor/commandregistry.h"

// The generated reference documents. tools/check_docs.sh compares them with docs/commands.md and docs/components.md
// (a test and a CI step), so the documents cannot fall behind the registry and the reflection table.
namespace mse::editor
{
    // docs/commands.md: every registered command with its documentation, effect, parameters, result and example.
    std::string generateCommandDocs(const CommandRegistry& registry);
    // docs/components.md: every component of the reflection table with its fields.
    std::string generateComponentDocs();
}
