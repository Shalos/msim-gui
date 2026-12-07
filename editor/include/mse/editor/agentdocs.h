#pragma once

#include <string>
#include <string_view>
#include <vector>

#include "mse/editor/commandregistry.h"

// The documents the program itself serves to an agent: the generated references (printed from the registries at run
// time, so they always describe this program), the guide and the skill that teach an agent to use the program, and
// the skill's worked examples - compiled into the program (mse_embed_files), so an installed program has them
// without any file. The command agent.read_document returns them on every transport; under the Model Context
// Protocol they are also the resources "msim://<name>".
namespace mse::editor
{
    struct AgentDocument
    {
        // "docs/commands", "skills/mse-build-simulation/SKILL.md", ...: the file's place in the repository,
        // without ".md" for the documents of docs/.
        std::string Name;
        std::string Title;
        std::string Description;
        // "text/markdown", "application/jsonl", "text/x-lua"
        std::string MimeType;
    };

    // In a fixed order: the references, the guide, the skill, its examples.
    const std::vector<AgentDocument>& listAgentDocuments();
    // The text of a document; false if there is none of that name.
    bool readAgentDocument(const CommandRegistry& registry, std::string_view name, std::string& text);
}
