#include "agentdocs.h"

#include <span>

#include "agentdocuments.h"
#include "mse/editor/docgen.h"
#include "mse/script/scriptapi.h"

namespace mse::editor
{
    namespace
    {
        std::string toText(std::span<const uint8_t> bytes)
        {
            return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());  // bytes as characters
        }
    }

    const std::vector<AgentDocument>& listAgentDocuments()
    {
        static const std::vector<AgentDocument> documents = {
            {"docs/commands", "Command reference", "Every command with its parameters, result and an example; the error codes. Large: agent.describe_commands is the compact form.", "text/markdown"},
            {"docs/components", "Component reference", "Every component of a model with its fields: type, unit, default, range and where it applies.", "text/markdown"},
            {"docs/lua-api", "Lua script API", "Every function a Lua script can call, with its signature and an example.", "text/markdown"},
            {"docs/agent-guide", "Guide for agents", "How to drive the editor: transports, the working loop, errors, events, pictures, limits.", "text/markdown"},
            {"skills/mse-build-simulation/SKILL.md", "Skill: build and analyse a simulation", "The procedure and the model's concepts, with worked examples.", "text/markdown"},
            {"skills/mse-build-simulation/examples/four_bar.jsonl", "Example: four-bar linkage", "Requests that build, run and analyse a four-bar linkage.", "application/jsonl"},
            {"skills/mse-build-simulation/examples/slider_crank.jsonl", "Example: slider-crank", "Requests that build, run and analyse a slider-crank.", "application/jsonl"},
            {"skills/mse-build-simulation/examples/falling_ball.jsonl", "Example: falling ball with a contact callback", "Requests that drop a ball on a floor with a script that counts the contacts.", "application/jsonl"},
            {"skills/mse-build-simulation/examples/bounce_counter.lua", "Example: contact callback", "The Lua script of the falling ball.", "text/x-lua"},
        };
        return documents;
    }

    bool readAgentDocument(const CommandRegistry& registry, std::string_view name, std::string& text)
    {
        if(name == "docs/commands")
        {
            text = generateCommandDocs(registry);
        }
        else if(name == "docs/components")
        {
            text = generateComponentDocs();
        }
        else if(name == "docs/lua-api")
        {
            text = generateScriptApiDocs();
        }
        else if(name == "docs/agent-guide")
        {
            text = toText(embedded::agentGuide());
        }
        else if(name == "skills/mse-build-simulation/SKILL.md")
        {
            text = toText(embedded::skillBuildSimulation());
        }
        else if(name == "skills/mse-build-simulation/examples/four_bar.jsonl")
        {
            text = toText(embedded::exampleFourBar());
        }
        else if(name == "skills/mse-build-simulation/examples/slider_crank.jsonl")
        {
            text = toText(embedded::exampleSliderCrank());
        }
        else if(name == "skills/mse-build-simulation/examples/falling_ball.jsonl")
        {
            text = toText(embedded::exampleFallingBall());
        }
        else if(name == "skills/mse-build-simulation/examples/bounce_counter.lua")
        {
            text = toText(embedded::exampleBounceCounter());
        }
        else
        {
            return false;
        }
        return true;
    }
}
