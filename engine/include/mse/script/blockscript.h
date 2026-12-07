#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/analysis/blockrun.h"
#include "mse/scene/scene.h"
#include "mse/script/scriptrun.h"

// Sandboxed Lua evaluator for BlockKind::SCRIPT signal blocks (implements BlockScriptEvaluator from
// mse/analysis/blockrun.h). No Lua headers are exposed here: only engine/src/script includes Lua.
//
// Each script block runs in an isolated chunk environment backed by the engine's ScriptHost sandbox (bounded memory,
// deterministic instruction budget with WallSeconds = 0, deterministic math.randomseed, stripped os/io/package/debug,
// and no sim/scene/physics/results/input/editor mutation APIs). A block script must define function step(t, dt, u, state)
// and may optionally define function init(state).
namespace mse
{
    // True if the scene has at least one BlockKind::SCRIPT block.
    bool hasScriptBlock(const Scene& scene);

    class LuaBlockScriptEvaluator : public BlockScriptEvaluator
    {
        public:
        explicit LuaBlockScriptEvaluator(const ScriptRunOptions& options);
        ~LuaBlockScriptEvaluator() override;
        LuaBlockScriptEvaluator(const LuaBlockScriptEvaluator&) = delete;
        LuaBlockScriptEvaluator& operator=(const LuaBlockScriptEvaluator&) = delete;

        bool Prepare(const std::vector<ScriptBlockBinding>& bindings, ModelReport& report) override;
        bool Reset(std::string& error) override;
        bool Step(uint32_t bindingIndex, double time, double dt, std::span<const std::span<const double>> inputs, std::span<double> output, std::string& error) override;
        void End() override;

        private:
        struct Impl;
        std::unique_ptr<Impl> mImpl;
    };

    // Checks a BlockKind::SCRIPT block's inline code or file asset without stepping: verifies file readability,
    // Lua text syntax, top-level chunk load in the stripped block sandbox, and that step is a function (and init, if
    // present, is a function). Returns false with a single-line diagnostic in `error` on failure.
    bool checkBlockScript(std::string_view code, std::string_view asset, std::string_view blockName, const std::filesystem::path& projectDirectory, const ScriptLimits& limits, std::string& error, const std::filesystem::path& fence = {});
}
