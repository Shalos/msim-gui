#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/scene.h"

// The widths of a scene's signal blocks (docs/architecture.md, "Signal blocks: vector signals"): how many values each
// block's output carries in one pass, inferred from what comes in and from what each kind expects - never stored. No
// model is needed: a source's width is that of its quantity among the entity's signals (mse/scene/signalports.h).
//
// The rules per kind, u<k> the inputs and w(u<k>) the width of the block an input names - 1 where the input takes one
// element of it (Block.elements):
//   source                   1 for "<property>.<variable>", the number of the property's variables for "<property>"
//   constant, parameter      1
//   gain, bias, abs, saturation, dead_zone, derivative, integrator, low_pass      w(u1)
//   sum, product, divide, min, max, expression     the widest input: inputs of width 1 or of one width n > 1 (an input
//                            of width 1 goes into every element)
//   combine                  w(u1) + ... + w(u<k>), at most MaxSignalWidth
//   scope                    no output; its inputs together at most MaxScopeValues values
//   actuator                 no output; its input has width 1
//
// The inference orders the widths UNKNOWN < 1 < ... < 16 < 17 (more than a signal holds) < INVALID (a block with an
// error of its own: a source whose quantity the entity does not have, a number of inputs the kind does not take, an
// input that is no block or has no output, a bad entry of Block.elements; or an input that is INVALID). Every rule is
// monotone in that order, so a worklist - every block in scene order, then the takers of each block whose width
// changed - reaches the least fixed point; each width changes at most 18 times, so the rules are applied at most 18 x
// (blocks + links) times. Then the strongly connected components of the links (Tarjan's algorithm, iterative): an
// integrator or a low-pass still UNKNOWN on a loop gets 1, once (nothing else fixes the width of a loop of delaying
// and element-wise blocks), and the worklist runs again from its takers. A block still UNKNOWN after that lies on or
// after an algebraic loop, whose error is the plan's (mse/analysis/blockplan.h).
//
// The errors, per block in scene order, each skipped where an input the check needs is UNKNOWN, 17 or INVALID (one
// error, no cascade: E2 needs the input it is about, E1 the two it names, E3 and E5 every input, E4 the one), with the
// messages of docs/architecture.md, "Signal blocks: vector signals":
//   E1 (inputs/<k>)  two inputs of a multi-input kind whose widths are above 1 and differ
//   E2 (inputs/<k>)  an input that takes an element beyond the width of the block it names
//   E3 (inputs)      a combine that would have more than 16 values, on no loop
//   E4 (inputs/0)    an actuator whose input has more than one value
//   E5 (inputs)      a scope whose inputs have more than 16 values together
//   E6 (inputs)      a loop through a combine whose width grows: once per loop, on its first block in scene order
// (E7, a bad entry of Block.elements, is checkBlock's: blockrules.h.)
namespace mse
{
    // A width that nothing determines (yet), one beyond MaxSignalWidth, and that of a block with an error.
    inline constexpr uint32_t UnknownWidth = 0;
    inline constexpr uint32_t OverflowWidth = MaxSignalWidth + 1;
    inline constexpr uint32_t InvalidWidth = MaxSignalWidth + 2;
    // Most values a scope's inputs have together: a scope's tab is a plot (editor/src/plots.cpp asserts that it is
    // the plot's MaxPlotCurves).
    inline constexpr uint32_t MaxScopeValues = MaxSignalWidth;

    // True for a width of 1 ... MaxSignalWidth.
    constexpr bool isKnownWidth(uint32_t width)
    {
        return width >= 1 && width <= MaxSignalWidth;
    }

    struct BlockWidths
    {
        // The scene's blocks in scene order, and per block its width (UnknownWidth also for a scope and an actuator,
        // which have no output; InvalidWidth for either with an error of its own) and, for display only, its elements' labels (the variables of a source - "x", "y",
        // "phi" - carried through element-wise blocks; empty strings where there is none; empty unless the width is
        // known).
        std::vector<Entity> Blocks;
        std::vector<uint32_t> Widths;
        std::vector<std::vector<std::string>> Labels;
        // The rule applications of the worklist (its bound: 18 x (blocks + links)).
        uint64_t Steps = 0;

        // The index into Blocks of a block entity; Blocks.size() for an entity that is no block.
        uint32_t IndexOf(const Uuid& id) const;
        // The width of a block entity; UnknownWidth for one that is no block.
        uint32_t WidthOf(const Uuid& id) const;

        std::unordered_map<Uuid, uint32_t> Index;
    };

    struct WidthIssue
    {
        Entity Block = NullEntity;
        BlockIssue Issue;
    };

    // Infers the widths of every block of the scene and appends E1-E6 to `issues`. Returns false if there is an
    // issue. Linear in blocks and links but for the factor 18 above; allocates only its result and arrays of the
    // blocks' size.
    bool inferBlockWidths(const Scene& scene, BlockWidths& widths, std::vector<WidthIssue>& issues);
}
