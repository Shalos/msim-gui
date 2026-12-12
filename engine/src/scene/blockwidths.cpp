#include "blockwidths.h"

#include <algorithm>
#include <deque>

#include "mse/scene/signalports.h"

namespace mse
{
    namespace
    {
        // Most blocks the message of a loop through a combine names (as the plan's loop message).
        constexpr uint32_t MaxLoopNames = 8;

        bool isMultiInput(BlockKind kind)
        {
            switch(kind)
            {
            case BlockKind::SUM:
            case BlockKind::PRODUCT:
            case BlockKind::DIVIDE:
            case BlockKind::MIN:
            case BlockKind::MAX:
            case BlockKind::EXPRESSION:
            case BlockKind::SWITCH:
                return true;
            default:
                return false;
            }
        }

        bool isElementWise(BlockKind kind)
        {
            switch(kind)
            {
            case BlockKind::GAIN:
            case BlockKind::BIAS:
            case BlockKind::ABS:
            case BlockKind::SATURATION:
            case BlockKind::DEAD_ZONE:
            case BlockKind::DERIVATIVE:
            case BlockKind::INTEGRATOR:
            case BlockKind::LOW_PASS:
            case BlockKind::PID:
            case BlockKind::RATE_LIMITER:
            case BlockKind::RELAY:
            case BlockKind::UNIT_DELAY:
            case BlockKind::TIME_DELAY:
            case BlockKind::ZOH:
                return true;
            default:
                return false;
            }
        }

        // What the inference keeps of one block.
        struct Node
        {
            const BlockComponent* Component = nullptr;
            // The blocks of its inputs (indices) and the element each takes (0: the whole signal).
            std::vector<uint32_t> Inputs;
            std::vector<uint32_t> Elements;
            // Its width is not given by a rule: a source, a constant, a parameter, a block with an error of its own
            // (INVALID), a scope or an actuator.
            bool Fixed = false;
            bool OwnError = false;
        };

        std::string quoted(const Scene& scene, Entity entity)
        {
            return "'" + scene.GetName(entity).substr(0, 64) + "'";
        }

        std::string values(uint32_t count)
        {
            return std::to_string(count) + (count == 1 ? " value" : " values");
        }
    }

    uint32_t BlockWidths::IndexOf(const Uuid& id) const
    {
        const auto found = Index.find(id);
        return found != Index.end() ? found->second : static_cast<uint32_t>(Blocks.size());
    }

    uint32_t BlockWidths::WidthOf(const Uuid& id) const
    {
        const uint32_t index = IndexOf(id);
        return index < Widths.size() ? Widths[index] : UnknownWidth;
    }

    bool inferBlockWidths(const Scene& scene, BlockWidths& widths, std::vector<WidthIssue>& issues)
    {
        widths = BlockWidths();
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            if(scene.TryGet<BlockComponent>(entity) != nullptr)
            {
                widths.Index.emplace(scene.GetId(entity), static_cast<uint32_t>(widths.Blocks.size()));
                widths.Blocks.push_back(entity);
            }
        }
        const uint32_t count = static_cast<uint32_t>(widths.Blocks.size());
        widths.Widths.assign(count, UnknownWidth);
        widths.Labels.assign(count, {});
        std::vector<Node> nodes(count);
        std::vector<std::vector<uint32_t>> takers(count);
        std::vector<std::vector<std::string>> labels(count);

        //step 1: the widths no rule gives, and the blocks with an error of their own
        for(uint32_t b = 0; b < count; ++b)
        {
            Node& node = nodes[b];
            const BlockComponent& block = *scene.TryGet<BlockComponent>(widths.Blocks[b]);
            node.Component = &block;
            const BlockInputCount allowed = getBlockInputCount(block.Kind);
            const uint32_t inputs = allowed.Max > 0 ? static_cast<uint32_t>(block.Inputs.size()) : 0;
            node.OwnError = allowed.Max > 0 && (inputs < allowed.Min || inputs > allowed.Max);
            for(uint32_t k = 0; k < inputs && k < allowed.Max; ++k)
            {
                const uint32_t named = widths.IndexOf(block.Inputs[k]);
                if(named == count || !hasBlockOutput(scene.TryGet<BlockComponent>(widths.Blocks[named])->Kind))
                {
                    node.OwnError = true;
                    continue;
                }
                node.Inputs.push_back(named);
                node.Elements.push_back(getInputElement(block, k));
                takers[named].push_back(b);
            }
            std::vector<BlockIssue> elementIssues;
            checkBlockElements(block, elementIssues);
            node.OwnError = node.OwnError || !elementIssues.empty();
            node.Fixed = true;
            if(node.OwnError)
            {
                widths.Widths[b] = InvalidWidth;
                continue;
            }
            switch(block.Kind)
            {
            case BlockKind::SOURCE:
            {
                const Entity source = block.Source.IsNil() ? NullEntity : scene.FindEntity(block.Source);
                const std::vector<SignalProperty> properties = getSignalProperties(scene, source);
                const uint64_t dot = block.Quantity.find('.');
                const SignalProperty* property = findSignalProperty(properties, block.Quantity.substr(0, dot));
                widths.Widths[b] = InvalidWidth;
                if(property != nullptr && dot == std::string::npos)
                {
                    widths.Widths[b] = static_cast<uint32_t>(property->Variables.size());
                    for(const SignalVariable& variable : property->Variables)
                    {
                        labels[b].push_back(variable.Name);
                    }
                }
                else if(property != nullptr)
                {
                    const std::string variable = block.Quantity.substr(dot + 1);
                    if(std::any_of(property->Variables.begin(), property->Variables.end(), [&variable](const SignalVariable& v)
                                   {
                                       return v.Name == variable;
                                   }))
                    {
                        widths.Widths[b] = 1;
                        labels[b].push_back(variable);
                    }
                }
                break;
            }
            case BlockKind::CONSTANT:
            case BlockKind::PARAMETER:
            case BlockKind::STEP:
            case BlockKind::RAMP:
            case BlockKind::SINE:
            case BlockKind::PULSE:
            case BlockKind::CLOCK:
                widths.Widths[b] = 1;
                labels[b].push_back("");
                break;
            case BlockKind::SCRIPT:
                if(block.OutputWidth >= 1 && block.OutputWidth <= static_cast<int32_t>(MaxSignalWidth))
                {
                    widths.Widths[b] = static_cast<uint32_t>(block.OutputWidth);
                    labels[b].assign(static_cast<uint64_t>(block.OutputWidth), "");
                }
                else
                {
                    node.OwnError = true;
                    widths.Widths[b] = InvalidWidth;
                }
                break;
            default:
                if(!hasBlockOutput(block.Kind))
                {
                    break;
                }
                node.Fixed = false;
                break;
            }
        }

        //the effective width of an input: the named block's, or 1 where the input takes one element of a known one
        const auto effective = [&widths, &nodes](uint32_t b, uint32_t k)
        {
            const uint32_t w = widths.Widths[nodes[b].Inputs[k]];
            return isKnownWidth(w) && nodes[b].Elements[k] > 0 ? 1u : w;
        };
        //step 3: the rule of a block
        const auto rule = [&nodes, &effective](uint32_t b)
        {
            const Node& node = nodes[b];
            uint32_t largest = UnknownWidth;
            uint32_t total = 0;
            bool unknown = false;
            for(uint32_t k = 0; k < node.Inputs.size(); ++k)
            {
                const uint32_t w = effective(b, k);
                if(w == InvalidWidth)
                {
                    return InvalidWidth;
                }
                unknown = unknown || w == UnknownWidth;
                largest = std::max(largest, w);
                total += w;
            }
            const BlockKind kind = node.Component->Kind;
            if(isElementWise(kind))
            {
                return effective(b, 0);
            }
            if(kind == BlockKind::COMBINE)
            {
                return unknown ? UnknownWidth : std::min(total, OverflowWidth);
            }
            return largest;
        };
        //step 4: the worklist
        std::deque<uint32_t> queue;
        std::vector<uint8_t> queued(count, 0);
        const auto run = [&]()
        {
            while(!queue.empty())
            {
                const uint32_t b = queue.front();
                queue.pop_front();
                queued[b] = 0;
                if(nodes[b].Fixed)
                {
                    continue;
                }
                widths.Steps++;
                const uint32_t w = rule(b);
                if(w == widths.Widths[b])
                {
                    continue;
                }
                widths.Widths[b] = w;
                for(const uint32_t taker : takers[b])
                {
                    if(queued[taker] == 0 && !nodes[taker].Fixed)
                    {
                        queued[taker] = 1;
                        queue.push_back(taker);
                    }
                }
            }
        };
        for(uint32_t b = 0; b < count; ++b)
        {
            if(!nodes[b].Fixed)
            {
                queued[b] = 1;
                queue.push_back(b);
            }
        }
        run();

        //step 5: the strongly connected components of the links input -> block (Tarjan's algorithm, iterative)
        std::vector<uint32_t> component(count, count);
        std::vector<uint32_t> componentSize;
        {
            std::vector<uint32_t> order(count, count);
            std::vector<uint32_t> low(count, 0);
            std::vector<uint8_t> onStack(count, 0);
            std::vector<uint32_t> stack;
            std::vector<std::pair<uint32_t, uint32_t>> calls;
            uint32_t visited = 0;
            for(uint32_t root = 0; root < count; ++root)
            {
                if(order[root] != count)
                {
                    continue;
                }
                calls.push_back({root, 0});
                while(!calls.empty())
                {
                    auto& [v, next] = calls.back();
                    if(next == 0)
                    {
                        order[v] = low[v] = visited++;
                        stack.push_back(v);
                        onStack[v] = 1;
                    }
                    if(next < takers[v].size())
                    {
                        const uint32_t w = takers[v][next++];
                        if(order[w] == count)
                        {
                            calls.push_back({w, 0});
                        }
                        else if(onStack[w] != 0)
                        {
                            low[v] = std::min(low[v], order[w]);
                        }
                        continue;
                    }
                    const uint32_t done = v;
                    calls.pop_back();
                    if(!calls.empty())
                    {
                        low[calls.back().first] = std::min(low[calls.back().first], low[done]);
                    }
                    if(low[done] == order[done])
                    {
                        const uint32_t id = static_cast<uint32_t>(componentSize.size());
                        componentSize.push_back(0);
                        //the members are the stack down to the component's root
                        bool more = true;
                        while(more)
                        {
                            const uint32_t member = stack.back();
                            stack.pop_back();
                            onStack[member] = 0;
                            component[member] = id;
                            componentSize[id]++;
                            more = member != done;
                        }
                    }
                }
            }
        }
        const auto onLoop = [&](uint32_t b)
        {
            return componentSize[component[b]] >= 2 || std::find(nodes[b].Inputs.begin(), nodes[b].Inputs.end(), b) != nodes[b].Inputs.end();
        };
        //a loop of delaying and element-wise blocks that nothing fixes: its integrators and low-passes get 1, once
        for(uint32_t b = 0; b < count; ++b)
        {
            if(!nodes[b].Fixed && isDelayingBlock(nodes[b].Component->Kind) && widths.Widths[b] == UnknownWidth && onLoop(b))
            {
                widths.Widths[b] = 1;
                for(const uint32_t taker : takers[b])
                {
                    if(queued[taker] == 0 && !nodes[taker].Fixed)
                    {
                        queued[taker] = 1;
                        queue.push_back(taker);
                    }
                }
            }
        }
        run();

        //step 6: the checks, per block in scene order
        const uint64_t before = issues.size();
        std::vector<uint8_t> reportedLoop(componentSize.size(), 0);
        for(uint32_t b = 0; b < count; ++b)
        {
            const Node& node = nodes[b];
            const Entity entity = widths.Blocks[b];
            const BlockKind kind = node.Component->Kind;
            const uint32_t inputs = static_cast<uint32_t>(node.Inputs.size());
            if(node.OwnError)
            {
                continue;
            }
            //E6: a combine on a loop whose width grows, once per loop, at the loop's first block (this one, if the
            //loop's combine comes later in scene order); its inputs from outside the loop are of known widths
            if(onLoop(b) && reportedLoop[component[b]] == 0)
            {
                for(uint32_t c = b; c < count; ++c)
                {
                    if(component[c] != component[b] || nodes[c].OwnError || nodes[c].Component->Kind != BlockKind::COMBINE || widths.Widths[c] != OverflowWidth)
                    {
                        continue;
                    }
                    bool outside = true;
                    for(uint32_t k = 0; k < nodes[c].Inputs.size(); ++k)
                    {
                        outside = outside && (component[nodes[c].Inputs[k]] == component[c] || isKnownWidth(effective(c, k)));
                    }
                    //a 17 that enters the loop from outside, at any of its blocks, is the error of the block it comes from
                    //(E3 or E5 there), not the loop's: the loop's width does not grow by itself
                    for(uint32_t m = 0; m < count && outside; ++m)
                    {
                        for(uint32_t k = 0; component[m] == component[c] && k < nodes[m].Inputs.size(); ++k)
                        {
                            outside = outside && !(component[nodes[m].Inputs[k]] != component[c] && effective(m, k) == OverflowWidth);
                        }
                    }
                    if(!outside)
                    {
                        continue;
                    }
                    //walk from the combine against the links, along inputs in the loop, until a block repeats
                    std::vector<uint32_t> walk;
                    std::vector<int32_t> seen(count, -1);
                    uint32_t current = c;
                    while(seen[current] < 0)
                    {
                        seen[current] = static_cast<int32_t>(walk.size());
                        walk.push_back(current);
                        uint32_t next = current;
                        for(const uint32_t input : nodes[current].Inputs)
                        {
                            if(component[input] == component[c])
                            {
                                next = input;
                                break;
                            }
                        }
                        current = next;
                    }
                    const uint64_t first = static_cast<uint64_t>(seen[current]);
                    std::string text = quoted(scene, widths.Blocks[walk[first]]);
                    uint32_t listed = 1;
                    for(uint64_t i = walk.size() - 1; i > first; --i)
                    {
                        if(listed == MaxLoopNames)
                        {
                            text += " -> ... (" + std::to_string(i - first) + " more)";
                            break;
                        }
                        text += " -> " + quoted(scene, widths.Blocks[walk[i]]);
                        listed++;
                    }
                    text += " -> " + quoted(scene, widths.Blocks[walk[first]]);
                    issues.push_back({entity, {"inputs", "the blocks " + text + " form a loop through a combine block, so its width would grow with every pass: a loop keeps its width"}});
                    break;
                }
                reportedLoop[component[b]] = 1;
            }
            //each check is skipped where an input it needs has no known width (UNKNOWN, 17, INVALID): E2 needs the
            //input it is about, E1 the two inputs it names (a third without a width hides nothing), E3 and E5 every
            //input, E4 the one input
            bool known = true;
            for(uint32_t k = 0; k < inputs; ++k)
            {
                known = known && isKnownWidth(effective(b, k));
            }
            for(uint32_t k = 0; k < inputs; ++k)
            {
                const uint32_t w = widths.Widths[node.Inputs[k]];
                if(isKnownWidth(w) && node.Elements[k] > w)
                {
                    issues.push_back({entity, {"inputs/" + std::to_string(k), "input " + std::to_string(k + 1) + " takes element " + std::to_string(node.Elements[k]) + " of " + quoted(scene, widths.Blocks[node.Inputs[k]]) + ", which has " + values(w)}});
                }
            }
            if(isMultiInput(kind))
            {
                uint32_t j = inputs;
                for(uint32_t k = 0; k < inputs; ++k)
                {
                    const uint32_t w = effective(b, k);
                    if(!isKnownWidth(w) || w == 1)
                    {
                        continue;
                    }
                    if(j == inputs)
                    {
                        j = k;
                    }
                    else if(w != effective(b, j))
                    {
                        issues.push_back({entity, {"inputs/" + std::to_string(k), "input " + std::to_string(k + 1) + " (" + quoted(scene, widths.Blocks[node.Inputs[k]]) + ") has " + values(w) + " and input " + std::to_string(j + 1) + " (" + quoted(scene, widths.Blocks[node.Inputs[j]]) + ") has " + std::to_string(effective(b, j)) + ": " + describeBlockKind(kind) + " takes inputs of one width (an input of one value goes into every element)"}});
                        break;
                    }
                }
            }
            if(!known)
            {
                continue;
            }
            if(kind == BlockKind::COMBINE && widths.Widths[b] == OverflowWidth && !onLoop(b))
            {
                issues.push_back({entity, {"inputs", quoted(scene, entity) + " would have more than " + std::to_string(MaxSignalWidth) + " values: a signal has at most " + std::to_string(MaxSignalWidth)}});
            }
            if(kind == BlockKind::ACTUATOR && inputs == 1 && effective(b, 0) != 1)
            {
                issues.push_back({entity, {"inputs/0", "an actuator writes one value into the model, and " + quoted(scene, widths.Blocks[node.Inputs[0]]) + " has " + values(effective(b, 0)) + ": take one element of it (the input's element in Properties)"}});
            }
            if(kind == BlockKind::SCOPE)
            {
                uint32_t total = 0;
                for(uint32_t k = 0; k < inputs; ++k)
                {
                    total += effective(b, k);
                }
                if(total > MaxScopeValues)
                {
                    issues.push_back({entity, {"inputs", "a scope draws at most " + std::to_string(MaxScopeValues) + " curves, and its inputs have " + std::to_string(total) + " values"}});
                }
            }
            if(isExternalOutputBlock(kind))
            {
                uint32_t total = 0;
                for(uint32_t k = 0; k < inputs; ++k)
                {
                    total += effective(b, k);
                }
                if(total > MaxOutputChannels)
                {
                    issues.push_back({entity, {"inputs", describeBlockKind(kind) + " takes at most " + std::to_string(MaxOutputChannels) + " channels, and its inputs have " + std::to_string(total) + " values"}});
                }
            }
        }

        //the labels, for display: a block's follow its inputs', so each block is labelled after its inputs (a depth-first
        //walk; an input on a loop that is not labelled yet contributes empty labels)
        std::vector<uint8_t> state(count, 0);
        std::vector<uint32_t> pending;
        for(uint32_t root = 0; root < count; ++root)
        {
            pending.push_back(root);
            while(!pending.empty())
            {
                const uint32_t b = pending.back();
                if(state[b] == 2)
                {
                    pending.pop_back();
                    continue;
                }
                const Node& node = nodes[b];
                if(state[b] == 0)
                {
                    state[b] = 1;
                    bool waiting = false;
                    for(const uint32_t input : node.Inputs)
                    {
                        if(state[input] == 0)
                        {
                            pending.push_back(input);
                            waiting = true;
                        }
                    }
                    if(waiting)
                    {
                        continue;
                    }
                }
                pending.pop_back();
                state[b] = 2;
                const uint32_t w = widths.Widths[b];
                const bool externalOutput = isExternalOutputBlock(node.Component->Kind);
                if(!externalOutput && (node.Fixed || !isKnownWidth(w)))
                {
                    continue;
                }
                if(externalOutput && node.OwnError)
                {
                    continue;
                }
                const auto inputLabels = [&](uint32_t k)
                {
                    const std::vector<std::string>& named = labels[node.Inputs[k]];
                    const uint32_t e = node.Elements[k];
                    if(e > 0)
                    {
                        return std::vector<std::string>{e <= named.size() ? named[e - 1] : std::string()};
                    }
                    return named;
                };
                std::vector<std::string> mine;
                if(node.Component->Kind == BlockKind::COMBINE || externalOutput)
                {
                    for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                    {
                        const uint32_t ew = effective(b, k);
                        if(!isKnownWidth(ew))
                        {
                            continue;
                        }
                        std::vector<std::string> in = inputLabels(k);
                        in.resize(std::max<uint64_t>(in.size(), ew));
                        const std::string inputName = scene.GetName(widths.Blocks[node.Inputs[k]]);
                        if(in.size() == 1 && in[0].empty())
                        {
                            in[0] = inputName;
                        }
                        else if(externalOutput)
                        {
                            for(uint64_t idx = 0; idx < in.size(); ++idx)
                            {
                                if(in[idx].empty())
                                {
                                    in[idx] = in.size() == 1 ? inputName : (inputName + "_" + std::to_string(idx + 1));
                                }
                                else
                                {
                                    in[idx] = inputName + "." + in[idx];
                                }
                            }
                        }
                        mine.insert(mine.end(), in.begin(), in.end());
                    }
                }
                else
                {
                    for(uint32_t k = 0; k < node.Inputs.size(); ++k)
                    {
                        if(effective(b, k) == w)
                        {
                            mine = inputLabels(k);
                            break;
                        }
                    }
                }
                if(!externalOutput)
                {
                    mine.resize(w);
                }
                labels[b] = std::move(mine);
            }
        }
        for(uint32_t b = 0; b < count; ++b)
        {
            if(isKnownWidth(widths.Widths[b]))
            {
                labels[b].resize(widths.Widths[b]);
                widths.Labels[b] = std::move(labels[b]);
            }
            else if(isExternalOutputBlock(nodes[b].Component->Kind) && !nodes[b].OwnError)
            {
                widths.Labels[b] = std::move(labels[b]);
            }
        }
        return issues.size() == before;
    }
}
