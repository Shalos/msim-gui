#include "blockplan.h"

#include <algorithm>
#include <functional>
#include <memory>
#include <queue>
#include <unordered_map>

#include "mse/analysis/outputformat.h"
#include "mse/analysis/signals.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/blockwidths.h"

namespace mse
{
    namespace
    {
        // Most signal names an error lists when a source asks for one the entity does not have.
        constexpr uint32_t MaxListedSignals = 12;
        // Most blocks the message of a loop names (rule 9: what an error repeats is bounded).
        constexpr uint32_t MaxLoopNames = 8;

        void addError(std::vector<SceneIssue>& issues, const Uuid& entity, std::string field, std::string message)
        {
            if(issues.size() < MaxSceneIssues)
            {
                issues.push_back({IssueSeverity::ERROR, entity, "Block", std::move(field), std::move(message)});
            }
        }

        // Is `id` one of the model's elements? (A disabled spring-damper, for one, is not.)
        bool isInModel(const SimModelInfo& info, const Uuid& id)
        {
            const auto has = [&id](const auto& list)
            {
                return std::any_of(list.begin(), list.end(), [&id](const auto& element)
                                   {
                                       return element.Id == id;
                                   });
            };
            const bool hasForce = std::any_of(info.Forces.begin(), info.Forces.end(), [&id](const SimForceInfo& force)
                                              {
                                                  return force.Entity == id;
                                              });
            return has(info.Bodies) || has(info.Constraints) || has(info.SpringDampers) || has(info.Points) || hasForce;
        }

        // An error, unless `issues` holds an equal one already (validateScene's, which the model report starts with).
        void addOnce(std::vector<SceneIssue>& issues, const Uuid& entity, const std::string& field, const std::string& message)
        {
            for(const SceneIssue& issue : issues)
            {
                if(issue.Entity == entity && issue.Component == "Block" && issue.Field == field && issue.Message == message)
                {
                    return;
                }
            }
            addError(issues, entity, field, message);
        }

        // Where a pass reads one signal of the catalogue (an element of a source): the state, the frame, a point, a
        // spring-damper, a driver's target. False with an error for a signal no block can read (an energy).
        bool resolveSignal(const SimModelInfo& info, const SignalInfo& signal, const std::string& quantity, PlannedBlock& block, PlannedSourceElement& element, std::vector<SceneIssue>& issues)
        {
            element.Signal = signal.Name;
            element.Index = signal.Index;
            element.Component = signal.Component;
            const bool dynamic = info.Analysis == AnalysisType::DYNAMIC;
            const SimFrameLayout layout = makeFrameLayout(info, 0);
            const uint32_t coordinates = static_cast<uint32_t>(info.Bodies.size()) * layout.Positions;
            const uint32_t rates = static_cast<uint32_t>(info.Bodies.size()) * layout.Velocities;
            switch(signal.Source)
            {
            case SignalSource::FRAME:
                //a coordinate or a velocity of a dynamic model is the state's own value (WriteFrame copies it)
                if(dynamic && signal.Index >= layout.Position && signal.Index < layout.Position + coordinates)
                {
                    element.Source = BlockSourceKind::POSITION;
                    element.Index = signal.Index - layout.Position;
                    element.FromState = true;
                }
                else if(dynamic && signal.Index >= layout.Velocity && signal.Index < layout.Velocity + rates)
                {
                    element.Source = BlockSourceKind::VELOCITY;
                    element.Index = signal.Index - layout.Velocity;
                    element.FromState = true;
                }
                else
                {
                    element.Source = BlockSourceKind::FRAME;
                }
                return true;
            case SignalSource::NEGATED_FRAME:
                element.Source = BlockSourceKind::NEGATED_FRAME;
                return true;
            case SignalSource::POINT:
                element.Source = BlockSourceKind::POINT;
                block.Body = info.Points[signal.Index].Body;
                block.Point = info.Points[signal.Index].Position;
                element.FromState = dynamic && signal.Component < 6;
                return true;
            case SignalSource::SPRING:
                element.Source = BlockSourceKind::SPRING;
                return true;
            case SignalSource::DRIVER_TARGET:
            {
                element.Source = BlockSourceKind::DRIVER_TARGET;
                element.FromState = true;
                if(block.Target.has_value())
                {
                    return true;
                }
                //the expression as the catalogue evaluates it: the model's text with the parameters' values at the start
                std::vector<ExpressionParameter> parameters;
                parameters.reserve(info.Parameters.size());
                for(const SimParameterInfo& parameter : info.Parameters)
                {
                    parameters.push_back({parameter.Name, parameter.Value});
                }
                ExpressionError error;
                block.Target = Expression::Parse(info.Constraints[signal.Index].Expression, parameters, error);
                if(!block.Target.has_value())
                {
                    addError(issues, block.Id, "quantity", "the driver's expression does not compile: " + error.Message);
                    return false;
                }
                return true;
            }
            case SignalSource::FORCE_MAGNITUDE:
                element.Source = BlockSourceKind::FORCE_MAGNITUDE;
                return true;
            case SignalSource::ENERGY:
                break;
            }
            addError(issues, block.Id, "quantity", "'" + quantity.substr(0, 64) + "' is no signal a block can read");
            return false;
        }

        // Resolves a source to the signals of the catalogue - one for "<property>.<variable>", every variable of the
        // property for "<property>" -, and from them to where a pass reads each element.
        bool resolveSource(const SignalCatalogue& catalogue, const SimModelInfo& info, const Scene& scene, const BlockComponent& component, PlannedBlock& block, std::vector<SceneIssue>& issues)
        {
            const Entity source = scene.FindEntity(component.Source);
            const std::string sourceName = source != NullEntity ? scene.GetName(source) : component.Source.ToString();
            if(component.Source.IsNil() || !isInModel(info, component.Source))
            {
                addError(issues, block.Id, "source", component.Source.IsNil() ? "no entity is set" : "'" + sourceName + "' is not part of the model (a disabled spring-damper, or an entity without signals)");
                return false;
            }
            //the identifier stands for the object in every signal's second name
            const std::string id = component.Source.ToString();
            std::vector<const SignalInfo*> signals;
            const bool whole = component.Quantity.find('.') == std::string::npos;
            if(whole)
            {
                for(const SignalInfo& candidate : catalogue.GetSignals())
                {
                    if(candidate.Id == id && candidate.Property == component.Quantity)
                    {
                        signals.push_back(&candidate);
                    }
                }
            }
            else if(const SignalInfo* signal = catalogue.Find(id + "." + component.Quantity); signal != nullptr && signal->Id == id)
            {
                signals.push_back(signal);
            }
            if(signals.empty() && !whole)
            {
                std::string known;
                uint32_t listed = 0;
                for(const SignalInfo& candidate : catalogue.GetSignals())
                {
                    if(candidate.Id == id && listed < MaxListedSignals)
                    {
                        known += (listed == 0 ? "" : ", ") + candidate.Property + "." + candidate.Variable;
                        listed++;
                    }
                }
                addError(issues, block.Id, "quantity", "'" + sourceName + "' has no signal '" + component.Quantity.substr(0, 64) + "'; its signals are " + known + (listed == MaxListedSignals ? ", ..." : ""));
                return false;
            }
            if(signals.empty())
            {
                //the properties with their variables, in the catalogue's order
                std::string known;
                std::string property;
                uint32_t listed = 0;
                bool cut = false;
                for(const SignalInfo& candidate : catalogue.GetSignals())
                {
                    if(candidate.Id != id)
                    {
                        continue;
                    }
                    if(candidate.Property != property)
                    {
                        if(listed == MaxListedSignals)
                        {
                            cut = true;
                            break;
                        }
                        known += (listed == 0 ? "" : "), ") + candidate.Property + " (" + candidate.Variable;
                        property = candidate.Property;
                        listed++;
                    }
                    else
                    {
                        known += ", " + candidate.Variable;
                    }
                }
                addError(issues, block.Id, "quantity", "'" + sourceName + "' has no property '" + component.Quantity.substr(0, 64) + "'; its properties are " + known + (listed > 0 ? ")" : "") + (cut ? ", ..." : ""));
                return false;
            }
            for(const SignalInfo* signal : signals)
            {
                PlannedSourceElement element;
                if(!resolveSignal(info, *signal, component.Quantity, block, element, issues))
                {
                    return false;
                }
                block.SourceElements.push_back(std::move(element));
            }
            //the first element in the block's own fields
            const PlannedSourceElement& first = block.SourceElements.front();
            block.Source = first.Source;
            block.Signal = first.Signal;
            block.Index = first.Index;
            block.Component = first.Component;
            block.FromState = first.FromState;
            return true;
        }

        // Resolves an actuator's target to the model's body, spring-damper or parameter.
        bool resolveActuator(const SimModelInfo& info, const Scene& scene, const BlockComponent& component, PlannedBlock& block, BlockPlan& plan, std::vector<SceneIssue>& issues)
        {
            const std::string quantity(getActuatorQuantityName(component.TargetQuantity));
            block.Quantity = component.TargetQuantity;
            const auto named = [&scene, &component]()
            {
                const Entity target = scene.FindEntity(component.Target);
                return target != NullEntity ? scene.GetName(target) : component.Target.ToString();
            };
            switch(getActuatorTarget(component.TargetQuantity))
            {
            case ActuatorTarget::PARAMETER:
                for(const SimParameterInfo& parameter : info.Parameters)
                {
                    if(parameter.Name == component.Parameter)
                    {
                        return true;
                    }
                }
                addError(issues, block.Id, "parameter", "the model has no parameter '" + component.Parameter.substr(0, 64) + "' for the actuator to set");
                return false;
            case ActuatorTarget::SPRING_DAMPER:
                for(uint32_t i = 0; i < info.SpringDampers.size(); ++i)
                {
                    if(info.SpringDampers[i].Id == component.Target && !component.Target.IsNil())
                    {
                        block.TargetIndex = i;
                        return true;
                    }
                }
                addError(issues, block.Id, "target", "'" + named() + "' is no spring-damper of the model (a disabled one is not): " + quantity + " is a spring-damper's value");
                return false;
            case ActuatorTarget::BODY:
                break;
            }
            const uint32_t axis = getActuatorAxis(component.TargetQuantity);
            if(info.Analysis != AnalysisType::DYNAMIC)
            {
                addError(issues, block.Id, "target_quantity", "a kinematic model's motion is prescribed: a force cannot act on it (" + quantity + ")");
                return false;
            }
            if(info.Dimension == ModelDimension::PLANAR && (axis == 2 || axis == 3 || axis == 4))
            {
                addError(issues, block.Id, "target_quantity", "a planar model's bodies take a force in x and y and a torque about z, not " + quantity);
                return false;
            }
            for(uint32_t i = 0; i < info.Bodies.size(); ++i)
            {
                if(info.Bodies[i].Id == component.Target && !component.Target.IsNil())
                {
                    if(i == 0 || info.Bodies[i].Ground)
                    {
                        addError(issues, block.Id, "target", "'" + named() + "' is the ground: it does not move, so " + quantity + " cannot act on it");
                        return false;
                    }
                    block.TargetIndex = i;
                    const auto slot = std::find(plan.ActuatedBodies.begin(), plan.ActuatedBodies.end(), i);
                    block.Slot = static_cast<uint32_t>(slot - plan.ActuatedBodies.begin());
                    if(slot == plan.ActuatedBodies.end())
                    {
                        plan.ActuatedBodies.push_back(i);
                    }
                    return true;
                }
            }
            addError(issues, block.Id, "target", component.Target.IsNil() ? "no entity is set: " + quantity + " acts on a body" : "'" + named() + "' is no body of the model: " + quantity + " acts on a body");
            return false;
        }

        // The loop through `start` that is left after the sort, in the direction of the links: "'a' -> 'b' -> 'a'".
        std::string describeLoop(const BlockPlan& plan, const std::vector<uint32_t>& pending, uint32_t start)
        {
            //walk against the links (from a block to an input that is not sorted) until a block repeats
            std::vector<uint32_t> walk;
            std::vector<int32_t> seen(plan.Blocks.size(), -1);
            uint32_t current = start;
            while(seen[current] < 0)
            {
                seen[current] = static_cast<int32_t>(walk.size());
                walk.push_back(current);
                uint32_t next = current;
                for(uint32_t input : plan.Blocks[current].Inputs)
                {
                    //an input that is not sorted (a block with nothing pending was sorted)
                    if(pending[input] > 0)
                    {
                        next = input;
                        break;
                    }
                }
                current = next;
            }
            //the loop is the walk from the repeated block on, and the links run the other way: from the repeated
            //block to the walk's last, back along the walk, to the repeated block again
            //each name cut to 64 bytes, at most MaxLoopNames of them (a loop of a thousand blocks is one line)
            const uint64_t first = static_cast<uint64_t>(seen[current]);
            const auto quoted = [&plan](uint32_t block)
            {
                return "'" + plan.Blocks[block].Name.substr(0, 64) + "'";
            };
            std::string text = quoted(walk[first]);
            uint32_t listed = 1;
            for(uint64_t i = walk.size() - 1; i > first; --i)
            {
                if(listed == MaxLoopNames)
                {
                    text += " -> ... (" + std::to_string(i - first) + " more)";
                    break;
                }
                text += " -> " + quoted(walk[i]);
                listed++;
            }
            return text + " -> " + quoted(walk[first]);
        }
    }

    bool hasBlocks(const Scene& scene)
    {
        return !scene.GetRegistry().view<const BlockComponent>().empty();
    }

    bool buildBlockPlan(const Scene& scene, const SimModelInfo& info, BlockPlan& plan, std::vector<SceneIssue>& issues)
    {
        plan = BlockPlan();
        const uint64_t errorsBefore = issues.size();
        std::vector<Entity> entities;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            if(scene.TryGet<BlockComponent>(entity) != nullptr)
            {
                entities.push_back(entity);
            }
        }
        if(entities.size() > MaxBlocks)
        {
            addError(issues, scene.GetId(entities[MaxBlocks]), "", "the scene has " + std::to_string(entities.size()) + " blocks; a run takes at most " + std::to_string(MaxBlocks));
            return false;
        }
        std::unordered_map<Uuid, uint32_t> index;
        for(Entity entity : entities)
        {
            index.emplace(scene.GetId(entity), static_cast<uint32_t>(index.size()));
        }
        //the widths of the blocks' signals, and their errors (validateScene reports them too)
        BlockWidths widths;
        std::vector<WidthIssue> widthIssues;
        inferBlockWidths(scene, widths, widthIssues);
        for(const WidthIssue& issue : widthIssues)
        {
            addOnce(issues, scene.GetId(issue.Block), issue.Issue.Field, issue.Issue.Message);
        }
        //the catalogue of the model's signals, without samples: the names and where each comes from
        std::unique_ptr<SignalCatalogue> catalogue;
        //an error that was reported already (validateScene's, in `issues`) refuses the plan too
        bool refused = false;
        for(Entity entity : entities)
        {
            const BlockComponent& component = *scene.TryGet<BlockComponent>(entity);
            PlannedBlock block;
            block.Id = scene.GetId(entity);
            block.Name = scene.GetName(entity);
            block.Kind = component.Kind;
            block.Value = component.Value;
            block.Gain = component.Gain;
            block.Bias = component.Bias;
            block.Lower = component.Lower;
            block.Upper = component.Upper;
            block.Limited = component.Limited;
            block.Initial = component.Initial;
            block.TimeConstant = component.TimeConstant;
            block.Span = component.Span;
            block.Kp = component.Kp;
            block.Ki = component.Ki;
            block.Kd = component.Kd;
            block.Amplitude = component.Amplitude;
            block.Frequency = component.Frequency;
            block.Phase = component.Phase;
            block.DutyCycle = component.DutyCycle;
            block.DelayTime = component.DelayTime;
            block.SampleTime = component.SampleTime;
            block.Threshold = component.Threshold;
            block.OutputLow = component.OutputLow;
            block.OutputHigh = component.OutputHigh;
            block.ScriptCode = component.ScriptCode;
            block.ScriptAsset = component.ScriptAsset;
            block.OutputWidth = component.OutputWidth;
            block.OutputInterval = component.OutputInterval;
            block.OutputFormat = component.OutputFormat;
            block.IncludeTime = component.IncludeTime;
            block.OnError = component.OnError;
            block.FilePath = component.FilePath;
            block.FileAppend = component.FileAppend;
            block.WriteHeader = component.WriteHeader;
            block.FlushEachStep = component.FlushEachStep;
            block.Host = component.Host;
            block.Port = component.Port;
            block.SocketProto = component.SocketProto;
            block.Delimiter = component.Delimiter;
            block.Topic = component.Topic;
            block.ClientId = component.ClientId;
            block.Qos = component.Qos;
            block.Retain = component.Retain;
            block.Username = component.Username;
            block.Password = component.Password;
            block.Ros2Proto = component.Ros2Proto;
            block.Ros2MsgType = component.Ros2MsgType;
            block.FrameId = component.FrameId;
            block.Parameter = component.Parameter;
            const BlockInputCount count = getBlockInputCount(component.Kind);
            const uint32_t inputs = count.Max > 0 ? static_cast<uint32_t>(component.Inputs.size()) : 0;
            if(inputs < count.Min || inputs > count.Max)
            {
                addError(issues, block.Id, "inputs", describeBlockKind(component.Kind) + " takes " + std::to_string(count.Min) + " to " + std::to_string(count.Max) + " inputs, this one has " + std::to_string(inputs));
            }
            std::vector<BlockIssue> elementIssues;
            checkBlockElements(component, elementIssues);
            for(const BlockIssue& issue : elementIssues)
            {
                addOnce(issues, block.Id, issue.Field, issue.Message);
            }
            refused = refused || !elementIssues.empty();
            for(uint32_t k = 0; k < inputs && k < count.Max; ++k)
            {
                const auto found = index.find(component.Inputs[k]);
                if(found == index.end())
                {
                    addError(issues, block.Id, "inputs/" + std::to_string(k), "input " + std::to_string(k + 1) + " is no block of the scene");
                    continue;
                }
                const Entity input = entities[found->second];
                if(!hasBlockOutput(scene.TryGet<BlockComponent>(input)->Kind))
                {
                    addError(issues, block.Id, "inputs/" + std::to_string(k), "'" + scene.GetName(input) + "' is " + describeNoOutputBlock(scene.TryGet<BlockComponent>(input)->Kind) + ": it has no output to take");
                    continue;
                }
                block.Inputs.push_back(found->second);
                block.InputElements.push_back(getInputElement(component, k));
                const bool minus = component.Kind == BlockKind::SUM && k < component.Signs.size() && component.Signs[k] == '-';
                block.Signs.push_back(minus ? -1.0 : 1.0);
            }
            if(component.Kind == BlockKind::EXPRESSION)
            {
                const std::vector<std::string> variables = getBlockExpressionVariables(scene.GetSettings(), static_cast<uint32_t>(block.Inputs.size()));
                block.ExpressionParameters.assign(variables.begin() + static_cast<int64_t>(block.Inputs.size()), variables.end());
                ExpressionError error;
                block.Compiled = Expression::Parse(component.Expression, {}, variables, error);
                if(!block.Compiled.has_value())
                {
                    addError(issues, block.Id, "expression", "position " + std::to_string(error.Position) + ": " + error.Message);
                }
            }
            if(component.Kind == BlockKind::SOURCE)
            {
                if(catalogue == nullptr)
                {
                    catalogue = std::make_unique<SignalCatalogue>(std::make_shared<const SimRecording>(info, MinRecordingBytes, 1));
                }
                if(resolveSource(*catalogue, info, scene, component, block, issues))
                {
                    for(const PlannedSourceElement& element : block.SourceElements)
                    {
                        plan.NeedsFrame = plan.NeedsFrame || !element.FromState;
                    }
                }
                else
                {
                    plan.NeedsFrame = plan.NeedsFrame || !block.FromState;
                }
            }
            if(component.Kind == BlockKind::ACTUATOR)
            {
                resolveActuator(info, scene, component, block, plan, issues);
            }
            if(component.Kind == BlockKind::SCRIPT)
            {
                if(component.OutputWidth < 1 || component.OutputWidth > static_cast<int32_t>(MaxSignalWidth))
                {
                    addOnce(issues, block.Id, "output_width", "must be between 1 and " + std::to_string(MaxSignalWidth));
                }
                if(component.ScriptCode.empty() && component.ScriptAsset.empty())
                {
                    addOnce(issues, block.Id, "script_code", "a script block needs script_code or script_asset");
                }
                else if(!component.ScriptCode.empty() && !component.ScriptAsset.empty())
                {
                    addOnce(issues, block.Id, "script_asset", "a script block cannot set both script_code and script_asset");
                }
            }
            if(isExternalOutputBlock(component.Kind))
            {
                const uint32_t wIdx = widths.IndexOf(block.Id);
                if(wIdx < widths.Labels.size())
                {
                    block.OutputChannels = resolveOutputChannels(widths.Labels[wIdx], component.OutputFields).Names;
                }
            }
            //the width as inferred (a block the inference left without one has an error that refuses the plan)
            const uint32_t width = widths.WidthOf(block.Id);
            block.Width = hasBlockOutput(component.Kind) ? (isKnownWidth(width) ? width : 1) : 0;
            if(component.Kind == BlockKind::SOURCE && !block.SourceElements.empty() && (!isKnownWidth(width) || block.SourceElements.size() != width))
            {
                addError(issues, block.Id, "quantity", "the signals of '" + component.Quantity.substr(0, 64) + "' are " + std::to_string(block.SourceElements.size()) + " in the model and " + (isKnownWidth(width) ? std::to_string(width) : std::string("none")) + " in the scene");
            }
            block.Offset = plan.ValueCount;
            plan.ValueCount += block.Width;
            if(hasBlockOutput(component.Kind))
            {
                block.Channel = static_cast<int32_t>(plan.Channels.size());
                plan.Channels.push_back({block.Id, block.Name, block.Width});
            }
            plan.Blocks.push_back(std::move(block));
        }
        //two actuators on one spring-damper value or parameter (checkActuators, the check validateScene makes)
        for(const ActuatorIssue& issue : checkActuators(scene))
        {
            if(!issue.Issue.Warning)
            {
                addError(issues, scene.GetId(issue.Block), issue.Issue.Field, issue.Issue.Message);
            }
        }
        if(issues.size() > errorsBefore || !widthIssues.empty() || refused)
        {
            return false;
        }
        //where each input's values are: element i of a block reads InputValues[k] + i * InputSteps[k]
        for(PlannedBlock& block : plan.Blocks)
        {
            for(uint32_t k = 0; k < block.Inputs.size(); ++k)
            {
                const PlannedBlock& named = plan.Blocks[block.Inputs[k]];
                const uint32_t element = block.InputElements[k];
                block.InputValues.push_back(named.Offset + (element > 0 ? element - 1 : 0));
                block.InputSteps.push_back(element == 0 && named.Width > 1 ? 1 : 0);
                block.InputWidths.push_back(element > 0 ? 1u : named.Width);
            }
        }

        //Kahn's sort: a block is ready when the blocks it takes are evaluated; an integrator or a low-pass takes
        //nothing of this pass (its output is its state). The ready block that comes first in scene order goes first.
        const uint32_t count = static_cast<uint32_t>(plan.Blocks.size());
        std::vector<uint32_t> pending(count, 0);
        std::vector<std::vector<uint32_t>> takers(count);
        for(uint32_t i = 0; i < count; ++i)
        {
            if(isDelayingBlock(plan.Blocks[i].Kind))
            {
                continue;
            }
            for(uint32_t input : plan.Blocks[i].Inputs)
            {
                pending[i]++;
                takers[input].push_back(i);
            }
        }
        std::priority_queue<uint32_t, std::vector<uint32_t>, std::greater<uint32_t>> ready;
        for(uint32_t i = 0; i < count; ++i)
        {
            if(pending[i] == 0)
            {
                ready.push(i);
            }
        }
        while(!ready.empty())
        {
            const uint32_t next = ready.top();
            ready.pop();
            plan.Order.push_back(next);
            for(uint32_t taker : takers[next])
            {
                if(--pending[taker] == 0)
                {
                    ready.push(taker);
                }
            }
        }
        for(const uint32_t ordered : plan.Order)
        {
            if(plan.Blocks[ordered].Kind == BlockKind::ACTUATOR)
            {
                plan.Actuators.push_back(ordered);
            }
            else if(isExternalOutputBlock(plan.Blocks[ordered].Kind))
            {
                plan.ExternalOutputs.push_back(ordered);
            }
        }
        if(plan.Order.size() < count)
        {
            //what is left lies on loops or after them: name the loop through the first such block in scene order
            for(uint32_t i = 0; i < count; ++i)
            {
                if(pending[i] > 0)
                {
                    addError(issues, plan.Blocks[i].Id, "inputs", "the blocks " + describeLoop(plan, pending, i) + " form a loop without an integrator or a low-pass: a loop needs a block that delays by one step");
                    break;
                }
            }
            return false;
        }
        return true;
    }
}
