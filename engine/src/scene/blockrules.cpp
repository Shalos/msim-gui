#include "blockrules.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <unordered_map>
#include <utility>
#include <variant>

#include "mse/core/expression.h"
#include "mse/scene/reflection.h"

namespace mse
{
    namespace
    {
        bool hasSignals(const Scene& scene, Entity entity)
        {
            if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity); force != nullptr && force->Enabled && force->Type != ForceType::GRAVITY && scene.GetSettings().Analysis == AnalysisType::DYNAMIC)
            {
                return true;
            }
            return scene.TryGet<BodyComponent>(entity) != nullptr || scene.TryGet<JointComponent>(entity) != nullptr || scene.TryGet<DriverComponent>(entity) != nullptr || scene.TryGet<SpringDamperComponent>(entity) != nullptr
                   || scene.TryGet<PointOfInterestComponent>(entity) != nullptr;
        }

        bool isNumberParameter(const Scene& scene, const std::string& name)
        {
            for(const Property& property : scene.GetSettings().Parameters)
            {
                if(property.Name == name && std::holds_alternative<double>(property.Value))
                {
                    return true;
                }
            }
            return false;
        }

        // An actuator's target (checkBlock's comment).
        void checkActuator(const Scene& scene, const BlockComponent& block, std::vector<BlockIssue>& issues)
        {
            const std::string quantity(getActuatorQuantityName(block.TargetQuantity));
            switch(getActuatorTarget(block.TargetQuantity))
            {
            case ActuatorTarget::PARAMETER:
            {
                if(!isNumberParameter(scene, block.Parameter))
                {
                    issues.push_back({"parameter", "the settings have no number parameter '" + block.Parameter.substr(0, 64) + "' for the actuator to set"});
                    return;
                }
                //the drivers that use it: checkActuators says so, once per parameter
                return;
            }
            case ActuatorTarget::BODY:
            {
                if(scene.GetSettings().Analysis == AnalysisType::KINEMATIC)
                {
                    issues.push_back({"target_quantity", "a kinematic model's motion is prescribed: a force cannot act on it (" + quantity + ")"});
                }
                break;
            }
            case ActuatorTarget::SPRING_DAMPER:
                break;
            }
            const bool body = getActuatorTarget(block.TargetQuantity) == ActuatorTarget::BODY;
            const Entity target = block.Target.IsNil() ? NullEntity : scene.FindEntity(block.Target);
            if(block.Target.IsNil())
            {
                issues.push_back({"target", std::string("no entity is set: ") + quantity + " acts on " + (body ? "a body" : "a spring-damper")});
                return;
            }
            if(target == NullEntity)
            {
                //a reference that does not exist: the general reference check says so
                return;
            }
            if(body)
            {
                const BodyComponent* component = scene.TryGet<BodyComponent>(target);
                if(component == nullptr)
                {
                    issues.push_back({"target", "'" + scene.GetName(target) + "' has no Body component: " + quantity + " acts on a body"});
                }
                else if(component->Ground)
                {
                    issues.push_back({"target", "'" + scene.GetName(target) + "' is the ground: it does not move, so " + quantity + " cannot act on it"});
                }
            }
            else if(scene.TryGet<SpringDamperComponent>(target) == nullptr)
            {
                issues.push_back({"target", "'" + scene.GetName(target) + "' has no SpringDamper component: " + quantity + " is a spring-damper's value"});
            }
        }

        std::string inputWord(uint32_t count)
        {
            return std::to_string(count) + (count == 1 ? " input" : " inputs");
        }
    }

    BlockInputCount getBlockInputCount(BlockKind kind)
    {
        switch(kind)
        {
        case BlockKind::SOURCE:
        case BlockKind::CONSTANT:
        case BlockKind::PARAMETER:
        case BlockKind::STEP:
        case BlockKind::RAMP:
        case BlockKind::SINE:
        case BlockKind::PULSE:
        case BlockKind::CLOCK:
            return {0, 0};
        case BlockKind::DIVIDE:
            return {2, 2};
        case BlockKind::SWITCH:
            return {3, 3};
        case BlockKind::SUM:
        case BlockKind::PRODUCT:
        case BlockKind::MIN:
        case BlockKind::MAX:
        case BlockKind::EXPRESSION:
        case BlockKind::SCOPE:
        case BlockKind::COMBINE:
        case BlockKind::FILE_OUTPUT:
        case BlockKind::SOCKET_OUTPUT:
        case BlockKind::MQTT_OUTPUT:
        case BlockKind::ROS2_OUTPUT:
            return {1, MaxBlockInputs};
        case BlockKind::SCRIPT:
            return {0, MaxBlockInputs};
        default:
            return {1, 1};
        }
    }

    bool isExternalOutputBlock(BlockKind kind)
    {
        return kind == BlockKind::FILE_OUTPUT || kind == BlockKind::SOCKET_OUTPUT || kind == BlockKind::MQTT_OUTPUT || kind == BlockKind::ROS2_OUTPUT;
    }

    bool hasBlockOutput(BlockKind kind)
    {
        return kind != BlockKind::SCOPE && kind != BlockKind::ACTUATOR && !isExternalOutputBlock(kind);
    }

    std::string describeNoOutputBlock(BlockKind kind)
    {
        switch(kind)
        {
        case BlockKind::ACTUATOR:
            return "an actuator";
        case BlockKind::SCOPE:
            return "a scope";
        case BlockKind::FILE_OUTPUT:
            return "a file output block";
        case BlockKind::SOCKET_OUTPUT:
            return "a TCP/UDP output block";
        case BlockKind::MQTT_OUTPUT:
            return "an MQTT output block";
        case BlockKind::ROS2_OUTPUT:
            return "a ROS 2 output block";
        default:
            return describeBlockKind(kind);
        }
    }

    bool isDelayingBlock(BlockKind kind)
    {
        return kind == BlockKind::INTEGRATOR || kind == BlockKind::LOW_PASS || kind == BlockKind::UNIT_DELAY || kind == BlockKind::TIME_DELAY;
    }

    std::string_view getBlockKindName(BlockKind kind)
    {
        //the names of the reflection table, which files use
        static const FieldInfo* const KindField = findField(*findComponent("Block"), "kind");
        const uint32_t index = static_cast<uint32_t>(kind);
        return index < KindField->EnumValues.size() ? std::string_view(KindField->EnumValues[index].Name) : std::string_view("?");
    }

    ActuatorTarget getActuatorTarget(ActuatorQuantity quantity)
    {
        switch(quantity)
        {
        case ActuatorQuantity::SPRING_ACTUATOR_FORCE:
        case ActuatorQuantity::SPRING_STIFFNESS:
        case ActuatorQuantity::SPRING_DAMPING:
            return ActuatorTarget::SPRING_DAMPER;
        case ActuatorQuantity::PARAMETER:
            return ActuatorTarget::PARAMETER;
        default:
            return ActuatorTarget::BODY;
        }
    }

    uint32_t getActuatorAxis(ActuatorQuantity quantity)
    {
        const uint32_t axis = static_cast<uint32_t>(quantity) - static_cast<uint32_t>(ActuatorQuantity::FORCE_X);
        return axis < 6 ? axis : 0;
    }

    std::string describeBlockKind(BlockKind kind)
    {
        const std::string_view name = getBlockKindName(kind);
        const bool vowel = !name.empty() && std::string_view("aeiou").find(name[0]) != std::string_view::npos;
        return std::string(vowel ? "an " : "a ") + std::string(name) + " block";
    }

    std::string_view getActuatorQuantityName(ActuatorQuantity quantity)
    {
        static const FieldInfo* const QuantityField = findField(*findComponent("Block"), "target_quantity");
        const uint32_t index = static_cast<uint32_t>(quantity);
        return index < QuantityField->EnumValues.size() ? std::string_view(QuantityField->EnumValues[index].Name) : std::string_view("?");
    }

    std::vector<std::string> findDriversUsingParameter(const Scene& scene, std::string_view parameter)
    {
        //an expression uses the parameter if it compiles with every parameter and not without that one
        std::vector<ExpressionParameter> all;
        std::vector<ExpressionParameter> without;
        for(const Property& property : scene.GetSettings().Parameters)
        {
            if(const double* value = std::get_if<double>(&property.Value))
            {
                all.push_back({property.Name, *value});
                if(property.Name != parameter)
                {
                    without.push_back({property.Name, *value});
                }
            }
        }
        std::vector<std::string> names;
        if(all.size() == without.size())
        {
            return names;
        }
        for(const auto& [entity, driver] : scene.GetRegistry().view<const DriverComponent>().each())
        {
            ExpressionError error;
            if(Expression::Parse(driver.Expression, all, error).has_value() && !Expression::Parse(driver.Expression, without, error).has_value())
            {
                names.push_back(scene.GetName(entity));
            }
        }
        //sorted by name: the same list whatever the registry's order
        std::sort(names.begin(), names.end());
        return names;
    }

    std::vector<std::string> getBlockExpressionVariables(const SimSettings& settings, uint32_t inputs)
    {
        std::vector<std::string> names;
        names.reserve(inputs + settings.Parameters.size());
        for(uint32_t i = 0; i < inputs; ++i)
        {
            names.push_back("u" + std::to_string(i + 1));
        }
        for(const Property& property : settings.Parameters)
        {
            bool hidden = false;
            for(uint32_t i = 0; i < inputs; ++i)
            {
                hidden = hidden || property.Name == names[i];
            }
            if(std::holds_alternative<double>(property.Value) && !hidden)
            {
                names.push_back(property.Name);
            }
        }
        return names;
    }

    std::vector<BlockIssue> checkBlock(const Scene& scene, const BlockComponent& block)
    {
        std::vector<BlockIssue> issues;
        const BlockInputCount count = getBlockInputCount(block.Kind);
        const uint32_t inputs = static_cast<uint32_t>(block.Inputs.size());
        if(count.Max > 0 && (inputs < count.Min || inputs > count.Max))
        {
            const std::string wanted = count.Min == count.Max ? "exactly " + inputWord(count.Min) : std::to_string(count.Min) + " to " + std::to_string(count.Max) + " inputs";
            issues.push_back({"inputs", describeBlockKind(block.Kind) + " takes " + wanted + ", this one has " + std::to_string(inputs)});
        }
        if(count.Max > 0)
        {
            for(uint32_t i = 0; i < inputs; ++i)
            {
                const Entity input = scene.FindEntity(block.Inputs[i]);
                const BlockComponent* source = input != NullEntity ? scene.TryGet<BlockComponent>(input) : nullptr;
                if(source != nullptr && !hasBlockOutput(source->Kind))
                {
                    issues.push_back({"inputs/" + std::to_string(i), "'" + scene.GetName(input) + "' is " + describeNoOutputBlock(source->Kind) + ": it has no output to take"});
                }
            }
        }
        if(block.Kind == BlockKind::SUM)
        {
            bool signsValid = block.Signs.empty() || block.Signs.size() == inputs;
            for(char sign : block.Signs)
            {
                signsValid = signsValid && (sign == '+' || sign == '-');
            }
            if(!signsValid)
            {
                issues.push_back({"signs", "expected one + or - per input (" + std::to_string(inputs) + "), or nothing for all +"});
            }
        }
        const bool limits = block.Kind == BlockKind::SATURATION || block.Kind == BlockKind::DEAD_ZONE || (block.Kind == BlockKind::INTEGRATOR && block.Limited)
                            || block.Kind == BlockKind::PID || block.Kind == BlockKind::RATE_LIMITER || block.Kind == BlockKind::RELAY;
        if(limits && !(block.Lower <= block.Upper))
        {
            issues.push_back({"upper", "the upper limit is below the lower limit"});
        }
        if(block.Kind == BlockKind::LOW_PASS && !(block.TimeConstant > 0.0))
        {
            issues.push_back({"time_constant", "must be above 0 for a low-pass block"});
        }
        if((block.Kind == BlockKind::SINE || block.Kind == BlockKind::PULSE) && !(block.Frequency > 0.0))
        {
            issues.push_back({"frequency", "must be above 0"});
        }
        if(block.Kind == BlockKind::PULSE && !(block.DutyCycle >= 0.0 && block.DutyCycle <= 1.0))
        {
            issues.push_back({"duty_cycle", "must be between 0 and 1"});
        }
        if((block.Kind == BlockKind::STEP || block.Kind == BlockKind::RAMP || block.Kind == BlockKind::PULSE || block.Kind == BlockKind::TIME_DELAY) && !(block.DelayTime >= 0.0))
        {
            issues.push_back({"delay_time", "must be at least 0"});
        }
        if(block.Kind == BlockKind::ZOH && !(block.SampleTime > 0.0))
        {
            issues.push_back({"sample_time", "must be above 0"});
        }
        if(block.Kind == BlockKind::SCRIPT)
        {
            if(block.OutputWidth < 1 || block.OutputWidth > static_cast<int32_t>(MaxSignalWidth))
            {
                issues.push_back({"output_width", "must be between 1 and " + std::to_string(MaxSignalWidth)});
            }
            if(block.ScriptCode.empty() && block.ScriptAsset.empty())
            {
                issues.push_back({"script_code", "a script block needs script_code or script_asset"});
            }
            else if(!block.ScriptCode.empty() && !block.ScriptAsset.empty())
            {
                issues.push_back({"script_asset", "a script block cannot set both script_code and script_asset"});
            }
        }
        if(isExternalOutputBlock(block.Kind))
        {
            if(!std::isfinite(block.OutputInterval) || block.OutputInterval < 0.0)
            {
                issues.push_back({"output_interval", "must be 0 or greater"});
            }
            if(block.Kind == BlockKind::FILE_OUTPUT && block.FilePath.empty())
            {
                issues.push_back({"file_path", "file_path is empty: no file will be written", true});
            }
            if(block.Kind == BlockKind::SOCKET_OUTPUT)
            {
                if(block.Host.empty())
                {
                    issues.push_back({"host", "host is empty: no packets will be sent", true});
                }
                if(block.Port < 0 || block.Port > 65535)
                {
                    issues.push_back({"port", "must be between 0 and 65535"});
                }
            }
            if(block.Kind == BlockKind::MQTT_OUTPUT)
            {
                if(block.Host.empty())
                {
                    issues.push_back({"host", "host is empty: no messages will be published", true});
                }
                if(block.Port < 0 || block.Port > 65535)
                {
                    issues.push_back({"port", "must be between 0 and 65535"});
                }
                if(block.Topic.empty())
                {
                    issues.push_back({"topic", "topic is empty: no messages will be published", true});
                }
                else if(block.Topic.find('+') != std::string::npos || block.Topic.find('#') != std::string::npos)
                {
                    issues.push_back({"topic", "MQTT publish topic must not contain wildcards '+' or '#'"});
                }
                if(block.Qos < 0 || block.Qos > 1)
                {
                    issues.push_back({"qos", "must be 0 or 1"});
                }
            }
            if(block.Kind == BlockKind::ROS2_OUTPUT)
            {
                if(block.Host.empty())
                {
                    issues.push_back({"host", "host is empty: no ROS 2 messages will be published", true});
                }
                if(block.Port < 0 || block.Port > 65535)
                {
                    issues.push_back({"port", "must be between 0 and 65535"});
                }
                if(block.Topic.empty())
                {
                    issues.push_back({"topic", "topic is empty: no ROS 2 messages will be published", true});
                }
            }
        }
        if(block.Kind == BlockKind::PARAMETER)
        {
            if(!isNumberParameter(scene, block.Parameter))
            {
                issues.push_back({"parameter", "the settings have no number parameter '" + block.Parameter.substr(0, 64) + "'"});
            }
        }
        if(block.Kind == BlockKind::EXPRESSION)
        {
            ExpressionError error;
            const std::vector<std::string> variables = getBlockExpressionVariables(scene.GetSettings(), std::min(inputs, MaxBlockInputs));
            if(!Expression::Parse(block.Expression, {}, variables, error).has_value())
            {
                issues.push_back({"expression", "position " + std::to_string(error.Position) + ": " + error.Message});
            }
        }
        checkBlockElements(block, issues);
        if(block.Kind == BlockKind::ACTUATOR)
        {
            checkActuator(scene, block, issues);
        }
        if(block.Kind == BlockKind::SOURCE)
        {
            const Entity source = block.Source.IsNil() ? NullEntity : scene.FindEntity(block.Source);
            if(source != NullEntity && !hasSignals(scene, source))
            {
                issues.push_back({"source", "'" + scene.GetName(source) + "' has no signals: a source reads a body, a joint, a driver, a spring-damper or a point of interest"});
            }
            if(block.Quantity.empty())
            {
                issues.push_back({"quantity", "no quantity is set: \"<property>.<variable>\" of the entity's signals, like \"position.x\""});
            }
        }
        return issues;
    }

    uint32_t getInputElement(const BlockComponent& block, uint32_t input)
    {
        const std::string key = "u" + std::to_string(input + 1);
        for(const Property& entry : block.Elements)
        {
            if(entry.Name == key)
            {
                const double* number = std::get_if<double>(&entry.Value);
                const uint32_t inputs = getBlockInputCount(block.Kind).Max > 0 ? static_cast<uint32_t>(block.Inputs.size()) : 0;
                const bool whole = number != nullptr && *number >= 1.0 && *number <= static_cast<double>(MaxSignalWidth) && *number == std::floor(*number);
                return whole && input < inputs ? static_cast<uint32_t>(*number) : 0;
            }
        }
        return 0;
    }

    void checkBlockElements(const BlockComponent& block, std::vector<BlockIssue>& issues)
    {
        const uint32_t inputs = getBlockInputCount(block.Kind).Max > 0 ? static_cast<uint32_t>(block.Inputs.size()) : 0;
        uint32_t reported = 0;
        for(const Property& entry : block.Elements)
        {
            if(reported == MaxBlockInputs)
            {
                break;
            }
            //exactly "u" and 1 ... inputs, without leading zeros
            uint32_t k = 0;
            bool key = entry.Name.size() >= 2 && entry.Name.size() <= 3 && entry.Name[0] == 'u' && entry.Name[1] != '0';
            for(uint64_t i = 1; key && i < entry.Name.size(); ++i)
            {
                key = entry.Name[i] >= '0' && entry.Name[i] <= '9';
                k = 10 * k + static_cast<uint32_t>(entry.Name[i] - '0');
            }
            if(!key || k < 1 || k > inputs)
            {
                //a kind without inputs, a block without any yet, one input, several
                const std::string which = getBlockInputCount(block.Kind).Max == 0 ? "this block takes no inputs" : (inputs == 0 ? "this block has no inputs" : (inputs == 1 ? "its input is u1" : "its inputs are u1 ... u" + std::to_string(inputs)));
                issues.push_back({"elements", "'" + entry.Name.substr(0, 64) + "' is no input of this block: " + which});
                reported++;
                continue;
            }
            if(const double* number = std::get_if<double>(&entry.Value))
            {
                if(!(*number >= 1.0 && *number <= static_cast<double>(MaxSignalWidth) && *number == std::floor(*number)))
                {
                    issues.push_back({"elements", entry.Name + " takes element " + std::format("{}", *number) + ": an element is a whole number from 1 to " + std::to_string(MaxSignalWidth)});
                    reported++;
                }
                continue;
            }
            const bool* flag = std::get_if<bool>(&entry.Value);
            const std::string text = flag != nullptr ? (*flag ? "true" : "false") : std::get<std::string>(entry.Value).substr(0, 64);
            issues.push_back({"elements", entry.Name + " takes '" + text + "': an element is a number"});
            reported++;
        }
    }

    std::vector<ActuatorIssue> checkActuators(const Scene& scene)
    {
        std::vector<ActuatorIssue> issues;
        //the spring-damper values each parameter writes through a run binding (Bindings: SpringDamper.stiffness,
        //.damping, .actuator_force), under the keys of the actuators that write them directly
        std::unordered_map<std::string, std::vector<std::string>> boundSprings;
        for(const auto& [entity, bindings] : scene.GetRegistry().view<const BindingsComponent>().each())
        {
            if(scene.TryGet<SpringDamperComponent>(entity) == nullptr)
            {
                continue;
            }
            for(const Property& binding : bindings.Fields)
            {
                const std::string* parameter = std::get_if<std::string>(&binding.Value);
                const char* quantity = binding.Name == "SpringDamper.stiffness" ? "spring_stiffness" : (binding.Name == "SpringDamper.damping" ? "spring_damping" : (binding.Name == "SpringDamper.actuator_force" ? "spring_actuator_force" : nullptr));
                if(parameter != nullptr && quantity != nullptr)
                {
                    boundSprings[*parameter].push_back(scene.GetId(entity).ToString() + " " + quantity);
                }
            }
        }
        //the values written so far, by key (a spring-damper's identifier with its quantity, or "parameter <name>"):
        //the actuator that writes it, and the parameter it writes it through (empty: directly)
        struct Writer
        {
            Entity Block = NullEntity;
            std::string Through;
        };
        std::unordered_map<std::string, Writer> written;
        //the parameters whose drivers were looked up
        std::unordered_map<std::string, bool> warned;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
            if(block == nullptr || block->Kind != BlockKind::ACTUATOR)
            {
                continue;
            }
            const ActuatorTarget target = getActuatorTarget(block->TargetQuantity);
            if(target == ActuatorTarget::BODY || (target == ActuatorTarget::SPRING_DAMPER && block->Target.IsNil()))
            {
                continue;
            }
            std::vector<std::pair<std::string, std::string>> keys;
            if(target == ActuatorTarget::PARAMETER)
            {
                keys.emplace_back("parameter " + block->Parameter, std::string());
                if(const auto bound = boundSprings.find(block->Parameter); bound != boundSprings.end())
                {
                    for(const std::string& key : bound->second)
                    {
                        keys.emplace_back(key, block->Parameter);
                    }
                }
                //the drivers that use the parameter: a warning at the first actuator that sets it
                if(warned.emplace(block->Parameter, true).second && isNumberParameter(scene, block->Parameter))
                {
                    const std::vector<std::string> drivers = findDriversUsingParameter(scene, block->Parameter);
                    if(!drivers.empty())
                    {
                        std::string list;
                        for(uint64_t i = 0; i < drivers.size() && i < 4; ++i)
                        {
                            list += (i == 0 ? "'" : ", '") + drivers[i] + "'";
                        }
                        issues.push_back({entity, {"parameter", "the driver" + std::string(drivers.size() == 1 ? " " : "s ") + list + (drivers.size() > 4 ? ", ..." : "") + (drivers.size() == 1 ? " uses '" : " use '") + block->Parameter.substr(0, 64) + "': the actuator changes their targets at every step, and a jump of its value is a jump of theirs", true}});
                    }
                }
            }
            else
            {
                keys.emplace_back(block->Target.ToString() + " " + std::string(getActuatorQuantityName(block->TargetQuantity)), std::string());
            }
            for(const auto& [key, through] : keys)
            {
                const auto [found, added] = written.emplace(key, Writer{entity, through});
                if(added)
                {
                    continue;
                }
                const Writer& first = found->second;
                std::string what = key.starts_with("parameter ") ? "the parameter '" + block->Parameter.substr(0, 64) + "'" : key.substr(key.find(' ') + 1) + " of the spring-damper";
                if(!first.Through.empty() || !through.empty())
                {
                    what += " (through the parameter '" + (first.Through.empty() ? through : first.Through).substr(0, 64) + "', bound to it)";
                }
                issues.push_back({entity, {target == ActuatorTarget::PARAMETER ? "parameter" : "target_quantity", "the actuator '" + scene.GetName(first.Block) + "' writes " + what + " already: two actuators on one value would overwrite each other at every step"}});
                break;
            }
        }
        return issues;
    }
}
