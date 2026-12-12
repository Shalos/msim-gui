#include "modelkinds.h"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <glm/geometric.hpp>

#include "widgets.h"

#include "mse/analysis/ros2client.h"
#include "mse/scene/reflection.h"

namespace mse::editor::ui
{
    std::string shortNumber(double value)
    {
        char buffer[64];
        const std::to_chars_result result = std::to_chars(buffer, buffer + sizeof(buffer), value);
        return result.ec == std::errc() ? std::string(buffer, result.ptr) : std::string("?");
    }

    // The name of an enumeration value of a field, by the reflection table.
    std::string enumName(const char* component, const char* field, int64_t index)
    {
        const ComponentInfo* info = std::strcmp(component, "SimSettings") == 0 ? &getSettingsInfo() : findComponent(component);
        const FieldInfo* fieldInfo = info != nullptr ? findField(*info, field) : nullptr;
        if(fieldInfo == nullptr || index < 0 || static_cast<uint64_t>(index) >= fieldInfo->EnumValues.size())
        {
            return "?";
        }
        return fieldInfo->EnumValues[static_cast<uint64_t>(index)].Name;
    }

    Icon jointIcon(JointType type)
    {
        switch(type)
        {
        case JointType::REVOLUTE:
            return Icon::JOINT_REVOLUTE;
        case JointType::PRISMATIC:
            return Icon::JOINT_PRISMATIC;
        case JointType::FIXED:
            return Icon::JOINT_FIXED;
        case JointType::SPHERICAL:
            return Icon::JOINT_SPHERICAL;
        case JointType::CYLINDRICAL:
            return Icon::JOINT_CYLINDRICAL;
        case JointType::UNIVERSAL:
            return Icon::JOINT_UNIVERSAL;
        case JointType::DISTANCE:
            return Icon::JOINT_DISTANCE;
        }
        return Icon::JOINT;
    }

    Icon forceIcon(ForceType type)
    {
        switch(type)
        {
        case ForceType::GRAVITY:
            return Icon::GRAVITY;
        case ForceType::APPLIED_FORCE:
            return Icon::MOVE;
        case ForceType::APPLIED_TORQUE:
            return Icon::ROTATE;
        case ForceType::TORSIONAL_SPRING_DAMPER:
            return Icon::SPRING_DAMPER;
        case ForceType::BUSHING:
            return Icon::AXES;
        case ForceType::DRAG:
            return Icon::SPEED;
        case ForceType::FRICTION:
            return Icon::SNAP;
        }
        return Icon::GRAVITY;
    }

    namespace
    {
        std::string compactMagnitude(double value)
        {
            char buffer[64] = {};
            std::snprintf(buffer, sizeof(buffer), "%.4g", std::isfinite(value) ? value : 0.0);
            return std::string(buffer);
        }
    }

    std::string forceDetail(const ForceComponent& force, const SimSettings& settings)
    {
        const bool planar = settings.Dimension == ModelDimension::PLANAR;
        switch(force.Type)
        {
        case ForceType::GRAVITY:
        {
            const Vec3 acc = planar ? Vec3(force.Acceleration.x, force.Acceleration.y, 0.0) : force.Acceleration;
            const double mag = glm::length(acc);
            const std::string unit = getUnitLabel(UnitKind::ACCELERATION, settings);
            return compactMagnitude(mag) + (unit.empty() ? "" : " " + formatUnit(unit));
        }
        case ForceType::APPLIED_FORCE:
        {
            const Vec3 vec = planar ? Vec3(force.Force.x, force.Force.y, 0.0) : force.Force;
            const double mag = glm::length(vec);
            const std::string unit = getUnitLabel(UnitKind::FORCE, settings);
            const std::string base = "F " + compactMagnitude(mag) + (unit.empty() ? "" : " " + formatUnit(unit));
            return !force.Expression.empty() && force.Expression != "1" ? base + " * " + force.Expression : base;
        }
        case ForceType::APPLIED_TORQUE:
        {
            const Vec3 vec = planar ? Vec3(0.0, 0.0, force.Torque.z) : force.Torque;
            const double mag = glm::length(vec);
            const std::string unit = getUnitLabel(UnitKind::TORQUE, settings);
            const std::string base = "T " + compactMagnitude(mag) + (unit.empty() ? "" : " " + formatUnit(unit));
            return !force.Expression.empty() && force.Expression != "1" ? base + " * " + force.Expression : base;
        }
        case ForceType::TORSIONAL_SPRING_DAMPER:
            return "kt " + shortNumber(force.Stiffness) + ", ct " + shortNumber(force.Damping);
        case ForceType::BUSHING:
            return "bushing k " + shortNumber(force.TranslationalStiffness.x);
        case ForceType::DRAG:
            return "drag c1 " + shortNumber(force.LinearDrag) + ", c2 " + shortNumber(force.QuadraticDrag);
        case ForceType::FRICTION:
            return "friction Fc " + shortNumber(force.CoulombForce) + ", c " + shortNumber(force.ViscousDamping);
        }
        return enumName("Force", "type", static_cast<int64_t>(force.Type));
    }

    Icon blockIcon(BlockKind kind)
    {
        switch(kind)
        {
        case BlockKind::GAIN:
            return Icon::BLOCK_GAIN;
        case BlockKind::SUM:
            return Icon::BLOCK_SUM;
        case BlockKind::INTEGRATOR:
            return Icon::BLOCK_INTEGRATOR;
        case BlockKind::SCOPE:
            return Icon::BLOCK_SCOPE;
        case BlockKind::CONSTANT:
            return Icon::BLOCK_CONSTANT;
        case BlockKind::ACTUATOR:
            return Icon::BLOCK_ACTUATOR;
        case BlockKind::STEP:
        case BlockKind::RAMP:
        case BlockKind::SINE:
        case BlockKind::PULSE:
            return Icon::SIGNALS;
        case BlockKind::CLOCK:
            return Icon::TIME;
        case BlockKind::UNIT_DELAY:
        case BlockKind::TIME_DELAY:
        case BlockKind::ZOH:
            return Icon::TIMER;
        case BlockKind::PID:
            return Icon::SOLVER;
        case BlockKind::SCRIPT:
            return Icon::SCRIPT;
        case BlockKind::FILE_OUTPUT:
            return Icon::CSV;
        case BlockKind::SOCKET_OUTPUT:
            return Icon::WORLD;
        case BlockKind::MQTT_OUTPUT:
            return Icon::SIGNALS;
        case BlockKind::ROS2_OUTPUT:
            return Icon::SOLVER;
        default:
            break;
        }
        return Icon::BLOCK;
    }

    // A block's detail: its kind and its key value ("gain -40", "sum + - +").
    std::string blockDetail(const BlockComponent& block)
    {
        std::string kind = enumName("Block", "kind", static_cast<int64_t>(block.Kind));
        switch(block.Kind)
        {
        case BlockKind::GAIN:
            return kind + " " + shortNumber(block.Gain);
        case BlockKind::BIAS:
            return kind + " " + shortNumber(block.Bias);
        case BlockKind::CONSTANT:
            return kind + " " + shortNumber(block.Value);
        case BlockKind::SUM:
        {
            std::string signs;
            for(const char sign : block.Signs)
            {
                signs += std::string(signs.empty() ? "" : " ") + sign;
            }
            return signs.empty() ? kind : kind + " " + signs;
        }
        case BlockKind::PARAMETER:
            return block.Parameter.empty() ? kind : kind + " " + block.Parameter;
        case BlockKind::SOURCE:
            return block.Quantity.empty() ? kind : kind + " " + block.Quantity;
        case BlockKind::STEP:
            return "step " + shortNumber(block.Initial) + "->" + shortNumber(block.Amplitude);
        case BlockKind::RAMP:
            return "ramp " + shortNumber(block.Gain) + "/s";
        case BlockKind::SINE:
            return "sine " + shortNumber(block.Frequency) + " Hz";
        case BlockKind::PULSE:
            return "pulse " + shortNumber(block.Frequency) + " Hz";
        case BlockKind::CLOCK:
            return "clock t";
        case BlockKind::PID:
            return "Kp=" + shortNumber(block.Kp) + " Ki=" + shortNumber(block.Ki) + " Kd=" + shortNumber(block.Kd);
        case BlockKind::RATE_LIMITER:
            return "rate [" + shortNumber(block.Lower) + ", " + shortNumber(block.Upper) + "]";
        case BlockKind::RELAY:
            return "relay [" + shortNumber(block.Lower) + ", " + shortNumber(block.Upper) + "]";
        case BlockKind::SWITCH:
            return "switch >= " + shortNumber(block.Threshold);
        case BlockKind::UNIT_DELAY:
            return "z^-1 (" + shortNumber(block.Initial) + ")";
        case BlockKind::TIME_DELAY:
            return "delay " + shortNumber(block.DelayTime) + " s";
        case BlockKind::ZOH:
            return "zoh " + shortNumber(block.SampleTime) + " s";
        case BlockKind::SCRIPT:
        {
            if(!block.ScriptAsset.empty())
            {
                const uint64_t slash = block.ScriptAsset.find_last_of("/\\");
                return slash == std::string::npos ? block.ScriptAsset : block.ScriptAsset.substr(slash + 1);
            }
            return "inline Lua";
        }
        case BlockKind::FILE_OUTPUT:
        {
            const char* fmt = "CSV";
            switch(block.OutputFormat)
            {
            case BlockOutputFormat::CSV:
                fmt = "CSV";
                break;
            case BlockOutputFormat::TSV:
                fmt = "TSV";
                break;
            case BlockOutputFormat::JSON_OBJECT:
            case BlockOutputFormat::JSON_ARRAY:
                fmt = "JSON";
                break;
            case BlockOutputFormat::BINARY_F64:
                fmt = "BIN64";
                break;
            case BlockOutputFormat::BINARY_F32:
                fmt = "BIN32";
                break;
            }
            if(block.FilePath.empty())
            {
                return std::string(fmt) + " -> (unset)";
            }
            const uint64_t slash = block.FilePath.find_last_of("/\\");
            const std::string leaf = slash == std::string::npos ? block.FilePath : block.FilePath.substr(slash + 1);
            return std::string(fmt) + " -> " + leaf;
        }
        case BlockKind::SOCKET_OUTPUT:
        {
            const char* proto = block.SocketProto == SocketProtocol::TCP_CLIENT ? "TCP" : "UDP";
            const char* fmt = "CSV";
            switch(block.OutputFormat)
            {
            case BlockOutputFormat::CSV:
                fmt = "CSV";
                break;
            case BlockOutputFormat::TSV:
                fmt = "TSV";
                break;
            case BlockOutputFormat::JSON_OBJECT:
            case BlockOutputFormat::JSON_ARRAY:
                fmt = "JSON";
                break;
            case BlockOutputFormat::BINARY_F64:
            case BlockOutputFormat::BINARY_F32:
                fmt = "Binary";
                break;
            }
            const int32_t port = block.Port == 0 ? 9000 : block.Port;
            return std::string(proto) + " " + block.Host + ":" + std::to_string(port) + " · " + fmt;
        }
        case BlockKind::MQTT_OUTPUT:
        {
            const int32_t port = block.Port == 0 ? 1883 : block.Port;
            std::string detail = "MQTT " + block.Host + ":" + std::to_string(port);
            if(!block.Topic.empty())
            {
                detail += " · " + block.Topic;
            }
            if(block.Retain)
            {
                detail += " (retain)";
            }
            return detail;
        }
        case BlockKind::ROS2_OUTPUT:
        {
            const char* proto = block.Ros2Proto == Ros2Transport::UDP_JSON ? "UDP" : "WS";
            std::string topic;
            normalizeRos2Topic(block.Topic, topic);
            std::string detail = std::string("ROS 2 ") + proto;
            if(!topic.empty())
            {
                detail += " " + topic;
            }
            detail += " · ";
            detail += ros2ShortTypeName(block.Ros2MsgType);
            return detail;
        }
        default:
            break;
        }
        return kind;
    }
}
