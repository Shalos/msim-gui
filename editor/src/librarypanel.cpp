#include "mse/editor/librarypanel.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <string>
#include <vector>

#include <imgui.h>

#include "panels.h"
#include "ui/icons.h"
#include "ui/modelkinds.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/scene/components.h"
#include "mse/scene/reflection.h"

namespace mse::editor
{
    namespace
    {
        using K = LibraryItemKind;

        constexpr auto Catalog = std::to_array<LibraryCatalogItem>({
            // Control & Dynamics
            {"pid", "Control & Dynamics", "PID", "PID controller with derivative filter, output clamp, and anti-windup.", "In: e  |  Out: u", K::BLOCK, static_cast<uint8_t>(BlockKind::PID), "pid"},
            {"integrator", "Control & Dynamics", "Integrator", "Continuous-time Euler integrator with optional state saturation.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::INTEGRATOR), "integrator"},
            {"derivative", "Control & Dynamics", "Derivative", "Backward-difference time derivative (u(n) - u(n-1)) / dt.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::DERIVATIVE), "derivative"},
            {"low_pass", "Control & Dynamics", "Low-Pass", "First-order low-pass filter with time constant tau.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::LOW_PASS), "low_pass"},
            {"rate_limiter", "Control & Dynamics", "Rate Limiter", "Clamps rising and falling slew rate to [lower, upper] per second.", "In: in  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::RATE_LIMITER), "rate_limiter"},

            // Discrete & Delay
            {"unit_delay", "Discrete & Delay", "Unit Delay", "Delays input by one simulation step (breaks algebraic loops).", "In: in  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::UNIT_DELAY), "unit_delay"},
            {"time_delay", "Discrete & Delay", "Time Delay", "Continuous transport delay with linear interpolation over ring buffer.", "In: in  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::TIME_DELAY), "time_delay"},
            {"zoh", "Discrete & Delay", "Zero-Order Hold", "Samples and holds input every sample_time seconds.", "In: in  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::ZOH), "zoh"},

            // Sources
            {"source", "Sources", "Source", "Reads a simulation signal from a body, joint, spring-damper, driver, or sensor.", "In: entity  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::SOURCE), "source"},
            {"constant", "Sources", "Constant", "Outputs a constant scalar value.", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::CONSTANT), "constant"},
            {"parameter", "Sources", "Parameter", "Reads a model parameter from SimSettings.parameters.", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::PARAMETER), "parameter"},
            {"step", "Sources", "Step", "Outputs initial for t < delay_time, then amplitude.", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::STEP), "step"},
            {"ramp", "Sources", "Ramp", "Outputs initial for t < delay_time, then rises linearly at slope gain.", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::RAMP), "ramp"},
            {"sine", "Sources", "Sine", "Sinusoidal wave: bias + amplitude * sin(2*pi*frequency*t + phase).", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::SINE), "sine"},
            {"pulse", "Sources", "Pulse", "Periodic square pulse train with frequency, duty_cycle, and delay_time.", "Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::PULSE), "pulse"},
            {"clock", "Sources", "Clock", "Outputs current simulation time t.", "Out: t", K::BLOCK, static_cast<uint8_t>(BlockKind::CLOCK), "clock"},

            // Math
            {"gain", "Math", "Gain", "Multiplies input signal by scalar gain.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::GAIN), "gain"},
            {"bias", "Math", "Bias", "Adds constant offset bias to input signal.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::BIAS), "bias"},
            {"sum", "Math", "Sum", "Signed sum of 1 to 8 inputs (+ / - per input).", "In: u1..u8  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::SUM), "sum"},
            {"product", "Math", "Product", "Element-wise product of 1 to 8 inputs.", "In: u1..u8  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::PRODUCT), "product"},
            {"divide", "Math", "Divide", "Divides u1 by u2 (warns once on zero divisor).", "In: u1, u2  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::DIVIDE), "divide"},
            {"abs", "Math", "Abs", "Absolute value |u1|.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::ABS), "abs"},
            {"min", "Math", "Min", "Element-wise minimum across inputs.", "In: u1..u8  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::MIN), "min"},
            {"max", "Math", "Max", "Element-wise maximum across inputs.", "In: u1..u8  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::MAX), "max"},
            {"expression", "Math", "Expression", "Evaluates a math expression of u1..u8, t, and parameters.", "In: u1..u8  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::EXPRESSION), "expression"},
            {"combine", "Math", "Combine", "Concatenates scalar/vector inputs into a single vector signal (up to 16).", "In: u1..u8  |  Out: vec", K::BLOCK, static_cast<uint8_t>(BlockKind::COMBINE), "combine"},

            // Nonlinear & Routing
            {"saturation", "Nonlinear & Routing", "Saturation", "Clamps input to [lower, upper].", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::SATURATION), "saturation"},
            {"dead_zone", "Nonlinear & Routing", "Dead Zone", "Zeroes input inside [lower, upper] and shifts outside continuously.", "In: u1  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::DEAD_ZONE), "dead_zone"},
            {"relay", "Nonlinear & Routing", "Relay", "Hysteresis switch between output_low and output_high at [lower, upper].", "In: in  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::RELAY), "relay"},
            {"switch", "Nonlinear & Routing", "Switch", "Passes true input (t) when condition (c) >= threshold, else false input (f).", "In: t, c, f  |  Out: y", K::BLOCK, static_cast<uint8_t>(BlockKind::SWITCH), "switch"},

            // Scripting
            {"script", "Scripting", "Lua Script", "Sandboxed Lua signal block implementing step(t, dt, u, state) and optional init(state).", "In: u1..u8  |  Out: 1..16", K::BLOCK, static_cast<uint8_t>(BlockKind::SCRIPT), "script"},

            // Outputs
            {"scope", "Outputs", "Scope", "Plots up to 8 input signals live during simulation.", "In: u1..u8", K::BLOCK, static_cast<uint8_t>(BlockKind::SCOPE), "scope"},
            {"actuator", "Outputs", "Actuator", "Drives a body force/torque, spring-damper property, or model parameter.", "In: u1  |  Out: target", K::BLOCK, static_cast<uint8_t>(BlockKind::ACTUATOR), "actuator"},
            {"file_output", "Outputs", "File Output", "Streams combined scalar/vector signals to a file on disk (CSV, TSV, JSON, or binary).", "In: u1..u8", K::BLOCK, static_cast<uint8_t>(BlockKind::FILE_OUTPUT), "file_output"},
            {"socket_output", "Outputs", "TCP/UDP Output", "Streams combined scalar/vector signals over non-blocking UDP or TCP client sockets.", "In: u1..u8", K::BLOCK, static_cast<uint8_t>(BlockKind::SOCKET_OUTPUT), "socket_output"},
            {"mqtt_output", "Outputs", "MQTT Output", "Publishes combined scalar/vector signals to an OASIS MQTT 3.1.1 broker.", "In: u1..u8", K::BLOCK, static_cast<uint8_t>(BlockKind::MQTT_OUTPUT), "mqtt_output"},
            {"ros2_output", "Outputs", "ROS 2 Output", "Publishes combined scalar/vector signals as typed ROS 2 messages via rosbridge WebSocket or UDP JSON.", "In: u1..u8", K::BLOCK, static_cast<uint8_t>(BlockKind::ROS2_OUTPUT), "ros2_output"},

            // Forces
            {"gravity", "Forces", "Gravity", "Uniform gravitational acceleration field acting on dynamic bodies.", "World field", K::FORCE, static_cast<uint8_t>(ForceType::GRAVITY), "gravity"},
            {"spring_damper", "Forces", "Spring-Damper", "Point-to-point linear spring, damper, and actuator force element.", "End i -> End j", K::SPRING_DAMPER, 0, "spring_damper"},
            {"torsional_spring_damper", "Forces", "Torsional Spring-Damper", "Rotational spring-damper torque about an axis between two bodies.", "End i -> End j", K::FORCE, static_cast<uint8_t>(ForceType::TORSIONAL_SPRING_DAMPER), "torsional_spring_damper"},
            {"applied_force", "Forces", "Applied Force", "External force vector or f(t) expression acting on a body (optional reaction on body j).", "End i -> End j", K::FORCE, static_cast<uint8_t>(ForceType::APPLIED_FORCE), "applied_force"},
            {"applied_torque", "Forces", "Applied Torque", "External torque vector or f(t) expression acting on a body (optional reaction on body j).", "End i -> End j", K::FORCE, static_cast<uint8_t>(ForceType::APPLIED_TORQUE), "applied_torque"},
            {"bushing", "Forces", "Bushing", "6-DOF compliant translational and rotational elastic-viscous coupling between two bodies.", "End i -> End j", K::FORCE, static_cast<uint8_t>(ForceType::BUSHING), "bushing"},
            {"drag", "Forces", "Aerodynamic Drag", "Quadratic aerodynamic fluid drag opposing velocity relative to ambient flow.", "Target body", K::FORCE, static_cast<uint8_t>(ForceType::DRAG), "drag"},
            {"friction", "Forces", "Friction", "Regularized Coulomb and viscous sliding friction along an axis between two bodies.", "End i -> End j", K::FORCE, static_cast<uint8_t>(ForceType::FRICTION), "friction"},

            // Mechanism
            {"body", "Mechanism", "Body", "Rigid body with mass, inertia, and initial velocity.", "Frame", K::BODY, 0, "body"},
            {"joint_revolute", "Mechanism", "Revolute Joint", "Pin/hinge joint allowing rotation about one axis.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::REVOLUTE), "revolute"},
            {"joint_prismatic", "Mechanism", "Prismatic Joint", "Slider joint allowing translation along one axis.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::PRISMATIC), "prismatic"},
            {"joint_cylindrical", "Mechanism", "Cylindrical Joint", "Spatial joint allowing rotation and translation along one axis.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::CYLINDRICAL), "cylindrical"},
            {"joint_spherical", "Mechanism", "Spherical Joint", "Spatial ball-and-socket joint allowing 3 rotational DOFs.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::SPHERICAL), "spherical"},
            {"joint_universal", "Mechanism", "Universal Joint", "Spatial Cardan/Hooke joint with two perpendicular axes.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::UNIVERSAL), "universal"},
            {"joint_fixed", "Mechanism", "Fixed Joint", "Rigidly locks a body to ground.", "Base -> Ground", K::JOINT, static_cast<uint8_t>(JointType::FIXED), "fixed"},
            {"joint_distance", "Mechanism", "Distance Joint", "Spatial constant-length link between two body points.", "Base -> Follower", K::JOINT, static_cast<uint8_t>(JointType::DISTANCE), "distance"},
            {"driver", "Mechanism", "Driver", "Prescribes a body coordinate as a symbolic function f(t).", "Target body", K::DRIVER, 0, "driver"},
            {"sensor", "Mechanism", "Sensor", "Point of interest fixed to a body reporting position, velocity, and acceleration.", "Target body", K::SENSOR, 0, "sensor"},
            {"scene_script", "Mechanism", "Scene Script", "Entity with a Lua Script component for simulation callbacks.", "Lifecycle hooks", K::SCENE_SCRIPT, 0, "script"},
        });

        constexpr const char* Categories[] = {
            "Control & Dynamics",
            "Discrete & Delay",
            "Sources",
            "Math",
            "Nonlinear & Routing",
            "Scripting",
            "Outputs",
            "Forces",
            "Mechanism",
        };

        bool containsCaseInsensitive(std::string_view haystack, std::string_view needle)
        {
            if(needle.empty())
            {
                return true;
            }
            if(needle.size() > haystack.size())
            {
                return false;
            }
            for(uint64_t i = 0; i + needle.size() <= haystack.size(); ++i)
            {
                bool match = true;
                for(uint64_t j = 0; j < needle.size(); ++j)
                {
                    const unsigned char a = static_cast<unsigned char>(haystack[i + j]);
                    const unsigned char b = static_cast<unsigned char>(needle[j]);
                    if(std::tolower(a) != std::tolower(b))
                    {
                        match = false;
                        break;
                    }
                }
                if(match)
                {
                    return true;
                }
            }
            return false;
        }

        ui::Icon itemIcon(const LibraryCatalogItem& item)
        {
            switch(item.Kind)
            {
            case LibraryItemKind::BLOCK:
                return ui::blockIcon(static_cast<BlockKind>(item.SubKind));
            case LibraryItemKind::BODY:
                return ui::Icon::BODY;
            case LibraryItemKind::JOINT:
                return ui::jointIcon(static_cast<JointType>(item.SubKind));
            case LibraryItemKind::SPRING_DAMPER:
                return ui::Icon::SPRING_DAMPER;
            case LibraryItemKind::FORCE:
                return ui::forceIcon(static_cast<ForceType>(item.SubKind));
            case LibraryItemKind::DRIVER:
                return ui::Icon::DRIVER;
            case LibraryItemKind::SENSOR:
                return ui::Icon::SENSOR;
            case LibraryItemKind::SCENE_SCRIPT:
                return ui::Icon::SCRIPT;
            }
            return ui::Icon::BLOCK;
        }

        bool isItemUsable(const LibraryCatalogItem& item, ModeMask mode)
        {
            if(item.Kind == LibraryItemKind::JOINT)
            {
                const ComponentInfo* jointComp = findComponent("Joint");
                const FieldInfo* typeField = jointComp != nullptr ? findField(*jointComp, "type") : nullptr;
                if(typeField != nullptr && item.SubKind < typeField->EnumValues.size())
                {
                    return (typeField->EnumValues[item.SubKind].Modes & mode) != 0;
                }
            }
            return true;
        }
    }

    std::span<const LibraryCatalogItem> getLibraryCatalog()
    {
        return Catalog;
    }

    const LibraryCatalogItem* findLibraryItem(std::string_view id)
    {
        for(const LibraryCatalogItem& item : Catalog)
        {
            if(id == item.Id)
            {
                return &item;
            }
        }
        return nullptr;
    }

    Json buildLibraryCreateParams(const LibraryCatalogItem& item, double x, double y, bool placeNode)
    {
        Json params = Json::object();
        params["select"] = true;
        Json components = Json::object();
        switch(item.Kind)
        {
        case LibraryItemKind::BLOCK:
        {
            params["name"] = std::string(item.TypeName) + " block";
            Json block = Json::object();
            block["kind"] = item.TypeName;
            if(static_cast<BlockKind>(item.SubKind) == BlockKind::SCRIPT)
            {
                block["script_code"] = ui::DefaultScriptBlockCode;
            }
            else if(static_cast<BlockKind>(item.SubKind) == BlockKind::FILE_OUTPUT)
            {
                block["output_format"] = "csv";
                block["file_path"] = "signals.csv";
            }
            else if(static_cast<BlockKind>(item.SubKind) == BlockKind::SOCKET_OUTPUT)
            {
                block["output_format"] = "json_object";
                block["socket_protocol"] = "udp";
                block["host"] = "127.0.0.1";
                block["port"] = 9000;
            }
            else if(static_cast<BlockKind>(item.SubKind) == BlockKind::MQTT_OUTPUT)
            {
                block["output_format"] = "json_object";
                block["host"] = "127.0.0.1";
                block["port"] = 1883;
                block["topic"] = "msim/signals";
            }
            else if(static_cast<BlockKind>(item.SubKind) == BlockKind::ROS2_OUTPUT)
            {
                block["host"] = "127.0.0.1";
                block["port"] = 9090;
                block["topic"] = "/msim/signals";
                block["ros2_transport"] = "rosbridge";
                block["ros2_message_type"] = "float64_multi_array";
            }
            components["Block"] = std::move(block);
            break;
        }
        case LibraryItemKind::BODY:
            params["name"] = "Body";
            components["Body"] = Json::object();
            break;
        case LibraryItemKind::JOINT:
        {
            params["name"] = std::string(item.TypeName) + " joint";
            Json joint = Json::object();
            joint["type"] = item.TypeName;
            components["Joint"] = std::move(joint);
            break;
        }
        case LibraryItemKind::SPRING_DAMPER:
            params["name"] = "Spring-damper";
            components["SpringDamper"] = Json::object();
            break;
        case LibraryItemKind::FORCE:
        {
            params["name"] = item.Label;
            Json force = Json::object();
            force["type"] = item.TypeName;
            components["Force"] = std::move(force);
            break;
        }
        case LibraryItemKind::DRIVER:
            params["name"] = "Driver";
            components["Driver"] = Json::object();
            break;
        case LibraryItemKind::SENSOR:
            params["name"] = "Sensor";
            components["PointOfInterest"] = Json::object();
            break;
        case LibraryItemKind::SCENE_SCRIPT:
            params["name"] = "Script";
            components["Script"] = Json::object();
            break;
        }
        if(placeNode)
        {
            Json layout = Json::object();
            layout["x"] = x;
            layout["y"] = y;
            layout["placed"] = true;
            components["NodeLayout"] = std::move(layout);
        }
        params["components"] = std::move(components);
        return params;
    }

    void LibraryPanel::Draw(UiContext& context, bool& open, ImGuiID leftDock)
    {
        if(leftDock != 0)
        {
            ImGui::SetNextWindowDockID(leftDock, ImGuiCond_FirstUseEver);
        }
        const PanelInfo& panel = getPanels()[static_cast<uint32_t>(PanelId::LIBRARY)];
        const bool shown = ImGui::Begin(panel.Window, &open);
        if(!shown)
        {
            ImGui::End();
            return;
        }
        const ImVec2 winPos = ImGui::GetWindowPos();
        const ImVec2 winSize = ImGui::GetWindowSize();
        context.ItemRect("library", winPos, ImVec2(winPos.x + winSize.x, winPos.y + winSize.y), true, true);

        if(context.GetLiveText("library/filter") != nullptr && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
        {
            mFilter.clear();
        }
        ui::searchField(context, "library/filter", mFilter, "Filter");

        const ModeMask mode = context.GetScene().GetMode();
        const bool filtering = !mFilter.empty();

        ImGui::BeginChild("##library-list", ImVec2(0.0f, 0.0f), ImGuiChildFlags_None);
        uint32_t totalShown = 0;
        for(const char* category : Categories)
        {
            std::vector<const LibraryCatalogItem*> matching;
            for(const LibraryCatalogItem& item : Catalog)
            {
                if(std::strcmp(item.Category, category) != 0)
                {
                    continue;
                }
                if(!filtering || containsCaseInsensitive(item.Label, mFilter) || containsCaseInsensitive(item.Id, mFilter) || containsCaseInsensitive(item.Category, mFilter) || containsCaseInsensitive(item.Description, mFilter)
                   || containsCaseInsensitive(item.TypeName, mFilter))
                {
                    matching.push_back(&item);
                }
            }
            if(matching.empty())
            {
                continue;
            }
            if(filtering)
            {
                ImGui::SetNextItemOpen(true, ImGuiCond_Always);
            }
            const ImGuiTreeNodeFlags headerFlags = ImGuiTreeNodeFlags_DefaultOpen | ImGuiTreeNodeFlags_SpanAvailWidth;
            const bool headerOpen = ImGui::CollapsingHeader(category, headerFlags);
            context.Item("library/category/" + std::string(category), category);
            if(!headerOpen)
            {
                continue;
            }
            for(const LibraryCatalogItem* item : matching)
            {
                ++totalShown;
                const bool usable = isItemUsable(*item, mode);
                const char* glyph = ui::getIconGlyphText(itemIcon(*item));
                const std::string rowLabel = (glyph != nullptr ? std::string(glyph) + "  " : std::string()) + item->Label;
                ImGui::PushID(item->Id);
                const float availWidth = std::max(ImGui::GetContentRegionAvail().x, 40.0f);
                const ImGuiSelectableFlags flags = ImGuiSelectableFlags_AllowDoubleClick | (usable ? ImGuiSelectableFlags_None : ImGuiSelectableFlags_Disabled);
                ImGui::Selectable(rowLabel.c_str(), false, flags, ImVec2(availWidth, 0.0f));
                context.Item("library/item/" + std::string(item->Id), item->Label, usable);

                if(usable && ImGui::BeginDragDropSource(ImGuiDragDropFlags_None))
                {
                    LibraryDragPayload payload{};
                    payload.Kind = item->Kind;
                    payload.SubKind = item->SubKind;
                    std::strncpy(payload.Key, item->Id, sizeof(payload.Key) - 1);
                    std::strncpy(payload.Label, item->Label, sizeof(payload.Label) - 1);
                    ImGui::SetDragDropPayload(LibraryDragType, &payload, sizeof(payload));
                    ImGui::TextUnformatted(rowLabel.c_str());
                    ImGui::TextDisabled("Drop on Diagram");
                    ImGui::EndDragDropSource();
                }

                if(usable && ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                {
                    const NodeEditorView& view = context.GetUi().Nodes;
                    const double x = view.PanX + 120.0 + static_cast<double>(mInsertCount % 6u) * 32.0;
                    const double y = view.PanY + 100.0 + static_cast<double>(mInsertCount % 6u) * 28.0;
                    ++mInsertCount;
                    context.Run("entity.create", buildLibraryCreateParams(*item, x, y, true));
                    if(findUiItem(context.GetUi(), "nodes/canvas") == nullptr)
                    {
                        Json focus = Json::object();
                        focus["panel"] = "nodes";
                        context.Run("ui.focus", std::move(focus));
                    }
                }

                if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort | ImGuiHoveredFlags_AllowWhenDisabled) && ImGui::BeginTooltip())
                {
                    ImGui::PushTextWrapPos(ImGui::GetFontSize() * 24.0f);
                    ImGui::TextUnformatted(item->Label);
                    ImGui::TextDisabled("%s", item->Description);
                    if(item->Ports != nullptr && item->Ports[0] != '\0')
                    {
                        ImGui::TextDisabled("%s", item->Ports);
                    }
                    if(!usable)
                    {
                        ImGui::TextDisabled("Available in spatial models only.");
                    }
                    ImGui::PopTextWrapPos();
                    ImGui::EndTooltip();
                }
                ImGui::PopID();
            }
        }
        if(totalShown == 0)
        {
            ui::emptyState(context, "library/empty", ui::Icon::FILTER, "No matching library items.");
        }
        ImGui::EndChild();
        ImGui::End();
    }
}
