#include "panels.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>

#include <glm/geometric.hpp>
#include <imgui_internal.h>

#include "ui/modelkinds.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"
#include "mse/core/expression.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/scene/attachment.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/blockwidths.h"
#include "mse/scene/fieldbinding.h"
#include "mse/scene/gravity.h"
#include "mse/scene/scenevalidation.h"

// Properties (docs/architecture.md, "Properties: pages, rows, labels"): the page of what the model tree selects - the selected
// entities' components field by field from the reflection table, or the settings, the solver, the parameters or one
// parameter. No component has code of its own here; what a field looks like follows from its type, its unit, its
// range, its label and group, the model kinds it is used in and the field it depends on.
namespace mse::editor
{
    namespace
    {
        constexpr double Pi = 3.141592653589793;
        constexpr const char* AxisNames[4] = {"x", "y", "z", "w"};
        constexpr const char* AssetDragType = "mse-asset";
        // Change of a number per pixel of a drag on its label, as a part of its size (at least of 1).
        constexpr double DragPerPixel = 0.01;

        // Significant digits of a number in a field that is not being edited: enough to read and compare values,
        // few enough that a field of a vector's cell shows them whole (the full text is the tooltip's).
        constexpr uint32_t DisplayDigits = 6;
        // From this size on a number is shown as a whole number instead: its integer digits are never rounded away
        // (1234567.89 reads 1234568, not 1234570).
        constexpr double DisplayWholeFrom = 1e6;

        // The item of an entry of a property list (Script.fields, SimSettings.parameters): "<field>/<name>", or
        // "<field>/@<name>" when the name is that of one of the field's own items (its label, its error and issue
        // lines, the row that adds an entry, ...), which would otherwise give two items of one name. A property
        // name is an identifier and never starts with '@'.
        std::string propertyRowItem(const std::string& field, const std::string& name)
        {
            constexpr const char* FieldItems[] = {"label", "error", "issue", "new", "pick", "option", "swatch", "value", "reset", "unit", "tooltip"};
            const bool clashes = std::any_of(std::begin(FieldItems), std::end(FieldItems), [&name](const char* own)
                                             {
                                                 return name == own;
                                             })
                                 || name.starts_with("issue#");
            return field + (clashes ? "/@" : "/") + name;
        }

        // A number as the inspector shows it: the shortest text that reads back as the same number.
        std::string numberText(double value)
        {
            //Numbers of everyday sizes without an exponent ("0.0005", not "5e-04"); the digits are still the
            //fewest that read back as the same number.
            const double size = std::fabs(value);
            if(std::isfinite(value) && (value == 0.0 || (size >= 1e-6 && size < 1e15)))
            {
                char buffer[400];
                const std::to_chars_result result = std::to_chars(buffer, buffer + sizeof(buffer), value, std::chars_format::fixed);
                if(result.ec == std::errc())
                {
                    return std::string(buffer, result.ptr);
                }
            }
            std::string text = formatDouble(value);
            //"3.0" reads better as "3"
            if(text.size() > 2 && text.compare(text.size() - 2, 2, ".0") == 0)
            {
                text.resize(text.size() - 2);
            }
            return text;
        }

        // What the user typed as a number: a literal, or an expression of constants and the settings' parameters
        // ("345.52*3.14/180"). Returns false and the reason.
        bool parseNumber(const std::string& text, const SimSettings& settings, double& value, std::string& error)
        {
            const char* begin = text.data();
            const char* end = begin + text.size();
            while(begin != end && (*begin == ' ' || *begin == '\t'))
            {
                ++begin;
            }
            while(end != begin && (end[-1] == ' ' || end[-1] == '\t'))
            {
                --end;
            }
            if(begin == end)
            {
                error = "a number is needed";
                return false;
            }
            const std::from_chars_result result = std::from_chars(begin, end, value);
            if(result.ec == std::errc() && result.ptr == end && std::isfinite(value))
            {
                return true;
            }
            ExpressionError reason;
            const std::vector<ExpressionParameter> parameters = getExpressionParameters(settings);
            const std::optional<Expression> expression = Expression::Parse(std::string_view(begin, static_cast<uint64_t>(end - begin)), parameters, reason);
            if(!expression.has_value())
            {
                error = reason.Message;
                return false;
            }
            value = expression->Evaluate(0.0).Value;
            if(!std::isfinite(value))
            {
                error = "the value is not a finite number";
                return false;
            }
            return true;
        }

        // Factor from the stored value to the shown one: angles in degrees if the settings ask for it.
        double displayFactor(const FieldInfo& field, const SimSettings& settings)
        {
            return field.Unit == UnitKind::ANGLE && settings.AngleDisplay == AngleUnit::DEGREES ? 180.0 / Pi : 1.0;
        }

        // The shown text of a stored number. An angle in degrees is rounded to 12 digits for display (30 degrees
        // are stored as 0.5235987755982988 rad, which is 29.999999999999996); the stored number changes only
        // when the user types another text.
        std::string shownNumber(double stored, double factor)
        {
            if(factor == 1.0)
            {
                return numberText(stored);
            }
            char buffer[40];
            std::snprintf(buffer, sizeof(buffer), "%.12g", stored * factor);
            return buffer;
        }

        // A number as a field shows it while it is not being edited: rounded to 6 significant digits
        // ("345.345" for 345.344836085, "6.28319" for 2 pi), written as numberText writes the rounded number; from
        // DisplayWholeFrom on rounded to a whole number. The
        // field's text - what an edit starts from, what its item and its tooltip say - stays the full text, and the
        // stored number changes only when the user types another text (docs/architecture.md, "Properties").
        std::string displayNumber(double shown)
        {
            if(!std::isfinite(shown) || shown == 0.0)
            {
                return numberText(shown);
            }
            if(std::fabs(shown) >= DisplayWholeFrom)
            {
                return numberText(std::round(shown));
            }
            char buffer[40];
            const std::to_chars_result written = std::to_chars(buffer, buffer + sizeof(buffer), shown, std::chars_format::scientific, DisplayDigits - 1);
            double rounded = shown;
            if(written.ec != std::errc() || std::from_chars(buffer, written.ptr, rounded).ec != std::errc())
            {
                return numberText(shown);
            }
            return numberText(rounded);
        }

        bool inRange(const FieldInfo& field, double value)
        {
            return std::isfinite(value) && (field.ExclusiveMin ? value > field.Min : value >= field.Min) && (field.ExclusiveMax ? value < field.Max : value <= field.Max);
        }

        std::string rangeText(const FieldInfo& field)
        {
            std::string text;
            if(std::isfinite(field.Min))
            {
                text += std::string(field.ExclusiveMin ? "above " : "at least ") + numberText(field.Min);
            }
            if(std::isfinite(field.Max))
            {
                text += std::string(text.empty() ? "" : " and ") + (field.ExclusiveMax ? "below " : "at most ") + numberText(field.Max);
            }
            return text;
        }

        // Unique, readable names for the entities a reference may point to.
        std::string entityLabel(const Scene& scene, Entity entity)
        {
            const std::string& name = scene.GetName(entity);
            if(scene.FindEntitiesByName(name).size() == 1 && !name.empty())
            {
                return name;
            }
            return name + " (" + scene.GetId(entity).ToString().substr(0, 8) + ")";
        }

        // A list that opens only if `enabled`. (The list is a window of its own: it must not be opened between
        // BeginDisabled and EndDisabled, which belong to the window they are called in.)
        bool beginCombo(const char* id, const char* preview, ImGuiComboFlags flags, bool enabled)
        {
            if(enabled)
            {
                return ImGui::BeginCombo(id, preview, flags);
            }
            ImGui::BeginDisabled();
            if(ImGui::BeginCombo(id, preview, flags))
            {
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            return false;
        }

        Json quatJson(const Quat& q)
        {
            return Json::array({q.w, q.x, q.y, q.z});
        }

        // A number field of one component of a vector, with the component's label inside it at the left.
        bool axisField(UiContext& context, const std::string& item, const char* id, const std::string& shown, std::string& committed, float width, bool enabled, const std::string& axis, const std::string& display = {})
        {
            const ImGuiStyle& style = ImGui::GetStyle();
            const float label = ImGui::GetFont()->CalcTextSizeA(getScaledThemeSizes(getThemeScale()).FontSmall, FLT_MAX, 0.0f, axis.c_str()).x;
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(style.FramePadding.x + label + style.ItemInnerSpacing.x, style.FramePadding.y));
            const bool changed = context.TextField(item, id, shown, committed, width, enabled, display);
            ImGui::PopStyleVar();
            const ImVec2 min = ImGui::GetItemRectMin();
            const ThemeSizes scaled = getScaledThemeSizes(getThemeScale());
            ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), scaled.FontSmall, ImVec2(min.x + style.FramePadding.x, std::floor(0.5f * (min.y + ImGui::GetItemRectMax().y - scaled.FontSmall))), getThemeColors().TextSecondary, axis.c_str());
            return changed;
        }

        // The kind's icon of an entity (its component that makes it what it is) and its colour.
        ui::Icon entityIcon(const Scene& scene, Entity entity, ImU32& color)
        {
            color = ui::getKindColor(ui::Kind::SCENE);
            if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
            {
                color = ui::getKindColor(body->Ground ? ui::Kind::GROUND : ui::Kind::BODY);
                return body->Ground ? ui::Icon::GROUND : ui::Icon::BODY;
            }
            if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity))
            {
                color = ui::getKindColor(ui::Kind::FORCE);
                return ui::forceIcon(force->Type);
            }
            const struct
            {
                const char* Component;
                ui::Icon Glyph;
            } kinds[] = {{"AttachmentPoint", ui::Icon::POINT}, {"Joint", ui::Icon::JOINT}, {"SpringDamper", ui::Icon::SPRING_DAMPER}, {"Driver", ui::Icon::DRIVER}, {"PointOfInterest", ui::Icon::SENSOR}, {"Block", ui::Icon::BLOCK}, {"Script", ui::Icon::SCRIPT}, {"Light", ui::Icon::LIGHT}, {"Camera", ui::Icon::CAMERA}, {"Environment", ui::Icon::ENVIRONMENT}, {"Mesh", ui::Icon::MESH}, {"Collider", ui::Icon::COLLIDER}};
            for(const auto& kind : kinds)
            {
                if(scene.HasComponent(entity, *findComponent(kind.Component)))
                {
                    color = ui::getKindColor(kind.Component);
                    return kind.Glyph;
                }
            }
            return ui::Icon::FOLDER;
        }

        std::string nameOrNone(const Scene& scene, const Uuid& id)
        {
            const Entity entity = id.IsNil() ? NullEntity : scene.FindEntity(id);
            return entity != NullEntity ? scene.GetName(entity) : (id.IsNil() ? std::string("none") : std::string("?"));
        }

        std::string enumLabel(const ComponentInfo& component, const char* field, int64_t index)
        {
            const FieldInfo* info = findField(component, field);
            return info != nullptr && index >= 0 && static_cast<uint64_t>(index) < info->EnumValues.size() ? getEnumValueLabel(info->EnumValues[static_cast<uint64_t>(index)]) : std::string("?");
        }

        // The kind of an entity in words with its context: "Prismatic joint - ground to slider", "Body - 0.5 kg".
        std::string entitySummary(const Scene& scene, Entity entity)
        {
            const SimSettings& settings = scene.GetSettings();
            if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
            {
                return body->Ground ? std::string("Ground") : "Body - " + numberText(body->Mass) + " " + ui::formatUnit(getUnitLabel(UnitKind::MASS, settings));
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                const Entity body = findAttachmentBody(scene, entity);
                return "Attachment point - on " + (body != NullEntity ? scene.GetName(body) : std::string("no body"));
            }
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                return enumLabel(*findComponent("Joint"), "type", static_cast<int64_t>(joint->Type)) + " joint - " + nameOrNone(scene, joint->BodyI) + " to " + nameOrNone(scene, joint->BodyJ);
            }
            if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity))
            {
                return "Spring-damper - " + nameOrNone(scene, spring->BodyI) + " to " + nameOrNone(scene, spring->BodyJ);
            }
            if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity))
            {
                const std::string kind = enumLabel(*findComponent("Force"), "type", static_cast<int64_t>(force->Type));
                if(force->Type == ForceType::GRAVITY)
                {
                    return kind + " - " + ui::forceDetail(*force, settings);
                }
                if(force->Type == ForceType::DRAG || force->BodyJ.IsNil())
                {
                    return kind + " - on " + nameOrNone(scene, force->BodyI);
                }
                return kind + " - " + nameOrNone(scene, force->BodyI) + " to " + nameOrNone(scene, force->BodyJ);
            }
            if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity))
            {
                return "Driver - " + enumLabel(*findComponent("Driver"), "coordinate", static_cast<int64_t>(driver->Coordinate)) + " of " + nameOrNone(scene, driver->Body);
            }
            if(const PointOfInterestComponent* point = scene.TryGet<PointOfInterestComponent>(entity))
            {
                return "Sensor - on " + nameOrNone(scene, point->Body);
            }
            if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity))
            {
                const uint64_t inputs = block->Inputs.size();
                return enumLabel(*findComponent("Block"), "kind", static_cast<int64_t>(block->Kind)) + " block - " + std::to_string(inputs) + (inputs == 1 ? " input" : " inputs");
            }
            if(const ScriptComponent* script = scene.TryGet<ScriptComponent>(entity))
            {
                return "Script - " + (script->Asset.empty() ? std::string("no file") : script->Asset);
            }
            if(const LightComponent* light = scene.TryGet<LightComponent>(entity))
            {
                return enumLabel(*findComponent("Light"), "type", static_cast<int64_t>(light->Type)) + " light";
            }
            if(scene.TryGet<CameraComponent>(entity) != nullptr)
            {
                return "Camera";
            }
            if(scene.TryGet<EnvironmentComponent>(entity) != nullptr)
            {
                return "Environment";
            }
            if(const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity))
            {
                return "Mesh - " + mesh->Asset;
            }
            if(scene.TryGet<ColliderComponent>(entity) != nullptr)
            {
                return "Collider";
            }
            return "Group";
        }

        // The identifiers of an expression (a driver's, an expression block's), for the uses of a parameter.
        uint32_t countName(std::string_view text, std::string_view name)
        {
            uint32_t count = 0;
            const auto identifier = [](char c, bool first)
            {
                return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' || (!first && c >= '0' && c <= '9');
            };
            for(uint64_t i = 0; i < text.size();)
            {
                if(!identifier(text[i], true) || (i > 0 && (identifier(text[i - 1], false) || text[i - 1] == '.')))
                {
                    ++i;
                    continue;
                }
                uint64_t end = i;
                while(end < text.size() && identifier(text[end], false))
                {
                    ++end;
                }
                count += text.substr(i, end - i) == name ? 1u : 0u;
                i = end;
            }
            return count;
        }

        using ParameterUse = InspectorPanel::ParameterUse;

        // What names a parameter: a binding, a parameter block or an actuator, an expression. One entry each.
        std::vector<ParameterUse> findParameterUses(const Scene& scene, const std::string& name)
        {
            std::vector<ParameterUse> uses;
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                const Uuid id = scene.GetId(entity);
                const std::string& entityName = scene.GetName(entity);
                if(const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity))
                {
                    for(const Property& entry : bindings->Fields)
                    {
                        const std::string* value = std::get_if<std::string>(&entry.Value);
                        if(value == nullptr || *value != name)
                        {
                            continue;
                        }
                        //"SpringDamper.stiffness" in words: "Spring-damper: Stiffness"
                        std::string what = entry.Name;
                        const uint64_t dot = entry.Name.find('.');
                        const ComponentInfo* component = dot != std::string::npos ? findComponent(entry.Name.substr(0, dot)) : nullptr;
                        if(component != nullptr)
                        {
                            const uint64_t axis = entry.Name.find('.', dot + 1);
                            const FieldInfo* field = findField(*component, entry.Name.substr(dot + 1, axis == std::string::npos ? std::string::npos : axis - dot - 1));
                            what = std::string(component->Label) + ": " + (field != nullptr ? field->Label : entry.Name.substr(dot + 1)) + (axis != std::string::npos ? " " + entry.Name.substr(axis + 1) : "");
                        }
                        uses.push_back({id, entityName + " - " + what + " (bound)"});
                    }
                }
                if(const BlockComponent* block = scene.TryGet<BlockComponent>(entity))
                {
                    if((block->Kind == BlockKind::PARAMETER || block->Kind == BlockKind::ACTUATOR) && block->Parameter == name)
                    {
                        uses.push_back({id, entityName + std::string(block->Kind == BlockKind::PARAMETER ? " - reads it (parameter block)" : " - sets it (actuator)")});
                    }
                    if(block->Kind == BlockKind::EXPRESSION && countName(block->Expression, name) > 0)
                    {
                        uses.push_back({id, entityName + " - Signal block: Expression"});
                    }
                }
                if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity); driver != nullptr && countName(driver->Expression, name) > 0)
                {
                    uses.push_back({id, entityName + " - Driver: Motion f(t)"});
                }
            }
            return uses;
        }

        // A field's binding in words, for its tooltip.
        const char* bindingText(FieldBinding binding)
        {
            switch(binding)
            {
            case FieldBinding::RUN:
                return "Can be bound to a parameter: during the run.";
            case FieldBinding::START:
                return "Can be bound to a parameter: at the start of a run.";
            case FieldBinding::NONE:
                break;
            }
            return "";
        }

        // Whether an entity participates in the mechanism's simplified shapes (eligible for the Simplified tab).
        bool isSimplifiedEligibleEntity(const Scene& scene, Entity entity)
        {
            return scene.TryGet<BodyComponent>(entity) != nullptr || scene.TryGet<JointComponent>(entity) != nullptr || scene.TryGet<SpringDamperComponent>(entity) != nullptr
                   || scene.TryGet<PointOfInterestComponent>(entity) != nullptr || scene.TryGet<AttachmentPointComponent>(entity) != nullptr;
        }

        bool isSimplifiedEligible(const Scene& scene, const std::vector<Entity>& entities)
        {
            return !entities.empty() && std::all_of(entities.begin(), entities.end(), [&scene](Entity entity)
                                                    {
                                                        return isSimplifiedEligibleEntity(scene, entity);
                                                    });
        }

        // Concise description of the entity's automatic simplified representation.
        std::string simplifiedAutoSummary(const Scene& scene, Entity entity)
        {
            if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
            {
                return body->Ground ? "Ground - 2D hatched symbol" : "Body - bars between joints";
            }
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                switch(joint->Type)
                {
                case JointType::REVOLUTE:
                    return "Revolute joint - cylinder along joint axis";
                case JointType::PRISMATIC:
                    return "Prismatic joint - slide rail";
                case JointType::SPHERICAL:
                    return "Spherical joint - sphere";
                case JointType::CYLINDRICAL:
                    return "Cylindrical joint - coaxial cylinders";
                case JointType::UNIVERSAL:
                    return "Universal joint - cross yoke";
                case JointType::DISTANCE:
                    return "Distance joint - link rod";
                case JointType::FIXED:
                    return "Fixed joint - block";
                }
            }
            if(scene.TryGet<SpringDamperComponent>(entity) != nullptr)
            {
                return "Spring-damper - helical coil & damper";
            }
            if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
            {
                return "Sensor - marker sphere";
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                return "Attachment point - marker sphere";
            }
            return "Simplified mechanism shape";
        }

        Entity resolvedElementBody(const Scene& scene, const Uuid& bodyId, const Uuid& pointId)
        {
            if(!bodyId.IsNil())
            {
                const Entity body = scene.FindEntity(bodyId);
                if(body != NullEntity && scene.TryGet<BodyComponent>(body) != nullptr)
                {
                    return body;
                }
            }
            AttachedPoint point;
            if(!pointId.IsNil() && resolveAttachmentPoint(scene, pointId, point) == AttachmentStatus::RESOLVED)
            {
                return point.Body;
            }
            return NullEntity;
        }

        // True when the entity's simplified shape is currently hidden in Meshes view with MeshShapesOpacity == 0.
        bool isHiddenByMeshesView(const Scene& scene, Entity entity, bool& isElement)
        {
            isElement = false;
            if(scene.TryGet<BodyComponent>(entity) != nullptr)
            {
                return bodyHasVisibleMesh(scene, entity);
            }
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                isElement = true;
                const Entity bodyI = resolvedElementBody(scene, joint->BodyI, joint->PointI);
                const Entity bodyJ = resolvedElementBody(scene, joint->BodyJ, joint->PointJ);
                bool hasMoving = false;
                bool allMovingMeshed = true;
                bool hasGround = false;
                bool allGroundMeshed = true;
                for(const Entity body : {bodyI, bodyJ})
                {
                    if(body == NullEntity)
                    {
                        continue;
                    }
                    const BodyComponent* comp = scene.TryGet<BodyComponent>(body);
                    if(comp == nullptr)
                    {
                        continue;
                    }
                    const bool meshed = bodyHasVisibleMesh(scene, body);
                    if(comp->Ground)
                    {
                        hasGround = true;
                        allGroundMeshed = allGroundMeshed && meshed;
                    }
                    else
                    {
                        hasMoving = true;
                        allMovingMeshed = allMovingMeshed && meshed;
                    }
                }
                return hasMoving ? allMovingMeshed : (hasGround && allGroundMeshed);
            }
            if(const PointOfInterestComponent* poi = scene.TryGet<PointOfInterestComponent>(entity))
            {
                isElement = true;
                const Entity body = resolvedElementBody(scene, poi->Body, poi->Point);
                return body != NullEntity && bodyHasVisibleMesh(scene, body);
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                isElement = true;
                const Entity body = findAttachmentBody(scene, entity);
                return body != NullEntity && bodyHasVisibleMesh(scene, body);
            }
            // Spring-dampers are never hidden by Meshes view.
            return false;
        }
    }

    void InspectorPanel::SetField(UiContext& context, const Target& target, const FieldInfo& field, Json value, const std::string& merge)
    {
        Json params = Json::object();
        if(target.Component->Singleton)
        {
            params["field"] = field.Name;
            params["value"] = std::move(value);
            context.Run("settings.set", std::move(params));
            return;
        }
        if(target.AutoAttach && target.Entities.size() == 1)
        {
            Json fields = Json::object();
            fields[field.Name] = std::move(value);
            params["entity"] = target.Entities.front().ToString();
            params["component"] = target.Component->Name;
            params["fields"] = std::move(fields);
            context.Run("component.add", std::move(params));
            return;
        }
        params["component"] = target.Component->Name;
        params["field"] = field.Name;
        params["value"] = std::move(value);
        if(!merge.empty())
        {
            params["merge"] = merge;
        }
        if(target.Entities.size() == 1)
        {
            params["entity"] = target.Entities.front().ToString();
            context.Run("field.set", std::move(params));
        }
        else
        {
            //the selection is exactly the entities of the target, plus those without the component
            context.Run("selection.set_field", std::move(params));
        }
    }

    void InspectorPanel::DrawField(UiContext& context, const Target& target, const FieldInfo& field, const std::string& prefix, bool readOnly)
    {
        const Scene& scene = context.GetScene();
        const SimSettings& settings = scene.GetSettings();
        const ModeMask mode = scene.GetMode();
        const FieldUse use = getFieldUse(*target.Component, field, target.Instance, mode);
        if(use == FieldUse::HIDDEN)
        {
            return;
        }
        const bool enabled = use == FieldUse::ENABLED && !field.ReadOnly && !readOnly;
        const std::string item = prefix + field.Name;
        const FieldValue value = field.Get(target.Instance);
        bool mixed = false;
        bool modified = false;
        for(const void* instance : target.Instances)
        {
            mixed = mixed || !sameFieldValue(value, field.Get(instance));
            modified = modified || !sameFieldValue(field.Default, field.Get(instance));
        }
        modified = modified || !sameFieldValue(field.Default, value);

        ImGui::PushID(field.Name);
        // The rotation of a planar body is one angle (see QUAT below): the row says so.
        const bool planarAngle = field.Type == FieldType::QUAT && settings.Dimension == ModelDimension::PLANAR && !target.Component->Singleton && target.Entities.size() == 1 && scene.TryGet<BodyComponent>(scene.FindEntity(target.Entities.front())) != nullptr;
        // The unit as a suffix inside the field (the label carries none); the rotation's angles are in the angle unit.
        const bool angles = planarAngle || (field.Type == FieldType::QUAT && context.GetUi().Rotation == RotationDisplay::EULER);
        std::string unit = angles ? getUnitLabel(UnitKind::ANGLE, settings) : (field.Unit == UnitKind::COLOR ? std::string() : getUnitLabel(field.Unit, settings));
        if(field.Type == FieldType::INT && std::strcmp(target.Component->Name, "Mesh") == 0 && std::strcmp(field.Name, "submesh") == 0 && std::get<int64_t>(value) == -1)
        {
            //"All parts" for -1
            unit = "all parts";
        }
        const std::string label = planarAngle ? std::string("Angle") : std::string(field.Label);
        const std::string range = rangeText(field);
        const std::string doc = std::string(field.Doc) + (field.Binding != FieldBinding::NONE ? std::string("\n") + bindingText(field.Binding) : std::string());
        ui::PropertyRowDesc row;
        row.Label = label;
        row.Doc = doc;
        row.Unit = unit;
        row.Key = field.Name;
        row.Range = range;
        //a planar body's angle has no default of its own (Body.angle and the rotation together): no reset
        row.Modified = modified && !mixed && !field.ReadOnly && !readOnly && !planarAngle && use == FieldUse::ENABLED;
        row.Enabled = use == FieldUse::ENABLED;
        // a vector's fields are narrow: its unit stands after them
        row.UnitOutside = !unit.empty() && (field.Type == FieldType::VEC3 || field.Type == FieldType::VEC4 || (field.Type == FieldType::QUAT && !planarAngle));
        const float rowStart = ImGui::GetCursorPosX();
        ui::beginPropertyRow(context, item, row);
        const bool draggable = enabled && field.Type == FieldType::DOUBLE && !mixed;
        if(draggable)
        {
            // Dragging the label changes the number: one step of undo per drag.
            const std::string labelItem = item + "/label";
            const double stored = std::get<double>(value);
            if(ImGui::IsItemActivated())
            {
                mDragItem = labelItem;
                mDragToken = context.NewMergeToken();
                mDragStart = stored;
                mDragPixels = 0.0f;
            }
            if(ImGui::IsItemActive() && mDragItem == labelItem)
            {
                const float pixels = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0.0f).x;
                if(pixels != mDragPixels)
                {
                    mDragPixels = pixels;
                    const double changed = mDragStart + static_cast<double>(pixels) * DragPerPixel * std::max(std::fabs(mDragStart), 1.0);
                    if(inRange(field, changed))
                    {
                        SetField(context, target, field, changed, mDragToken);
                    }
                }
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            }
            else if(mDragItem == labelItem && !ImGui::IsItemActive())
            {
                mDragItem.clear();
            }
            if(ImGui::IsItemHovered())
            {
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeEW);
            }
        }
        // the value column: what is left of the row but the reset button
        // lines after the first (a list's rows, an expression's values, messages) start at the value column too
        const float valueIndent = ImGui::GetCursorPosX() - rowStart;
        ImGui::Indent(valueIndent);
        const float unitRoom = row.UnitOutside ? ImGui::CalcTextSize(ui::formatUnit(unit).c_str()).x + ImGui::GetStyle().ItemSpacing.x : 0.0f;
        float width = std::max(ImGui::GetContentRegionAvail().x - ui::getButtonSide(ui::ButtonSize::PANEL) - ImGui::GetStyle().ItemSpacing.x - unitRoom, 40.0f * getThemeScale());
        std::string committed;
        // A field bound to a parameter of the settings (the Bindings component of the one selected entity) is
        // read-only here: "= <parameter>", and a button that unbinds it (field.unbind).
        const Entity single = !target.Component->Singleton && target.Entities.size() == 1 ? scene.FindEntity(target.Entities.front()) : NullEntity;
        const auto bindingOf = [&](int32_t axis) -> const std::string*
        {
            return single != NullEntity && field.Binding != FieldBinding::NONE ? findFieldBinding(scene, single, *target.Component, field, axis) : nullptr;
        };
        const auto unbindButton = [&](const std::string& name, const char* buttonLabel, int32_t axis)
        {
            if(ui::button(context, name, buttonLabel))
            {
                Json params = Json::object();
                params["entity"] = target.Entities.front().ToString();
                params["field"] = makeBindingKey(*target.Component, field, axis);
                context.Run("field.unbind", std::move(params));
            }
        };
        const auto boundText = [&](const std::string& parameter)
        {
            return "= " + parameter;
        };
        // A text that could not be read: the message stays under the field until the field is edited again.
        const auto fail = [this, &item](std::string message)
        {
            mErrorItem = item;
            mErrorText = std::move(message);
        };
        const auto succeed = [this, &item]()
        {
            if(mErrorItem == item)
            {
                mErrorItem.clear();
            }
        };
        switch(field.Type)
        {
        case FieldType::BOOL:
        {
            bool flag = std::get<bool>(value);
            if(ui::toggle(context, item, mixed ? "(mixed)" : "", flag, ui::Icon::NONE, enabled))
            {
                SetField(context, target, field, flag, {});
            }
            break;
        }
        case FieldType::INT:
        {
            const std::string shown = mixed ? std::string() : std::to_string(std::get<int64_t>(value));
            if(context.TextField(item, "##value", shown, committed, width, enabled))
            {
                double number = 0.0;
                std::string error;
                if(!parseNumber(committed, settings, number, error))
                {
                    fail(error);
                }
                else if(number != std::round(number) || !inRange(field, number))
                {
                    fail("a whole number is needed, " + rangeText(field));
                }
                else
                {
                    succeed();
                    SetField(context, target, field, static_cast<int64_t>(number), {});
                }
            }
            break;
        }
        case FieldType::DOUBLE:
        {
            if(std::strcmp(target.Component->Name, "Visual") == 0 && std::strcmp(field.Name, "opacity") == 0)
            {
                const double stored = std::get<double>(value);
                float pct = mixed ? 100.0f : static_cast<float>(std::lround(std::clamp(stored, 0.0, 1.0) * 100.0));
                ImGui::SetNextItemWidth(width);
                ImGui::BeginDisabled(!enabled);
                const bool changed = ImGui::SliderFloat("##value", &pct, 0.0f, 100.0f, mixed ? "(mixed)" : "%.0f%%", ImGuiSliderFlags_AlwaysClamp);
                ImGui::EndDisabled();
                context.Item(item, mixed ? std::string() : shownNumber(stored, 1.0), enabled);
                if(ImGui::IsItemActivated() || (changed && mActiveItem != item))
                {
                    mActiveItem = item;
                    mActiveToken = context.NewMergeToken();
                }
                if(changed)
                {
                    succeed();
                    const double updated = std::round(std::clamp(static_cast<double>(pct) / 100.0, 0.0, 1.0) * 1e4) / 1e4;
                    SetField(context, target, field, updated, mActiveToken);
                }
                break;
            }
            if(const std::string* parameter = bindingOf(-1))
            {
                const float button = context.ButtonWidth("Unbind");
                context.TextField(item, "##value", boundText(*parameter), committed, width - button - ImGui::GetStyle().ItemSpacing.x, false);
                ImGui::SameLine();
                unbindButton(item + "/unbind", "Unbind", -1);
                if(field.Binding == FieldBinding::START)
                {
                    ImGui::TextDisabled("applies at the start");
                    context.Item(item + "/binding", "applies at the start");
                }
                break;
            }
            const double factor = displayFactor(field, settings);
            const std::string shown = mixed ? std::string() : shownNumber(std::get<double>(value), factor);
            const std::string display = mixed ? std::string() : displayNumber(std::get<double>(value) * factor);
            if(context.TextField(item, "##value", shown, committed, width, enabled, display))
            {
                double number = 0.0;
                std::string error;
                if(!parseNumber(committed, settings, number, error))
                {
                    fail(error);
                }
                else if(!inRange(field, number / factor))
                {
                    fail("must be " + rangeText(field));
                }
                else
                {
                    succeed();
                    SetField(context, target, field, number / factor, {});
                }
            }
            break;
        }
        case FieldType::VEC3:
        case FieldType::VEC4:
        {
            const uint32_t count = field.Type == FieldType::VEC3 ? 3u : 4u;
            Vec4 vector(0.0);
            if(field.Type == FieldType::VEC3)
            {
                vector = Vec4(std::get<Vec3>(value), 0.0);
            }
            else
            {
                vector = std::get<Vec4>(value);
            }
            // One cell per axis the model uses (docs/architecture.md, "Properties: pages, rows, labels"): a planar model shows x and y of a point, z of
            // an inertia or a torque; the cells it does not use are left out, their values kept as they are.
            const uint32_t usedAxes = field.Type == FieldType::VEC3 ? getUsedAxes(field, mode) : 15u;
            uint32_t shownCount = 0;
            for(uint32_t i = 0; i < count; ++i)
            {
                shownCount += (usedAxes >> i) & 1u;
            }
            // A color has a swatch after its numbers, which opens a picker.
            const bool color = field.Unit == UnitKind::COLOR;
            const float swatch = color ? ImGui::GetFrameHeight() + ImGui::GetStyle().ItemSpacing.x : 0.0f;
            const float each = (width - swatch - ImGui::GetStyle().ItemSpacing.x * static_cast<float>(shownCount - 1)) / static_cast<float>(shownCount);
            bool firstCell = true;
            for(uint32_t i = 0; i < count; ++i)
            {
                if((usedAxes & (1u << i)) == 0)
                {
                    continue;
                }
                if(!firstCell)
                {
                    ImGui::SameLine();
                }
                firstCell = false;
                ImGui::PushID(static_cast<int32_t>(i));
                const std::string axisItem = item + "/" + AxisNames[i];
                const bool axisEnabled = enabled;
                bool axisMixed = false;
                for(const void* instance : target.Instances)
                {
                    const FieldValue other = field.Get(instance);
                    const double otherValue = field.Type == FieldType::VEC3 ? std::get<Vec3>(other)[static_cast<int32_t>(i)] : std::get<Vec4>(other)[static_cast<int32_t>(i)];
                    axisMixed = axisMixed || otherValue != vector[static_cast<int32_t>(i)];
                }
                //A cell's edit writes the whole vector to every selected entity (selection.set_field): only while
                //the other cells agree, so that no entity's other components are overwritten unseen
                bool othersMixed = false;
                for(uint32_t k = 0; k < count && target.Instances.size() > 1; ++k)
                {
                    for(const void* instance : target.Instances)
                    {
                        const FieldValue other = field.Get(instance);
                        const double otherValue = field.Type == FieldType::VEC3 ? std::get<Vec3>(other)[static_cast<int32_t>(k)] : std::get<Vec4>(other)[static_cast<int32_t>(k)];
                        othersMixed = othersMixed || (k != i && otherValue != vector[static_cast<int32_t>(k)]);
                    }
                }
                const std::string* axisParameter = field.Type == FieldType::VEC3 ? bindingOf(static_cast<int32_t>(i)) : nullptr;
                const std::string shown = axisParameter != nullptr ? boundText(*axisParameter) : (axisMixed ? std::string() : numberText(vector[static_cast<int32_t>(i)]));
                const std::string display = axisParameter != nullptr || axisMixed ? std::string() : displayNumber(vector[static_cast<int32_t>(i)]);
                if(axisField(context, axisItem, "##axis", shown, committed, each, axisEnabled && axisParameter == nullptr && !othersMixed, getAxisLabel(field, i), display))
                {
                    double number = 0.0;
                    std::string error;
                    if(!parseNumber(committed, settings, number, error))
                    {
                        fail(error);
                    }
                    else if(!inRange(field, number))
                    {
                        fail("must be " + rangeText(field));
                    }
                    else
                    {
                        succeed();
                        vector[static_cast<int32_t>(i)] = number;
                        Json json = Json::array();
                        for(uint32_t k = 0; k < count; ++k)
                        {
                            json.push_back(vector[static_cast<int32_t>(k)]);
                        }
                        SetField(context, target, field, std::move(json), {});
                    }
                }
                ImGui::PopID();
            }
            // the bound vector, or its bound components: a button each that unbinds
            if(field.Type == FieldType::VEC3 && field.Binding != FieldBinding::NONE && single != NullEntity)
            {
                bool any = false;
                const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(single);
                const bool whole = bindings != nullptr && findBinding(*bindings, makeBindingKey(*target.Component, field)) != nullptr;
                for(int32_t axis = whole ? -1 : 0; axis < (whole ? 0 : 3); ++axis)
                {
                    if(bindingOf(axis) == nullptr)
                    {
                        continue;
                    }
                    if(any)
                    {
                        ImGui::SameLine();
                    }
                    any = true;
                    unbindButton(axis < 0 ? item + "/unbind" : item + "/" + AxisNames[axis] + "/unbind", axis < 0 ? "Unbind" : (std::string("Unbind ") + AxisNames[axis]).c_str(), axis);
                }
                if(any && field.Binding == FieldBinding::START)
                {
                    ImGui::SameLine();
                    ImGui::TextDisabled("applies at the start");
                    context.Item(item + "/binding", "applies at the start");
                }
            }
            if(color)
            {
                ImGui::SameLine();
                float picked[4] = {static_cast<float>(vector.x), static_cast<float>(vector.y), static_cast<float>(vector.z), count == 4 ? static_cast<float>(vector.w) : 1.0f};
                const std::string swatchItem = item + "/swatch";
                ImGui::BeginDisabled(!enabled || mixed);
                const ImGuiColorEditFlags flags = ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel | ImGuiColorEditFlags_Float | (count == 4 ? ImGuiColorEditFlags_AlphaBar : ImGuiColorEditFlags_NoAlpha);
                const bool changed = count == 4 ? ImGui::ColorEdit4("##swatch", picked, flags) : ImGui::ColorEdit3("##swatch", picked, flags);
                ImGui::EndDisabled();
                context.Item(swatchItem, "", enabled && !mixed);
                //one step of undo for as long as the picker is dragged in
                if(ImGui::IsItemActivated() || (changed && mActiveItem != swatchItem))
                {
                    mActiveItem = swatchItem;
                    mActiveToken = context.NewMergeToken();
                }
                if(changed)
                {
                    // The picker works in single precision: a channel it left alone keeps its value, a changed
                    // one is rounded to four decimals (no 0.30000001192 in a model file).
                    Json json = Json::array();
                    for(uint32_t k = 0; k < count; ++k)
                    {
                        const double before = vector[static_cast<glm::length_t>(k)];
                        json.push_back(picked[k] == static_cast<float>(before) ? before : std::round(static_cast<double>(picked[k]) * 1e4) / 1e4);
                    }
                    SetField(context, target, field, std::move(json), mActiveToken);
                }
            }
            break;
        }
        case FieldType::QUAT:
        {
            const Quat rotation = std::get<Quat>(value);
            const BodyComponent* body = planarAngle ? scene.TryGet<BodyComponent>(scene.FindEntity(target.Entities.front())) : nullptr;
            if(body != nullptr)
            {
                // A planar body has one angle: the transform's rotation and Body.angle are written together.
                const Entity entity = scene.FindEntity(target.Entities.front());
                const Mat4 world = scene.GetWorldMatrix(entity);
                const double angle = body->UseAngle ? body->Angle : std::atan2(world[0][1], world[0][0]);
                const double factor = settings.AngleDisplay == AngleUnit::DEGREES ? 180.0 / Pi : 1.0;
                const std::string angleItem = prefix + "angle";
                if(context.TextField(angleItem, "##angle", shownNumber(angle, factor), committed, width, enabled, displayNumber(angle * factor)))
                {
                    double number = 0.0;
                    std::string error;
                    if(!parseNumber(committed, settings, number, error))
                    {
                        fail(error);
                    }
                    else
                    {
                        succeed();
                        Json params = Json::object();
                        params["entity"] = target.Entities.front().ToString();
                        params["angle"] = number / factor;
                        context.Run("body.set_angle", std::move(params));
                    }
                }
                break;
            }
            // Euler angles or a quaternion: the row's segmented control, then the numbers
            {
                const ui::Segment segments[2] = {{"inspector/rotation_display/euler", "Euler", ui::Icon::NONE, "Rotations as Euler angles about X, Y and Z"}, {"inspector/rotation_display/quaternion", "Quaternion", ui::Icon::NONE, "Rotations as quaternions"}};
                uint32_t chosen = context.GetUi().Rotation == RotationDisplay::EULER ? 0u : 1u;
                const float control = ui::getSegmentedWidth(segments);
                if(ui::segmentedControl(context, "inspector/rotation_display", segments, chosen, true))
                {
                    Json params = Json::object();
                    params["rotation_display"] = chosen == 0 ? "euler" : "quaternion";
                    context.Run("ui.set_options", std::move(params));
                }
                // the numbers beside it where they have room (a field of 56 pixels each), else on the line below
                const float rest = width - control - ImGui::GetStyle().ItemSpacing.x;
                const float fields = context.GetUi().Rotation == RotationDisplay::EULER ? 3.0f : 4.0f;
                if(rest >= fields * 56.0f * getThemeScale())
                {
                    ImGui::SameLine();
                    width = rest;
                }
            }
            if(context.GetUi().Rotation == RotationDisplay::EULER)
            {
                // Angles about X, Y and Z, applied in that order about the fixed axes.
                const Vec3 eulerAngles = glm::eulerAngles(glm::normalize(rotation));
                const double factor = settings.AngleDisplay == AngleUnit::DEGREES ? 180.0 / Pi : 1.0;
                const float each = (width - ImGui::GetStyle().ItemSpacing.x * 2.0f) / 3.0f;
                for(uint32_t i = 0; i < 3; ++i)
                {
                    if(i != 0)
                    {
                        ImGui::SameLine();
                    }
                    ImGui::PushID(static_cast<int32_t>(i));
                    const double angle = eulerAngles[static_cast<int32_t>(i)] == 0.0 ? 0.0 : eulerAngles[static_cast<int32_t>(i)];
                    const std::string shown = mixed ? std::string() : shownNumber(angle, factor);
                    if(axisField(context, item + "/" + AxisNames[i], "##euler", shown, committed, each, enabled, AxisNames[i], mixed ? std::string() : displayNumber(angle * factor)))
                    {
                        double number = 0.0;
                        std::string error;
                        if(!parseNumber(committed, settings, number, error))
                        {
                            fail(error);
                        }
                        else
                        {
                            succeed();
                            Vec3 changed = eulerAngles;
                            changed[static_cast<int32_t>(i)] = number / factor;
                            SetField(context, target, field, quatJson(Quat(changed)), {});
                        }
                    }
                    ImGui::PopID();
                }
                break;
            }
            const float each = (width - ImGui::GetStyle().ItemSpacing.x * 3.0f) / 4.0f;
            const double parts[4] = {rotation.w, rotation.x, rotation.y, rotation.z};
            const char* names[4] = {"w", "x", "y", "z"};
            for(uint32_t i = 0; i < 4; ++i)
            {
                if(i != 0)
                {
                    ImGui::SameLine();
                }
                ImGui::PushID(static_cast<int32_t>(i));
                if(axisField(context, item + "/" + names[i], "##quat", mixed ? std::string() : numberText(parts[i]), committed, each, enabled, names[i], mixed ? std::string() : displayNumber(parts[i])))
                {
                    double number = 0.0;
                    std::string error;
                    double changed[4] = {parts[0], parts[1], parts[2], parts[3]};
                    if(!parseNumber(committed, settings, number, error))
                    {
                        fail(error);
                    }
                    else
                    {
                        changed[i] = number;
                        if(changed[0] == 0.0 && changed[1] == 0.0 && changed[2] == 0.0 && changed[3] == 0.0)
                        {
                            fail("a quaternion must not be zero");
                        }
                        else
                        {
                            succeed();
                            SetField(context, target, field, Json::array({changed[0], changed[1], changed[2], changed[3]}), {});
                        }
                    }
                }
                ImGui::PopID();
            }
            break;
        }
        case FieldType::STRING:
        {
            const std::string shown = mixed ? std::string() : std::get<std::string>(value);
            if(std::strcmp(target.Component->Name, "Block") == 0 && std::strcmp(field.Name, "script_code") == 0)
            {
                const uint64_t capacity = std::max<uint64_t>(field.MaxLength, 16384u) + 1u;
                const bool editing = mCodeEditItem == item;
                char* buffer = nullptr;
                if(editing)
                {
                    if(mCodeEditBuffer.size() < capacity)
                    {
                        mCodeEditBuffer.resize(capacity, '\0');
                    }
                    buffer = mCodeEditBuffer.data();
                }
                else
                {
                    mCodeScratchBuffer.resize(capacity, '\0');
                    const uint64_t copyLen = std::min<uint64_t>(shown.size(), capacity - 1u);
                    if(copyLen > 0)
                    {
                        std::memcpy(mCodeScratchBuffer.data(), shown.data(), copyLen);
                    }
                    mCodeScratchBuffer[copyLen] = '\0';
                    buffer = mCodeScratchBuffer.data();
                }
                const float editorWidth = std::max(width, 40.0f);
                ImFont* mono = getMonospaceFont();
                if(mono != nullptr)
                {
                    ImGui::PushFont(mono, 0.0f);
                }
                const float editorHeight = ImGui::GetTextLineHeight() * 8.0f + ImGui::GetStyle().FramePadding.y * 2.0f;
                ImGui::BeginDisabled(!enabled);
                ImGui::InputTextMultiline("##code", buffer, capacity, ImVec2(editorWidth, editorHeight), ImGuiInputTextFlags_AllowTabInput);
                ImGui::EndDisabled();
                if(mono != nullptr)
                {
                    ImGui::PopFont();
                }
                const bool activated = ImGui::IsItemActivated();
                const bool deactivated = ImGui::IsItemDeactivated();
                context.Item(item, editing ? std::string_view(mCodeEditBuffer.data()) : std::string_view(shown), enabled);
                if(enabled)
                {
                    if(activated && !editing)
                    {
                        mCodeEditItem = item;
                        mCodeEditStart = shown;
                        mCodeEditBuffer.assign(capacity, '\0');
                        const uint64_t copyLen = std::min<uint64_t>(std::strlen(buffer), capacity - 1u);
                        if(copyLen > 0)
                        {
                            std::memcpy(mCodeEditBuffer.data(), buffer, copyLen);
                        }
                        mCodeEditBuffer[copyLen] = '\0';
                    }
                    else if(editing && deactivated)
                    {
                        const std::string edited(mCodeEditBuffer.data());
                        mCodeEditItem.clear();
                        if(edited != mCodeEditStart && edited != shown)
                        {
                            SetField(context, target, field, edited, {});
                        }
                    }
                }
                const char* hint = "step(t, dt, u, state) -> y  |  init(state)";
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
                ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + editorWidth);
                ImGui::TextUnformatted(hint);
                ImGui::PopTextWrapPos();
                ImGui::PopStyleColor();
                context.Item(item + "/hint", hint, false);
                break;
            }
            const bool isPassword = std::strcmp(target.Component->Name, "Block") == 0 && std::strcmp(field.Name, "password") == 0;
            if(context.TextField(item, "##value", shown, committed, width, enabled, {}, isPassword ? ImGuiInputTextFlags_Password : ImGuiInputTextFlags_None))
            {
                SetField(context, target, field, committed, {});
            }
            break;
        }
        case FieldType::ENUM:
        {
            const int64_t index = std::get<int64_t>(value);
            const bool known = index >= 0 && static_cast<uint64_t>(index) < field.EnumValues.size();
            // the value's name is the item's text (files and commands use it); the label is what is drawn
            const std::string name = mixed ? std::string("(mixed)") : (known ? field.EnumValues[static_cast<uint64_t>(index)].Name : "?");
            const std::string preview = mixed ? std::string("(mixed)") : (known ? getEnumValueLabel(field.EnumValues[static_cast<uint64_t>(index)]) : std::string("?"));
            // The unit preset: one dropdown that applies a preset (settings.apply_unit_preset: the unit names and
            // gravity's magnitude with it); its entries answer to the preset buttons' names too. "custom" says the
            // unit names were typed: shown, not chosen.
            const bool preset = target.Component->Singleton && std::string_view(field.Name) == "units";
            ImGui::SetNextItemWidth(width);
            const bool open = beginCombo("##value", preview.c_str(), ImGuiComboFlags_None, enabled);
            context.Item(item, name, enabled);
            if(preset && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("Sets the unit names and the gravity; values in the model are not converted.");
            }
            if(open)
            {
                for(uint64_t i = 0; i < field.EnumValues.size(); ++i)
                {
                    const EnumValueInfo& option = field.EnumValues[i];
                    const bool custom = preset && std::string_view(option.Name) == "custom";
                    if(custom && static_cast<int64_t>(i) != index)
                    {
                        continue;
                    }
                    //a value the model kind does not have is listed, greyed
                    const bool usable = (option.Modes & mode) != 0 && !custom;
                    const std::string optionLabel = getEnumValueLabel(option);
                    const bool chosen = ImGui::Selectable(optionLabel.c_str(), static_cast<int64_t>(i) == index && !mixed, usable ? ImGuiSelectableFlags_None : ImGuiSelectableFlags_Disabled);
                    context.Item(item + "/option/" + option.Name, option.Name, usable);
                    if(preset && !custom)
                    {
                        context.Item(std::string("system/preset/") + option.Name, option.Name, usable);
                    }
                    if(chosen && usable)
                    {
                        if(preset)
                        {
                            Json params = Json::object();
                            params["preset"] = option.Name;
                            context.Run("settings.apply_unit_preset", std::move(params));
                        }
                        else
                        {
                            SetField(context, target, field, std::string(option.Name), {});
                        }
                    }
                }
                ImGui::EndCombo();
            }
            break;
        }
        case FieldType::UUID:
        {
            //36 characters, cut with an ellipsis where the column is narrower (the item and the copy have them all)
            const std::string text = std::get<Uuid>(value).ToString();
            const float button = ui::getButtonSide(ui::ButtonSize::PANEL);
            const ImVec2 at = ImGui::GetCursorScreenPos();
            const float textWidth = std::max(width - button - ImGui::GetStyle().ItemSpacing.x, 20.0f);
            ImGui::Dummy(ImVec2(textWidth, ImGui::GetFrameHeight()));
            context.Item(item, text, false);
            ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
            ImGui::RenderTextEllipsis(ImGui::GetWindowDrawList(), ImVec2(at.x, at.y + ImGui::GetStyle().FramePadding.y), ImVec2(at.x + textWidth, at.y + ImGui::GetFrameHeight()), at.x + textWidth, text.c_str(), text.c_str() + text.size(), nullptr);
            ImGui::PopStyleColor();
            ImGui::SameLine();
            if(ui::iconButton(context, prefix + "copy", ui::Icon::DUPLICATE, "Copy", "Copy the identifier", {}, true, false, ui::ButtonSize::PANEL))
            {
                ImGui::SetClipboardText(text.c_str());
            }
            break;
        }
        case FieldType::ENTITY:
        {
            const Uuid reference = std::get<Uuid>(value);
            const Entity referenced = reference.IsNil() ? NullEntity : scene.FindEntity(reference);
            const std::string preview = mixed ? "(mixed)" : (reference.IsNil() ? "(none)" : (referenced != NullEntity ? entityLabel(scene, referenced) : "(missing " + reference.ToString().substr(0, 8) + ")"));
            if(field.ReadOnly)
            {
                ImGui::TextDisabled("%s", preview.c_str());
                context.Item(item, preview, false);
                break;
            }
            ImGui::SetNextItemWidth(width);
            const bool open = beginCombo("##value", preview.c_str(), ImGuiComboFlags_None, enabled);
            context.Item(item, preview, enabled);
            if(open)
            {
                if(!field.Required)
                {
                    const bool chosen = ImGui::Selectable("(none)", reference.IsNil());
                    context.Item(item + "/option/(none)", "(none)");
                    if(chosen)
                    {
                        SetField(context, target, field, nullptr, {});
                    }
                }
                // Only what the reference may point to: entities with the component it asks for.
                const ComponentInfo* required = field.RequiredComponent != nullptr ? findComponent(field.RequiredComponent) : nullptr;
                for(Entity candidate : scene.GetEntitiesInOrder())
                {
                    if(required != nullptr && !scene.HasComponent(candidate, *required))
                    {
                        continue;
                    }
                    const std::string candidateLabel = entityLabel(scene, candidate);
                    const bool chosen = ImGui::Selectable(candidateLabel.c_str(), scene.GetId(candidate) == reference && !mixed);
                    context.Item(item + "/option/" + candidateLabel, candidateLabel);
                    if(chosen)
                    {
                        SetField(context, target, field, scene.GetId(candidate).ToString(), {});
                    }
                }
                ImGui::EndCombo();
            }
            break;
        }
        case FieldType::ENTITIES:
        {
            // One row per element - a choice that replaces it and a button that removes it -, then a choice that
            // appends one, while there is room. Each change is the node editor's command on the list's pin
            // (node.link appends or replaces, node.unlink removes), so what goes with the list - a sum's signs - stays
            // aligned with it in the same step of undo. With several entities selected the list is shown, not edited.
            if(mixed)
            {
                ImGui::TextDisabled("(mixed)");
                context.Item(item, "(mixed)", false);
                break;
            }
            const bool editable = enabled && target.Entities.size() == 1;
            const std::string pin = std::string(target.Component->Name) + "." + field.Name;
            const auto link = [&](const std::string& pinName, const Uuid* element)
            {
                Json params = Json::object();
                params["entity"] = target.Entities.front().ToString();
                params["pin"] = pinName;
                if(element != nullptr)
                {
                    params["target"] = element->ToString();
                    context.Run("node.link", std::move(params));
                }
                else
                {
                    context.Run("node.unlink", std::move(params));
                }
            };
            const EntityList& list = std::get<EntityList>(value);
            const ComponentInfo* required = field.RequiredComponent != nullptr ? findComponent(field.RequiredComponent) : nullptr;
            // the entities the list may hold, with their labels; a choice of one calls `pick`
            const auto choices = [&](const std::string& choiceItem, const Uuid& current, const auto& pick)
            {
                for(Entity candidate : scene.GetEntitiesInOrder())
                {
                    if(required != nullptr && !scene.HasComponent(candidate, *required))
                    {
                        continue;
                    }
                    const std::string candidateLabel = entityLabel(scene, candidate);
                    const bool chosen = ImGui::Selectable(candidateLabel.c_str(), scene.GetId(candidate) == current);
                    context.Item(choiceItem + "/option/" + candidateLabel, candidateLabel);
                    if(chosen)
                    {
                        pick(scene.GetId(candidate));
                    }
                }
            };
            const float button = ImGui::GetFrameHeight();
            // a block's inputs: the width of each input's signal, and the element an input takes of a vector (design
            // docs/architecture.md, "Properties: pages, rows, labels"; the widths are the session's, inferred once per change of the document)
            const bool blockInputs = std::string_view(target.Component->Name) == "Block" && std::string_view(field.Name) == "inputs" && target.Entities.size() == 1;
            const BlockWidths* widths = blockInputs ? &context.GetSession().GetBlockWidths() : nullptr;
            const BlockComponent* block = blockInputs ? scene.TryGet<BlockComponent>(scene.FindEntity(target.Entities.front())) : nullptr;
            const float elementWidth = 7.0f * ImGui::GetFontSize();
            for(uint32_t k = 0; k < list.size(); ++k)
            {
                ImGui::PushID(static_cast<int32_t>(k));
                const std::string rowItem = item + "/" + std::to_string(k);
                const Entity referenced = scene.FindEntity(list[k]);
                std::string preview = std::to_string(k + 1) + ": " + (referenced != NullEntity ? entityLabel(scene, referenced) : "(missing " + list[k].ToString().substr(0, 8) + ")");
                const uint32_t inputWidth = widths != nullptr ? widths->WidthOf(list[k]) : 1;
                const bool vector = widths != nullptr && block != nullptr && isKnownWidth(inputWidth) && inputWidth > 1;
                if(widths != nullptr && referenced != NullEntity && scene.TryGet<BlockComponent>(referenced) != nullptr && hasBlockOutput(scene.TryGet<BlockComponent>(referenced)->Kind))
                {
                    preview += isKnownWidth(inputWidth) ? (inputWidth > 1 ? " (" + std::to_string(inputWidth) + " values)" : "") : " (? values)";
                }
                // the element choice beside the row, or below it where the row would be left too narrow to read
                const bool beside = width - button - elementWidth - 2.0f * ImGui::GetStyle().ItemSpacing.x >= 1.2f * elementWidth;
                const float rowLeft = ImGui::GetCursorPosX();
                ImGui::SetNextItemWidth(width - button - ImGui::GetStyle().ItemSpacing.x - (vector && beside ? elementWidth + ImGui::GetStyle().ItemSpacing.x : 0.0f));
                const bool open = beginCombo("##element", preview.c_str(), ImGuiComboFlags_None, editable);
                context.Item(rowItem, preview, editable);
                if(open)
                {
                    choices(rowItem, list[k], [&](const Uuid& id)
                            {
                                link(pin + "." + std::to_string(k), &id);
                            });
                    ImGui::EndCombo();
                }
                // the remove button on the input's row; the element choice beside it, or - where the row would be left too
                // narrow to read - on a line of its own below the row, as wide as the value column (the remove button
                // stays on the row it removes)
                const auto removeButton = [&]()
                {
                    ImGui::SameLine();
                    if(ui::iconButton(context, rowItem + "/remove", ui::Icon::CLOSE, "Remove", {}, {}, editable, false, ui::ButtonSize::PANEL))
                    {
                        link(pin + "." + std::to_string(k), nullptr);
                    }
                };
                if(!vector || !beside)
                {
                    removeButton();
                }
                if(vector)
                {
                    // the element the input takes: all of them, or one; a choice links the same block again with take
                    const uint32_t taken = getInputElement(*block, k);
                    const std::vector<std::string>& labels = widths->Labels[widths->IndexOf(list[k])];
                    const auto optionText = [&labels](uint32_t e)
                    {
                        const std::string elementLabel = e <= labels.size() ? labels[e - 1] : std::string();
                        return std::to_string(e) + (elementLabel.empty() ? "" : ": " + elementLabel);
                    };
                    const std::string shownElement = taken == 0 ? "all " + std::to_string(inputWidth) + " values" : optionText(taken);
                    if(beside)
                    {
                        ImGui::SameLine();
                    }
                    else
                    {
                        ImGui::SetCursorPosX(rowLeft);
                    }
                    ImGui::SetNextItemWidth(beside ? elementWidth : width - button - ImGui::GetStyle().ItemSpacing.x);
                    const bool elementOpen = beginCombo("##take", shownElement.c_str(), ImGuiComboFlags_None, editable);
                    context.Item(rowItem + "/element", shownElement, editable);
                    if(elementOpen)
                    {
                        for(uint32_t e = 0; e <= inputWidth; ++e)
                        {
                            const std::string text = e == 0 ? "all " + std::to_string(inputWidth) + " values" : optionText(e);
                            const bool chosen = ImGui::Selectable(text.c_str(), e == taken);
                            context.Item(rowItem + "/element/option/" + (e == 0 ? std::string("all") : std::to_string(e)), text);
                            if(chosen && e != taken)
                            {
                                Json params = Json::object();
                                params["entity"] = target.Entities.front().ToString();
                                params["pin"] = pin + "." + std::to_string(k);
                                params["target"] = list[k].ToString();
                                params["take"] = e;
                                context.Run("node.link", std::move(params));
                            }
                        }
                        ImGui::EndCombo();
                    }
                    if(beside)
                    {
                        removeButton();
                    }
                }
                // what the validation says about this input (docs/architecture.md, "Signal blocks: vector signals": E1, E2, E4 at "inputs/<k>")
                if(blockInputs)
                {
                    for(const SceneIssue& issue : mIssues)
                    {
                        if(issue.Component == "Block" && issue.Field == "inputs/" + std::to_string(k) && issue.Entity == target.Entities.front())
                        {
                            ImGui::PushStyleColor(ImGuiCol_Text, issue.Severity == IssueSeverity::ERROR ? getThemeColors().StatusError : getThemeColors().StatusWarning);
                            ImGui::TextWrapped("%s", issue.Message.c_str());
                            ImGui::PopStyleColor();
                            context.Item(rowItem + "/issue", issue.Message);
                            break;
                        }
                    }
                }
                ImGui::PopID();
            }
            if(list.size() < field.MaxLength)
            {
                ImGui::SetNextItemWidth(width);
                const bool open = beginCombo("##add", "(add)", ImGuiComboFlags_None, editable);
                context.Item(item + "/add", "(add)", editable);
                if(open)
                {
                    choices(item + "/add", Uuid(), [&](const Uuid& id)
                            {
                                link(pin, &id);
                            });
                    ImGui::EndCombo();
                }
            }
            break;
        }
        case FieldType::ASSET:
        {
            const std::string shown = mixed ? std::string() : std::get<std::string>(value);
            const float button = ImGui::GetFrameHeight();
            if(context.TextField(item, "##value", shown, committed, width - button - ImGui::GetStyle().ItemSpacing.x, enabled))
            {
                SetField(context, target, field, committed, {});
            }
            // An asset dragged from the browser onto the field.
            if(enabled && ImGui::BeginDragDropTarget())
            {
                if(const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(AssetDragType))
                {
                    SetField(context, target, field, std::string(static_cast<const char*>(payload->Data), static_cast<uint64_t>(payload->DataSize)), {});
                }
                ImGui::EndDragDropTarget();
            }
            ImGui::SameLine();
            const bool open = beginCombo("##pick", "", ImGuiComboFlags_NoPreview | ImGuiComboFlags_PopupAlignLeft, enabled);
            context.Item(item + "/pick", "", enabled);
            if(open)
            {
                // The assets the document uses already, and for a mesh the generated shapes.
                std::vector<std::string> choices;
                if(std::strcmp(target.Component->Name, "Mesh") == 0)
                {
                    for(const char* shape : {"sphere", "box", "cylinder", "capsule", "plane", "arrow", "axis_triad", "spring_coil"})
                    {
                        choices.push_back(std::string("primitive:") + shape);
                    }
                }
                for(const AssetInfo& asset : context.GetSession().GetAssets().List())
                {
                    if(std::find(choices.begin(), choices.end(), asset.Reference) == choices.end())
                    {
                        choices.push_back(asset.Reference);
                    }
                }
                const bool none = ImGui::Selectable("(none)", shown.empty());
                context.Item(item + "/option/(none)", "(none)");
                if(none)
                {
                    SetField(context, target, field, std::string(), {});
                }
                for(const std::string& choice : choices)
                {
                    const bool chosen = ImGui::Selectable(choice.c_str(), choice == shown);
                    context.Item(item + "/option/" + choice, choice);
                    if(chosen)
                    {
                        SetField(context, target, field, choice, {});
                    }
                }
                ImGui::EndCombo();
            }
            break;
        }
        case FieldType::EXPRESSION:
        {
            const std::string shown = mixed ? std::string() : std::get<std::string>(value);
            const bool changed = context.TextField(item, "##value", shown, committed, width, enabled);
            // What is typed is read as it is typed: the error, or the value and both derivatives at t = 0.
            const char* live = context.GetLiveText(item);
            const std::string text = live != nullptr ? std::string(live) : (changed ? committed : shown);
            ExpressionError parseError;
            const std::vector<ExpressionParameter> parameters = getExpressionParameters(settings);
            const std::optional<Expression> expression = Expression::Parse(text, parameters, parseError);
            const std::string error = parseError.Message + (expression.has_value() ? "" : " (at character " + std::to_string(parseError.Position + 1) + ")");
            if(changed && expression.has_value())
            {
                SetField(context, target, field, committed, {});
            }
            if(!expression.has_value())
            {
                //an expression that does not parse never reaches the document
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().StatusError);
                ImGui::TextWrapped("%s", error.c_str());
                ImGui::PopStyleColor();
                context.Item(item + "/error", error);
            }
            else if(!mixed)
            {
                const ExpressionValue at0 = expression->Evaluate(0.0);
                const std::string values = "f(0) = " + numberText(at0.Value) + "   f'(0) = " + numberText(at0.First) + "   f''(0) = " + numberText(at0.Second);
                ImGui::TextDisabled("%s", values.c_str());
                context.Item(item + "/value", values);
            }
            break;
        }
        case FieldType::PROPERTIES:
        {
            const PropertyList& list = std::get<PropertyList>(value);
            const auto listJson = [](const PropertyList& properties)
            {
                Json json = Json::object();
                for(const Property& property : properties)
                {
                    if(const bool* flag = std::get_if<bool>(&property.Value))
                    {
                        json[property.Name] = *flag;
                    }
                    else if(const double* number = std::get_if<double>(&property.Value))
                    {
                        json[property.Name] = *number;
                    }
                    else
                    {
                        json[property.Name] = std::get<std::string>(property.Value);
                    }
                }
                return json;
            };
            // What a typed value is: true or false, a number (or an expression of numbers), else text.
            const auto readValue = [&settings](const std::string& text) -> std::variant<bool, double, std::string>
            {
                if(text == "true" || text == "false")
                {
                    return text == "true";
                }
                double number = 0.0;
                std::string ignored;
                if(parseNumber(text, settings, number, ignored))
                {
                    return number;
                }
                return text;
            };
            const float half = (width - ImGui::GetFrameHeight() - 2.0f * ImGui::GetStyle().ItemSpacing.x) * 0.5f;
            // The fields of a Script component follow what its script declares (the session's script cache): a
            // row per declared property with its kind and default, then the entries the script does not declare.
            const ScriptInfo* script = nullptr;
            if(!mixed && std::strcmp(target.Component->Name, "Script") == 0 && std::strcmp(field.Name, "fields") == 0)
            {
                const std::string& asset = static_cast<const ScriptComponent*>(target.Instance)->Asset;
                const bool sameScript = std::all_of(target.Instances.begin(), target.Instances.end(), [&asset](const void* instance)
                                                    {
                                                        return static_cast<const ScriptComponent*>(instance)->Asset == asset;
                                                    });
                if(!asset.empty() && sameScript)
                {
                    script = &context.GetScriptInfo(asset);
                }
            }
            const auto isDeclared = [script](const std::string& name)
            {
                return script != nullptr && script->Described && std::any_of(script->Description.Properties.begin(), script->Description.Properties.end(), [&name](const ScriptProperty& property)
                                                                             {
                                                                                 return property.Name == name;
                                                                             });
            };
            if(script != nullptr && !script->Loaded)
            {
                //the script does not load: its error line, above the properties of the last version that did
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().StatusError);
                ImGui::TextWrapped("%s", script->ErrorLine.c_str());
                ImGui::PopStyleColor();
                context.Item(prefix + "script_error", script->ErrorLine);
            }
            if(script != nullptr && script->Described)
            {
                ImGui::PushID("declared");
                for(const ScriptProperty& property : script->Description.Properties)
                {
                    ImGui::PushID(property.Name.c_str());
                    const std::string rowItem = propertyRowItem(item, property.Name);
                    const auto stored = std::find_if(list.begin(), list.end(), [&property](const Property& entry)
                                                     {
                                                         return entry.Name == property.Name;
                                                     });
                    // What the script gets: the entry of the fields, or the declared default.
                    std::variant<bool, double, std::string> current;
                    if(stored != list.end())
                    {
                        current = stored->Value;
                    }
                    else if(property.Kind == ScriptPropertyKind::BOOLEAN)
                    {
                        bool defaultFlag = false;
                        jsonToBool(property.Default, defaultFlag);
                        current = defaultFlag;
                    }
                    else if(property.Kind == ScriptPropertyKind::NUMBER)
                    {
                        double defaultNumber = 0.0;
                        jsonToDouble(property.Default, defaultNumber);
                        current = defaultNumber;
                    }
                    else
                    {
                        std::string defaultString;
                        jsonToString(property.Default, defaultString);
                        current = defaultString;
                    }
                    const auto write = [&](std::variant<bool, double, std::string> changedValue)
                    {
                        PropertyList changed = list;
                        const auto entry = std::find_if(changed.begin(), changed.end(), [&property](const Property& candidate)
                                                        {
                                                            return candidate.Name == property.Name;
                                                        });
                        if(entry != changed.end())
                        {
                            entry->Value = std::move(changedValue);
                        }
                        else
                        {
                            changed.push_back({property.Name, std::move(changedValue)});
                        }
                        SetField(context, target, field, listJson(changed), {});
                    };
                    std::string defaultText;
                    formatJson(property.Default, JsonStyle::COMPACT, defaultText);
                    const std::string kind = std::string(getScriptPropertyKindName(property.Kind)) + ", default " + defaultText;
                    //the name is the script's: shown, not edited
                    std::string ignored;
                    context.TextField(rowItem + "/name", "##name", property.Name, ignored, half, false);
                    context.Item(rowItem + "/kind", kind, false);
                    if(ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
                    {
                        ImGui::SetTooltip("%s\nDeclared by the script: %s.", property.Name.c_str(), kind.c_str());
                    }
                    ImGui::SameLine();
                    if(const bool* flag = std::get_if<bool>(&current); flag != nullptr && property.Kind == ScriptPropertyKind::BOOLEAN)
                    {
                        bool checked = *flag;
                        if(context.Checkbox(rowItem, "##value", checked, enabled))
                        {
                            write(checked);
                        }
                        //the reset button stays where the other rows have it
                        ImGui::SameLine(0.0f, 0.0f);
                        ImGui::Dummy(ImVec2(std::max(0.0f, half - ImGui::GetFrameHeight()), 0.0f));
                    }
                    else
                    {
                        const std::string shownValue = std::holds_alternative<bool>(current) ? (std::get<bool>(current) ? "true" : "false") : (std::holds_alternative<double>(current) ? numberText(std::get<double>(current)) : std::get<std::string>(current));
                        const std::string displayValue = std::holds_alternative<double>(current) ? displayNumber(std::get<double>(current)) : std::string();
                        if(context.TextField(rowItem, "##value", shownValue, committed, half, enabled, displayValue))
                        {
                            // read as the declared kind: a text that is none never reaches the document
                            double number = 0.0;
                            std::string error;
                            if(property.Kind == ScriptPropertyKind::STRING)
                            {
                                succeed();
                                write(committed);
                            }
                            else if(property.Kind == ScriptPropertyKind::BOOLEAN)
                            {
                                if(committed == "true" || committed == "false")
                                {
                                    succeed();
                                    write(committed == "true");
                                }
                                else
                                {
                                    fail("'" + property.Name + "' is a boolean: true or false");
                                }
                            }
                            else if(parseNumber(committed, settings, number, error))
                            {
                                succeed();
                                write(number);
                            }
                            else
                            {
                                fail("'" + property.Name + "' is a number: " + error);
                            }
                        }
                    }
                    ImGui::SameLine();
                    // Back to the script's default: the entry leaves the fields.
                    if(ui::iconButton(context, rowItem + "/remove", ui::Icon::CLOSE, "Remove", {}, {}, enabled && stored != list.end(), false, ui::ButtonSize::PANEL))
                    {
                        PropertyList changed = list;
                        changed.erase(changed.begin() + (stored - list.begin()));
                        SetField(context, target, field, listJson(changed), {});
                    }
                    ImGui::PopID();
                }
                ImGui::PopID();
            }
            for(uint64_t i = 0; i < list.size() && !mixed; ++i)
            {
                if(isDeclared(list[i].Name))
                {
                    continue;
                }
                ImGui::PushID(static_cast<int32_t>(i));
                const std::string rowItem = propertyRowItem(item, list[i].Name);
                std::string shownValue;
                std::string displayValue;
                if(const bool* flag = std::get_if<bool>(&list[i].Value))
                {
                    shownValue = *flag ? "true" : "false";
                }
                else if(const double* number = std::get_if<double>(&list[i].Value))
                {
                    shownValue = numberText(*number);
                    displayValue = displayNumber(*number);
                }
                else
                {
                    shownValue = std::get<std::string>(list[i].Value);
                }
                if(context.TextField(rowItem + "/name", "##name", list[i].Name, committed, half, enabled) && !committed.empty())
                {
                    if(target.Component->Singleton && std::strcmp(field.Name, "parameters") == 0)
                    {
                        //a parameter's new name goes into what uses it: bindings, blocks, expressions (one step)
                        Json params = Json::object();
                        params["from"] = list[i].Name;
                        params["to"] = committed;
                        context.Run("settings.rename_parameter", std::move(params));
                    }
                    else
                    {
                        PropertyList changed = list;
                        changed[i].Name = committed;
                        SetField(context, target, field, listJson(changed), {});
                    }
                }
                ImGui::SameLine();
                if(context.TextField(rowItem, "##value", shownValue, committed, half, enabled, displayValue))
                {
                    PropertyList changed = list;
                    changed[i].Value = readValue(committed);
                    SetField(context, target, field, listJson(changed), {});
                }
                ImGui::SameLine();
                if(ui::iconButton(context, rowItem + "/remove", ui::Icon::CLOSE, "Remove", {}, {}, enabled, false, ui::ButtonSize::PANEL))
                {
                    PropertyList changed = list;
                    changed.erase(changed.begin() + static_cast<int64_t>(i));
                    SetField(context, target, field, listJson(changed), {});
                }
                ImGui::PopID();
            }
            if(mixed)
            {
                ImGui::TextDisabled("(mixed)");
            }
            else
            {
                // The row that adds an entry: a name, a value, and the button.
                std::string typed;
                if(context.TextField(item + "/new/name", "##newname", mNewPropertyName, typed, half, enabled))
                {
                    mNewPropertyName = typed;
                }
                if(const char* live = context.GetLiveText(item + "/new/name"))
                {
                    mNewPropertyName = live;
                }
                ImGui::SameLine();
                if(context.TextField(item + "/new/value", "##newvalue", mNewPropertyValue, typed, half, enabled))
                {
                    mNewPropertyValue = typed;
                }
                if(const char* live = context.GetLiveText(item + "/new/value"))
                {
                    mNewPropertyValue = live;
                }
                ImGui::SameLine();
                const bool exists = std::any_of(list.begin(), list.end(), [this](const Property& property)
                                                {
                                                    return property.Name == mNewPropertyName;
                                                });
                if(ui::iconButton(context, item + "/new/add", ui::Icon::ADD, "Add", {}, {}, enabled && !mNewPropertyName.empty() && !exists, false, ui::ButtonSize::PANEL))
                {
                    PropertyList changed = list;
                    changed.push_back({mNewPropertyName, readValue(mNewPropertyValue)});
                    SetField(context, target, field, listJson(changed), {});
                    mNewPropertyName.clear();
                    mNewPropertyValue.clear();
                }
            }
            break;
        }
        }

        // the unit inside the field and the reset button
        if(ui::endPropertyRow(context, item, row))
        {
            ResetField(context, target, field);
        }

        // What could not be read, and what the validation says about this field: under the value.
        if(mErrorItem == item)
        {
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().StatusError);
            ImGui::TextWrapped("%s", mErrorText.c_str());
            ImGui::PopStyleColor();
            context.Item(item + "/error", mErrorText);
        }
        uint32_t issueIndex = 0;
        for(const SceneIssue& issue : mIssues)
        {
            const bool here = issue.Component == target.Component->Name && issue.Field == field.Name && (target.Component->Singleton ? issue.Entity.IsNil() : std::find(target.Entities.begin(), target.Entities.end(), issue.Entity) != target.Entities.end());
            if(here)
            {
                ImGui::PushStyleColor(ImGuiCol_Text, issue.Severity == IssueSeverity::ERROR ? getThemeColors().StatusError : getThemeColors().StatusWarning);
                ImGui::TextWrapped("%s", issue.Message.c_str());
                ImGui::PopStyleColor();
                context.Item(item + (issueIndex == 0 ? "/issue" : "/issue#" + std::to_string(issueIndex + 1)), issue.Message);
                ++issueIndex;
            }
        }
        ImGui::Unindent(valueIndent);
        ImGui::PopID();
    }

    void InspectorPanel::ResetField(UiContext& context, const Target& target, const FieldInfo& field)
    {
        Json params = Json::object();
        if(target.Component->Singleton)
        {
            params["field"] = field.Name;
            params["value"] = fieldValueToJson(field, field.Default);
            context.Run("settings.set", std::move(params));
            return;
        }
        params["component"] = target.Component->Name;
        params["field"] = field.Name;
        if(target.Entities.size() == 1)
        {
            params["entity"] = target.Entities.front().ToString();
            context.Run("field.reset", std::move(params));
            return;
        }
        params["value"] = fieldValueToJson(field, field.Default);
        context.Run("selection.set_field", std::move(params));
    }

    bool InspectorPanel::IsShowingAll(const ComponentInfo& component) const
    {
        return std::find(mShowAll.begin(), mShowAll.end(), std::string(component.Name)) != mShowAll.end();
    }

    void InspectorPanel::DrawFields(UiContext& context, const Target& target, const std::string& prefix, bool readOnly)
    {
        const Scene& scene = context.GetScene();
        const ModeMask mode = scene.GetMode();
        const ComponentInfo& component = *target.Component;
        const bool showAll = IsShowingAll(component);
        // a field of another kind (an enumeration of another value disables it) is left out unless "Show all fields"
        const auto drawn = [&](const FieldInfo& field)
        {
            if(getFieldUse(component, field, target.Instance, mode) == FieldUse::HIDDEN)
            {
                return false;
            }
            return showAll || std::none_of(target.Instances.begin(), target.Instances.end(), [&](const void* instance)
                                           {
                                               return isFieldOfOtherKind(component, field, instance, mode);
                                           });
        };
        // the untitled first group, then the groups in their order; inside a group the table's order
        for(const FieldInfo& field : component.Fields)
        {
            if(field.Group == nullptr && drawn(field))
            {
                DrawField(context, target, field, prefix, readOnly);
            }
        }
        for(const char* group : component.Groups)
        {
            bool titled = false;
            for(const FieldInfo& field : component.Fields)
            {
                if(field.Group == nullptr || std::strcmp(field.Group, group) != 0 || !drawn(field))
                {
                    continue;
                }
                if(!titled)
                {
                    ui::propertyGroup(context, group);
                    titled = true;
                }
                DrawField(context, target, field, prefix, readOnly);
            }
        }
    }

    void InspectorPanel::RefreshIssues(UiContext& context)
    {
        const EditorSession& session = context.GetSession();
        const Scene& scene = session.GetScene();
        if(mIssueScene == &scene && mIssueSerial == session.GetChangeCount())
        {
            return;
        }
        mIssues = validateScene(scene);
        //what the collision world says about the colliders (a shape that cannot be built, a mesh that is missing)
        //shows at the same fields; an issue both name is shown once
        for(const SceneIssue& issue : context.GetColliderIssues())
        {
            const bool known = std::any_of(mIssues.begin(), mIssues.end(), [&issue](const SceneIssue& other)
                                           {
                                               return other.Entity == issue.Entity && other.Component == issue.Component && other.Field == issue.Field && other.Message == issue.Message;
                                           });
            if(!known && mIssues.size() < MaxSceneIssues)
            {
                mIssues.push_back(issue);
            }
        }
        mIssueScene = &scene;
        mIssueSerial = session.GetChangeCount();
    }

    namespace
    {
        // The icon of a component's section.
        ui::Icon componentIcon(std::string_view name)
        {
            const struct
            {
                const char* Name;
                ui::Icon Glyph;
            } icons[] = {{"Transform", ui::Icon::MOVE}, {"Mesh", ui::Icon::MESH}, {"Material", ui::Icon::MATERIAL}, {"Light", ui::Icon::LIGHT}, {"Camera", ui::Icon::CAMERA}, {"Environment", ui::Icon::ENVIRONMENT}, {"Body", ui::Icon::BODY}, {"Joint", ui::Icon::JOINT}, {"Driver", ui::Icon::DRIVER}, {"SpringDamper", ui::Icon::SPRING_DAMPER}, {"Force", ui::Icon::GRAVITY}, {"PointOfInterest", ui::Icon::SENSOR}, {"AttachmentPoint", ui::Icon::POINT}, {"Visual", ui::Icon::VISUAL}, {"Collider", ui::Icon::COLLIDER}, {"Script", ui::Icon::SCRIPT}, {"Bindings", ui::Icon::BOUND}, {"Block", ui::Icon::BLOCK}, {"NodeLayout", ui::Icon::PANEL_DIAGRAM}};
            for(const auto& icon : icons)
            {
                if(name == icon.Name)
                {
                    return icon.Glyph;
                }
            }
            return ui::Icon::FIELDS;
        }

        // A page's header: its icon, its title (the item "inspector/page") and a line under it.
        void pageHeader(UiContext& context, ui::Icon icon, ImU32 color, const std::string& title, const std::string& line)
        {
            const ThemeSizes scaled = getScaledThemeSizes(getThemeScale());
            const ImVec2 at = ImGui::GetCursorScreenPos();
            const float height = ImGui::GetFrameHeight();
            ui::drawIcon(ImGui::GetWindowDrawList(), icon, at, ImVec2(at.x + height, at.y + height), scaled.Icon, color);
            ImGui::SetCursorScreenPos(ImVec2(at.x + height + scaled.Space2, at.y));
            ImGui::AlignTextToFramePadding();
            ImFont* heading = ui::getHeadingFont();
            ImGui::PushFont(heading != nullptr ? heading : ImGui::GetFont(), scaled.FontHeading);
            ImGui::TextUnformatted(title.c_str());
            ImGui::PopFont();
            context.Item("inspector/page", title);
            if(!line.empty())
            {
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
                ImGui::TextWrapped("%s", line.c_str());
                ImGui::PopStyleColor();
                context.Item("inspector/kind", line);
            }
            ImGui::Spacing();
        }
    }

    void InspectorPanel::DrawIdentity(UiContext& context, Entity entity)
    {
        const Scene& scene = context.GetScene();
        // collapsed by default: the identifier, the parent and the place in the diagram are rarely what one edits
        if(ui::sectionHeader(context, "inspector/Id", ui::Icon::FIELDS, "Identity", false, false) == ui::SectionState::CLOSED)
        {
            return;
        }
        const Uuid id = scene.GetId(entity);
        Target identity;
        identity.Component = findComponent("Id");
        identity.Entities.push_back(id);
        identity.Instance = scene.GetComponent(entity, *identity.Component);
        identity.Instances.push_back(identity.Instance);
        DrawFields(context, identity, "inspector/Id/", true);
        // the parent: a link that selects it
        {
            const FieldInfo& parentField = *findField(*findComponent("Hierarchy"), "parent");
            ui::PropertyRowDesc row;
            row.Label = parentField.Label;
            row.Doc = parentField.Doc;
            row.Key = parentField.Name;
            ui::beginPropertyRow(context, "inspector/Hierarchy/parent", row);
            const Entity parent = scene.GetParent(entity);
            const std::string name = parent != NullEntity ? scene.GetName(parent) : std::string("none (a root)");
            ImGui::PushStyleColor(ImGuiCol_Text, parent != NullEntity ? getThemeColors().TextAccent : getThemeColors().TextSecondary);
            ImGui::BeginDisabled(parent == NullEntity);
            const bool clicked = ImGui::Selectable(name.c_str(), false, ImGuiSelectableFlags_None, ImVec2(std::max(ImGui::GetContentRegionAvail().x - ui::getButtonSide(ui::ButtonSize::PANEL), 40.0f), ImGui::GetFrameHeight()));
            ImGui::EndDisabled();
            ImGui::PopStyleColor();
            context.Item("inspector/Hierarchy/parent", name, parent != NullEntity);
            if(clicked && parent != NullEntity)
            {
                Json params = Json::object();
                params["entities"] = Json::array({scene.GetId(parent).ToString()});
                context.Run("selection.set", std::move(params));
            }
            ui::endPropertyRow(context, "inspector/Hierarchy/parent", row);
        }
        // the node's place in the diagram, read-only, and the way back to the automatic layout
        const ComponentInfo& layoutInfo = *findComponent("NodeLayout");
        if(const void* layout = scene.GetComponent(entity, layoutInfo))
        {
            ui::propertyGroup(context, layoutInfo.Label);
            const ImVec2 min = ImGui::GetItemRectMin();
            context.ItemRect("inspector/NodeLayout", min, ImVec2(min.x + ImGui::GetContentRegionAvail().x, ImGui::GetItemRectMax().y), true, true, layoutInfo.Label);
            Target target;
            target.Component = &layoutInfo;
            target.Entities.push_back(id);
            target.Instance = layout;
            target.Instances.push_back(layout);
            DrawFields(context, target, "inspector/NodeLayout/", true);
            if(ui::button(context, "inspector/NodeLayout/auto_layout", "Arrange automatically", ui::Icon::AUTO_LAYOUT, true, false, "Give the node back to the diagram's automatic layout"))
            {
                Json params = Json::object();
                params["entities"] = Json::array({id.ToString()});
                context.Run("node.auto_layout", std::move(params));
            }
        }
        ImGui::Spacing();
    }

    const NodeGraph& InspectorPanel::Graph(UiContext& context)
    {
        const EditorSession& session = context.GetSession();
        if(mGraphScene != &session.GetScene() || mGraphSerial != session.GetChangeCount())
        {
            //the ports and links only: no layout (the diagram lays the graph out itself)
            mGraph = buildNodePorts(session.GetScene());
            mGraphScene = &session.GetScene();
            mGraphSerial = session.GetChangeCount();
        }
        return mGraph;
    }

    namespace
    {
        // What a port of the diagram is linked to, by name (", "-separated); empty: nothing. A folded source standing
        // at a signal port counts (its consumers, or the source itself where it is a tap).
        std::string portLinks(const NodeGraph& graph, uint32_t node, const std::string& name)
        {
            const int32_t port = findPort(graph.Nodes[node], name);
            std::string text;
            if(port < 0)
            {
                return text;
            }
            for(const GraphLink& link : graph.Links)
            {
                if(link.FromNode == node && link.FromPort == port)
                {
                    text += (text.empty() ? "" : ", ") + graph.Nodes[link.ToNode].Name;
                }
                else if(link.ToNode == node && link.ToPort == port)
                {
                    text += (text.empty() ? "" : ", ") + graph.Nodes[link.FromNode].Name;
                }
            }
            for(const GraphNode& other : graph.Nodes)
            {
                if(text.empty() && other.Folded && other.FoldNode == static_cast<int32_t>(node) && other.FoldPort == port)
                {
                    text = other.Name;
                }
            }
            return text;
        }

        // A checkbox row of a port's list (Outputs, Signals): "[x] <label>" as its item's text, disabled and checked
        // while linked (the tooltip names what it is linked to); a click runs node.show_port.
        void portCheckbox(UiContext& context, const std::string& item, const std::string& label, const Uuid& entity, const std::string& port, bool shown, const std::string& linked)
        {
            bool value = shown || !linked.empty();
            const bool enabled = linked.empty();
            ImGui::BeginDisabled(!enabled);
            const bool clicked = ImGui::Checkbox(label.c_str(), &value);
            ImGui::EndDisabled();
            if(!linked.empty() && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
            {
                ImGui::SetTooltip("linked to: %s", linked.c_str());
            }
            context.Item(item, std::string(shown || !linked.empty() ? "[x] " : "[ ] ") + label, enabled);
            if(clicked && enabled)
            {
                Json params = Json::object();
                params["entity"] = entity.ToString();
                params["port"] = port;
                params["shown"] = value;
                context.Run("node.show_port", std::move(params));
            }
        }

        //"applied_force" -> "Applied force"
        std::string propertyWords(const std::string& name)
        {
            std::string text = name;
            std::replace(text.begin(), text.end(), '_', ' ');
            if(!text.empty() && text[0] >= 'a' && text[0] <= 'z')
            {
                text[0] = static_cast<char>(text[0] - 'a' + 'A');
            }
            return text;
        }
    }

    void InspectorPanel::DrawScopeOptions(UiContext& context, Entity entity)
    {
        const Scene& scene = context.GetScene();
        const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
        if(block == nullptr || block->Kind != BlockKind::SCOPE)
        {
            return;
        }
        const Uuid id = scene.GetId(entity);
        std::vector<ScopeDefinition> scopes;
        collectScopes(scene, scopes);
        uint32_t tab = 0;
        for(uint32_t k = 0; k < scopes.size() && k < MaxScopeTabs && tab == 0; ++k)
        {
            tab = scopes[k].Entity == id ? k + 1 : 0;
        }
        const bool enabled = tab > 0;
        bool isOpen = enabled && isScopeOpen(context.GetUi(), id);
        ui::PropertyRowDesc row;
        row.Label = "Scope window";
        row.Doc = enabled ? "Opens or closes this scope's live plot window (closed by default)." : "Only the first 8 scope blocks in scene order have a live plot window.";
        row.Enabled = enabled;
        const std::string item = "inspector/Block/scope_window";
        const float rowStart = ImGui::GetCursorPosX();
        ui::beginPropertyRow(context, item, row);
        const float valueIndent = ImGui::GetCursorPosX() - rowStart;
        ImGui::Indent(valueIndent);
        if(ui::toggle(context, item, "", isOpen, ui::Icon::NONE, enabled))
        {
            Json params = Json::object();
            params["tab"] = tab;
            if(isOpen)
            {
                context.Run("scope.focus", std::move(params));
            }
            else
            {
                params["open"] = false;
                context.Run("scope.set_open", std::move(params));
            }
        }
        if(!enabled && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled | ImGuiHoveredFlags_DelayShort))
        {
            ImGui::SetTooltip("Only the first 8 scope blocks in scene order have a live plot window.");
        }
        ui::endPropertyRow(context, item, row);
        ImGui::Unindent(valueIndent);
    }

    void InspectorPanel::DrawBlockOutputs(UiContext& context, Entity entity)
    {
        // A block's output and its elements (docs/architecture.md, "Properties: pages, rows, labels"): "y (n values)" - shown unless hidden, which only an
        // unlinked output can be -, and for a vector one row per element, "y[<e>] <label>", checked while its element
        // port is shown; each a node.show_port.
        const Scene& scene = context.GetScene();
        const NodeGraph& graph = Graph(context);
        const int32_t index = findGraphNode(graph, scene.GetId(entity));
        if(index < 0 || !graph.Nodes[static_cast<uint64_t>(index)].HasOutput || graph.Nodes[static_cast<uint64_t>(index)].Folded)
        {
            return;
        }
        const GraphNode& node = graph.Nodes[static_cast<uint64_t>(index)];
        const uint32_t width = isKnownWidth(node.SignalWidth) ? node.SignalWidth : 0;
        ui::propertyGroup(context, "Outputs");
        const std::string values = width == 0 ? " (? values)" : (width > 1 ? " (" + std::to_string(width) + " values)" : std::string());
        ImGui::PushID("outputs");
        portCheckbox(context, "inspector/Block/outputs/out", "y" + values, node.Id, "out", findPort(node, "out") >= 0, portLinks(graph, static_cast<uint32_t>(index), "out"));
        for(uint32_t e = 1; width > 1 && e <= width; ++e)
        {
            const std::string port = getElementPortName(e);
            const std::string label = "y[" + std::to_string(e) + "]" + (e <= node.ElementLabels.size() && !node.ElementLabels[e - 1].empty() ? " " + node.ElementLabels[e - 1] : std::string());
            ImGui::PushID(static_cast<int32_t>(e));
            portCheckbox(context, "inspector/Block/outputs/" + port, label, node.Id, port, findPort(node, port) >= 0, portLinks(graph, static_cast<uint32_t>(index), port));
            ImGui::PopID();
        }
        ImGui::PopID();
    }

    void InspectorPanel::DrawSignals(UiContext& context, Entity entity)
    {
        // The Signals of a mechanism node (docs/architecture.md, "Properties: pages, rows, labels"): one row per property - its whole port, with a chevron
        // that opens one row per element - checked while the port is shown, disabled while linked; node.show_port.
        const Scene& scene = context.GetScene();
        const NodeGraph& graph = Graph(context);
        const int32_t index = findGraphNode(graph, scene.GetId(entity));
        if(index < 0 || graph.Nodes[static_cast<uint64_t>(index)].Signals.empty())
        {
            return;
        }
        const GraphNode& node = graph.Nodes[static_cast<uint64_t>(index)];
        uint32_t shown = 0;
        for(const NodePort& port : node.Ports)
        {
            shown += port.Kind == PortKind::SIGNAL ? 1 : 0;
        }
        const std::string title = "Signals" + (shown > 0 ? "  (" + std::to_string(shown) + " shown)" : std::string());
        if(ui::sectionHeader(context, "inspector/signals", ui::Icon::SIGNALS, title, false, false) == ui::SectionState::CLOSED)
        {
            return;
        }
        ImGui::PushID("signals");
        for(const SignalProperty& property : node.Signals)
        {
            ImGui::PushID(property.Name.c_str());
            const std::string item = "inspector/signals/" + property.Name;
            const bool vector = property.Variables.size() > 1;
            bool open = std::find(mOpenSignals.begin(), mOpenSignals.end(), property.Name) != mOpenSignals.end();
            if(vector)
            {
                if(ui::iconButton(context, item + "/toggle", open ? ui::Icon::CHEVRON_DOWN : ui::Icon::CHEVRON_RIGHT, open ? "Hide the elements" : "Show the elements", {}, {}, true, false, ui::ButtonSize::PANEL))
                {
                    if(open)
                    {
                        mOpenSignals.erase(std::find(mOpenSignals.begin(), mOpenSignals.end(), property.Name));
                    }
                    else if(mOpenSignals.size() < MaxSignalPorts)
                    {
                        mOpenSignals.push_back(property.Name);
                    }
                    open = !open;
                }
                ImGui::SameLine();
                portCheckbox(context, item, propertyWords(property.Name) + " (" + std::to_string(property.Variables.size()) + " values)", node.Id, "signal/" + property.Name, findPort(node, "signal/" + property.Name) >= 0, portLinks(graph, static_cast<uint32_t>(index), "signal/" + property.Name));
            }
            for(const SignalVariable& variable : property.Variables)
            {
                if(vector && !open)
                {
                    break;
                }
                const std::string quantity = property.Name + "." + variable.Name;
                if(vector)
                {
                    ImGui::Indent(2.0f * ImGui::GetFrameHeight());
                }
                ImGui::PushID(variable.Name.c_str());
                portCheckbox(context, "inspector/signals/" + quantity, vector ? variable.Name : propertyWords(property.Name) + ": " + variable.Name, node.Id, "signal/" + quantity, findPort(node, "signal/" + quantity) >= 0, portLinks(graph, static_cast<uint32_t>(index), "signal/" + quantity));
                ImGui::PopID();
                if(vector)
                {
                    ImGui::Unindent(2.0f * ImGui::GetFrameHeight());
                }
            }
            ImGui::PopID();
        }
        ImGui::PopID();
        ImGui::Spacing();
    }

    void InspectorPanel::DrawEntityPage(UiContext& context, const std::vector<Entity>& entities)
    {
        const Scene& scene = context.GetScene();
        // the header: the kind's icon, the name (or how many entities the edits go to), the kind in words
        {
            const ThemeSizes scaled = getScaledThemeSizes(getThemeScale());
            ImU32 color = 0;
            const ui::Icon icon = entities.size() == 1 ? entityIcon(scene, entities.front(), color) : ui::Icon::FIELDS;
            const ImVec2 at = ImGui::GetCursorScreenPos();
            const float side = ImGui::GetFrameHeight();
            ui::drawIcon(ImGui::GetWindowDrawList(), icon, at, ImVec2(at.x + side, at.y + side), scaled.Icon, entities.size() == 1 ? color : getThemeColors().TextSecondary);
            ImGui::SetCursorScreenPos(ImVec2(at.x + side + scaled.Space2, at.y));
            if(entities.size() == 1)
            {
                std::string committed;
                if(context.TextField("inspector/name", "##name", scene.GetName(entities.front()), committed, ImGui::GetContentRegionAvail().x) && !committed.empty())
                {
                    Json params = Json::object();
                    params["entity"] = scene.GetId(entities.front()).ToString();
                    params["name"] = committed;
                    context.Run("entity.rename", std::move(params));
                }
                const std::string summary = entitySummary(scene, entities.front());
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
                ImGui::TextWrapped("%s", summary.c_str());
                ImGui::PopStyleColor();
                context.Item("inspector/kind", summary);
            }
            else
            {
                ImGui::AlignTextToFramePadding();
                ImGui::Text("%u selected", static_cast<uint32_t>(entities.size()));
                context.Item("inspector/count", std::to_string(entities.size()));
            }
            ImGui::Spacing();
        }
        const bool simplifiedEligible = isSimplifiedEligible(scene, entities);
        if(simplifiedEligible)
        {
            const ui::Segment entityTabs[2] = {
                {"inspector/tab/properties", "Properties", ui::Icon::NONE, "Component properties"},
                {"inspector/tab/simplified", "Simplified", ui::Icon::NONE, "Simplified mechanism shape, colour, and opacity"},
            };
            uint32_t activeTab = mEntityTab == EntityTab::SIMPLIFIED ? 1u : 0u;
            if(ui::segmentedControl(context, "inspector/tabs", entityTabs, activeTab))
            {
                mEntityTab = activeTab == 1u ? EntityTab::SIMPLIFIED : EntityTab::PROPERTIES;
            }
            ImGui::Spacing();
            if(mEntityTab == EntityTab::SIMPLIFIED)
            {
                DrawSimplifiedTab(context, entities);
                return;
            }
        }
        if(entities.size() == 1)
        {
            DrawIdentity(context, entities.front());
        }

        const std::span<const ComponentInfo> table = getComponentTable();
        for(const ComponentInfo& component : table)
        {
            //the name is the header's field; the identity, the place in the tree and in the diagram are Identity's;
            //Visual lives on the Simplified tab for eligible entities
            if(component.Singleton || component.Key || std::strcmp(component.Name, "Name") == 0 || std::strcmp(component.Name, "Hierarchy") == 0 || std::strcmp(component.Name, "NodeLayout") == 0
               || (simplifiedEligible && std::strcmp(component.Name, "Visual") == 0))
            {
                continue;
            }
            Target target;
            target.Component = &component;
            for(Entity entity : entities)
            {
                if(const void* instance = scene.GetComponent(entity, component))
                {
                    target.Entities.push_back(scene.GetId(entity));
                    target.Instances.push_back(instance);
                }
            }
            //a component shows only if every selected entity has it
            if(target.Instances.size() != entities.size())
            {
                continue;
            }
            target.Instance = target.Instances.front();
            const std::string prefix = std::string("inspector/") + component.Name + "/";
            ImGui::PushID(component.Name);
            const std::string section = std::string("inspector/") + component.Name;
            const ui::SectionState state = ui::sectionHeader(context, section, componentIcon(component.Name), component.Label);
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("%s", component.Doc);
            }
            if(state == ui::SectionState::MENU_OPEN && ui::beginSectionMenu(context, section))
            {
                // one step of undo for one entity (field.reset with fields); with several, each would be a step of its
                // own: offered for one entity only
                if(context.MenuItem(prefix + "reset", "Reset to defaults", nullptr, false, target.Entities.size() == 1, ui::getIconGlyphText(ui::Icon::RESET_VALUE)))
                {
                    // every field that can be set, in one step of undo per entity (field.reset with fields)
                    Json fields = Json::array();
                    for(const FieldInfo& field : component.Fields)
                    {
                        if(!field.ReadOnly)
                        {
                            fields.push_back(field.Name);
                        }
                    }
                    for(const Uuid& id : target.Entities)
                    {
                        Json params = Json::object();
                        params["entity"] = id.ToString();
                        params["component"] = component.Name;
                        params["fields"] = fields;
                        context.Run("field.reset", std::move(params));
                    }
                }
                if(context.MenuItem(prefix + "copy", "Copy values", nullptr, false, true, ui::getIconGlyphText(ui::Icon::DUPLICATE)))
                {
                    std::string text;
                    formatJson(componentToJson(component, target.Instance), JsonStyle::COMPACT, text);
                    ImGui::SetClipboardText(text.c_str());
                }
                const bool showAll = IsShowingAll(component);
                if(context.MenuItem(prefix + "show_all", "Show all fields", nullptr, showAll))
                {
                    if(showAll)
                    {
                        mShowAll.erase(std::find(mShowAll.begin(), mShowAll.end(), std::string(component.Name)));
                    }
                    else
                    {
                        mShowAll.emplace_back(component.Name);
                    }
                }
                if(!component.Required)
                {
                    ImGui::Separator();
                    if(context.MenuItem(prefix + "remove", "Remove", nullptr, false, true, ui::getIconGlyphText(ui::Icon::DELETE)))
                    {
                        for(const Uuid& id : target.Entities)
                        {
                            Json params = Json::object();
                            params["entity"] = id.ToString();
                            params["component"] = component.Name;
                            context.Run("component.remove", std::move(params));
                        }
                    }
                }
                ui::endSectionMenu();
            }
            if(state != ui::SectionState::CLOSED)
            {
                // What the validation says about the component as a whole.
                for(const SceneIssue& issue : mIssues)
                {
                    if(issue.Component == component.Name && issue.Field.empty() && std::find(target.Entities.begin(), target.Entities.end(), issue.Entity) != target.Entities.end())
                    {
                        ImGui::PushStyleColor(ImGuiCol_Text, issue.Severity == IssueSeverity::ERROR ? getThemeColors().StatusError : getThemeColors().StatusWarning);
                        ImGui::TextWrapped("%s", issue.Message.c_str());
                        ImGui::PopStyleColor();
                        context.Item(prefix + "issue", issue.Message);
                    }
                }
                DrawFields(context, target, prefix, false);
                if(std::strcmp(component.Name, "Block") == 0 && entities.size() == 1)
                {
                    DrawScopeOptions(context, entities.front());
                    DrawBlockOutputs(context, entities.front());
                }
                ImGui::Spacing();
            }
            ImGui::PopID();
        }
        if(entities.size() == 1)
        {
            DrawSignals(context, entities.front());
        }

        // the + menu of the components the selection lacks, with a filter
        ImGui::Spacing();
        if(ui::iconButton(context, "inspector/add_component", ui::Icon::ADD, "Add component", "Add a component", {}, true, false, ui::ButtonSize::PANEL))
        {
            mAddFilter.clear();
            ImGui::OpenPopup("inspector-add");
        }
        if(ImGui::BeginPopup("inspector-add"))
        {
            ui::closePopupOnEscape();
            ui::searchField(context, "inspector/add_component/filter", mAddFilter, "Search components", 220.0f);
            for(const ComponentInfo& component : table)
            {
                if(component.Singleton || component.Required || (simplifiedEligible && std::strcmp(component.Name, "Visual") == 0))
                {
                    continue;
                }
                std::vector<Entity> lacking;
                for(Entity entity : entities)
                {
                    if(!scene.HasComponent(entity, component))
                    {
                        lacking.push_back(entity);
                    }
                }
                const auto matches = [this](const char* text)
                {
                    std::string lower(text);
                    std::string part = mAddFilter;
                    for(char& c : lower)
                    {
                        c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                    }
                    for(char& c : part)
                    {
                        c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
                    }
                    return lower.find(part) != std::string::npos;
                };
                if(lacking.empty() || !(matches(component.Label) || matches(component.Name) || matches(component.Doc)))
                {
                    continue;
                }
                if(context.MenuItem(std::string("inspector/add_component/") + component.Name, component.Label, nullptr, false, true, ui::getIconGlyphText(componentIcon(component.Name))))
                {
                    for(Entity entity : lacking)
                    {
                        Json params = Json::object();
                        params["entity"] = scene.GetId(entity).ToString();
                        params["component"] = component.Name;
                        context.Run("component.add", std::move(params));
                    }
                }
                if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("%s", component.Doc);
                }
            }
            ImGui::EndPopup();
        }
    }

    void InspectorPanel::DrawSimplifiedTab(UiContext& context, const std::vector<Entity>& entities)
    {
        const Scene& scene = context.GetScene();
        const ComponentInfo* visualInfo = findComponent("Visual");
        if(visualInfo == nullptr || entities.empty())
        {
            return;
        }
        ImGui::PushID("Visual");
        const std::string summary = entities.size() == 1 ? simplifiedAutoSummary(scene, entities.front()) : (std::to_string(entities.size()) + " mechanism entities selected");
        ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
        ImGui::TextWrapped("%s", summary.c_str());
        ImGui::PopStyleColor();
        context.Item("inspector/Visual", summary);

        // Contextual hint when the entity is currently hidden in Meshes view with MeshShapesOpacity == 0.
        const UiState& ui = context.GetUi();
        if(ui.Overlays.Mechanism == MechanismMode::MESHES && ui.Overlays.MeshShapesOpacity <= 1e-4)
        {
            bool anyElement = false;
            bool allHidden = true;
            for(const Entity entity : entities)
            {
                bool isElement = false;
                if(!isHiddenByMeshesView(scene, entity, isElement))
                {
                    allHidden = false;
                    break;
                }
                anyElement = anyElement || isElement;
            }
            if(allHidden)
            {
                ImGui::Spacing();
                ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
                ImGui::TextWrapped("Hidden in Meshes view");
                ImGui::PopStyleColor();
                if(anyElement)
                {
                    if(ui::button(context, "inspector/Visual/show_ghost", "Ghost 30%", ui::Icon::NONE, true, false, "Show simplified element shapes at 30% opacity in Meshes view"))
                    {
                        Json params = Json::object();
                        params["mesh_shapes_opacity"] = 0.3;
                        context.Run("view.set_overlays", std::move(params));
                    }
                    ui::sameRow(context);
                }
                if(ui::button(context, "inspector/Visual/show_simplified", "Simplified view", ui::Icon::NONE, true, false, "Switch the viewport to Simplified mode"))
                {
                    Json params = Json::object();
                    params["mechanism"] = "shapes";
                    context.Run("view.set_overlays", std::move(params));
                }
            }
        }
        ImGui::Spacing();

        const VisualComponent defaultVisual;
        Target target;
        target.Component = visualInfo;
        uint32_t existingCount = 0;
        for(const Entity entity : entities)
        {
            if(const VisualComponent* existing = scene.TryGet<VisualComponent>(entity))
            {
                target.Entities.push_back(scene.GetId(entity));
                target.Instances.push_back(existing);
                ++existingCount;
            }
        }
        if(entities.size() > 1 && existingCount != entities.size())
        {
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextSecondary);
            ImGui::TextWrapped("Select one entity to customize its simplified shape, or select entities that already have custom simplified shapes.");
            ImGui::PopStyleColor();
            ImGui::PopID();
            return;
        }
        if(entities.size() == 1 && existingCount == 0)
        {
            target.Entities.push_back(scene.GetId(entities.front()));
            target.Instances.push_back(&defaultVisual);
            target.AutoAttach = true;
        }
        target.Instance = target.Instances.front();

        const std::string prefix = "inspector/Visual/";
        for(const SceneIssue& issue : mIssues)
        {
            if(issue.Component == "Visual" && issue.Field.empty() && std::find(target.Entities.begin(), target.Entities.end(), issue.Entity) != target.Entities.end())
            {
                ImGui::PushStyleColor(ImGuiCol_Text, issue.Severity == IssueSeverity::ERROR ? getThemeColors().StatusError : getThemeColors().StatusWarning);
                ImGui::TextWrapped("%s", issue.Message.c_str());
                ImGui::PopStyleColor();
                context.Item(prefix + "issue", issue.Message);
            }
        }

        // Visibility toggle (maps directly to Visual.mode != HIDDEN).
        if(const FieldInfo* modeField = findField(*visualInfo, "mode"))
        {
            bool visible = static_cast<const VisualComponent*>(target.Instance)->Mode != VisualMode::HIDDEN;
            bool mixedVisible = false;
            for(const void* inst : target.Instances)
            {
                const bool other = static_cast<const VisualComponent*>(inst)->Mode != VisualMode::HIDDEN;
                mixedVisible = mixedVisible || other != visible;
            }
            ui::PropertyRowDesc row;
            row.Label = "Visible";
            row.Doc = "Show or hide this entity's simplified shape.";
            row.Key = "mode";
            row.Modified = false;
            row.Enabled = true;
            const std::string visibleItem = prefix + "visible";
            const float rowStart = ImGui::GetCursorPosX();
            ui::beginPropertyRow(context, visibleItem, row);
            const float valueIndent = ImGui::GetCursorPosX() - rowStart;
            ImGui::Indent(valueIndent);
            if(ui::toggle(context, visibleItem, mixedVisible ? "(mixed)" : "", visible, ui::Icon::NONE, true))
            {
                SetField(context, target, *modeField, visible ? std::string("auto") : std::string("hidden"), {});
            }
            ui::endPropertyRow(context, visibleItem, row);
            ImGui::Unindent(valueIndent);
        }

        DrawFields(context, target, prefix, false);

        ImGui::Spacing();
        if(ui::button(context, prefix + "reset", "Reset to default", ui::Icon::RESET_VALUE, existingCount > 0, false, "Remove custom simplified shape settings and restore defaults"))
        {
            for(const Uuid& id : target.Entities)
            {
                Json params = Json::object();
                params["entity"] = id.ToString();
                params["component"] = "Visual";
                context.Run("component.remove", std::move(params));
            }
        }
        ImGui::PopID();
    }

    void InspectorPanel::DrawSettingsPage(UiContext& context, bool solver)
    {
        const Scene& scene = context.GetScene();
        const SimSettings& settings = scene.GetSettings();
        Target target;
        target.Entities.push_back(Uuid());
        target.Component = &getSettingsInfo();
        target.Instance = &settings;
        target.Instances.push_back(target.Instance);
        const std::string title = solver ? "Solver" : "Settings";
        const std::string line = solver ? "The simulation's time steps, the constraints' stabilization and the kinematic solver's tolerance." : "The kind of model, its units and its gravity.";
        pageHeader(context, solver ? ui::Icon::SOLVER : ui::Icon::SETTINGS, getThemeColors().TextSecondary, title, line);
        // sections by the table's groups; their items "<page>/@<group>" (no key starts with '@')
        const struct
        {
            const char* Group;
            const char* Item;
        } settingsGroups[] = {{"Model", "system/@model"}, {"Units", "system/@units"}, {"Gravity", "system/@gravity"}}, solverGroups[] = {{"Time", "solver/@time"}, {"Constraint stabilization", "solver/@stabilization"}, {"Kinematics", "solver/@kinematics"}};
        const std::string prefix = solver ? "solver/" : "system/";
        const ModeMask mode = scene.GetMode();
        for(const auto& group : solver ? std::span(solverGroups) : std::span(settingsGroups))
        {
            // a section with nothing to show in this model (a spatial model's kinematic tolerance) is left out
            const bool any = std::any_of(target.Component->Fields.begin(), target.Component->Fields.end(), [&](const FieldInfo& field)
                                         {
                                             return field.Group != nullptr && std::strcmp(field.Group, group.Group) == 0 && getFieldUse(*target.Component, field, target.Instance, mode) != FieldUse::HIDDEN;
                                         });
            if(!any)
            {
                continue;
            }
            if(ui::sectionHeader(context, group.Item, ui::Icon::NONE, group.Group, true, false) == ui::SectionState::CLOSED)
            {
                continue;
            }
            const bool isGravityGroup = !solver && std::strcmp(group.Group, "Gravity") == 0;
            const GravitySummary gravity = isGravityGroup ? resolveSceneGravity(scene) : GravitySummary{};
            if(isGravityGroup && gravity.FromEntities)
            {
                const ThemeColors& colors = getThemeColors();
                const std::string unit = ui::formatUnit(getUnitLabel(UnitKind::ACCELERATION, settings));
                const double mag = glm::length(gravity.Effective);
                char magBuf[64] = {};
                std::snprintf(magBuf, sizeof(magBuf), "%.4g", std::isfinite(mag) ? mag : 0.0);
                const std::string vecText = "(" + numberText(gravity.Effective.x) + ", " + numberText(gravity.Effective.y) + ", " + numberText(gravity.Effective.z) + ") " + unit;
                const std::string magText = std::string(magBuf) + (unit.empty() ? "" : " " + unit);
                std::string source;
                if(gravity.EnabledCount == 0)
                {
                    source = "Gravity disabled by Gravity entity";
                }
                else if(gravity.EnabledCount == 1)
                {
                    const Entity primary = scene.FindEntity(gravity.PrimaryEntity);
                    source = "Driven by Gravity entity '" + (primary != NullEntity ? scene.GetName(primary) : std::string("Gravity")) + "'";
                }
                else
                {
                    source = "Driven by " + std::to_string(gravity.EnabledCount) + " active Gravity entities (summed)";
                }
                const std::string summaryText = "Effective: " + magText + " " + vecText + " — " + source;
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colors.TextPrimary), "Effective: %s", magText.c_str());
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colors.TextSecondary), "%s", vecText.c_str());
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(colors.TextSecondary), "%s", source.c_str());
                ImGui::PopTextWrapPos();
                context.Item("system/gravity_summary", summaryText, true);
                if(!gravity.PrimaryEntity.IsNil() && ui::button(context, "system/select_gravity_force", "Select Gravity", ui::Icon::GRAVITY, true, false, "Select the Gravity force entity in the model"))
                {
                    Json params = Json::object();
                    params["entities"] = Json::array({gravity.PrimaryEntity.ToString()});
                    context.Run("selection.set", std::move(params));
                }
                for(const FieldInfo& field : target.Component->Fields)
                {
                    if(field.Group != nullptr && std::strcmp(field.Group, group.Group) == 0 && getFieldUse(*target.Component, field, target.Instance, mode) != FieldUse::HIDDEN)
                    {
                        DrawField(context, target, field, prefix, true);
                    }
                }
            }
            else
            {
                for(const FieldInfo& field : target.Component->Fields)
                {
                    if(field.Group != nullptr && std::strcmp(field.Group, group.Group) == 0 && getFieldUse(*target.Component, field, target.Instance, mode) != FieldUse::HIDDEN)
                    {
                        DrawField(context, target, field, prefix, false);
                    }
                }
                if(isGravityGroup)
                {
                    if(ui::button(context, "system/add_gravity_force", "Add Gravity Force", ui::Icon::GRAVITY, true, false, "Create an explicit Gravity force entity initialized from Settings.gravity"))
                    {
                        Json params = Json::object();
                        params["name"] = "Gravity";
                        params["select"] = true;
                        Json forceJson = Json::object();
                        forceJson["type"] = "gravity";
                        forceJson["acceleration"] = Json::array({settings.Gravity.x, settings.Gravity.y, settings.Gravity.z});
                        params["components"] = Json::object();
                        params["components"]["Force"] = std::move(forceJson);
                        context.Run("entity.create", std::move(params));
                    }
                }
            }
            if(!solver && std::strcmp(group.Group, "Model") == 0)
            {
                const Uuid& startId = scene.GetStartState();
                const SimStateSnapshot* active = startId.IsNil() ? nullptr : scene.FindState(startId);
                const bool dangling = !startId.IsNil() && active == nullptr;
                const std::string preview = startId.IsNil() ? std::string(ModelDefinitionStateName) : (dangling ? std::string("(missing snapshot)") : active->Name);
                const std::string itemText = startId.IsNil() ? std::string("model") : (dangling ? std::string("(missing snapshot)") : active->Name);

                ui::PropertyRowDesc desc;
                desc.Label = "Start state";
                desc.Doc = "Simulation state snapshot used at t = 0 when starting a run.";
                desc.Key = "states.start";
                desc.Enabled = true;
                desc.Modified = !startId.IsNil();
                const float rowStart = ImGui::GetCursorPosX();
                ui::beginPropertyRow(context, "system/start_state", desc);
                const float valueIndent = ImGui::GetCursorPosX() - rowStart;
                ImGui::Indent(valueIndent);
                const float width = std::max(ImGui::GetContentRegionAvail().x - ui::getButtonSide(ui::ButtonSize::PANEL) - ImGui::GetStyle().ItemSpacing.x, 40.0f * getThemeScale());
                ImGui::SetNextItemWidth(width);
                const bool open = beginCombo("##start_state", preview.c_str(), ImGuiComboFlags_None, true);
                context.Item("system/start_state", itemText, true);
                if(dangling && ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                {
                    ImGui::SetTooltip("The selected start state no longer exists in this model. Choose Model definition or a saved snapshot.");
                }
                if(open)
                {
                    const bool modelChosen = ImGui::Selectable(ModelDefinitionStateName, startId.IsNil());
                    context.Item("system/start_state/option/model", "model", true);
                    if(modelChosen && !startId.IsNil())
                    {
                        Json params = Json::object();
                        params["state"] = nullptr;
                        context.Run("state.set_start", std::move(params));
                    }
                    for(const SimStateSnapshot& state : scene.GetStates())
                    {
                        const bool compatible = (state.Dimension == settings.Dimension);
                        const std::string optionLabel = compatible ? state.Name : (state.Name + " (wrong dimension)");
                        const bool chosen = ImGui::Selectable(optionLabel.c_str(), startId == state.Id, compatible ? ImGuiSelectableFlags_None : ImGuiSelectableFlags_Disabled);
                        context.Item("system/start_state/option/" + state.Name, state.Name, compatible);
                        if(chosen && compatible && startId != state.Id)
                        {
                            Json params = Json::object();
                            params["state"] = state.Id.ToString();
                            context.Run("state.set_start", std::move(params));
                        }
                    }
                    ImGui::EndCombo();
                }
                if(ui::endPropertyRow(context, "system/start_state", desc))
                {
                    Json params = Json::object();
                    params["state"] = nullptr;
                    context.Run("state.set_start", std::move(params));
                }
                if(ui::button(context, "system/open_states", "Open States", ui::Icon::LAYERS, true, false, "Open the Simulation States tab to capture, edit, or preview states"))
                {
                    Json params = Json::object();
                    params["panel"] = "states";
                    context.Run("ui.focus", std::move(params));
                }
                ImGui::Unindent(valueIndent);
            }
            ImGui::Spacing();
        }
    }

    const std::vector<InspectorPanel::ParameterUse>& InspectorPanel::ParameterUses(UiContext& context, const std::string& name)
    {
        // computed when the document changed, not per frame (bounded by the parameters)
        const EditorSession& session = context.GetSession();
        if(mUsesScene != &session.GetScene() || mUsesSerial != session.GetChangeCount())
        {
            mUses.clear();
            mUsesScene = &session.GetScene();
            mUsesSerial = session.GetChangeCount();
        }
        const auto found = mUses.find(name);
        if(found != mUses.end())
        {
            return found->second;
        }
        return mUses[name] = findParameterUses(session.GetScene(), name);
    }

    void InspectorPanel::DrawParametersPage(UiContext& context)
    {
        const Scene& scene = context.GetScene();
        const SimSettings& settings = scene.GetSettings();
        const PropertyList& parameters = settings.Parameters;
        pageHeader(context, ui::Icon::PARAMETERS, ui::getKindColor(ui::Kind::PARAMETER), "Parameters", "Named numbers the model's fields can be bound to and its expressions can use.");
        //the item the System panel's row of the list had (rule 14): the page's title stands for it
        context.ItemRect("system/parameters/label", ImGui::GetItemRectMin(), ImGui::GetItemRectMax(), true, true, "Parameters");
        const std::string field = "system/parameters";
        const ImGuiStyle& style = ImGui::GetStyle();
        const float button = ui::getButtonSide(ui::ButtonSize::PANEL);
        const float uses = ImGui::CalcTextSize("000 uses").x + 2.0f * style.FramePadding.x;
        const auto columns = [&]()
        {
            return std::max((ImGui::GetContentRegionAvail().x - uses - button - 3.0f * style.ItemSpacing.x) * 0.5f, 40.0f * getThemeScale());
        };
        // the list as JSON with one entry changed (a value) or left out
        const auto write = [&](const std::string& changed, const std::variant<bool, double, std::string>* value)
        {
            Json json = Json::object();
            for(const Property& property : parameters)
            {
                const std::variant<bool, double, std::string>& entry = property.Name == changed && value != nullptr ? *value : property.Value;
                if(property.Name == changed && value == nullptr)
                {
                    continue;
                }
                if(const bool* flag = std::get_if<bool>(&entry))
                {
                    json[property.Name] = *flag;
                }
                else if(const double* number = std::get_if<double>(&entry))
                {
                    json[property.Name] = *number;
                }
                else
                {
                    json[property.Name] = std::get<std::string>(entry);
                }
            }
            return json;
        };
        const auto readValue = [&settings](const std::string& text) -> std::variant<bool, double, std::string>
        {
            if(text == "true" || text == "false")
            {
                return text == "true";
            }
            double number = 0.0;
            std::string ignored;
            if(parseNumber(text, settings, number, ignored))
            {
                return number;
            }
            return text;
        };
        for(uint64_t i = 0; i < parameters.size(); ++i)
        {
            const Property& property = parameters[i];
            ImGui::PushID(static_cast<int32_t>(i));
            const std::string row = propertyRowItem(field, property.Name);
            const float half = columns();
            std::string committed;
            if(context.TextField(row + "/name", "##name", property.Name, committed, half) && !committed.empty())
            {
                //the new name goes into what uses it: bindings, blocks, expressions (one step)
                Json params = Json::object();
                params["from"] = property.Name;
                params["to"] = committed;
                context.Run("settings.rename_parameter", std::move(params));
            }
            ImGui::SameLine();
            std::string shown;
            std::string display;
            if(const double* number = std::get_if<double>(&property.Value))
            {
                shown = numberText(*number);
                display = displayNumber(*number);
            }
            else if(const bool* flag = std::get_if<bool>(&property.Value))
            {
                shown = *flag ? "true" : "false";
            }
            else
            {
                shown = std::get<std::string>(property.Value);
            }
            if(context.TextField(row, "##value", shown, committed, half, true, display))
            {
                const std::variant<bool, double, std::string> changed = readValue(committed);
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = write(property.Name, &changed);
                context.Run("settings.set", std::move(params));
            }
            ImGui::SameLine();
            // how many things name it; a click shows the parameter's page with the list
            const uint64_t count = ParameterUses(context, property.Name).size();
            const std::string usesText = std::to_string(count) + (count == 1 ? " use" : " uses");
            if(ui::button(context, row + "/uses", usesText, ui::Icon::NONE, true, false, "What uses the parameter"))
            {
                Json params = Json::object();
                params["item"] = "parameter";
                params["parameter"] = property.Name;
                context.Run("ui.inspect", std::move(params));
            }
            ImGui::SameLine();
            if(ui::iconButton(context, row + "/remove", ui::Icon::CLOSE, "Remove", "Remove the parameter and its bindings", {}, true, false, ui::ButtonSize::PANEL))
            {
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = write(property.Name, nullptr);
                context.Run("settings.set", std::move(params));
            }
            ImGui::PopID();
        }
        // the row that adds one: a name, a value, the button
        const float half = columns();
        std::string typed;
        if(context.TextField(field + "/new/name", "##newname", mNewPropertyName, typed, half))
        {
            mNewPropertyName = typed;
        }
        if(const char* live = context.GetLiveText(field + "/new/name"))
        {
            mNewPropertyName = live;
        }
        ImGui::SameLine();
        if(context.TextField(field + "/new/value", "##newvalue", mNewPropertyValue, typed, half))
        {
            mNewPropertyValue = typed;
        }
        if(const char* live = context.GetLiveText(field + "/new/value"))
        {
            mNewPropertyValue = live;
        }
        ImGui::SameLine();
        const bool exists = std::any_of(parameters.begin(), parameters.end(), [this](const Property& property)
                                        {
                                            return property.Name == mNewPropertyName;
                                        });
        if(ui::iconButton(context, field + "/new/add", ui::Icon::ADD, "Add", "Add the parameter", {}, !mNewPropertyName.empty() && !exists, false, ui::ButtonSize::PANEL, "Type a name no parameter has"))
        {
            const std::variant<bool, double, std::string> added = readValue(mNewPropertyValue);
            Json value = write(std::string(), nullptr);
            if(const bool* flag = std::get_if<bool>(&added))
            {
                value[mNewPropertyName] = *flag;
            }
            else if(const double* number = std::get_if<double>(&added))
            {
                value[mNewPropertyName] = *number;
            }
            else
            {
                value[mNewPropertyName] = std::get<std::string>(added);
            }
            Json params = Json::object();
            params["field"] = "parameters";
            params["value"] = std::move(value);
            context.Run("settings.set", std::move(params));
            mNewPropertyName.clear();
            mNewPropertyValue.clear();
        }
        // what validation says about the list
        uint32_t issueIndex = 0;
        for(const SceneIssue& issue : mIssues)
        {
            if(issue.Entity.IsNil() && issue.Component == "SimSettings" && issue.Field == "parameters")
            {
                ImGui::PushStyleColor(ImGuiCol_Text, issue.Severity == IssueSeverity::ERROR ? getThemeColors().StatusError : getThemeColors().StatusWarning);
                ImGui::TextWrapped("%s", issue.Message.c_str());
                ImGui::PopStyleColor();
                context.Item(field + (issueIndex == 0 ? "/issue" : "/issue#" + std::to_string(issueIndex + 1)), issue.Message);
                ++issueIndex;
            }
        }
    }

    void InspectorPanel::DrawParameterPage(UiContext& context, const std::string& name)
    {
        const Scene& scene = context.GetScene();
        const SimSettings& settings = scene.GetSettings();
        const auto found = std::find_if(settings.Parameters.begin(), settings.Parameters.end(), [&name](const Property& property)
                                        {
                                            return property.Name == name;
                                        });
        if(found == settings.Parameters.end())
        {
            return;
        }
        pageHeader(context, ui::Icon::PARAMETER, ui::getKindColor(ui::Kind::PARAMETER), name, "A parameter of the model.");
        const std::string row = propertyRowItem("system/parameters", name);
        std::string committed;
        {
            ui::PropertyRowDesc desc;
            desc.Label = "Name";
            desc.Doc = "Renaming it renames it in everything that uses it, in one step.";
            ui::beginPropertyRow(context, row + "/name", desc);
            if(context.TextField(row + "/name", "##name", name, committed, ImGui::GetContentRegionAvail().x - ui::getButtonSide(ui::ButtonSize::PANEL)) && !committed.empty())
            {
                Json params = Json::object();
                params["from"] = name;
                params["to"] = committed;
                context.Run("settings.rename_parameter", std::move(params));
            }
            ui::endPropertyRow(context, row + "/name", desc);
        }
        {
            ui::PropertyRowDesc desc;
            desc.Label = "Value";
            desc.Doc = "A number, true or false, or text; an expression of numbers and the other parameters is evaluated.";
            ui::beginPropertyRow(context, row, desc);
            std::string shown;
            std::string display;
            if(const double* number = std::get_if<double>(&found->Value))
            {
                shown = numberText(*number);
                display = displayNumber(*number);
            }
            else if(const bool* flag = std::get_if<bool>(&found->Value))
            {
                shown = *flag ? "true" : "false";
            }
            else
            {
                shown = std::get<std::string>(found->Value);
            }
            if(context.TextField(row, "##value", shown, committed, ImGui::GetContentRegionAvail().x - ui::getButtonSide(ui::ButtonSize::PANEL), true, display))
            {
                Json value = Json::object();
                for(const Property& property : settings.Parameters)
                {
                    if(property.Name == name)
                    {
                        double number = 0.0;
                        std::string ignored;
                        if(committed == "true" || committed == "false")
                        {
                            value[property.Name] = committed == "true";
                        }
                        else if(parseNumber(committed, settings, number, ignored))
                        {
                            value[property.Name] = number;
                        }
                        else
                        {
                            value[property.Name] = committed;
                        }
                    }
                    else if(const double* number = std::get_if<double>(&property.Value))
                    {
                        value[property.Name] = *number;
                    }
                    else if(const bool* flag = std::get_if<bool>(&property.Value))
                    {
                        value[property.Name] = *flag;
                    }
                    else
                    {
                        value[property.Name] = std::get<std::string>(property.Value);
                    }
                }
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = std::move(value);
                context.Run("settings.set", std::move(params));
            }
            ui::endPropertyRow(context, row, desc);
        }
        // what uses it: a row each, a click selects the entity
        ui::propertyGroup(context, "Used by");
        const std::vector<ParameterUse> uses = ParameterUses(context, name);
        if(uses.empty())
        {
            ImGui::TextDisabled("Nothing uses it.");
            context.Item(row + "/use/none", "Nothing uses it.", false);
        }
        for(uint64_t k = 0; k < uses.size(); ++k)
        {
            ImGui::PushID(static_cast<int32_t>(k));
            ImGui::PushStyleColor(ImGuiCol_Text, getThemeColors().TextAccent);
            const bool clicked = ImGui::Selectable(uses[k].What.c_str());
            ImGui::PopStyleColor();
            context.Item(row + "/use/" + std::to_string(k), uses[k].What);
            if(clicked)
            {
                Json params = Json::object();
                params["entities"] = Json::array({uses[k].Entity.ToString()});
                context.Run("selection.set", std::move(params));
            }
            ImGui::PopID();
        }
    }

    void InspectorPanel::Draw(UiContext& context, bool& open)
    {
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::INSPECTOR)].Window, &open))
        {
            const ImVec2 position = ImGui::GetWindowPos();
            context.ItemRect("inspector", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
            const EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            RefreshIssues(context);
            const InspectedItem inspected = getInspected(session);
            switch(inspected.Kind)
            {
            case InspectedKind::SETTINGS:
                DrawSettingsPage(context, false);
                break;
            case InspectedKind::SOLVER:
                DrawSettingsPage(context, true);
                break;
            case InspectedKind::PARAMETERS:
                DrawParametersPage(context);
                break;
            case InspectedKind::PARAMETER:
                DrawParameterPage(context, inspected.Parameter);
                break;
            case InspectedKind::ENTITY:
            {
                std::vector<Entity> entities;
                for(const Uuid& id : session.GetSelection())
                {
                    if(const Entity entity = scene.FindEntity(id); entity != NullEntity)
                    {
                        entities.push_back(entity);
                    }
                }
                if(entities.empty())
                {
                    ui::emptyState(context, "inspector/empty", ui::Icon::PANEL_PROPERTIES, "Select something in the model tree, the viewport or the diagram.");
                }
                else
                {
                    DrawEntityPage(context, entities);
                }
                break;
            }
            }
        }
        ImGui::End();
    }
}
