#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <entt/entity/registry.hpp>

#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/scene/components.h"

// The reflection table of the scene: every component type and every field, described once. Model files, the binary
// model, commands, validation and the generated documentation are driven by it; the inspector and the Lua bindings
// will be. To add a component or a field, change components.h and the table in reflection.cpp, nothing else.
namespace mse
{
    enum class FieldType : uint8_t
    {
        BOOL,
        INT,
        DOUBLE,
        VEC3,
        VEC4,
        QUAT,
        STRING,
        // one of a fixed list of names (FieldInfo::EnumValues)
        ENUM,
        // an identifier that is not a reference (the entity's own)
        UUID,
        // reference to another entity by its identifier; nil is "none"
        ENTITY,
        // reference to an asset: a string that names it (a path relative to the model file)
        ASSET,
        // text of an expression of time (mse/core/expression.h)
        EXPRESSION,
        // ordered list of named values
        PROPERTIES,
        // ordered list of references to other entities by their identifiers (none nil); RequiredComponent applies
        // to every element and MaxLength bounds their number
        ENTITIES
    };

    // "bool", "int", "double", "vec3", "vec4", "quat", "string", "enum", "uuid", "entity", "asset", "expression",
    // "properties", "entities"
    std::string_view getFieldTypeName(FieldType type);

    // What a number measures, so that a user interface can show the unit the model uses. Stored values are always in
    // the model's consistent units, angles in radians.
    enum class UnitKind : uint8_t
    {
        NONE,
        LENGTH,
        ANGLE,
        TIME,
        MASS,
        INERTIA,
        FORCE,
        TORQUE,
        VELOCITY,
        ANGULAR_VELOCITY,
        ACCELERATION,
        STIFFNESS,
        DAMPING,
        COLOR
    };

    // "none", "length", "angle", ... in lower case.
    std::string_view getUnitKindName(UnitKind unit);

    // The value of a field outside its component. The alternative follows the field type: BOOL bool; INT int64_t;
    // DOUBLE double; VEC3, VEC4, QUAT their type; STRING, ASSET, EXPRESSION std::string; ENUM int64_t (the index into
    // EnumValues); UUID, ENTITY Uuid; PROPERTIES PropertyList; ENTITIES EntityList.
    using FieldValue = std::variant<bool, int64_t, double, Vec3, Vec4, Quat, std::string, Uuid, PropertyList, EntityList>;

    // True if both hold the same alternative with the same bits (so 0.0 and -0.0 differ, unlike with ==).
    bool sameFieldValue(const FieldValue& a, const FieldValue& b);

    struct EnumValueInfo
    {
        // as written in files and commands
        const char* Name = "";
        // the model kinds in which the value can be used
        ModeMask Modes = ModeAll;
        // What a user interface shows for it ("Dead zone", "mks: m, N, s"); nullptr: the name with its first letter in
        // upper case and underscores as spaces (getEnumValueLabel). A description, not data: files and commands use
        // Name.
        const char* Label = nullptr;
    };

    // The label of an enumeration value: its Label, else its name with the first letter in upper case and every
    // underscore a space ("convex_hull" -> "Convex hull").
    std::string getEnumValueLabel(const EnumValueInfo& value);

    // Which components of a VEC3 mean something in a planar model (the others are ignored there).
    enum class PlanarUse : uint8_t
    {
        ALL,
        XY,
        Z
    };

    // Whether a field may be bound to a parameter of the settings (the Bindings component), and when a bound value
    // reaches the model: NONE not bindable; START when the run's model is built (a parameter changed during a run
    // does not change it); RUN also when the parameter changes during a run (sim.set_parameter).
    enum class FieldBinding : uint8_t
    {
        NONE,
        START,
        RUN
    };

    // "none", "start", "run"
    std::string_view getFieldBindingName(FieldBinding binding);

    struct FieldInfo
    {
        // Key in files, commands and scripts: lower case with underscores, unique within the component.
        const char* Name = "";
        const char* Doc = "";
        // What a user interface calls the field ("Point on base body"): every field has one, unique within its
        // component (fieldlabel_test). The user interface and the documents show it in place of the key; files,
        // commands and scripts use the key. A description, not data.
        const char* Label = "";
        // The group the field stands under in a user interface ("Points"), one of the component's Groups; nullptr: the
        // component's first group, which has no title. Inside a group the fields stand in table order.
        const char* Group = nullptr;
        // VEC3, VEC4: the labels of the components, comma-separated ("Ixx,Iyy,Izz"); nullptr: x, y, z (and w).
        const char* AxisLabels = nullptr;
        FieldType Type = FieldType::DOUBLE;
        UnitKind Unit = UnitKind::NONE;
        // Range of a DOUBLE or INT and of every component of a VEC3 or VEC4. Infinite where there is no bound.
        double Min = 0.0;
        double Max = 0.0;
        // The bound itself is not allowed (a mass must be greater than 0).
        bool ExclusiveMin = false;
        bool ExclusiveMax = false;
        // Longest value of a STRING, ASSET or EXPRESSION in bytes; most elements of an ENTITIES list.
        uint32_t MaxLength = 0;
        // The value of the field in a default-constructed component.
        FieldValue Default;
        // ENUM: the names, in the order of the enumerators.
        std::span<const EnumValueInfo> EnumValues;
        // The model kinds in which the field means something. Outside them it keeps its value and is ignored.
        ModeMask Modes = ModeAll;
        PlanarUse Planar = PlanarUse::ALL;
        // If set: the field means something only while the BOOL or ENUM field EnableField of the same component has a
        // value whose bit is set in EnableMask (bit = index of the enumeration value; false is bit 0, true bit 1).
        const char* EnableField = nullptr;
        uint64_t EnableMask = 0;
        // If set: in a planar model PlanarEnableMask takes the place of EnableMask (a revolute joint has an axis,
        // and so second points, only in a spatial model).
        bool HasPlanarRule = false;
        uint64_t PlanarEnableMask = 0;
        // A user interface does not show the field among the others: it is set together with something else,
        // through a command of its own (the start angle of a planar body: body.set_angle).
        bool Hidden = false;
        // Set by the scene only (an entity's identifier, its parent): commands refuse to write it.
        bool ReadOnly = false;
        // ENTITY: nil is a validation error.
        bool Required = false;
        // ENTITY, ENTITIES: the component the referenced entity (every element) must have, or nullptr.
        const char* RequiredComponent = nullptr;
        // ENTITY, a point field (Joint.point_i): the body field of the same component whose body the point lies on
        // (body_i). Commands keep the two in step (setting the point writes the body field in the same step of
        // undo; another body clears the point), and validateScene reports a point that is not on that body.
        const char* BodyField = nullptr;
        // If set: the field means nothing while the ENTITY field UnlessSet of the same component holds an entity
        // (the typed pi is replaced by the point of point_i). It is then shown greyed.
        const char* UnlessSet = nullptr;
        // Model files leave the field out while it holds its default, so that a scene that does not use it is
        // written as it was before the field existed (a missing field reads as its default).
        bool OmittedAtDefault = false;
        // DOUBLE, VEC3: whether the field (a VEC3 also by component) may be bound to a parameter (FieldBinding).
        FieldBinding Binding = FieldBinding::NONE;

        // Reads the field of a component of the type the field belongs to.
        FieldValue (*Get)(const void* component) = nullptr;
        // Writes it. The value must hold the alternative of Type (checkFieldValue); returns false otherwise.
        bool (*Set)(void* component, const FieldValue& value) = nullptr;
    };

    struct ComponentInfo
    {
        // Key in files, commands and scripts: "Transform", "Body", ...
        const char* Name = "";
        // What a user interface calls it ("Spring-damper", "Sensor"). A description, not data.
        const char* Label = "";
        // The titled groups of its fields, in the order a user interface shows them, after the first group without a
        // title (FieldInfo::Group nullptr).
        std::vector<const char*> Groups;
        const char* Doc = "";
        // Every entity has it; it cannot be added or removed.
        bool Required = false;
        // The entity's identifier: written as the key "id" of an entity in files instead of among its components.
        bool Key = false;
        // Not attached to an entity: the scene's SimSettings. The storage functions below are null.
        bool Singleton = false;
        std::vector<FieldInfo> Fields;

        // Storage in an EnTT registry, without the type.
        bool (*Has)(const entt::registry& registry, entt::entity entity) = nullptr;
        // nullptr if the entity has no such component.
        void* (*Get)(entt::registry& registry, entt::entity entity) = nullptr;
        const void* (*GetConst)(const entt::registry& registry, entt::entity entity) = nullptr;
        // The existing component, or a new default-constructed one.
        void* (*Emplace)(entt::registry& registry, entt::entity entity) = nullptr;
        void (*Remove)(entt::registry& registry, entt::entity entity) = nullptr;
        // Assigns one component to another of the same type.
        void (*Copy)(const void* from, void* to) = nullptr;
    };

    // All component types: the required ones first (Id, Name, Hierarchy, Transform), SimSettings last. The order is
    // the order of components in files.
    std::span<const ComponentInfo> getComponentTable();
    // nullptr if there is no such component or field.
    const ComponentInfo* findComponent(std::string_view name);
    const FieldInfo* findField(const ComponentInfo& component, std::string_view name);
    // The table entry of SimSettings.
    const ComponentInfo& getSettingsInfo();

    // The label of one component of a VEC3 or VEC4 field (0 x, 1 y, 2 z, 3 w): from AxisLabels, else "x" ... "w".
    std::string getAxisLabel(const FieldInfo& field, uint32_t axis);

    // True if the field means something for this component in this model kind (Modes, EnableField, the planar
    // rule and UnlessSet).
    bool isFieldEnabled(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode);

    // How a user interface shows a field in a model kind.
    enum class FieldUse : uint8_t
    {
        // The field means something: it is edited.
        ENABLED,
        // The field means nothing as things are - in this kind of analysis, or by the field it depends on - but
        // can come to: it is shown greyed.
        DISABLED,
        // The field means nothing in a model of this dimension (Modes, or the planar rule), or is Hidden: it is
        // not shown.
        HIDDEN
    };
    FieldUse getFieldUse(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode);
    // True if the field means nothing because the ENUM field it depends on (EnableField) has a value it is not for:
    // a gain block's limits, a directional light's cone angles. getFieldUse calls such a field DISABLED; a user
    // interface may leave it out (Properties does unless "Show all fields" is on). False for a field that depends on a
    // BOOL, on UnlessSet or on the analysis.
    bool isFieldOfOtherKind(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode);

    // Which components of a VEC3 field a model kind uses: bit 0 x, bit 1 y, bit 2 z (PlanarUse in a planar model,
    // all three in a spatial one).
    uint32_t getUsedAxes(const FieldInfo& field, ModeMask mode);

    // The unit a number of that kind has in a model with these settings, built from the names of the settings'
    // length, time and force units: "m", "m/s", "N m", "N s^2/m" - or "kg" where force, length and time are N, m
    // and s. Angles are "deg" or "rad" as the settings ask angles to be shown; an angular velocity is in radians
    // per time unit. Empty for a number without a unit.
    std::string getUnitLabel(UnitKind unit, const SimSettings& settings);

    // Checks a value against a field. Always: the alternative matches the type, numbers are finite, an enumeration
    // index exists, a quaternion is not zero, strings are valid UTF-8 and not longer than MaxLength, property names
    // are unique and not empty, an entity list has at most MaxLength elements and none is nil. With `checkRange`
    // also Min and Max. Returns false and sets `error`.
    bool checkFieldValue(const FieldInfo& field, const FieldValue& value, bool checkRange, std::string& error);

    // JSON form of a value: BOOL true/false; INT an integer; DOUBLE a number; VEC3 [x, y, z]; VEC4 [x, y, z, w];
    // QUAT [w, x, y, z]; STRING, ASSET, EXPRESSION a string; ENUM the name; UUID, ENTITY the identifier's text or
    // null for nil; PROPERTIES an object of booleans, numbers and strings; ENTITIES an array of identifiers' texts.
    Json fieldValueToJson(const FieldInfo& field, const FieldValue& value);
    // Returns false and sets `error` if the JSON value is not of that form. The result satisfies checkFieldValue
    // without the range.
    bool fieldValueFromJson(const FieldInfo& field, const Json& json, FieldValue& value, std::string& error);

    // All fields of a component as a JSON object, in table order.
    Json componentToJson(const ComponentInfo& component, const void* instance);
    // Sets the fields a JSON object names; the others keep their value. A key that is no field of the component is
    // skipped and named in `unknownKeys`. Returns false and sets `error` ("<field>: <reason>") on a value of the
    // wrong form, leaving the component partly written.
    bool componentFromJson(const ComponentInfo& component, const Json& json, void* instance, std::vector<std::string>& unknownKeys, std::string& error);
}
