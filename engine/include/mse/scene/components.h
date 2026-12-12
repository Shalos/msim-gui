#pragma once

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "mse/core/uuid.h"

// The components of the scene. Each is a plain struct with default values; reflection.cpp lists every field once
// (name, type, unit, range, enable rules, documentation), and everything else - JSON, the binary model, commands,
// validation, later the inspector and Lua - is generated from that table. A field's member type is one of:
// bool, int32_t, double, Vec3, Vec4, Quat, std::string, an enum class with uint8_t values counted from 0, Uuid,
// PropertyList, EntityList.
//
// Conventions: right-handed world, Y up by default; a planar model lives in the XY plane and rotates about Z.
// Angles are radians. Lengths, masses and forces are in the model's own consistent units (SimSettings names them).
namespace mse
{
    // Double precision throughout the scene: model parameters reach the simulation unchanged.
    using Vec3 = glm::dvec3;
    using Vec4 = glm::dvec4;
    using Quat = glm::dquat;
    using Mat4 = glm::dmat4;

    // A named value: a user parameter of expressions (numbers), or a field a script exposes.
    struct Property
    {
        std::string Name;
        std::variant<bool, double, std::string> Value = 0.0;

        friend bool operator==(const Property&, const Property&) = default;
    };
    using PropertyList = std::vector<Property>;
    // An ordered list of references to entities (a block's inputs): identifiers, none of them nil.
    using EntityList = std::vector<Uuid>;

    // The four kinds of model. A field or an enumeration value is marked with the kinds in which it means something.
    using ModeMask = uint8_t;
    inline constexpr ModeMask ModePlanarKinematic = 1;
    inline constexpr ModeMask ModePlanarDynamic = 2;
    inline constexpr ModeMask ModeSpatialKinematic = 4;
    inline constexpr ModeMask ModeSpatialDynamic = 8;
    inline constexpr ModeMask ModePlanar = ModePlanarKinematic | ModePlanarDynamic;
    inline constexpr ModeMask ModeSpatial = ModeSpatialKinematic | ModeSpatialDynamic;
    inline constexpr ModeMask ModeKinematic = ModePlanarKinematic | ModeSpatialKinematic;
    inline constexpr ModeMask ModeDynamic = ModePlanarDynamic | ModeSpatialDynamic;
    inline constexpr ModeMask ModeAll = ModePlanar | ModeSpatial;

    enum class ModelDimension : uint8_t
    {
        PLANAR,
        SPATIAL
    };

    enum class AnalysisType : uint8_t
    {
        KINEMATIC,
        DYNAMIC
    };

    enum class UnitPreset : uint8_t
    {
        CUSTOM,
        IPS,
        FPS,
        MKS,
        MMGS
    };

    enum class AngleUnit : uint8_t
    {
        DEGREES,
        RADIANS
    };

    enum class JointType : uint8_t
    {
        REVOLUTE,
        PRISMATIC,
        FIXED,
        SPHERICAL,
        CYLINDRICAL,
        DISTANCE,
        UNIVERSAL
    };

    enum class DriverCoordinate : uint8_t
    {
        X,
        Y,
        Z,
        PHI,
        E1,
        E2,
        E3
    };

    enum class LightType : uint8_t
    {
        DIRECTIONAL,
        POINT,
        SPOT
    };

    enum class CameraProjection : uint8_t
    {
        PERSPECTIVE,
        ORTHOGRAPHIC
    };

    // SOLID is glTF's "OPAQUE" (written "opaque" in files); the enumerator avoids the macro of that name in the
    // Windows headers.
    enum class AlphaMode : uint8_t
    {
        SOLID,
        MASK,
        BLEND
    };

    enum class Tonemapper : uint8_t
    {
        ACES,
        AGX
    };

    enum class ColliderShape : uint8_t
    {
        SPHERE,
        BOX,
        CAPSULE,
        CYLINDER,
        CONVEX_HULL,
        MESH,
        PLANE
    };

    enum class ColliderResponse : uint8_t
    {
        NONE,
        PENALTY
    };

    enum class VisualMode : uint8_t
    {
        AUTO,
        CUSTOM,
        HIDDEN
    };

    enum class VisualShape : uint8_t
    {
        BOX,
        CYLINDER,
        SPHERE,
        CAPSULE
    };

    // What a signal block computes (docs/architecture.md, "Signal blocks: the list field, the pass, the results file"; mse/scene/blockrules.h has the inputs
    // each kind takes). New kinds are appended: files hold the names.
    enum class BlockKind : uint8_t
    {
        SOURCE,
        CONSTANT,
        PARAMETER,
        GAIN,
        BIAS,
        SUM,
        PRODUCT,
        DIVIDE,
        ABS,
        MIN,
        MAX,
        SATURATION,
        DEAD_ZONE,
        DERIVATIVE,
        INTEGRATOR,
        LOW_PASS,
        EXPRESSION,
        SCOPE,
        ACTUATOR,
        COMBINE,
        STEP,
        RAMP,
        SINE,
        PULSE,
        CLOCK,
        PID,
        RATE_LIMITER,
        RELAY,
        SWITCH,
        UNIT_DELAY,
        TIME_DELAY,
        ZOH,
        SCRIPT,
        FILE_OUTPUT,
        SOCKET_OUTPUT,
        MQTT_OUTPUT,
        ROS2_OUTPUT
    };

    // Wire encoding for external signal output blocks (file_output, ...). New values are appended: files hold names.
    enum class BlockOutputFormat : uint8_t
    {
        CSV,
        TSV,
        JSON_OBJECT,
        JSON_ARRAY,
        BINARY_F64,
        BINARY_F32
    };

    // How an external signal output block reacts to an I/O error during a run.
    enum class BlockIoErrorPolicy : uint8_t
    {
        WARN_DROP,
        FAIL_RUN
    };

    // Transport protocol for BlockKind::SOCKET_OUTPUT.
    enum class SocketProtocol : uint8_t
    {
        UDP,
        TCP_CLIENT
    };

    // Transport protocol for BlockKind::ROS2_OUTPUT.
    enum class Ros2Transport : uint8_t
    {
        ROSBRIDGE,
        UDP_JSON
    };

    // Standard ROS 2 message schema emitted by BlockKind::ROS2_OUTPUT.
    enum class Ros2MessageType : uint8_t
    {
        FLOAT64_MULTI_ARRAY,
        FLOAT64,
        VECTOR3,
        TWIST,
        WRENCH,
        POSE,
        JOINT_STATE,
        IMU
    };

    // Maximum total scalar channels combined by an external signal output block.
    inline constexpr uint32_t MaxOutputChannels = 64;

    // What an actuator block (BlockKind::ACTUATOR) writes into the model (docs/architecture.md, "Actuators"): a
    // component of the force or the torque on a body (world frame, added to the scripts' and the contacts'), one of
    // the values of a spring-damper, or a parameter of the settings. New values are appended: files hold the names.
    enum class ActuatorQuantity : uint8_t
    {
        FORCE_X,
        FORCE_Y,
        FORCE_Z,
        TORQUE_X,
        TORQUE_Y,
        TORQUE_Z,
        SPRING_ACTUATOR_FORCE,
        SPRING_STIFFNESS,
        SPRING_DAMPING,
        PARAMETER
    };

    // Kind of multibody force element (ForceComponent::Type). New values are appended: files hold the names.
    enum class ForceType : uint32_t
    {
        GRAVITY = 0,
        APPLIED_FORCE = 1,
        APPLIED_TORQUE = 2,
        TORSIONAL_SPRING_DAMPER = 3,
        BUSHING = 4,
        DRAG = 5,
        FRICTION = 6
    };

    // Reference frame in which an applied force or torque vector is expressed.
    enum class ForceFrame : uint32_t
    {
        WORLD = 0,
        LOCAL = 1
    };

    // The identity of an entity. References between entities, in files and in commands, use it.
    struct IdComponent
    {
        Uuid Value;
    };

    struct NameComponent
    {
        std::string Name;
    };

    // Position in the hierarchy. Parent is nil for a root. Children are in sibling order. Only Scene changes these.
    struct HierarchyComponent
    {
        Uuid Parent;
        std::vector<Uuid> Children;
    };

    // Relative to the parent (to the world for a root). For an entity with a Body the world transform is the body's
    // initial position and orientation.
    struct TransformComponent
    {
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        Vec3 Scale = Vec3(1.0);
    };

    struct MeshComponent
    {
        std::string Asset;
        int32_t Submesh = -1;
        bool Visible = true;
    };

    struct MaterialComponent
    {
        Vec4 BaseColor = Vec4(1.0);
        std::string BaseColorTexture;
        double Metallic = 0.0;
        double Roughness = 0.5;
        std::string MetallicRoughnessTexture;
        std::string NormalTexture;
        double NormalScale = 1.0;
        std::string OcclusionTexture;
        double OcclusionStrength = 1.0;
        Vec3 Emissive = Vec3(0.0);
        double EmissiveStrength = 1.0;
        std::string EmissiveTexture;
        AlphaMode Alpha = AlphaMode::SOLID;
        double AlphaCutoff = 0.5;
        bool DoubleSided = false;
    };

    struct LightComponent
    {
        LightType Type = LightType::DIRECTIONAL;
        Vec3 Color = Vec3(1.0);
        double Intensity = 1.0;
        double Range = 10.0;
        double InnerConeAngle = 0.5;
        double OuterConeAngle = 0.7;
        bool CastShadows = true;
        double SourceAngle = 0.01;
        double SourceRadius = 0.05;
    };

    struct CameraComponent
    {
        CameraProjection Projection = CameraProjection::PERSPECTIVE;
        double FieldOfView = 0.8;
        double OrthographicSize = 10.0;
        double NearPlane = 0.1;
        double FarPlane = 1000.0;
        bool Primary = false;
    };

    struct EnvironmentComponent
    {
        std::string Hdri;
        double Intensity = 1.0;
        double Rotation = 0.0;
        double Exposure = 0.0;
        Tonemapper Tonemap = Tonemapper::ACES;
        bool SkyVisible = true;
        bool SsaoEnabled = true;
        double SsaoRadius = 0.5;
        double SsaoIntensity = 1.0;
        // Distance from the eye up to which the directional light's shadow cascades reach; 0: automatic.
        double ShadowDistance = 0.0;
    };

    struct BodyComponent
    {
        bool Ground = false;
        double Mass = 1.0;
        Vec3 Inertia = Vec3(1.0);
        Vec3 LinearVelocity = Vec3(0.0);
        Vec3 AngularVelocity = Vec3(0.0);
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
        bool Gravity = true;
        // Planar models: with UseAngle the body starts at exactly Angle (radians about Z, any number of turns)
        // instead of the angle read from the transform's rotation, which is rounded by the conversion from the
        // quaternion and lies between -pi and pi.
        bool UseAngle = false;
        double Angle = 0.0;
    };

    struct JointComponent
    {
        JointType Type = JointType::REVOLUTE;
        Uuid BodyI;
        Uuid BodyJ;
        // Attachment points (entities with an AttachmentPoint below body i and body j): when set, they give Pi, Qi
        // and Pj, Qj in place of the typed vectors (mse/scene/attachment.h).
        Uuid PointI;
        Uuid PointJ;
        Vec3 Pi = Vec3(0.0);
        Vec3 Qi = Vec3(0.0);
        Vec3 Pj = Vec3(0.0);
        Vec3 Qj = Vec3(0.0);
        double Length = 0.0;
    };

    struct DriverComponent
    {
        Uuid Body;
        DriverCoordinate Coordinate = DriverCoordinate::X;
        std::string Expression = "0";
    };

    struct SpringDamperComponent
    {
        Uuid BodyI;
        Uuid BodyJ;
        Uuid PointI;
        Uuid PointJ;
        Vec3 Pi = Vec3(0.0);
        Vec3 Pj = Vec3(0.0);
        double FreeLength = 0.0;
        double Stiffness = 0.0;
        double Damping = 0.0;
        double ActuatorForce = 0.0;
        bool Enabled = true;
    };

    struct PointOfInterestComponent
    {
        Uuid Body;
        Uuid Point;
        Vec3 Position = Vec3(0.0);
    };

    // A named place on a body that joints, spring-dampers and points of interest attach to: an entity below the
    // body's entity (a child, or a descendant of one). Its position in body coordinates is its transform relative
    // to the body; Axis, turned by its rotation relative to the body, is the axis a joint attached here gets
    // (mse/scene/attachment.h). The entity's Name is the label of its pin in the node editor.
    struct AttachmentPointComponent
    {
        Vec3 Axis = Vec3(0.0, 0.0, 1.0);
    };

    // How the mechanism's shapes (mse/render/mechanismshapes.h) draw the entity - a body, joint, spring-damper, point of
    // interest or attachment point: its generated shape (AUTO, Thickness a factor on its thickness), a shape of its
    // own (CUSTOM: Shape of Size at Offset from the entity's place, in the axes of its body), or nothing (HIDDEN).
    // UseColor gives either Color. Only pictures read it: the simulation does not.
    struct VisualComponent
    {
        VisualMode Mode = VisualMode::AUTO;
        VisualShape Shape = VisualShape::BOX;
        Vec3 Size = Vec3(0.1);
        Vec3 Offset = Vec3(0.0);
        bool UseColor = false;
        Vec4 Color = Vec4(0.8, 0.8, 0.8, 1.0);
        double Thickness = 1.0;
        double Opacity = 1.0;
    };

    // A collision shape on an entity (mse/physics). It moves with the nearest entity with a Body on the way up to
    // the root (the entity itself included); without one, or under the ground body, it does not move.
    struct ColliderComponent
    {
        ColliderShape Shape = ColliderShape::BOX;
        Vec3 Size = Vec3(1.0);
        Vec3 Offset = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        std::string Mesh;
        // Colliders A and B are tested against each other only if bit Layer of B is set in A's Mask and bit Layer
        // of A in B's.
        int32_t Layer = 0;
        int32_t Mask = 65535;
        bool CollideConnected = false;
        bool Enabled = true;
        ColliderResponse Response = ColliderResponse::NONE;
        // The contact force of a PENALTY response (mse/sim/contactresponse.h): force per depth and force per
        // depth rate at each contact point, in the model's units. A pair of colliders takes the two values in
        // series, so 0 on either side means no force. 0 by default: a stiffness is a number in the model's units
        // and has to fit the body's mass and the step size, so no default could be right.
        double Stiffness = 0.0;
        double Damping = 0.0;
    };

    struct ScriptComponent
    {
        std::string Asset;
        PropertyList Fields;
        bool Enabled = true;
    };

    // Fields of the entity's components that take the value of a parameter of the settings: Fields maps the key
    // "<Component>.<field>" (or "<Component>.<field>.<x|y|z>", one component of a vector) to the parameter's name
    // (mse/scene/fieldbinding.h). A run writes the parameters' values into the bound fields of its copy of the
    // scene before the model is built (mse/sim/bindings.h); the document keeps its own values.
    struct BindingsComponent
    {
        PropertyList Fields;
    };

    // Most inputs a block takes (the elements of BlockComponent::Inputs).
    inline constexpr uint32_t MaxBlockInputs = 8;
    // Most values of one block's signal (its width; mse/scene/blockwidths.h): the widest property of the signal
    // catalogue has 7 (a spatial body's position), two of them combined 14; also the curves a plot holds.
    inline constexpr uint32_t MaxSignalWidth = 16;

    // A signal block: one per entity; its output is evaluated once per step of a run, after the scripts, and
    // recorded as the channel "block.<name>.value" - a vector of n values as "block.<name>.value1" ... "value<n>"
    // (mse/analysis/blockplan.h, blockrun.h). Inputs are other blocks, in order; a source reads a signal of an entity
    // of the model (Source, Quantity "<property>.<variable>" of the signal catalogue, e.g. "position.x", or a whole
    // property "<property>", a vector); an actuator writes its input into the model (Target, TargetQuantity; a
    // parameter's name in Parameter), held from that step to the next. The other fields are the parameters of the
    // kinds that use them.
    struct BlockComponent
    {
        BlockKind Kind = BlockKind::CONSTANT;
        EntityList Inputs;
        // sum: one '+' or '-' per input; empty: all '+'.
        std::string Signs;
        // The inputs that take one element of a vector: "u<k>" (1-based, input Inputs[k - 1]) -> the element, 1 ...
        // MaxSignalWidth (a number); an input without an entry takes the whole signal (mse/scene/blockwidths.h).
        PropertyList Elements;
        Uuid Source;
        std::string Quantity;
        double Value = 0.0;
        std::string Parameter;
        double Gain = 1.0;
        double Bias = 0.0;
        double Lower = -1.0;
        double Upper = 1.0;
        bool Limited = false;
        double Initial = 0.0;
        double TimeConstant = 1.0;
        std::string Expression = "u1";
        double Span = 0.0;
        Uuid Target;
        ActuatorQuantity TargetQuantity = ActuatorQuantity::FORCE_X;
        double Kp = 1.0;
        double Ki = 0.0;
        double Kd = 0.0;
        double Amplitude = 1.0;
        double Frequency = 1.0;
        double Phase = 0.0;
        double DutyCycle = 0.5;
        double DelayTime = 0.1;
        double SampleTime = 0.05;
        double Threshold = 0.0;
        double OutputLow = 0.0;
        double OutputHigh = 1.0;
        std::string ScriptCode;
        std::string ScriptAsset;
        int32_t OutputWidth = 1;
        // External signal output block fields (file_output, ...): all omitted at default in scene files.
        std::string OutputFields;
        double OutputInterval = 0.0;
        BlockOutputFormat OutputFormat = BlockOutputFormat::CSV;
        bool IncludeTime = true;
        BlockIoErrorPolicy OnError = BlockIoErrorPolicy::WARN_DROP;
        std::string FilePath;
        bool FileAppend = false;
        bool WriteHeader = true;
        bool FlushEachStep = false;
        // Network external output fields (socket_output, ...): all omitted at default in scene files.
        std::string Host = "127.0.0.1";
        int32_t Port = 0;
        SocketProtocol SocketProto = SocketProtocol::UDP;
        std::string Delimiter = "\\n";
        // MQTT / pub-sub output fields (mqtt_output, ros2_output): all omitted at default in scene files.
        std::string Topic = "msim/signals";
        std::string ClientId = "msim";
        int32_t Qos = 0;
        bool Retain = false;
        std::string Username;
        std::string Password;
        // ROS 2 output fields (ros2_output): all omitted at default in scene files.
        Ros2Transport Ros2Proto = Ros2Transport::ROSBRIDGE;
        Ros2MessageType Ros2MsgType = Ros2MessageType::FLOAT64_MULTI_ARRAY;
        std::string FrameId = "world";
    };

    // The entity's node in the node editor: where it stands, in the editor's canvas units (a body's node is 176 wide, an
    // element's 152, a block's 132), while
    // Placed - an entity whose node was not placed by hand has no component, or one with Placed false -, and the
    // fields it shows as input pins although they are not bound (Exposed: key as in BindingsComponent, value true).
    // It is document data of the editor: the simulation does not read it.
    struct NodeLayoutComponent
    {
        double X = 0.0;
        double Y = 0.0;
        bool Placed = true;
        PropertyList Exposed;
        PropertyList Ports;
    };

    // A multibody force element: gravity field or dynamic load between bodies (applied force/torque, torsional
    // spring-damper, 6-DOF bushing, aerodynamic drag, or friction).
    struct ForceComponent
    {
        ForceType Type = ForceType::GRAVITY;
        bool Enabled = true;
        Vec3 Acceleration = Vec3(0.0, -9.81, 0.0);
        Uuid BodyI;
        Uuid BodyJ;
        Uuid PointI;
        Uuid PointJ;
        Vec3 Pi = Vec3(0.0);
        Vec3 Pj = Vec3(0.0);
        ForceFrame Frame = ForceFrame::WORLD;
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
        std::string Expression = "1";
        Vec3 AxisI = Vec3(0.0, 0.0, 1.0);
        double FreeAngle = 0.0;
        double Stiffness = 0.0;
        double Damping = 0.0;
        double ActuatorTorque = 0.0;
        Vec3 TranslationalStiffness = Vec3(0.0);
        Vec3 TranslationalDamping = Vec3(0.0);
        Vec3 RotationalStiffness = Vec3(0.0);
        Vec3 RotationalDamping = Vec3(0.0);
        Vec3 FluidVelocity = Vec3(0.0);
        double LinearDrag = 0.0;
        double QuadraticDrag = 0.0;
        double RotationalLinearDrag = 0.0;
        double RotationalQuadraticDrag = 0.0;
        bool Rotational = true;
        double CoulombForce = 0.0;
        double ViscousDamping = 0.0;
        double TransitionSpeed = 0.01;
    };

    // One per scene (Scene::GetSettings), not attached to an entity.
    struct SimSettings
    {
        ModelDimension Dimension = ModelDimension::PLANAR;
        AnalysisType Analysis = AnalysisType::DYNAMIC;
        double StepSize = 0.01;
        double EndTime = 10.0;
        bool Stabilization = true;
        double Alpha = 10.0;
        double Beta = 10.0;
        double KinematicTolerance = 0.0001;
        Vec3 Gravity = Vec3(0.0, -9.81, 0.0);
        UnitPreset Units = UnitPreset::MKS;
        std::string LengthUnit = "m";
        std::string TimeUnit = "s";
        std::string ForceUnit = "N";
        AngleUnit AngleDisplay = AngleUnit::DEGREES;
        PropertyList Parameters;
    };

    // The model kind the settings select: one bit of ModeAll.
    ModeMask getMode(const SimSettings& settings);

    // The gravitational acceleration and the unit names of a preset (MotionSim's presets; its mm-g-s value of 9.81
    // is corrected to 9810). Returns false for UnitPreset::CUSTOM, which defines none.
    struct UnitPresetValues
    {
        const char* Length = "";
        const char* Time = "";
        const char* Force = "";
        double G = 0.0;
    };
    bool getUnitPresetValues(UnitPreset preset, UnitPresetValues& values);
}
