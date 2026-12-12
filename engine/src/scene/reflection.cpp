#include "reflection.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <limits>
#include <numbers>
#include <type_traits>

#include "mse/core/asserts.h"
#include "mse/core/expression.h"

namespace mse
{
    namespace
    {
        constexpr double Infinity = std::numeric_limits<double>::infinity();

        // Limits of strings and lists in fields. They bound what a file or a request can make the scene hold per
        // field; none is near what a model needs.
        constexpr uint32_t MaxNameLength = 256;  // entity names, unit names, property names
        constexpr uint32_t MaxStringLength = 4096;  // asset references and other strings
        constexpr uint32_t MaxProperties = 1024;  // entries of a PROPERTIES field

        // A quaternion with a squared norm below this cannot give a rotation (it is normalized where it is used).
        constexpr double MinQuatNormSquared = 1e-24;

        // --- conversion between member types and FieldValue ---

        FieldValue toValue(bool v)
        {
            return v;
        }
        FieldValue toValue(int32_t v)
        {
            return static_cast<int64_t>(v);
        }
        FieldValue toValue(double v)
        {
            return v;
        }
        FieldValue toValue(const Vec3& v)
        {
            return v;
        }
        FieldValue toValue(const Vec4& v)
        {
            return v;
        }
        FieldValue toValue(const Quat& v)
        {
            return v;
        }
        FieldValue toValue(const std::string& v)
        {
            return v;
        }
        FieldValue toValue(const Uuid& v)
        {
            return v;
        }
        FieldValue toValue(const PropertyList& v)
        {
            return v;
        }
        FieldValue toValue(const EntityList& v)
        {
            return v;
        }
        template <typename E>
            requires std::is_enum_v<E>
        FieldValue toValue(E v)
        {
            return static_cast<int64_t>(v);
        }

        template <typename T>
        bool fromValue(const FieldValue& value, T& out)
        {
            if(const T* held = std::get_if<T>(&value))
            {
                out = *held;
                return true;
            }
            return false;
        }
        bool fromValue(const FieldValue& value, int32_t& out)
        {
            const int64_t* held = std::get_if<int64_t>(&value);
            if(held == nullptr || *held < std::numeric_limits<int32_t>::min() || *held > std::numeric_limits<int32_t>::max())
            {
                return false;
            }
            out = static_cast<int32_t>(*held);
            return true;
        }
        template <typename E>
            requires std::is_enum_v<E>
        bool fromValue(const FieldValue& value, E& out)
        {
            const int64_t* held = std::get_if<int64_t>(&value);
            if(held == nullptr || *held < 0 || *held > std::numeric_limits<uint8_t>::max())
            {
                return false;
            }
            out = static_cast<E>(*held);
            return true;
        }

        // The field type a member type stands for unless the table says otherwise (strings and identifiers have
        // several).
        template <typename M>
        constexpr FieldType defaultFieldType()
        {
            if constexpr(std::is_same_v<M, bool>)
                return FieldType::BOOL;
            else if constexpr(std::is_same_v<M, int32_t>)
                return FieldType::INT;
            else if constexpr(std::is_same_v<M, double>)
                return FieldType::DOUBLE;
            else if constexpr(std::is_same_v<M, Vec3>)
                return FieldType::VEC3;
            else if constexpr(std::is_same_v<M, Vec4>)
                return FieldType::VEC4;
            else if constexpr(std::is_same_v<M, Quat>)
                return FieldType::QUAT;
            else if constexpr(std::is_same_v<M, std::string>)
                return FieldType::STRING;
            else if constexpr(std::is_same_v<M, Uuid>)
                return FieldType::ENTITY;
            else if constexpr(std::is_same_v<M, PropertyList>)
                return FieldType::PROPERTIES;
            else if constexpr(std::is_same_v<M, EntityList>)
                return FieldType::ENTITIES;
            else
            {
                static_assert(std::is_enum_v<M>, "a component field has a type the reflection table does not know");
                return FieldType::ENUM;
            }
        }

        template <typename T>
        struct MemberPointer;
        template <typename C, typename M>
        struct MemberPointer<M C::*>
        {
            using Class = C;
            using Type = M;
        };

        // One row of the table, with the modifiers the rows below chain.
        struct Row : FieldInfo
        {
            Row& As(FieldType type)
            {
                Type = type;
                return *this;
            }
            Row& In(UnitKind unit)
            {
                Unit = unit;
                return *this;
            }
            Row& AtLeast(double min)
            {
                Min = min;
                return *this;
            }
            Row& Above(double min)
            {
                Min = min;
                ExclusiveMin = true;
                return *this;
            }
            Row& AtMost(double max)
            {
                Max = max;
                return *this;
            }
            Row& Below(double max)
            {
                Max = max;
                ExclusiveMax = true;
                return *this;
            }
            Row& Length(uint32_t maxLength)
            {
                MaxLength = maxLength;
                return *this;
            }
            Row& Values(std::span<const EnumValueInfo> values)
            {
                EnumValues = values;
                return *this;
            }
            Row& For(ModeMask modes)
            {
                Modes = modes;
                return *this;
            }
            Row& InPlane(PlanarUse planar)
            {
                Planar = planar;
                return *this;
            }
            Row& When(const char* field, uint64_t mask)
            {
                EnableField = field;
                EnableMask = mask;
                return *this;
            }
            Row& WhenPlanar(uint64_t mask)
            {
                HasPlanarRule = true;
                PlanarEnableMask = mask;
                return *this;
            }
            Row& NotShown()
            {
                Hidden = true;
                return *this;
            }
            Row& Fixed()
            {
                ReadOnly = true;
                return *this;
            }
            Row& Needed()
            {
                Required = true;
                return *this;
            }
            Row& Refers(const char* component)
            {
                RequiredComponent = component;
                return *this;
            }
            Row& Fixes(const char* bodyField)
            {
                BodyField = bodyField;
                return *this;
            }
            Row& UnlessSet(const char* pointField)
            {
                FieldInfo::UnlessSet = pointField;
                return *this;
            }
            Row& OmitDefault()
            {
                OmittedAtDefault = true;
                return *this;
            }
            Row& Bindable(FieldBinding binding)
            {
                Binding = binding;
                return *this;
            }
            // what a user interface calls the field, and the group it stands under (nullptr: the first, untitled one)
            Row& Labeled(const char* label, const char* group = nullptr)
            {
                Label = label;
                Group = group;
                return *this;
            }
            Row& Axes(const char* labels)
            {
                AxisLabels = labels;
                return *this;
            }
        };

        // field<&Component::Member>("name", "doc"): type, accessors and default range come from the member.
        template <auto Member>
        Row field(const char* name, const char* doc)
        {
            using C = typename MemberPointer<decltype(Member)>::Class;
            using M = typename MemberPointer<decltype(Member)>::Type;
            Row row;
            row.Name = name;
            row.Doc = doc;
            row.Type = defaultFieldType<M>();
            row.Min = -Infinity;
            row.Max = Infinity;
            if constexpr(std::is_same_v<M, int32_t>)
            {
                row.Min = std::numeric_limits<int32_t>::min();
                row.Max = std::numeric_limits<int32_t>::max();
            }
            if constexpr(std::is_same_v<M, std::string>)
            {
                row.MaxLength = MaxStringLength;
            }
            row.Get = [](const void* component)
            {
                return toValue(static_cast<const C*>(component)->*Member);
            };
            row.Set = [](void* component, const FieldValue& value)
            {
                return fromValue(value, static_cast<C*>(component)->*Member);
            };
            return row;
        }

        // bit of an enumerator, for Row::When
        template <typename E>
        constexpr uint64_t bit(E value)
        {
            return 1ull << static_cast<uint64_t>(value);
        }
        constexpr uint64_t WhenFalse = 1ull;
        constexpr uint64_t WhenTrue = 2ull;

        // component<Type>("Key", "Label", {"Group", ...}, "doc", {rows}): the groups are the titled ones in the order a user
        // interface shows them, after the untitled first group.
        template <typename T>
        ComponentInfo component(const char* name, const char* label, std::initializer_list<const char*> groups, const char* doc, std::initializer_list<Row> rows)
        {
            ComponentInfo info;
            info.Name = name;
            info.Label = label;
            info.Groups = groups;
            info.Doc = doc;
            const T defaults{};
            for(const Row& row : rows)
            {
                FieldInfo fieldInfo = row;
                fieldInfo.Default = fieldInfo.Get(&defaults);
                info.Fields.push_back(std::move(fieldInfo));
            }
            info.Has = [](const entt::registry& registry, entt::entity entity)
            {
                return registry.all_of<T>(entity);
            };
            info.Get = [](entt::registry& registry, entt::entity entity) -> void*
            {
                return registry.try_get<T>(entity);
            };
            info.GetConst = [](const entt::registry& registry, entt::entity entity) -> const void*
            {
                return registry.try_get<T>(entity);
            };
            info.Emplace = [](entt::registry& registry, entt::entity entity) -> void*
            {
                return &registry.get_or_emplace<T>(entity);
            };
            info.Remove = [](entt::registry& registry, entt::entity entity)
            {
                registry.remove<T>(entity);
            };
            info.Copy = [](const void* from, void* to)
            {
                *static_cast<T*>(to) = *static_cast<const T*>(from);
            };
            return info;
        }

        // --- enumerations: names in the order of the enumerators, with the model kinds each value is for ---

        const EnumValueInfo DimensionValues[] = {{"planar", ModeAll}, {"spatial", ModeAll}};
        const EnumValueInfo AnalysisValues[] = {{"kinematic", ModeAll}, {"dynamic", ModeAll}};
        // the presets by what they set (settings.apply_unit_preset)
        const EnumValueInfo UnitPresetValueNames[] = {{"custom", ModeAll}, {"ips", ModeAll, "ips: in, lb, s"}, {"fps", ModeAll, "fps: ft, lb, s"}, {"mks", ModeAll, "mks: m, N, s"}, {"mmgs", ModeAll, "mmgs: mm, N, s"}};
        const EnumValueInfo AngleUnitValues[] = {{"degrees", ModeAll}, {"radians", ModeAll}};
        const EnumValueInfo JointTypeValues[] = {{"revolute", ModeAll}, {"prismatic", ModeAll}, {"fixed", ModeAll}, {"spherical", ModeSpatial}, {"cylindrical", ModeSpatial}, {"distance", ModeSpatial}, {"universal", ModeSpatial}};
        const EnumValueInfo DriverCoordinateValues[] = {{"x", ModeAll}, {"y", ModeAll}, {"z", ModeSpatial}, {"phi", ModePlanar, "Angle (phi)"}, {"e1", ModeSpatial, "Euler parameter e1"}, {"e2", ModeSpatial, "Euler parameter e2"}, {"e3", ModeSpatial, "Euler parameter e3"}};
        const EnumValueInfo LightTypeValues[] = {{"directional", ModeAll}, {"point", ModeAll}, {"spot", ModeAll}};
        const EnumValueInfo ProjectionValues[] = {{"perspective", ModeAll}, {"orthographic", ModeAll}};
        const EnumValueInfo AlphaModeValues[] = {{"opaque", ModeAll}, {"mask", ModeAll}, {"blend", ModeAll}};
        const EnumValueInfo TonemapperValues[] = {{"aces", ModeAll, "ACES"}, {"agx", ModeAll, "AgX"}};
        const EnumValueInfo ColliderShapeValues[] = {{"sphere", ModeAll}, {"box", ModeAll}, {"capsule", ModeAll}, {"cylinder", ModeAll}, {"convex_hull", ModeAll}, {"mesh", ModeAll}, {"plane", ModeAll}};
        const EnumValueInfo ColliderResponseValues[] = {{"none", ModeAll}, {"penalty", ModeDynamic}};
        const EnumValueInfo VisualModeValues[] = {{"auto", ModeAll}, {"custom", ModeAll}, {"hidden", ModeAll}};
        const EnumValueInfo VisualShapeValues[] = {{"box", ModeAll}, {"cylinder", ModeAll}, {"sphere", ModeAll}, {"capsule", ModeAll}};
        const EnumValueInfo BlockKindValues[] = {{"source", ModeAll},
                                                 {"constant", ModeAll},
                                                 {"parameter", ModeAll},
                                                 {"gain", ModeAll},
                                                 {"bias", ModeAll},
                                                 {"sum", ModeAll},
                                                 {"product", ModeAll},
                                                 {"divide", ModeAll},
                                                 {"abs", ModeAll},
                                                 {"min", ModeAll},
                                                 {"max", ModeAll},
                                                 {"saturation", ModeAll},
                                                 {"dead_zone", ModeAll},
                                                 {"derivative", ModeAll},
                                                 {"integrator", ModeAll},
                                                 {"low_pass", ModeAll, "Low-pass"},
                                                 {"expression", ModeAll},
                                                 {"scope", ModeAll},
                                                 {"actuator", ModeAll},
                                                 {"combine", ModeAll},
                                                 {"step", ModeAll, "Step"},
                                                 {"ramp", ModeAll, "Ramp"},
                                                 {"sine", ModeAll, "Sine"},
                                                 {"pulse", ModeAll, "Pulse"},
                                                 {"clock", ModeAll, "Clock"},
                                                 {"pid", ModeAll, "PID"},
                                                 {"rate_limiter", ModeAll, "Rate Limiter"},
                                                 {"relay", ModeAll, "Relay"},
                                                 {"switch", ModeAll, "Switch"},
                                                 {"unit_delay", ModeAll, "Unit Delay"},
                                                 {"time_delay", ModeAll, "Time Delay"},
                                                 {"zoh", ModeAll, "Zero-Order Hold"},
                                                 {"script", ModeAll, "Script"},
                                                 {"file_output", ModeAll, "File output"},
                                                 {"socket_output", ModeAll, "TCP/UDP output"},
                                                 {"mqtt_output", ModeAll, "MQTT output"},
                                                 {"ros2_output", ModeAll, "ROS 2 output"}};
        const EnumValueInfo BlockOutputFormatValues[] = {{"csv", ModeAll, "CSV"},
                                                         {"tsv", ModeAll, "TSV"},
                                                         {"json_object", ModeAll, "JSON object"},
                                                         {"json_array", ModeAll, "JSON array"},
                                                         {"binary_f64", ModeAll, "Binary float64"},
                                                         {"binary_f32", ModeAll, "Binary float32"}};
        const EnumValueInfo BlockIoErrorPolicyValues[] = {{"warn_drop", ModeAll, "Warn and drop"},
                                                          {"fail_run", ModeAll, "Fail run"}};
        const EnumValueInfo SocketProtocolValues[] = {{"udp", ModeAll, "UDP"},
                                                      {"tcp_client", ModeAll, "TCP client"}};
        const EnumValueInfo Ros2TransportValues[] = {{"rosbridge", ModeAll, "Rosbridge WebSocket"},
                                                     {"udp_json", ModeAll, "UDP JSON"}};
        const EnumValueInfo Ros2MessageTypeValues[] = {{"float64_multi_array", ModeAll, "Float64MultiArray"},
                                                       {"float64", ModeAll, "Float64"},
                                                       {"vector3", ModeAll, "Vector3"},
                                                       {"twist", ModeAll, "Twist"},
                                                       {"wrench", ModeAll, "Wrench"},
                                                       {"pose", ModeAll, "Pose"},
                                                       {"joint_state", ModeAll, "JointState"},
                                                       {"imu", ModeAll, "Imu"}};
        // a planar model's bodies take forces in x and y and a torque about z
        const EnumValueInfo ActuatorQuantityValues[] = {{"force_x", ModeAll}, {"force_y", ModeAll}, {"force_z", ModeSpatial}, {"torque_x", ModeSpatial}, {"torque_y", ModeSpatial}, {"torque_z", ModeAll}, {"spring_actuator_force", ModeAll}, {"spring_stiffness", ModeAll}, {"spring_damping", ModeAll}, {"parameter", ModeAll}};
        const EnumValueInfo ForceTypeValues[] = {{"gravity", ModeAll, "Gravity"}, {"applied_force", ModeAll, "Applied force"}, {"applied_torque", ModeAll, "Applied torque"}, {"torsional_spring_damper", ModeAll, "Torsional spring-damper"}, {"bushing", ModeAll, "Bushing"}, {"drag", ModeAll, "Aerodynamic drag"}, {"friction", ModeAll, "Friction"}};
        const EnumValueInfo ForceFrameValues[] = {{"world", ModeAll, "World"}, {"local", ModeAll, "Local"}};

        // The largest step msim-core accepts (its Simulation::SetStepSize).
        constexpr double MaxStepSize = 4294967.0;

        std::vector<ComponentInfo> buildTable()
        {
            std::vector<ComponentInfo> table;

            ComponentInfo id = component<IdComponent>("Id", "Identity", {}, "The entity's identifier. References between entities use it; it never changes.",
                                                      {
                                                          field<&IdComponent::Value>("uuid", "The identifier.").As(FieldType::UUID).Fixed().Labeled("Identifier"),
                                                      });
            id.Required = true;
            id.Key = true;
            table.push_back(std::move(id));

            ComponentInfo name = component<NameComponent>("Name", "Name", {}, "The entity's name. Names need not be unique.",
                                                          {
                                                              field<&NameComponent::Name>("name", "Shown in the hierarchy; commands also accept it in place of the identifier while it is unique.").Length(MaxNameLength).Labeled("Name"),
                                                          });
            name.Required = true;
            table.push_back(std::move(name));

            ComponentInfo hierarchy = component<HierarchyComponent>("Hierarchy", "Identity", {}, "The entity's place in the hierarchy. Changed with the hierarchy commands.",
                                                                    {
                                                                        field<&HierarchyComponent::Parent>("parent", "The parent entity, or null for a root.").Fixed().Labeled("Parent"),
                                                                    });
            hierarchy.Required = true;
            table.push_back(std::move(hierarchy));

            ComponentInfo transform = component<TransformComponent>("Transform", "Transform", {}, "Position, orientation and scale relative to the parent. For an entity with a Body the world transform is the body's initial position and orientation.",
                                                                    {
                                                                        field<&TransformComponent::Position>("position", "Position relative to the parent.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).Labeled("Position"),
                                                                        field<&TransformComponent::Rotation>("rotation", "Orientation relative to the parent as a quaternion [w, x, y, z]. It need not be normalized (it is where it is used) but must not be zero. A planar model uses the rotation about Z.").Labeled("Rotation"),
                                                                        field<&TransformComponent::Scale>("scale", "Scale relative to the parent. Affects what is drawn; it reaches the simulation only through attachment points (a point's position on its body is scaled by the body's scale and the scales in between).").Labeled("Scale"),
                                                                    });
            transform.Required = true;
            table.push_back(std::move(transform));

            table.push_back(component<MeshComponent>("Mesh", "Mesh", {}, "A mesh drawn at the entity's transform.",
                                                     {
                                                         field<&MeshComponent::Asset>("asset", "The model that holds the mesh: the path of a glTF file (.gltf, .glb) relative to the model file, or 'primitive:<name>' for a generated shape (sphere, box, cylinder, capsule, plane, arrow, axis_triad, spring_coil).").As(FieldType::ASSET).Labeled("Mesh file"),
                                                         field<&MeshComponent::Submesh>("submesh", "Index of the part of the asset to draw; -1 draws all parts.").AtLeast(-1.0).Labeled("Part"),
                                                         field<&MeshComponent::Visible>("visible", "Whether the mesh is drawn.").Labeled("Visible"),
                                                     }));

            table.push_back(component<MaterialComponent>("Material", "Material", {"Colour", "Surface", "Emission", "Transparency", "Textures"}, "Physically based material (metallic-roughness) of the entity's mesh.",
                                                         {
                                                             field<&MaterialComponent::BaseColor>("base_color", "Base color and opacity [r, g, b, a], linear.").In(UnitKind::COLOR).AtLeast(0.0).AtMost(1.0).Labeled("Base colour", "Colour"),
                                                             field<&MaterialComponent::BaseColorTexture>("base_color_texture", "Texture multiplied with the base color (sRGB): the path of an image file (.png, .jpg) relative to the model file, or '<glTF file>#texture<N>' for texture N of a glTF file with its sampler. The other textures are named the same way.").As(FieldType::ASSET).Labeled("Base colour texture", "Textures"),
                                                             field<&MaterialComponent::Metallic>("metallic", "0 dielectric, 1 metal.").AtLeast(0.0).AtMost(1.0).Labeled("Metallic", "Surface"),
                                                             field<&MaterialComponent::Roughness>("roughness", "0 mirror, 1 fully rough. Values below 0.045 are drawn as 0.045.").AtLeast(0.0).AtMost(1.0).Labeled("Roughness", "Surface"),
                                                             field<&MaterialComponent::MetallicRoughnessTexture>("metallic_roughness_texture", "Texture with roughness in G and metallic in B (linear), multiplied with the two factors.").As(FieldType::ASSET).Labeled("Metallic-roughness texture", "Textures"),
                                                             field<&MaterialComponent::NormalTexture>("normal_texture", "Tangent-space normal map (linear; green points up in the image, as in glTF).").As(FieldType::ASSET).Labeled("Normal map", "Textures"),
                                                             field<&MaterialComponent::NormalScale>("normal_scale", "Factor on the normal map's x and y.").Labeled("Normal map strength", "Textures"),
                                                             field<&MaterialComponent::OcclusionTexture>("occlusion_texture", "Ambient occlusion in R (linear); it dims the ambient light only.").As(FieldType::ASSET).Labeled("Occlusion texture", "Textures"),
                                                             field<&MaterialComponent::OcclusionStrength>("occlusion_strength", "Strength of the occlusion texture.").AtLeast(0.0).AtMost(1.0).Labeled("Occlusion strength", "Textures"),
                                                             field<&MaterialComponent::Emissive>("emissive", "Emitted color [r, g, b], linear.").In(UnitKind::COLOR).AtLeast(0.0).Labeled("Emission colour", "Emission"),
                                                             field<&MaterialComponent::EmissiveStrength>("emissive_strength", "Factor on the emitted color.").AtLeast(0.0).Labeled("Emission strength", "Emission"),
                                                             field<&MaterialComponent::EmissiveTexture>("emissive_texture", "Texture multiplied with the emitted color (sRGB).").As(FieldType::ASSET).Labeled("Emission texture", "Textures"),
                                                             field<&MaterialComponent::Alpha>("alpha_mode", "How opacity (the alpha of base color, texture and vertex color) is used: opaque ignores it, mask cuts at alpha_cutoff, blend mixes the surface over what is behind it.").Values(AlphaModeValues).Labeled("Opacity mode", "Transparency"),
                                                             field<&MaterialComponent::AlphaCutoff>("alpha_cutoff", "Opacity below which a masked surface is not drawn.").AtLeast(0.0).AtMost(1.0).When("alpha_mode", bit(AlphaMode::MASK)).Labeled("Opacity cut-off", "Transparency"),
                                                             field<&MaterialComponent::DoubleSided>("double_sided", "Draw both sides of the surface; the back is shaded with the normal turned over.").Labeled("Double-sided", "Surface"),
                                                         }));

            table.push_back(component<LightComponent>("Light", "Light", {"Shadows"}, "A light source. It shines along the entity's -Z axis (directional and spot).",
                                                      {
                                                          field<&LightComponent::Type>("type", "Kind of light.").Values(LightTypeValues).Labeled("Type"),
                                                          field<&LightComponent::Color>("color", "Color [r, g, b], linear.").In(UnitKind::COLOR).AtLeast(0.0).Labeled("Colour"),
                                                          field<&LightComponent::Intensity>("intensity", "Brightness: for a directional light the irradiance on a surface that faces it (lux in photometric terms); for a point or spot light the intensity, which gives the irradiance when divided by the squared distance (candela).").AtLeast(0.0).Labeled("Intensity"),
                                                          field<&LightComponent::Range>("range", "Distance at which the light ends; 0: no limit, the light only falls off with the square of the distance.").In(UnitKind::LENGTH).AtLeast(0.0).When("type", bit(LightType::POINT) | bit(LightType::SPOT)).Labeled("Range"),
                                                          field<&LightComponent::InnerConeAngle>("inner_cone_angle", "Half angle of the cone of full brightness.").In(UnitKind::ANGLE).AtLeast(0.0).AtMost(std::numbers::pi / 2).When("type", bit(LightType::SPOT)).Labeled("Inner cone angle"),
                                                          field<&LightComponent::OuterConeAngle>("outer_cone_angle", "Half angle at which the light ends.").In(UnitKind::ANGLE).AtLeast(0.0).AtMost(std::numbers::pi / 2).When("type", bit(LightType::SPOT)).Labeled("Outer cone angle"),
                                                          field<&LightComponent::CastShadows>("cast_shadows", "Whether the light casts shadows. The first directional light of the scene that does and the first four spot lights that do get shadow maps; point lights cast no shadows.").When("type", bit(LightType::DIRECTIONAL) | bit(LightType::SPOT)).Labeled("Cast shadows", "Shadows"),
                                                          field<&LightComponent::SourceAngle>("source_angle", "Half angle under which the source of a directional light is seen (the sun: 0.0047). Its shadows get softer with the distance from what casts them; 0: sharp shadows.").In(UnitKind::ANGLE).AtLeast(0.0).AtMost(0.5).When("type", bit(LightType::DIRECTIONAL)).Labeled("Sun size (half angle)", "Shadows"),
                                                          field<&LightComponent::SourceRadius>("source_radius", "Radius of the source of a spot light. Its shadows get softer with the distance from what casts them; 0: sharp shadows.").In(UnitKind::LENGTH).AtLeast(0.0).When("type", bit(LightType::SPOT)).Labeled("Source radius", "Shadows"),
                                                      }));

            table.push_back(component<CameraComponent>("Camera", "Camera", {}, "A camera looking along the entity's -Z axis with +Y up.",
                                                       {
                                                           field<&CameraComponent::Projection>("projection", "Kind of projection.").Values(ProjectionValues).Labeled("Projection"),
                                                           field<&CameraComponent::FieldOfView>("field_of_view", "Vertical field of view.").In(UnitKind::ANGLE).Above(0.0).Below(std::numbers::pi).When("projection", bit(CameraProjection::PERSPECTIVE)).Labeled("Field of view"),
                                                           field<&CameraComponent::OrthographicSize>("orthographic_size", "Height of the view volume.").In(UnitKind::LENGTH).Above(0.0).When("projection", bit(CameraProjection::ORTHOGRAPHIC)).Labeled("View height"),
                                                           field<&CameraComponent::NearPlane>("near_plane", "Distance of the near plane.").In(UnitKind::LENGTH).Above(0.0).Labeled("Near plane"),
                                                           field<&CameraComponent::FarPlane>("far_plane", "Distance of the far plane.").In(UnitKind::LENGTH).Above(0.0).Labeled("Far plane"),
                                                           field<&CameraComponent::Primary>("primary", "The camera the scene is looked through; without a primary camera it is the first camera of the scene, without any a view that frames the scene.").Labeled("Primary camera"),
                                                       }));

            table.push_back(component<EnvironmentComponent>("Environment", "Environment", {"Lighting", "Picture", "Ambient occlusion", "Shadows"}, "Image-based lighting, sky and post-processing of the scene.",
                                                            {
                                                                field<&EnvironmentComponent::Hdri>("hdri", "Equirectangular HDR image (Radiance .hdr) that lights the scene and is its sky. Empty: a uniform grey environment and no sky.").As(FieldType::ASSET).Labeled("Panorama (HDR)", "Lighting"),
                                                                field<&EnvironmentComponent::Intensity>("intensity", "Factor on the environment's radiance: its light on the scene and the sky.").AtLeast(0.0).Labeled("Intensity", "Lighting"),
                                                                field<&EnvironmentComponent::Rotation>("rotation", "Rotation of the environment about the up axis (+Y), counter-clockwise seen from above.").In(UnitKind::ANGLE).Labeled("Rotation", "Lighting"),
                                                                field<&EnvironmentComponent::Exposure>("exposure", "Exposure in stops applied before tonemapping: the picture is brighter by a factor of 2 per stop.").Labeled("Exposure", "Picture"),
                                                                field<&EnvironmentComponent::Tonemap>("tonemapper", "Tonemapping curve from scene radiance to the display: ACES (Hill's fit) or AgX.").Values(TonemapperValues).Labeled("Tone mapping", "Picture"),
                                                                field<&EnvironmentComponent::SkyVisible>("sky_visible", "Draw the environment as the background where nothing else is drawn.").Labeled("Show sky", "Picture"),
                                                                field<&EnvironmentComponent::SsaoEnabled>("ssao_enabled", "Screen-space ambient occlusion: corners and contacts receive less of the environment's light. Light sources are not affected.").Labeled("Ambient occlusion", "Ambient occlusion"),
                                                                field<&EnvironmentComponent::SsaoRadius>("ssao_radius", "Distance within which surfaces occlude each other.").In(UnitKind::LENGTH).Above(0.0).When("ssao_enabled", WhenTrue).Labeled("Occlusion radius", "Ambient occlusion"),
                                                                field<&EnvironmentComponent::SsaoIntensity>("ssao_intensity", "Strength of the occlusion: the exponent on the visible part of the surroundings (0: none, 1: as computed, more: darker).").AtLeast(0.0).When("ssao_enabled", WhenTrue).Labeled("Occlusion strength", "Ambient occlusion"),
                                                                field<&EnvironmentComponent::ShadowDistance>("shadow_distance", "Distance from the eye, along the view, up to which the shadow cascades of the directional light reach; 0: automatic, from the nearest to the farthest thing that casts shadows. Set it when a large ground spreads the cascades thin.").In(UnitKind::LENGTH).AtLeast(0.0).Labeled("Shadow distance", "Shadows"),
                                                            }));

            table.push_back(component<BodyComponent>("Body", "Body", {"Mass properties", "Initial state", "Loads"}, "A rigid body of the simulation. Its initial position and orientation are the entity's world transform.",
                                                     {
                                                         field<&BodyComponent::Ground>("ground", "The body is the fixed ground: it does not move, and its mass properties are not used. A model has exactly one.").Labeled("Fixed ground"),
                                                         field<&BodyComponent::Mass>("mass", "Mass of the body. A kinematic model uses the mass properties and forces only for the reactions and the drivers' efforts.").In(UnitKind::MASS).Above(0.0).When("ground", WhenFalse).Bindable(FieldBinding::START).Labeled("Mass", "Mass properties"),
                                                         field<&BodyComponent::Inertia>("inertia", "Principal moments of inertia about the body's axes [Ixx, Iyy, Izz]. A planar model uses Izz.").In(UnitKind::INERTIA).Above(0.0).InPlane(PlanarUse::Z).When("ground", WhenFalse).Bindable(FieldBinding::START).Labeled("Moments of inertia", "Mass properties").Axes("Ixx,Iyy,Izz"),
                                                         field<&BodyComponent::LinearVelocity>("linear_velocity", "Initial velocity of the body's origin, world frame.").In(UnitKind::VELOCITY).For(ModeDynamic).InPlane(PlanarUse::XY).When("ground", WhenFalse).Bindable(FieldBinding::START).Labeled("Initial velocity", "Initial state"),
                                                         field<&BodyComponent::AngularVelocity>("angular_velocity", "Initial angular velocity: in the body's own coordinates in a spatial model, about Z in a planar one.").In(UnitKind::ANGULAR_VELOCITY).For(ModeDynamic).InPlane(PlanarUse::Z).When("ground", WhenFalse).Bindable(FieldBinding::START).Labeled("Initial angular velocity", "Initial state"),
                                                         field<&BodyComponent::Force>("force", "Constant force at the body's origin, world frame. Gravity is added separately.").In(UnitKind::FORCE).InPlane(PlanarUse::XY).When("ground", WhenFalse).Bindable(FieldBinding::RUN).Labeled("Applied force", "Loads"),
                                                         field<&BodyComponent::Torque>("torque", "Constant torque, world frame (about Z in a planar model).").In(UnitKind::TORQUE).InPlane(PlanarUse::Z).When("ground", WhenFalse).Bindable(FieldBinding::RUN).Labeled("Applied torque", "Loads"),
                                                         field<&BodyComponent::Gravity>("gravity", "Whether the weight (mass times the settings' gravity) acts on the body.").When("ground", WhenFalse).Labeled("Weight", "Loads"),
                                                         field<&BodyComponent::UseAngle>("use_angle", "Planar model: start the body at the angle of the field angle instead of the angle of the transform's rotation, which lies between -pi and pi and is rounded by the conversion.").For(ModePlanar).NotShown().Labeled("Exact start angle", "Initial state"),
                                                         field<&BodyComponent::Angle>("angle", "Planar model: the body's angle about Z at the start, any number of turns. Keep the transform's rotation at the same angle.").In(UnitKind::ANGLE).For(ModePlanar).When("use_angle", WhenTrue).NotShown().Bindable(FieldBinding::START).Labeled("Start angle", "Initial state"),
                                                     }));

            constexpr uint64_t JointsWithPoints = bit(JointType::REVOLUTE) | bit(JointType::PRISMATIC) | bit(JointType::SPHERICAL) | bit(JointType::CYLINDRICAL) | bit(JointType::DISTANCE) | bit(JointType::UNIVERSAL);
            constexpr uint64_t JointsWithAxes = bit(JointType::REVOLUTE) | bit(JointType::PRISMATIC) | bit(JointType::CYLINDRICAL) | bit(JointType::UNIVERSAL);
            table.push_back(component<JointComponent>("Joint", "Joint", {"Bodies", "Points"}, "A joint between two bodies. Points are in the coordinates of their body.",
                                                      {
                                                          field<&JointComponent::Type>("type", "Kind of joint. A planar model has revolute, prismatic and fixed joints. A fixed joint holds body i where it is defined; its body j must be the ground.").Values(JointTypeValues).Labeled("Type"),
                                                          field<&JointComponent::BodyI>("body_i", "First body.").Needed().Refers("Body").Labeled("Base body", "Bodies"),
                                                          field<&JointComponent::BodyJ>("body_j", "Second body.").Needed().Refers("Body").Labeled("Follower body", "Bodies"),
                                                          field<&JointComponent::PointI>("point_i", "Attachment point on body i: when set, it gives pi (its position on the body) and qi (pi minus its axis) in place of the typed vectors.").Refers("AttachmentPoint").Fixes("body_i").OmitDefault().When("type", JointsWithPoints).Labeled("Attachment point on base", "Bodies"),
                                                          field<&JointComponent::PointJ>("point_j", "Attachment point on body j: when set, it gives pj and qj in place of the typed vectors.").Refers("AttachmentPoint").Fixes("body_j").OmitDefault().When("type", JointsWithPoints).Labeled("Attachment point on follower", "Bodies"),
                                                          field<&JointComponent::Pi>("pi", "Joint point on body i.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", JointsWithPoints).UnlessSet("point_i").Labeled("Point on base body", "Points"),
                                                          field<&JointComponent::Qi>("qi", "Second point on body i; with pi it gives the joint axis on body i (the axis points from qi to pi). Not used by a planar revolute joint.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", JointsWithAxes).WhenPlanar(bit(JointType::PRISMATIC)).UnlessSet("point_i").Labeled("Axis point on base body", "Points"),
                                                          field<&JointComponent::Pj>("pj", "Joint point on body j.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", JointsWithPoints).UnlessSet("point_j").Labeled("Point on follower body", "Points"),
                                                          field<&JointComponent::Qj>("qj", "Second point on body j; with pj it gives the joint axis on body j (the axis points from qj to pj). Not used by a planar revolute joint.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", JointsWithAxes).WhenPlanar(bit(JointType::PRISMATIC)).UnlessSet("point_j").Labeled("Axis point on follower body", "Points"),
                                                          field<&JointComponent::Length>("length", "Distance the joint keeps between pi and pj.").In(UnitKind::LENGTH).AtLeast(0.0).For(ModeSpatial).When("type", bit(JointType::DISTANCE)).Bindable(FieldBinding::START).Labeled("Distance"),
                                                      }));

            table.push_back(component<DriverComponent>("Driver", "Driver", {}, "Prescribes one coordinate of a body as a function of time.",
                                                       {
                                                           field<&DriverComponent::Body>("body", "The driven body.").Needed().Refers("Body").Labeled("Driven body"),
                                                           field<&DriverComponent::Coordinate>("coordinate", "The driven coordinate: x, y and phi (rotation about Z) in a planar model; x, y, z and the Euler parameters e1, e2, e3 in a spatial one.").Values(DriverCoordinateValues).Labeled("Driven coordinate"),
                                                           field<&DriverComponent::Expression>("expression", "The coordinate as an expression of t; its first and second derivative are computed from it. May use the parameters of the settings.").As(FieldType::EXPRESSION).Length(ExpressionMaxLength).Labeled("Motion f(t)"),
                                                       }));

            table.push_back(component<SpringDamperComponent>("SpringDamper", "Spring-damper", {"Ends", "Properties"}, "A spring, damper and actuator along the line between a point on each of two bodies. A kinematic model uses it only for the reactions and the drivers' efforts.",
                                                             {
                                                                 field<&SpringDamperComponent::BodyI>("body_i", "First body.").Needed().Refers("Body").Labeled("First body", "Ends"),
                                                                 field<&SpringDamperComponent::BodyJ>("body_j", "Second body.").Needed().Refers("Body").Labeled("Second body", "Ends"),
                                                                 field<&SpringDamperComponent::PointI>("point_i", "Attachment point on body i: when set, its position on the body takes the place of pi.").Refers("AttachmentPoint").Fixes("body_i").OmitDefault().Labeled("Attachment point on first body", "Ends"),
                                                                 field<&SpringDamperComponent::PointJ>("point_j", "Attachment point on body j: when set, its position on the body takes the place of pj.").Refers("AttachmentPoint").Fixes("body_j").OmitDefault().Labeled("Attachment point on second body", "Ends"),
                                                                 field<&SpringDamperComponent::Pi>("pi", "Attachment point on body i, body coordinates.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).UnlessSet("point_i").Labeled("Point on first body", "Ends"),
                                                                 field<&SpringDamperComponent::Pj>("pj", "Attachment point on body j, body coordinates.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).UnlessSet("point_j").Labeled("Point on second body", "Ends"),
                                                                 field<&SpringDamperComponent::FreeLength>("free_length", "Length at which the spring exerts no force.").In(UnitKind::LENGTH).AtLeast(0.0).Bindable(FieldBinding::RUN).Labeled("Free length", "Properties"),
                                                                 field<&SpringDamperComponent::Stiffness>("stiffness", "Spring stiffness.").In(UnitKind::STIFFNESS).AtLeast(0.0).Bindable(FieldBinding::RUN).Labeled("Stiffness", "Properties"),
                                                                 field<&SpringDamperComponent::Damping>("damping", "Damping coefficient.").In(UnitKind::DAMPING).AtLeast(0.0).Bindable(FieldBinding::RUN).Labeled("Damping", "Properties"),
                                                                 field<&SpringDamperComponent::ActuatorForce>("actuator_force", "Constant force along the line; positive pushes the points apart.").In(UnitKind::FORCE).Bindable(FieldBinding::RUN).Labeled("Actuator force", "Properties"),
                                                                 field<&SpringDamperComponent::Enabled>("enabled", "A disabled element is left out of the model.").Labeled("Enabled"),
                                                             }));

            table.push_back(component<PointOfInterestComponent>("PointOfInterest", "Sensor", {}, "A point fixed to a body whose position, velocity and acceleration are reported.",
                                                                {
                                                                    field<&PointOfInterestComponent::Body>("body", "The body the point belongs to.").Needed().Refers("Body").Labeled("Body"),
                                                                    field<&PointOfInterestComponent::Point>("point", "Attachment point on the body: when set, its position on the body takes the place of position.").Refers("AttachmentPoint").Fixes("body").OmitDefault().Labeled("Attachment point"),
                                                                    field<&PointOfInterestComponent::Position>("position", "The point in body coordinates.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).UnlessSet("point").Labeled("Position on the body"),
                                                                }));

            table.push_back(component<AttachmentPointComponent>("AttachmentPoint", "Attachment point", {}, "A place on a body that joints, spring-dampers and points of interest attach to (their point fields). The entity lies below the body's entity - a child, or a descendant of one - and its position on the body is its transform relative to the body. Its name labels its pin on the body's node.",
                                                                {
                                                                    field<&AttachmentPointComponent::Axis>("axis", "The axis a joint attached here gets, in the point's own frame (turned by its rotation relative to the body): the joint's second point is the point minus the axis. Its length is used as it is (msim-core scales rows of the joint by it). Not used by spring-dampers and points of interest.").In(UnitKind::LENGTH).Labeled("Joint axis"),
                                                                }));

            table.push_back(component<VisualComponent>("Visual", "Shape", {"Custom shape", "Colour"}, "How the mechanism's shapes in the viewport and the exported program draw the entity - a body, joint, spring-damper, point of interest or attachment point: its generated shape, a shape of its own, or nothing. Only pictures read it; the simulation does not.",
                                                       {
                                                           field<&VisualComponent::Mode>("mode", "auto: the generated shape; custom: the shape given below; hidden: nothing is drawn for this entity (the shapes of other entities stay).").Values(VisualModeValues).Labeled("Shape"),
                                                           field<&VisualComponent::Shape>("shape", "The custom shape. A cylinder and a capsule lie along the Y axis of the shape's frame.").Values(VisualShapeValues).When("mode", bit(VisualMode::CUSTOM)).Labeled("Custom shape", "Custom shape"),
                                                           field<&VisualComponent::Size>("size", "The custom shape's size in model units: a box's edges [x, y, z]; a cylinder's and a capsule's diameter (x) and whole length (y); a sphere's diameter (x).").In(UnitKind::LENGTH).AtLeast(0.0).When("mode", bit(VisualMode::CUSTOM)).Labeled("Size", "Custom shape"),
                                                           field<&VisualComponent::Offset>("offset", "Where the custom shape's centre is, from the entity's place - a body's origin, a joint's or spring-damper's point on body i, the point of a point of interest or an attachment point - in the axes of that body (for revolute, prismatic and cylindrical joints, the custom shape aligns its Y axis with the joint axis).").In(UnitKind::LENGTH).When("mode", bit(VisualMode::CUSTOM)).Labeled("Offset", "Custom shape"),
                                                           field<&VisualComponent::UseColor>("use_color", "Draw the entity's shapes in the color below instead of the color of their kind.").When("mode", bit(VisualMode::AUTO) | bit(VisualMode::CUSTOM)).Labeled("Own colour", "Colour"),
                                                           field<&VisualComponent::Color>("color", "Base color [r, g, b, a], linear RGB (opacity controls transparency; a is not used).").In(UnitKind::COLOR).AtLeast(0.0).AtMost(1.0).When("use_color", WhenTrue).Labeled("Colour", "Colour"),
                                                           field<&VisualComponent::Thickness>("thickness", "Factor on the generated shape's thickness: a body's bars, plates and blocks and the ground's anchors across, a joint's radius and size, a coil's and a ball's radius. Lengths that the geometry gives (a bar's, a coil's) stay.").Above(0.0).When("mode", bit(VisualMode::AUTO)).Labeled("Thickness factor"),
                                                           field<&VisualComponent::Opacity>("opacity", "Opacity of the simplified shape (0 hides it, 1 is opaque).").AtLeast(0.0).AtMost(1.0).OmitDefault().When("mode", bit(VisualMode::AUTO) | bit(VisualMode::CUSTOM)).Labeled("Opacity", "Colour"),
                                                       }));

            table.push_back(component<ColliderComponent>("Collider", "Collider", {"Shape", "Filtering", "Response"}, "A collision shape attached to the entity. It moves with the nearest entity with a Body on the way up to the root; without one, or under the ground body, it is fixed.",
                                                         {
                                                             field<&ColliderComponent::Shape>("shape", "Kind of shape.").Values(ColliderShapeValues).Labeled("Shape", "Shape"),
                                                             field<&ColliderComponent::Size>("size", "Size of the shape, before the entity's scale: half extents of a box; radius in x of a sphere; radius in x and half height in y of a cylinder (axis Y); radius in x and half height of the cylindrical part in y of a capsule (axis Y; half height 0 is a sphere). A component that is used must be greater than 0.").In(UnitKind::LENGTH).AtLeast(0.0).When("shape", bit(ColliderShape::SPHERE) | bit(ColliderShape::BOX) | bit(ColliderShape::CAPSULE) | bit(ColliderShape::CYLINDER)).Labeled("Size", "Shape"),
                                                             field<&ColliderComponent::Offset>("offset", "Position of the shape's origin relative to the entity, in the entity's axes (scaled with the entity).").In(UnitKind::LENGTH).Labeled("Offset", "Shape"),
                                                             field<&ColliderComponent::Rotation>("rotation", "Orientation of the shape relative to the entity as a quaternion [w, x, y, z]. It need not be normalized but must not be zero.").Labeled("Rotation", "Shape"),
                                                             field<&ColliderComponent::Mesh>("mesh", "Mesh asset of a convex hull or mesh shape, named like the asset of a Mesh component; all its parts are used, in the entity's coordinates. A convex hull is the hull of the vertices (at most 256 of them are kept); a mesh is the surface of the triangles, solid on no side.").As(FieldType::ASSET).When("shape", bit(ColliderShape::CONVEX_HULL) | bit(ColliderShape::MESH)).Labeled("Mesh file", "Shape"),
                                                             field<&ColliderComponent::Layer>("layer", "Collision layer of the shape, 0 to 15.").AtLeast(0.0).AtMost(15.0).Labeled("Layer", "Filtering"),
                                                             field<&ColliderComponent::Mask>("mask", "The layers the shape collides with, 0 to 65535: bit i (value 2^i) stands for layer i. Two shapes are tested only if each has the other's layer in its mask.").AtLeast(0.0).AtMost(65535.0).Labeled("Collides with layers", "Filtering"),
                                                             field<&ColliderComponent::CollideConnected>("collide_connected", "Whether the shape is tested against shapes of a body that a joint connects with its own body. Both shapes must say so; by default jointed bodies do not collide.").Labeled("Collide with jointed bodies", "Filtering"),
                                                             field<&ColliderComponent::Enabled>("enabled", "A disabled collider is not part of the collision world.").Labeled("Enabled", "Filtering"),
                                                             field<&ColliderComponent::Response>("response", "What a contact does: none reports events only; penalty also applies a contact force between this shape and every shape that says penalty too (dynamic models only; a shape with none is a sensor).").Values(ColliderResponseValues).Labeled("Response", "Response"),
                                                             field<&ColliderComponent::Stiffness>("stiffness", "Contact stiffness of a penalty response: force per depth of the overlap at each contact point (a ball has one, a box up to four). The two shapes of a contact act in series (ka kb / (ka + kb)), so 0 on either side gives no spring force. Keep sqrt(stiffness / mass of the body) times the step size at or below 0.2; a run warns above it.").In(UnitKind::STIFFNESS).AtLeast(0.0).For(ModeDynamic).When("response", bit(ColliderResponse::PENALTY)).Labeled("Contact stiffness", "Response"),
                                                             field<&ColliderComponent::Damping>("damping", "Contact damping of a penalty response: force per rate at which the overlap deepens, at each contact point. The two shapes of a contact act in series, so 0 on either side gives no damping force. The contact never pulls: the force is cut off at 0. Keep damping times the step size over the mass of the body at or below 0.1; a run warns above it.").In(UnitKind::DAMPING).AtLeast(0.0).For(ModeDynamic).When("response", bit(ColliderResponse::PENALTY)).Labeled("Contact damping", "Response"),
                                                         }));

            table.push_back(component<ScriptComponent>("Script", "Script", {}, "A script that runs with the entity.",
                                                       {
                                                           field<&ScriptComponent::Asset>("asset", "The script file.").As(FieldType::ASSET).Labeled("Script file"),
                                                           field<&ScriptComponent::Fields>("fields", "Values the script exposes, by name.").Labeled("Script values"),
                                                           field<&ScriptComponent::Enabled>("enabled", "A disabled script does not run.").Labeled("Enabled"),
                                                       }));

            table.push_back(component<BindingsComponent>("Bindings", "Bound fields", {}, "Fields of the entity's components that take the value of a parameter of the settings. A run writes the parameter's value into each bound field of its copy of the scene before the model is built, so the model is the one with those values typed; a field whose binding is run also follows the parameter when sim.set_parameter changes it during a run. The document keeps the fields' own values (used again once a field is unbound).",
                                                         {
                                                             field<&BindingsComponent::Fields>("fields", "Key: the bound field, \"<Component>.<field>\" of a component of this entity (\"SpringDamper.stiffness\"), or \"<Component>.<field>.<x|y|z>\" for one component of a vector (\"Body.force.x\"); the field must be bindable (the Binding column of these tables). Value: the name of a number parameter of SimSettings.parameters. A vector is bound whole or by component, not both.").Labeled("Bound fields"),
                                                         }));

            // the kinds that take each field (docs/architecture.md, "Signal blocks: the list field, the pass, the results file")
            constexpr uint64_t AllBlockKinds = (bit(BlockKind::ROS2_OUTPUT) << 1) - 1;
            constexpr uint64_t ExternalOutputBlocks = bit(BlockKind::FILE_OUTPUT) | bit(BlockKind::SOCKET_OUTPUT) | bit(BlockKind::MQTT_OUTPUT) | bit(BlockKind::ROS2_OUTPUT);
            constexpr uint64_t FormattedOutputBlocks = bit(BlockKind::FILE_OUTPUT) | bit(BlockKind::SOCKET_OUTPUT) | bit(BlockKind::MQTT_OUTPUT);
            constexpr uint64_t NetworkOutputBlocks = bit(BlockKind::SOCKET_OUTPUT) | bit(BlockKind::MQTT_OUTPUT) | bit(BlockKind::ROS2_OUTPUT);
            constexpr uint64_t TopicOutputBlocks = bit(BlockKind::MQTT_OUTPUT) | bit(BlockKind::ROS2_OUTPUT);
            constexpr uint64_t BlockGenerators = bit(BlockKind::SOURCE) | bit(BlockKind::CONSTANT) | bit(BlockKind::PARAMETER) | bit(BlockKind::STEP) | bit(BlockKind::RAMP) | bit(BlockKind::SINE) | bit(BlockKind::PULSE) | bit(BlockKind::CLOCK);
            constexpr uint64_t BlocksWithInputs = AllBlockKinds & ~BlockGenerators;
            constexpr uint64_t BlocksWithLimits = bit(BlockKind::SATURATION) | bit(BlockKind::DEAD_ZONE) | bit(BlockKind::INTEGRATOR) | bit(BlockKind::PID) | bit(BlockKind::RATE_LIMITER) | bit(BlockKind::RELAY);
            constexpr uint64_t BlocksWithInitial = bit(BlockKind::INTEGRATOR) | bit(BlockKind::LOW_PASS) | bit(BlockKind::STEP) | bit(BlockKind::RAMP) | bit(BlockKind::PID) | bit(BlockKind::RATE_LIMITER) | bit(BlockKind::UNIT_DELAY) | bit(BlockKind::TIME_DELAY);
            table.push_back(component<BlockComponent>("Block", "Signal block", {"Inputs", "Parameters", "Output"}, "A signal block: one per entity, named by the entity's name. A run evaluates every block once per step after the scripts (and at its start), in the order of their links, and records each output as the channel block.<name>.value (a vector of n values: block.<name>.value1 ... value<n>), which plots, the CSV export and the frequency analysis take like any signal; a scope shows its inputs as a plot tab. A loop of links needs a delaying block (integrator, low_pass, unit_delay or time_delay) on it. Blocks read the model; only an actuator acts on it: its input, written into a body's force or torque, a spring-damper's value or a parameter after every pass, acts from that state to the next step (held, like a script's force).",
                                                      {
                                                          field<&BlockComponent::Kind>("kind", "What the block computes from its inputs u1, u2, ... (h the step size, n the step): source - a signal of an entity at the state; constant - value; parameter - the parameter's current value; gain - gain * u1; bias - u1 + bias; sum - the signed inputs, left to right; product, min, max - over the inputs, left to right; divide - u1 / u2; abs - |u1|; saturation - u1 clamped to [lower, upper]; dead_zone - u1 minus that; derivative - (u1(n) - u1(n-1)) / h, 0 at the start; integrator - x(n), x(0) = initial, x(n+1) = x(n) + h u1(n) (clamped to [lower, upper] when limited); low_pass - x(n), x(0) = initial, x(n+1) = x(n) + h / (time_constant + h) (u1(n) - x(n)); expression - the expression of u1 ... u8, t and the parameters; scope - no output: its inputs are a plot tab; actuator - no output: u1 is written into the model (target, target_quantity); combine - the values of its inputs one after the other, a vector as wide as their widths together (at most 16); step - initial for t < delay_time, else amplitude; ramp - initial for t < delay_time, else initial + gain * (t - delay_time); sine - bias + amplitude * sin(2 pi frequency t + phase); pulse - periodic square wave of frequency, duty_cycle, delay_time, amplitude and bias; clock - simulation time t; pid - PID controller with kp, ki, kd, derivative filter time_constant, clamping to [lower, upper] and anti-windup; rate_limiter - limits slew rate to [lower, upper] per second; relay - hysteresis switch between output_low and output_high at lower and upper thresholds; switch - passes u1 if u2 >= threshold else u3; unit_delay - one-step delay starting at initial; time_delay - continuous transport delay of delay_time starting at initial; zoh - zero-order hold sampling every sample_time; script - sandboxed Lua signal block running step(t, dt, u, state) with optional init(state) and fixed output_width; file_output - no output: streams its combined inputs to a file on disk in CSV, TSV, JSON or binary framing; socket_output - no output: streams its combined inputs over non-blocking UDP or TCP client sockets; mqtt_output - no output: publishes its combined inputs to an OASIS MQTT 3.1.1 broker; ros2_output - no output: publishes its combined inputs as typed ROS 2 messages over rosbridge v2 WebSocket or UDP JSON. A block whose input is a vector computes each element by its formula on that element of the input (an input of one value goes into every element; the parameters are the same for every element).").Values(BlockKindValues).Labeled("Kind"),
                                                          field<&BlockComponent::Inputs>("inputs", "The blocks whose outputs are the inputs u1, u2, ..., in order: one for gain, bias, abs, saturation, dead_zone, derivative, integrator, low_pass, actuator, pid, rate_limiter, relay, unit_delay, time_delay and zoh; two for divide; three for switch (u1 true, u2 condition, u3 false); one to eight for sum, product, min, max, expression, scope, combine, file_output, socket_output, mqtt_output and ros2_output; zero to eight for script. A block may appear more than once.").Refers("Block").Length(MaxBlockInputs).When("kind", BlocksWithInputs).Labeled("Inputs", "Inputs"),
                                                          field<&BlockComponent::Signs>("signs", "One + or - per input, in order; empty: every input is added.").Length(64).When("kind", bit(BlockKind::SUM)).Labeled("Signs", "Inputs"),
                                                          field<&BlockComponent::Elements>("elements", "The inputs that take one element of a vector signal: key \"u<k>\" (the input u<k>, k = 1 ... the number of inputs), value the element, a whole number 1 ... 16 (1-based); an input without an entry takes the whole signal of the block it names. A block of width 1 has the one element 1. Written in the order u1, u2, ...; Properties edits it through each input's element choice.").Length(MaxBlockInputs).OmitDefault().NotShown().When("kind", BlocksWithInputs).Labeled("Elements taken", "Inputs"),
                                                          field<&BlockComponent::Source>("source", "The entity whose signal the block reads: a body, a joint, a driver, a spring-damper or a point of interest of the model.").Needed().When("kind", bit(BlockKind::SOURCE)).Labeled("Source", "Inputs"),
                                                          field<&BlockComponent::Quantity>("quantity", "Which of the entity's signals: \"<property>.<variable>\" of its signal name (docs/results-format.md, Signals), e.g. \"position.x\", \"spring_damper.force\", \"point_velocity.y\" - one value; or a whole property, \"<property>\", e.g. \"position\" - a vector of its variables in their order (x, y, phi).").Length(64).When("kind", bit(BlockKind::SOURCE)).Labeled("Signal", "Inputs"),
                                                          field<&BlockComponent::Value>("value", "The constant's value.").When("kind", bit(BlockKind::CONSTANT)).Labeled("Value", "Parameters"),
                                                          field<&BlockComponent::Parameter>("parameter", "The name of a number parameter of the settings: a parameter block gives its current value (sim.set_parameter changes it during a run); an actuator whose target_quantity is parameter sets it.").Length(64).When("kind", bit(BlockKind::PARAMETER) | bit(BlockKind::ACTUATOR)).Labeled("Parameter", "Parameters"),
                                                          field<&BlockComponent::Gain>("gain", "The factor (for ramp: the slope per unit time).").When("kind", bit(BlockKind::GAIN) | bit(BlockKind::RAMP)).Labeled("Gain", "Parameters"),
                                                          field<&BlockComponent::Bias>("bias", "What is added (for sine and pulse: the DC offset).").When("kind", bit(BlockKind::BIAS) | bit(BlockKind::SINE) | bit(BlockKind::PULSE)).Labeled("Offset", "Parameters"),
                                                          field<&BlockComponent::Lower>("lower", "The lower limit of a saturation, dead zone, limited integrator, PID output clamp, rate limiter falling rate, or relay switch-off threshold.").When("kind", BlocksWithLimits).Labeled("Lower limit", "Parameters"),
                                                          field<&BlockComponent::Upper>("upper", "The upper limit (or relay switch-on threshold); not below lower.").When("kind", BlocksWithLimits).Labeled("Upper limit", "Parameters"),
                                                          field<&BlockComponent::Limited>("limited", "The integrator's state is kept within [lower, upper].").When("kind", bit(BlockKind::INTEGRATOR)).Labeled("Limit the state", "Parameters"),
                                                          field<&BlockComponent::Initial>("initial", "The initial value or state at the start (before delay_time for step and ramp, initial integral term for pid).").When("kind", BlocksWithInitial).Labeled("Initial value", "Parameters"),
                                                          field<&BlockComponent::TimeConstant>("time_constant", "The low-pass filter's time constant (above 0), or the PID derivative filter's time constant (0 for unfiltered derivative).").In(UnitKind::TIME).AtLeast(0.0).When("kind", bit(BlockKind::LOW_PASS) | bit(BlockKind::PID)).Labeled("Time constant", "Parameters"),
                                                          field<&BlockComponent::Expression>("expression", "The output as an expression of the inputs u1 ... u8 (as many as there are), the time t and the parameters of the settings, with the functions of driver expressions.").Length(ExpressionMaxLength).When("kind", bit(BlockKind::EXPRESSION)).Labeled("Expression", "Parameters"),
                                                          field<&BlockComponent::Span>("span", "Seconds before the current time that the scope's tab shows; 0: the whole run.").In(UnitKind::TIME).AtLeast(0.0).When("kind", bit(BlockKind::SCOPE)).Labeled("Time span", "Parameters"),
                                                          field<&BlockComponent::Target>("target", "The entity an actuator acts on: a body (not the ground) for a force or torque component, a spring-damper for one of its values; unused for a parameter.").OmitDefault().When("kind", bit(BlockKind::ACTUATOR)).Labeled("Target", "Output"),
                                                          field<&BlockComponent::TargetQuantity>("target_quantity", "What an actuator writes its input into: force_x, force_y, force_z, torque_x, torque_y, torque_z - that component of the body's force or torque (world frame), added to its own, the contacts' and the scripts' (several actuators on one body add up); spring_actuator_force, spring_stiffness, spring_damping - that value of the spring-damper; parameter - the parameter named by parameter, with the drivers and the run-bound fields that use it (sim.set_parameter). A kinematic model takes no force or torque.").Values(ActuatorQuantityValues).OmitDefault().When("kind", bit(BlockKind::ACTUATOR)).Labeled("Target quantity", "Output"),
                                                          field<&BlockComponent::Kp>("kp", "Proportional gain of a PID controller.").OmitDefault().When("kind", bit(BlockKind::PID)).Labeled("Proportional gain", "Parameters"),
                                                          field<&BlockComponent::Ki>("ki", "Integral gain of a PID controller.").OmitDefault().When("kind", bit(BlockKind::PID)).Labeled("Integral gain", "Parameters"),
                                                          field<&BlockComponent::Kd>("kd", "Derivative gain of a PID controller.").OmitDefault().When("kind", bit(BlockKind::PID)).Labeled("Derivative gain", "Parameters"),
                                                          field<&BlockComponent::Amplitude>("amplitude", "Final value of a step, or peak amplitude of a sine or pulse wave.").OmitDefault().When("kind", bit(BlockKind::STEP) | bit(BlockKind::SINE) | bit(BlockKind::PULSE)).Labeled("Amplitude", "Parameters"),
                                                          field<&BlockComponent::Frequency>("frequency", "Oscillation frequency in hertz (cycles per unit time), above 0.").Above(0.0).OmitDefault().When("kind", bit(BlockKind::SINE) | bit(BlockKind::PULSE)).Labeled("Frequency", "Parameters"),
                                                          field<&BlockComponent::Phase>("phase", "Phase offset of a sine wave in radians.").In(UnitKind::ANGLE).OmitDefault().When("kind", bit(BlockKind::SINE)).Labeled("Phase", "Parameters"),
                                                          field<&BlockComponent::DutyCycle>("duty_cycle", "Fraction of each pulse period spent high, from 0 to 1.").AtLeast(0.0).AtMost(1.0).OmitDefault().When("kind", bit(BlockKind::PULSE)).Labeled("Duty cycle", "Parameters"),
                                                          field<&BlockComponent::DelayTime>("delay_time", "Start delay of a step, ramp or pulse, or transport delay duration of a time_delay block.").In(UnitKind::TIME).AtLeast(0.0).OmitDefault().When("kind", bit(BlockKind::STEP) | bit(BlockKind::RAMP) | bit(BlockKind::PULSE) | bit(BlockKind::TIME_DELAY)).Labeled("Delay time", "Parameters"),
                                                          field<&BlockComponent::SampleTime>("sample_time", "Sampling period of a zero-order hold, above 0.").In(UnitKind::TIME).Above(0.0).OmitDefault().When("kind", bit(BlockKind::ZOH)).Labeled("Sample time", "Parameters"),
                                                          field<&BlockComponent::Threshold>("threshold", "Condition threshold of a switch: passes u1 when u2 >= threshold, else u3.").OmitDefault().When("kind", bit(BlockKind::SWITCH)).Labeled("Threshold", "Parameters"),
                                                          field<&BlockComponent::OutputLow>("output_low", "Output of a relay when switched off.").OmitDefault().When("kind", bit(BlockKind::RELAY)).Labeled("Output low", "Parameters"),
                                                          field<&BlockComponent::OutputHigh>("output_high", "Output of a relay when switched on.").OmitDefault().When("kind", bit(BlockKind::RELAY)).Labeled("Output high", "Parameters"),
                                                          field<&BlockComponent::ScriptCode>("script_code", "Inline Lua script defining step(t, dt, u, state) and optional init(state).").Length(16384).OmitDefault().When("kind", bit(BlockKind::SCRIPT)).Labeled("Script code", "Parameters"),
                                                          field<&BlockComponent::ScriptAsset>("script_asset", "Path to a Lua script file defining step(t, dt, u, state) and optional init(state).").As(FieldType::ASSET).OmitDefault().When("kind", bit(BlockKind::SCRIPT)).Labeled("Script file", "Parameters"),
                                                          field<&BlockComponent::OutputWidth>("output_width", "Number of scalar output elements returned by step (1 to 16).").AtLeast(1.0).AtMost(static_cast<double>(MaxSignalWidth)).OmitDefault().When("kind", bit(BlockKind::SCRIPT)).Labeled("Output width", "Output"),
                                                          field<&BlockComponent::OutputFields>("output_fields", "Optional comma-separated channel names overriding the inferred input labels for CSV/TSV headers, JSON object keys, and ROS 2 JointState names.").Length(1024).OmitDefault().When("kind", ExternalOutputBlocks).Labeled("Field names", "Output"),
                                                          field<&BlockComponent::OutputInterval>("output_interval", "Minimum simulated time between emitted samples (0 emits every step).").In(UnitKind::TIME).AtLeast(0.0).AtMost(1e6).OmitDefault().When("kind", ExternalOutputBlocks).Labeled("Output interval", "Output"),
                                                          field<&BlockComponent::OutputFormat>("output_format", "Wire format written by an external signal output block: csv, tsv, json_object, json_array, binary_f64 or binary_f32.").Values(BlockOutputFormatValues).OmitDefault().When("kind", FormattedOutputBlocks).Labeled("Output format", "Output"),
                                                          field<&BlockComponent::IncludeTime>("include_time", "Whether to include the simulation time t in each emitted record.").OmitDefault().When("kind", FormattedOutputBlocks).Labeled("Include time", "Output"),
                                                          field<&BlockComponent::OnError>("on_error", "How to react to a runtime I/O error: warn_drop logs once and drops samples, fail_run stops the simulation as failed.").Values(BlockIoErrorPolicyValues).OmitDefault().When("kind", ExternalOutputBlocks).Labeled("On error", "Output"),
                                                          field<&BlockComponent::FilePath>("file_path", "Destination file path for file_output (relative to the document directory, or absolute when not sandboxed).").Length(512).OmitDefault().When("kind", bit(BlockKind::FILE_OUTPUT)).Labeled("File path", "Output"),
                                                          field<&BlockComponent::FileAppend>("file_append", "Whether file_output appends to an existing file instead of truncating it at run start.").OmitDefault().When("kind", bit(BlockKind::FILE_OUTPUT)).Labeled("Append", "Output"),
                                                          field<&BlockComponent::WriteHeader>("write_header", "Whether file_output writes a header line at the top of a new CSV or TSV file.").OmitDefault().When("kind", bit(BlockKind::FILE_OUTPUT)).Labeled("Write header", "Output"),
                                                          field<&BlockComponent::FlushEachStep>("flush_each_step", "Whether file_output flushes the file stream after every emitted sample.").OmitDefault().When("kind", bit(BlockKind::FILE_OUTPUT)).Labeled("Flush each step", "Output"),
                                                          field<&BlockComponent::Host>("host", "Remote hostname or IP address for network output blocks.").Length(256).OmitDefault().When("kind", NetworkOutputBlocks).Labeled("Host", "Output"),
                                                          field<&BlockComponent::Port>("port", "Remote port number (0 uses the protocol default: 9000 TCP/UDP, 1883 MQTT, 9090 ROS 2).").AtLeast(0.0).AtMost(65535.0).OmitDefault().When("kind", NetworkOutputBlocks).Labeled("Port", "Output"),
                                                          field<&BlockComponent::SocketProto>("socket_protocol", "Transport protocol for socket_output: udp or tcp_client.").Values(SocketProtocolValues).OmitDefault().When("kind", bit(BlockKind::SOCKET_OUTPUT)).Labeled("Transport", "Output"),
                                                          field<&BlockComponent::Delimiter>("delimiter", "Appended to text frames (supports \\n, \\r, \\t, \\\\); ignored for binary formats.").Length(64).OmitDefault().When("kind", bit(BlockKind::SOCKET_OUTPUT)).Labeled("Message delimiter", "Output"),
                                                          field<&BlockComponent::Topic>("topic", "Publish topic path (MQTT publish topics must not contain wildcards '+' or '#'; ROS 2 topics are prefixed with '/' if omitted).").Length(256).OmitDefault().When("kind", TopicOutputBlocks).Labeled("Topic", "Output"),
                                                          field<&BlockComponent::ClientId>("client_id", "Client identifier sent in the MQTT CONNECT packet.").Length(128).OmitDefault().When("kind", bit(BlockKind::MQTT_OUTPUT)).Labeled("Client ID", "Output"),
                                                          field<&BlockComponent::Qos>("qos", "MQTT Quality of Service level: 0 (at most once) or 1 (at least once).").AtLeast(0.0).AtMost(1.0).OmitDefault().When("kind", bit(BlockKind::MQTT_OUTPUT)).Labeled("QoS", "Output"),
                                                          field<&BlockComponent::Retain>("retain", "Whether the MQTT broker retains the last published message for new subscribers.").OmitDefault().When("kind", bit(BlockKind::MQTT_OUTPUT)).Labeled("Retain", "Output"),
                                                          field<&BlockComponent::Username>("username", "Optional MQTT broker username.").Length(128).OmitDefault().When("kind", bit(BlockKind::MQTT_OUTPUT)).Labeled("Username", "Output"),
                                                          field<&BlockComponent::Password>("password", "Optional MQTT broker password (stored in plain text in .msim scene files; masked in the inspector).").Length(128).OmitDefault().When("kind", bit(BlockKind::MQTT_OUTPUT)).Labeled("Password", "Output"),
                                                          field<&BlockComponent::Ros2Proto>("ros2_transport", "Transport for ros2_output: rosbridge (RFC 6455 WebSocket rosbridge v2) or udp_json (lightweight UDP JSON envelope).").Values(Ros2TransportValues).OmitDefault().When("kind", bit(BlockKind::ROS2_OUTPUT)).Labeled("ROS 2 transport", "Output"),
                                                          field<&BlockComponent::Ros2MsgType>("ros2_message_type", "ROS 2 message schema: float64_multi_array (1..64 ch), float64 (1 ch), vector3 (3 ch), twist (6 ch), wrench (6 ch), pose (7 ch, scalar-first [x, y, z, qw, qx, qy, qz] matching spatial Body.position), joint_state (1..64 ch), or imu (10 ch, scalar-first [qw, qx, qy, qz, wx, wy, wz, ax, ay, az]).").Values(Ros2MessageTypeValues).OmitDefault().When("kind", bit(BlockKind::ROS2_OUTPUT)).Labeled("ROS 2 message", "Output"),
                                                          field<&BlockComponent::FrameId>("frame_id", "ROS 2 std_msgs/Header frame_id used by JointState and Imu messages.").Length(128).OmitDefault().When("kind", bit(BlockKind::ROS2_OUTPUT)).Labeled("Frame ID", "Output"),
                                                      }));

            table.push_back(component<NodeLayoutComponent>("NodeLayout", "Diagram position", {}, "The entity's node in the node editor: where it stands, if it was placed by hand (the others are placed by the automatic layout), the fields it shows as input pins without a binding, and the ports it shows without a link. The simulation does not read it.",
                                                           {
                                                               field<&NodeLayoutComponent::X>("x", "Horizontal position of the node's top left corner, in canvas units (a body's node is 176 wide, a joint's, spring-damper's, driver's or sensor's 152, a block's 132, a parameter's 120).").Labeled("Diagram x"),
                                                               field<&NodeLayoutComponent::Y>("y", "Vertical position of the node's top left corner, downwards, in canvas units.").Labeled("Diagram y"),
                                                               field<&NodeLayoutComponent::Placed>("placed", "True: the node stands at x, y. False: the automatic layout places it (the component holds exposed fields only).").OmitDefault().Labeled("Placed by hand"),
                                                               field<&NodeLayoutComponent::Exposed>("exposed", "Fields the node shows as input pins although they are not bound: key as in Bindings.fields, value true. A bound field is a pin either way.").OmitDefault().Labeled("Fields shown as pins"),
                                                               field<&NodeLayoutComponent::Ports>("ports", "Ports the node shows without a link (a port with a link is shown either way): a block's element output \"out[<e>]\" and a mechanism node's signal port \"signal/<property>\" or \"signal/<property>.<variable>\" with the value true, a block's whole output \"out\" with false where it is hidden. Written by node.show_port in the node's port order; an entry for a port the node does not have is ignored.").OmitDefault().Labeled("Ports shown"),
                                                           }));

            constexpr uint64_t NonGravityForces = bit(ForceType::APPLIED_FORCE) | bit(ForceType::APPLIED_TORQUE) | bit(ForceType::TORSIONAL_SPRING_DAMPER) | bit(ForceType::BUSHING) | bit(ForceType::DRAG) | bit(ForceType::FRICTION);
            constexpr uint64_t TwoBodyOptionalForces = bit(ForceType::APPLIED_FORCE) | bit(ForceType::APPLIED_TORQUE) | bit(ForceType::TORSIONAL_SPRING_DAMPER) | bit(ForceType::BUSHING) | bit(ForceType::FRICTION);
            constexpr uint64_t PointIForces = bit(ForceType::APPLIED_FORCE) | bit(ForceType::BUSHING) | bit(ForceType::DRAG);
            constexpr uint64_t PointJForces = bit(ForceType::APPLIED_FORCE) | bit(ForceType::BUSHING);
            constexpr uint64_t AppliedForces = bit(ForceType::APPLIED_FORCE) | bit(ForceType::APPLIED_TORQUE);
            constexpr uint64_t AxisForces = bit(ForceType::TORSIONAL_SPRING_DAMPER) | bit(ForceType::FRICTION);
            table.push_back(component<ForceComponent>("Force", "Force", {"Gravity", "Bodies", "Attachments", "Load", "Properties", "Stiffness & damping", "Drag", "Friction", "State"}, "A multibody force element: gravity field or dynamic load acting on one or two bodies (applied force or torque, torsional spring-damper, 6-DOF bushing, aerodynamic drag, or friction).",
                                                      {
                                                          field<&ForceComponent::Type>("type", "Kind of force element.").Values(ForceTypeValues).Labeled("Type"),
                                                          field<&ForceComponent::Enabled>("enabled", "A disabled force element exerts no load.").Labeled("Enabled", "State"),
                                                          field<&ForceComponent::Acceleration>("acceleration", "Gravitational acceleration vector in the world frame. When one or more Gravity force entities exist, enabled ones sum and replace SimSettings.gravity.").In(UnitKind::ACCELERATION).InPlane(PlanarUse::XY).When("type", bit(ForceType::GRAVITY)).Bindable(FieldBinding::START).Labeled("Acceleration", "Gravity"),
                                                          field<&ForceComponent::BodyI>("body_i", "Action body on which the force or torque acts (for torsional spring-damper and bushing, the base body).").Needed().Refers("Body").When("type", NonGravityForces).Labeled("Action body", "Bodies"),
                                                          field<&ForceComponent::BodyJ>("body_j", "Optional reaction body receiving equal and opposite reaction (required for torsional spring-damper and bushing; for friction, unset means ground).").Refers("Body").When("type", TwoBodyOptionalForces).Labeled("Reaction body", "Bodies"),
                                                          field<&ForceComponent::PointI>("point_i", "Attachment point on the action body: when set, its position on the body takes the place of pi.").Refers("AttachmentPoint").Fixes("body_i").OmitDefault().When("type", PointIForces).Labeled("Attachment point on action body", "Attachments"),
                                                          field<&ForceComponent::PointJ>("point_j", "Attachment point on the reaction body: when set, its position on the body takes the place of pj.").Refers("AttachmentPoint").Fixes("body_j").OmitDefault().When("type", PointJForces).Labeled("Attachment point on reaction body", "Attachments"),
                                                          field<&ForceComponent::Pi>("pi", "Application point on the action body, in body coordinates.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", PointIForces).UnlessSet("point_i").Labeled("Point on action body", "Attachments"),
                                                          field<&ForceComponent::Pj>("pj", "Application point on the reaction body, in body coordinates.").In(UnitKind::LENGTH).InPlane(PlanarUse::XY).When("type", PointJForces).UnlessSet("point_j").Labeled("Point on reaction body", "Attachments"),
                                                          field<&ForceComponent::Frame>("frame", "Reference frame in which the applied force or torque vector is expressed: world or body-local (rotates with body_i).").Values(ForceFrameValues).When("type", AppliedForces).Labeled("Reference frame", "Load"),
                                                          field<&ForceComponent::Force>("force", "Base force vector multiplied by expression f(t).").In(UnitKind::FORCE).InPlane(PlanarUse::XY).When("type", bit(ForceType::APPLIED_FORCE)).Bindable(FieldBinding::START).Labeled("Force", "Load"),
                                                          field<&ForceComponent::Torque>("torque", "Base torque vector multiplied by expression f(t).").In(UnitKind::TORQUE).InPlane(PlanarUse::Z).When("type", bit(ForceType::APPLIED_TORQUE)).Bindable(FieldBinding::START).Labeled("Torque", "Load"),
                                                          field<&ForceComponent::Expression>("expression", "Scalar time multiplier f(t) applied to the force or torque vector; may use the parameters of the settings.").As(FieldType::EXPRESSION).Length(ExpressionMaxLength).OmitDefault().When("type", AppliedForces).Labeled("Time scale f(t)", "Load"),
                                                          field<&ForceComponent::AxisI>("axis_i", "Action axis in the local frame of body_i (rotation axis for torsional spring-damper or rotational friction, sliding axis for translational friction; planar rotational elements always use +Z).").InPlane(PlanarUse::XY).When("type", AxisForces).Labeled("Action axis", "Properties"),
                                                          field<&ForceComponent::FreeAngle>("free_angle", "Unloaded relative angle about the action axis, in radians.").In(UnitKind::ANGLE).When("type", bit(ForceType::TORSIONAL_SPRING_DAMPER)).Bindable(FieldBinding::START).Labeled("Free angle", "Properties"),
                                                          field<&ForceComponent::Stiffness>("stiffness", "Torsional stiffness (torque per radian).").AtLeast(0.0).When("type", bit(ForceType::TORSIONAL_SPRING_DAMPER)).Bindable(FieldBinding::START).Labeled("Torsional stiffness", "Properties"),
                                                          field<&ForceComponent::Damping>("damping", "Torsional damping (torque per rad/s).").AtLeast(0.0).When("type", bit(ForceType::TORSIONAL_SPRING_DAMPER)).Bindable(FieldBinding::START).Labeled("Torsional damping", "Properties"),
                                                          field<&ForceComponent::ActuatorTorque>("actuator_torque", "Constant torque added about the action axis.").In(UnitKind::TORQUE).When("type", bit(ForceType::TORSIONAL_SPRING_DAMPER)).Bindable(FieldBinding::START).Labeled("Actuator torque", "Properties"),
                                                          field<&ForceComponent::TranslationalStiffness>("translational_stiffness", "Bushing translational stiffness [kx, ky, kz] in body_i's frame.").In(UnitKind::STIFFNESS).AtLeast(0.0).InPlane(PlanarUse::XY).When("type", bit(ForceType::BUSHING)).Bindable(FieldBinding::START).Labeled("Translational stiffness", "Stiffness & damping"),
                                                          field<&ForceComponent::TranslationalDamping>("translational_damping", "Bushing translational damping [cx, cy, cz] in body_i's frame.").In(UnitKind::DAMPING).AtLeast(0.0).InPlane(PlanarUse::XY).When("type", bit(ForceType::BUSHING)).Bindable(FieldBinding::START).Labeled("Translational damping", "Stiffness & damping"),
                                                          field<&ForceComponent::RotationalStiffness>("rotational_stiffness", "Bushing rotational stiffness [krx, kry, krz] in body_i's frame.").AtLeast(0.0).InPlane(PlanarUse::Z).When("type", bit(ForceType::BUSHING)).Bindable(FieldBinding::START).Labeled("Rotational stiffness", "Stiffness & damping"),
                                                          field<&ForceComponent::RotationalDamping>("rotational_damping", "Bushing rotational damping [crx, cry, crz] in body_i's frame.").AtLeast(0.0).InPlane(PlanarUse::Z).When("type", bit(ForceType::BUSHING)).Bindable(FieldBinding::START).Labeled("Rotational damping", "Stiffness & damping"),
                                                          field<&ForceComponent::FluidVelocity>("fluid_velocity", "Ambient fluid velocity vector in the world frame.").In(UnitKind::VELOCITY).InPlane(PlanarUse::XY).When("type", bit(ForceType::DRAG)).Bindable(FieldBinding::START).Labeled("Fluid velocity", "Drag"),
                                                          field<&ForceComponent::LinearDrag>("linear_drag", "Linear translational drag coefficient c1 (F = -c1 v_rel).").AtLeast(0.0).When("type", bit(ForceType::DRAG)).Bindable(FieldBinding::START).Labeled("Linear drag", "Drag"),
                                                          field<&ForceComponent::QuadraticDrag>("quadratic_drag", "Quadratic translational drag coefficient c2 (F = -c2 |v_rel| v_rel).").AtLeast(0.0).When("type", bit(ForceType::DRAG)).Bindable(FieldBinding::START).Labeled("Quadratic drag", "Drag"),
                                                          field<&ForceComponent::RotationalLinearDrag>("rotational_linear_drag", "Linear rotational drag coefficient (T = -c_w1 omega).").AtLeast(0.0).When("type", bit(ForceType::DRAG)).Bindable(FieldBinding::START).Labeled("Rotational linear drag", "Drag"),
                                                          field<&ForceComponent::RotationalQuadraticDrag>("rotational_quadratic_drag", "Quadratic rotational drag coefficient (T = -c_w2 |omega| omega).").AtLeast(0.0).When("type", bit(ForceType::DRAG)).Bindable(FieldBinding::START).Labeled("Rotational quadratic drag", "Drag"),
                                                          field<&ForceComponent::Rotational>("rotational", "True: rotational friction about axis_i; false: translational friction along axis_i.").When("type", bit(ForceType::FRICTION)).Labeled("Rotational", "Friction"),
                                                          field<&ForceComponent::CoulombForce>("coulomb_force", "Coulomb friction magnitude (torque if rotational, force if translational).").In(UnitKind::FORCE).AtLeast(0.0).When("type", bit(ForceType::FRICTION)).Bindable(FieldBinding::START).Labeled("Coulomb friction", "Friction"),
                                                          field<&ForceComponent::ViscousDamping>("viscous_damping", "Viscous friction coefficient proportional to relative speed.").AtLeast(0.0).When("type", bit(ForceType::FRICTION)).Bindable(FieldBinding::START).Labeled("Viscous damping", "Friction"),
                                                          field<&ForceComponent::TransitionSpeed>("transition_speed", "Regularization speed v_eps for smooth Coulomb tanh(v / v_eps) transition, above 0.").In(UnitKind::VELOCITY).Above(0.0).When("type", bit(ForceType::FRICTION)).Bindable(FieldBinding::START).Labeled("Transition speed", "Friction"),
                                                      }));

            ComponentInfo settings = component<SimSettings>("SimSettings", "Settings", {"Model", "Units", "Gravity", "Time", "Constraint stabilization", "Kinematics"}, "The settings of the scene's simulation. One per scene; not attached to an entity.",
                                                            {
                                                                field<&SimSettings::Dimension>("dimension", "Planar (bodies move in the XY plane) or spatial.").Values(DimensionValues).Labeled("Dimension", "Model"),
                                                                field<&SimSettings::Analysis>("analysis", "Kinematic (motion from the drivers alone) or dynamic (motion from forces).").Values(AnalysisValues).Labeled("Analysis", "Model"),
                                                                field<&SimSettings::StepSize>("step_size", "Time between two results.").In(UnitKind::TIME).Above(0.0).AtMost(MaxStepSize).Labeled("Step size", "Time"),
                                                                field<&SimSettings::EndTime>("end_time", "Time at which a run ends.").In(UnitKind::TIME).AtLeast(0.0).Labeled("End time", "Time"),
                                                                field<&SimSettings::Stabilization>("stabilization", "Baumgarte stabilization of the constraints.").For(ModeDynamic).Labeled("Baumgarte stabilization", "Constraint stabilization"),
                                                                field<&SimSettings::Alpha>("alpha", "Baumgarte velocity gain.").AtLeast(0.0).For(ModeDynamic).When("stabilization", WhenTrue).Labeled("Velocity gain (alpha)", "Constraint stabilization"),
                                                                field<&SimSettings::Beta>("beta", "Baumgarte position gain.").AtLeast(0.0).For(ModeDynamic).When("stabilization", WhenTrue).Labeled("Position gain (beta)", "Constraint stabilization"),
                                                                field<&SimSettings::KinematicTolerance>("kinematic_tolerance", "Largest coordinate update at which the kinematic position solution is accepted.").Above(0.0).For(ModePlanarKinematic).Labeled("Position tolerance", "Kinematics"),
                                                                field<&SimSettings::Gravity>("gravity", "Gravitational acceleration, world frame. A kinematic model uses it too: the weights are part of the efforts its drivers report.").In(UnitKind::ACCELERATION).InPlane(PlanarUse::XY).Labeled("Gravity", "Gravity"),
                                                                field<&SimSettings::Units>("units", "Unit preset the unit names and the gravity were taken from (settings.apply_unit_preset; the Settings page of Properties applies the preset it is given); custom if they were typed. A record: nothing converts values or reads it.").Values(UnitPresetValueNames).Labeled("Unit preset", "Units"),
                                                                field<&SimSettings::LengthUnit>("length_unit", "Name of the length unit (a label; values are not converted).").Length(MaxNameLength).Labeled("Length unit", "Units"),
                                                                field<&SimSettings::TimeUnit>("time_unit", "Name of the time unit.").Length(MaxNameLength).Labeled("Time unit", "Units"),
                                                                field<&SimSettings::ForceUnit>("force_unit", "Name of the force unit.").Length(MaxNameLength).Labeled("Force unit", "Units"),
                                                                field<&SimSettings::AngleDisplay>("angle_display", "Unit in which a user interface shows angles. Stored angles are radians.").Values(AngleUnitValues).Labeled("Show angles in", "Units"),
                                                                field<&SimSettings::Parameters>("parameters", "Named numbers that expressions may use.").Labeled("Parameters"),
                                                            });
            settings.Singleton = true;
            settings.Has = nullptr;
            settings.Get = nullptr;
            settings.GetConst = nullptr;
            settings.Emplace = nullptr;
            settings.Remove = nullptr;
            table.push_back(std::move(settings));

            // what the rows above must get right for the rest of the code
            for(const ComponentInfo& info : table)
            {
                for(const FieldInfo& fieldInfo : info.Fields)
                {
                    MSE_ASSERT((fieldInfo.Type == FieldType::ENUM) == !fieldInfo.EnumValues.empty(), "an ENUM field needs its values, and only an ENUM field has them");
                    MSE_ASSERT(fieldInfo.Label != nullptr && fieldInfo.Label[0] != '\0', "every field has a label");
                    MSE_ASSERT(fieldInfo.Group == nullptr || std::find_if(info.Groups.begin(), info.Groups.end(), [&fieldInfo](const char* group)
                                                                          {
                                                                              return std::string_view(group) == fieldInfo.Group;
                                                                          })
                                                                 != info.Groups.end(),
                               "a field's group is one of its component's groups");
                    MSE_ASSERT(fieldInfo.Type != FieldType::ENTITIES || fieldInfo.MaxLength > 0, "an ENTITIES field needs its bound (Length)");
                    MSE_ASSERT(fieldInfo.EnableField == nullptr || findField(info, fieldInfo.EnableField) != nullptr, "EnableField names no field of the component");
                    MSE_ASSERT(fieldInfo.BodyField == nullptr || (fieldInfo.Type == FieldType::ENTITY && findField(info, fieldInfo.BodyField) != nullptr && findField(info, fieldInfo.BodyField)->Type == FieldType::ENTITY), "BodyField names no entity field of the component, or is on a field that is no entity");
                    MSE_ASSERT(fieldInfo.Binding == FieldBinding::NONE || fieldInfo.Type == FieldType::DOUBLE || fieldInfo.Type == FieldType::VEC3, "only a DOUBLE or a VEC3 field can be bound");
                    MSE_ASSERT(fieldInfo.UnlessSet == nullptr || (findField(info, fieldInfo.UnlessSet) != nullptr && findField(info, fieldInfo.UnlessSet)->Type == FieldType::ENTITY), "UnlessSet names no entity field of the component");
                    std::string error;
                    MSE_ASSERT(checkFieldValue(fieldInfo, fieldInfo.Default, true, error), "the default of a field is outside the field's own rules");
                }
            }
            return table;
        }

        const std::vector<ComponentInfo>& table()
        {
            static const std::vector<ComponentInfo> Table = buildTable();
            return Table;
        }

        bool sameDouble(double a, double b)
        {
            return std::bit_cast<uint64_t>(a) == std::bit_cast<uint64_t>(b);
        }

        template <typename V>
        bool sameVector(const V& a, const V& b, int32_t count)
        {
            for(int32_t i = 0; i < count; ++i)
            {
                if(!sameDouble(a[i], b[i]))
                {
                    return false;
                }
            }
            return true;
        }

        bool sameProperty(const Property& a, const Property& b)
        {
            if(a.Name != b.Name || a.Value.index() != b.Value.index())
            {
                return false;
            }
            if(const double* number = std::get_if<double>(&a.Value))
            {
                return sameDouble(*number, std::get<double>(b.Value));
            }
            return a.Value == b.Value;
        }

        bool checkNumber(const FieldInfo& field, double number, bool checkRange, const char* what, std::string& error)
        {
            if(!std::isfinite(number))
            {
                error = std::string(what) + " is not a finite number";
                return false;
            }
            if(!checkRange)
            {
                return true;
            }
            if(number < field.Min || (field.ExclusiveMin && number <= field.Min))
            {
                error = std::string(what) + " " + formatDouble(number) + " is below the range: it must be " + (field.ExclusiveMin ? "greater than " : "at least ") + formatDouble(field.Min);
                return false;
            }
            if(number > field.Max || (field.ExclusiveMax && number >= field.Max))
            {
                error = std::string(what) + " " + formatDouble(number) + " is above the range: it must be " + (field.ExclusiveMax ? "less than " : "at most ") + formatDouble(field.Max);
                return false;
            }
            return true;
        }

        bool checkString(std::string_view text, uint32_t maxLength, const char* what, std::string& error)
        {
            if(text.size() > maxLength)
            {
                error = std::string(what) + " is longer than " + std::to_string(maxLength) + " bytes";
                return false;
            }
            if(!isValidUtf8(text))
            {
                error = std::string(what) + " is not valid UTF-8";
                return false;
            }
            return true;
        }

        bool wrongAlternative(const FieldInfo& field, std::string& error)
        {
            error = "the value does not have the type of the field (" + std::string(getFieldTypeName(field.Type)) + ")";
            return false;
        }

        Json vectorToJson(const double* values, uint32_t count)
        {
            Json array = Json::array();
            for(uint32_t i = 0; i < count; ++i)
            {
                array.push_back(values[i]);
            }
            return array;
        }

        bool vectorFromJson(const Json& json, double* values, uint32_t count, std::string& error)
        {
            if(!json.is_array() || json.size() != count)
            {
                error = "expected an array of " + std::to_string(count) + " numbers, found " + std::string(getJsonTypeName(json)) + (json.is_array() ? " of " + std::to_string(json.size()) : "");
                return false;
            }
            for(uint32_t i = 0; i < count; ++i)
            {
                if(!jsonToDouble(json[i], values[i]))
                {
                    error = "element " + std::to_string(i) + " is not a number";
                    return false;
                }
            }
            return true;
        }

        bool expected(const char* what, const Json& json, std::string& error)
        {
            error = std::string("expected ") + what + ", found " + std::string(getJsonTypeName(json));
            return false;
        }
    }

    std::string_view getFieldTypeName(FieldType type)
    {
        switch(type)
        {
        case FieldType::BOOL:
            return "bool";
        case FieldType::INT:
            return "int";
        case FieldType::DOUBLE:
            return "double";
        case FieldType::VEC3:
            return "vec3";
        case FieldType::VEC4:
            return "vec4";
        case FieldType::QUAT:
            return "quat";
        case FieldType::STRING:
            return "string";
        case FieldType::ENUM:
            return "enum";
        case FieldType::UUID:
            return "uuid";
        case FieldType::ENTITY:
            return "entity";
        case FieldType::ASSET:
            return "asset";
        case FieldType::EXPRESSION:
            return "expression";
        case FieldType::PROPERTIES:
            return "properties";
        case FieldType::ENTITIES:
            return "entities";
        }
        return "unknown";
    }

    std::string_view getFieldBindingName(FieldBinding binding)
    {
        switch(binding)
        {
        case FieldBinding::START:
            return "start";
        case FieldBinding::RUN:
            return "run";
        default:
            return "none";
        }
    }

    std::string_view getUnitKindName(UnitKind unit)
    {
        switch(unit)
        {
        case UnitKind::NONE:
            return "none";
        case UnitKind::LENGTH:
            return "length";
        case UnitKind::ANGLE:
            return "angle";
        case UnitKind::TIME:
            return "time";
        case UnitKind::MASS:
            return "mass";
        case UnitKind::INERTIA:
            return "inertia";
        case UnitKind::FORCE:
            return "force";
        case UnitKind::TORQUE:
            return "torque";
        case UnitKind::VELOCITY:
            return "velocity";
        case UnitKind::ANGULAR_VELOCITY:
            return "angular_velocity";
        case UnitKind::ACCELERATION:
            return "acceleration";
        case UnitKind::STIFFNESS:
            return "stiffness";
        case UnitKind::DAMPING:
            return "damping";
        case UnitKind::COLOR:
            return "color";
        }
        return "unknown";
    }

    bool sameFieldValue(const FieldValue& a, const FieldValue& b)
    {
        if(a.index() != b.index())
        {
            return false;
        }
        if(const double* number = std::get_if<double>(&a))
        {
            return sameDouble(*number, std::get<double>(b));
        }
        if(const Vec3* vector = std::get_if<Vec3>(&a))
        {
            return sameVector(*vector, std::get<Vec3>(b), 3);
        }
        if(const Vec4* vector = std::get_if<Vec4>(&a))
        {
            return sameVector(*vector, std::get<Vec4>(b), 4);
        }
        if(const Quat* quat = std::get_if<Quat>(&a))
        {
            return sameVector(*quat, std::get<Quat>(b), 4);
        }
        if(const PropertyList* list = std::get_if<PropertyList>(&a))
        {
            const PropertyList& other = std::get<PropertyList>(b);
            if(list->size() != other.size())
            {
                return false;
            }
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                if(!sameProperty((*list)[i], other[i]))
                {
                    return false;
                }
            }
            return true;
        }
        return a == b;
    }

    std::span<const ComponentInfo> getComponentTable()
    {
        return table();
    }

    const ComponentInfo* findComponent(std::string_view name)
    {
        for(const ComponentInfo& info : table())
        {
            if(name == info.Name)
            {
                return &info;
            }
        }
        return nullptr;
    }

    const FieldInfo* findField(const ComponentInfo& component, std::string_view name)
    {
        for(const FieldInfo& field : component.Fields)
        {
            if(name == field.Name)
            {
                return &field;
            }
        }
        return nullptr;
    }

    const ComponentInfo& getSettingsInfo()
    {
        return table().back();
    }

    std::string getEnumValueLabel(const EnumValueInfo& value)
    {
        if(value.Label != nullptr)
        {
            return value.Label;
        }
        std::string label(value.Name);
        for(char& c : label)
        {
            c = c == '_' ? ' ' : c;
        }
        if(!label.empty() && label[0] >= 'a' && label[0] <= 'z')
        {
            label[0] = static_cast<char>(label[0] - 'a' + 'A');
        }
        return label;
    }

    std::string getAxisLabel(const FieldInfo& field, uint32_t axis)
    {
        constexpr const char* Names[4] = {"x", "y", "z", "w"};
        if(field.AxisLabels == nullptr)
        {
            return axis < 4 ? Names[axis] : std::string();
        }
        //the axis-th of the comma-separated labels
        std::string_view rest(field.AxisLabels);
        for(uint32_t i = 0; i < axis && !rest.empty(); ++i)
        {
            const uint64_t comma = rest.find(',');
            rest = comma == std::string_view::npos ? std::string_view() : rest.substr(comma + 1);
        }
        const uint64_t end = rest.find(',');
        return std::string(rest.substr(0, end));
    }

    bool isFieldOfOtherKind(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode)
    {
        if(field.EnableField == nullptr || getFieldUse(component, field, instance, mode) != FieldUse::DISABLED)
        {
            return false;
        }
        const FieldInfo* controller = findField(component, field.EnableField);
        if(controller == nullptr || controller->Type != FieldType::ENUM)
        {
            return false;
        }
        const FieldValue value = controller->Get(instance);
        const int64_t* number = std::get_if<int64_t>(&value);
        const uint64_t index = number != nullptr && *number >= 0 && *number < 64 ? static_cast<uint64_t>(*number) : 0;
        const uint64_t mask = field.HasPlanarRule && (mode & ModePlanar) != 0 ? field.PlanarEnableMask : field.EnableMask;
        return (mask & (1ull << index)) == 0;
    }

    bool isFieldEnabled(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode)
    {
        if((field.Modes & mode) == 0)
        {
            return false;
        }
        if(field.UnlessSet != nullptr)
        {
            //the typed value gives way to an entity (a joint's pi to the point of point_i)
            const FieldInfo* replacement = findField(component, field.UnlessSet);
            if(replacement != nullptr)
            {
                const FieldValue value = replacement->Get(instance);
                if(const Uuid* id = std::get_if<Uuid>(&value); id != nullptr && !id->IsNil())
                {
                    return false;
                }
            }
        }
        if(field.EnableField == nullptr)
        {
            return true;
        }
        const FieldInfo* controller = findField(component, field.EnableField);
        if(controller == nullptr)
        {
            return true;
        }
        const FieldValue value = controller->Get(instance);
        uint64_t index = 0;
        if(const bool* flag = std::get_if<bool>(&value))
        {
            index = *flag ? 1u : 0u;
        }
        else if(const int64_t* number = std::get_if<int64_t>(&value))
        {
            index = *number >= 0 && *number < 64 ? static_cast<uint64_t>(*number) : 0;
        }
        const uint64_t mask = field.HasPlanarRule && (mode & ModePlanar) != 0 ? field.PlanarEnableMask : field.EnableMask;
        return (mask & (1ull << index)) != 0;
    }

    FieldUse getFieldUse(const ComponentInfo& component, const FieldInfo& field, const void* instance, ModeMask mode)
    {
        const bool planar = (mode & ModePlanar) != 0;
        if(field.Hidden || (field.Modes & (planar ? ModePlanar : ModeSpatial)) == 0)
        {
            return FieldUse::HIDDEN;
        }
        if(isFieldEnabled(component, field, instance, mode))
        {
            return FieldUse::ENABLED;
        }
        //Not enabled. If that is the planar rule's doing alone (in a spatial model of the same analysis the field
        //would be enabled), the dimension hides it; otherwise it is greyed.
        if(planar && field.HasPlanarRule)
        {
            const ModeMask spatial = (mode & ModeKinematic) != 0 ? ModeSpatialKinematic : ModeSpatialDynamic;
            FieldInfo general = field;
            general.HasPlanarRule = false;
            general.Modes = ModeAll;
            general.UnlessSet = nullptr;
            if(isFieldEnabled(component, general, instance, spatial))
            {
                return FieldUse::HIDDEN;
            }
        }
        return FieldUse::DISABLED;
    }

    uint32_t getUsedAxes(const FieldInfo& field, ModeMask mode)
    {
        if((mode & ModePlanar) == 0)
        {
            return 7;
        }
        switch(field.Planar)
        {
        case PlanarUse::XY:
            return 3;
        case PlanarUse::Z:
            return 4;
        case PlanarUse::ALL:
            break;
        }
        return 7;
    }

    std::string getUnitLabel(UnitKind unit, const SimSettings& settings)
    {
        const std::string& length = settings.LengthUnit;
        const std::string& time = settings.TimeUnit;
        const std::string& force = settings.ForceUnit;
        //the one derived unit with a name of its own
        const bool si = length == "m" && time == "s" && force == "N";
        switch(unit)
        {
        case UnitKind::NONE:
        case UnitKind::COLOR:
            return {};
        case UnitKind::LENGTH:
            return length;
        case UnitKind::ANGLE:
            return settings.AngleDisplay == AngleUnit::DEGREES ? "deg" : "rad";
        case UnitKind::TIME:
            return time;
        case UnitKind::MASS:
            return si ? "kg" : force + " " + time + "^2/" + length;
        case UnitKind::INERTIA:
            return si ? "kg m^2" : force + " " + time + "^2 " + length;
        case UnitKind::FORCE:
            return force;
        case UnitKind::TORQUE:
            return force + " " + length;
        case UnitKind::VELOCITY:
            return length + "/" + time;
        case UnitKind::ANGULAR_VELOCITY:
            return "rad/" + time;
        case UnitKind::ACCELERATION:
            return length + "/" + time + "^2";
        case UnitKind::STIFFNESS:
            return force + "/" + length;
        case UnitKind::DAMPING:
            return force + " " + time + "/" + length;
        }
        return {};
    }

    bool checkFieldValue(const FieldInfo& field, const FieldValue& value, bool checkRange, std::string& error)
    {
        switch(field.Type)
        {
        case FieldType::BOOL:
            return std::holds_alternative<bool>(value) || wrongAlternative(field, error);
        case FieldType::INT:
        {
            const int64_t* number = std::get_if<int64_t>(&value);
            if(number == nullptr)
            {
                return wrongAlternative(field, error);
            }
            //the range of an INT field always holds: its storage is 32 bits
            if(static_cast<double>(*number) < field.Min || static_cast<double>(*number) > field.Max)
            {
                error = "the value " + std::to_string(*number) + " is outside the range " + std::to_string(static_cast<int64_t>(field.Min)) + " to " + std::to_string(static_cast<int64_t>(field.Max));
                return false;
            }
            return true;
        }
        case FieldType::DOUBLE:
        {
            const double* number = std::get_if<double>(&value);
            return number != nullptr ? checkNumber(field, *number, checkRange, "the value", error) : wrongAlternative(field, error);
        }
        case FieldType::VEC3:
        {
            const Vec3* vector = std::get_if<Vec3>(&value);
            if(vector == nullptr)
            {
                return wrongAlternative(field, error);
            }
            return checkNumber(field, vector->x, checkRange, "component 0", error) && checkNumber(field, vector->y, checkRange, "component 1", error) && checkNumber(field, vector->z, checkRange, "component 2", error);
        }
        case FieldType::VEC4:
        {
            const Vec4* vector = std::get_if<Vec4>(&value);
            if(vector == nullptr)
            {
                return wrongAlternative(field, error);
            }
            return checkNumber(field, vector->x, checkRange, "component 0", error) && checkNumber(field, vector->y, checkRange, "component 1", error) && checkNumber(field, vector->z, checkRange, "component 2", error)
                   && checkNumber(field, vector->w, checkRange, "component 3", error);
        }
        case FieldType::QUAT:
        {
            const Quat* quat = std::get_if<Quat>(&value);
            if(quat == nullptr)
            {
                return wrongAlternative(field, error);
            }
            if(!std::isfinite(quat->w) || !std::isfinite(quat->x) || !std::isfinite(quat->y) || !std::isfinite(quat->z))
            {
                error = "the quaternion has a component that is not a finite number";
                return false;
            }
            const double normSquared = quat->w * quat->w + quat->x * quat->x + quat->y * quat->y + quat->z * quat->z;
            //also false for an overflow to infinity
            if(!(normSquared >= MinQuatNormSquared) || !std::isfinite(normSquared))
            {
                error = "the quaternion is zero or too large to be normalized";
                return false;
            }
            return true;
        }
        case FieldType::STRING:
        case FieldType::ASSET:
        case FieldType::EXPRESSION:
        {
            const std::string* text = std::get_if<std::string>(&value);
            return text != nullptr ? checkString(*text, field.MaxLength, "the text", error) : wrongAlternative(field, error);
        }
        case FieldType::ENUM:
        {
            const int64_t* index = std::get_if<int64_t>(&value);
            if(index == nullptr)
            {
                return wrongAlternative(field, error);
            }
            if(*index < 0 || static_cast<uint64_t>(*index) >= field.EnumValues.size())
            {
                error = "the index " + std::to_string(*index) + " names no value of the enumeration";
                return false;
            }
            return true;
        }
        case FieldType::UUID:
        case FieldType::ENTITY:
            return std::holds_alternative<Uuid>(value) || wrongAlternative(field, error);
        case FieldType::PROPERTIES:
        {
            const PropertyList* list = std::get_if<PropertyList>(&value);
            if(list == nullptr)
            {
                return wrongAlternative(field, error);
            }
            //a field's own bound (Length: Block.elements), else the property lists' one
            const uint32_t bound = field.MaxLength > 0 ? field.MaxLength : MaxProperties;
            if(list->size() > bound)
            {
                error = "more than " + std::to_string(bound) + " entries";
                return false;
            }
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                const Property& property = (*list)[i];
                if(property.Name.empty() || !checkString(property.Name, MaxNameLength, "a name", error))
                {
                    error = property.Name.empty() ? "an entry has an empty name" : error;
                    return false;
                }
                for(uint64_t j = 0; j < i; ++j)
                {
                    if((*list)[j].Name == property.Name)
                    {
                        error = "the name '" + property.Name + "' is used twice";
                        return false;
                    }
                }
                if(const double* number = std::get_if<double>(&property.Value))
                {
                    if(!std::isfinite(*number))
                    {
                        error = "the value of '" + property.Name + "' is not a finite number";
                        return false;
                    }
                }
                else if(const std::string* text = std::get_if<std::string>(&property.Value))
                {
                    if(!checkString(*text, MaxStringLength, "a value", error))
                    {
                        return false;
                    }
                }
            }
            return true;
        }
        case FieldType::ENTITIES:
        {
            const EntityList* list = std::get_if<EntityList>(&value);
            if(list == nullptr)
            {
                return wrongAlternative(field, error);
            }
            if(list->size() > field.MaxLength)
            {
                error = "more than " + std::to_string(field.MaxLength) + " entities";
                return false;
            }
            for(uint64_t i = 0; i < list->size(); ++i)
            {
                if((*list)[i].IsNil())
                {
                    error = "element " + std::to_string(i) + " is nil: a list holds entities only";
                    return false;
                }
            }
            return true;
        }
        }
        return false;
    }

    Json fieldValueToJson(const FieldInfo& field, const FieldValue& value)
    {
        if(const bool* flag = std::get_if<bool>(&value))
        {
            return *flag;
        }
        if(const int64_t* number = std::get_if<int64_t>(&value))
        {
            if(field.Type == FieldType::ENUM)
            {
                const bool known = *number >= 0 && static_cast<uint64_t>(*number) < field.EnumValues.size();
                return known ? Json(field.EnumValues[static_cast<uint64_t>(*number)].Name) : Json(nullptr);
            }
            return *number;
        }
        if(const double* number = std::get_if<double>(&value))
        {
            return *number;
        }
        if(const Vec3* vector = std::get_if<Vec3>(&value))
        {
            const double values[3] = {vector->x, vector->y, vector->z};
            return vectorToJson(values, 3);
        }
        if(const Vec4* vector = std::get_if<Vec4>(&value))
        {
            const double values[4] = {vector->x, vector->y, vector->z, vector->w};
            return vectorToJson(values, 4);
        }
        if(const Quat* quat = std::get_if<Quat>(&value))
        {
            const double values[4] = {quat->w, quat->x, quat->y, quat->z};
            return vectorToJson(values, 4);
        }
        if(const std::string* text = std::get_if<std::string>(&value))
        {
            return *text;
        }
        if(const Uuid* id = std::get_if<Uuid>(&value))
        {
            return id->IsNil() ? Json(nullptr) : Json(id->ToString());
        }
        if(const EntityList* entities = std::get_if<EntityList>(&value))
        {
            Json array = Json::array();
            for(const Uuid& element : *entities)
            {
                array.push_back(element.ToString());
            }
            return array;
        }
        const PropertyList& list = std::get<PropertyList>(value);
        Json object = Json::object();
        for(const Property& property : list)
        {
            if(const bool* flag = std::get_if<bool>(&property.Value))
            {
                object[property.Name] = *flag;
            }
            else if(const double* number = std::get_if<double>(&property.Value))
            {
                object[property.Name] = *number;
            }
            else
            {
                object[property.Name] = std::get<std::string>(property.Value);
            }
        }
        return object;
    }

    bool fieldValueFromJson(const FieldInfo& field, const Json& json, FieldValue& value, std::string& error)
    {
        FieldValue result;
        switch(field.Type)
        {
        case FieldType::BOOL:
        {
            bool flag = false;
            if(!jsonToBool(json, flag))
            {
                return expected("true or false", json, error);
            }
            result = flag;
            break;
        }
        case FieldType::INT:
        {
            int64_t number = 0;
            if(!jsonToInt(json, number))
            {
                return expected("an integer", json, error);
            }
            result = number;
            break;
        }
        case FieldType::DOUBLE:
        {
            double number = 0.0;
            if(!jsonToDouble(json, number))
            {
                return expected("a number", json, error);
            }
            result = number;
            break;
        }
        case FieldType::VEC3:
        {
            double values[3] = {};
            if(!vectorFromJson(json, values, 3, error))
            {
                return false;
            }
            result = Vec3(values[0], values[1], values[2]);
            break;
        }
        case FieldType::VEC4:
        {
            double values[4] = {};
            if(!vectorFromJson(json, values, 4, error))
            {
                return false;
            }
            result = Vec4(values[0], values[1], values[2], values[3]);
            break;
        }
        case FieldType::QUAT:
        {
            double values[4] = {};
            if(!vectorFromJson(json, values, 4, error))
            {
                return false;
            }
            result = Quat(values[0], values[1], values[2], values[3]);
            break;
        }
        case FieldType::STRING:
        case FieldType::ASSET:
        case FieldType::EXPRESSION:
        {
            std::string text;
            if(!jsonToString(json, text))
            {
                return expected("a string", json, error);
            }
            result = std::move(text);
            break;
        }
        case FieldType::ENUM:
        {
            std::string text;
            if(!jsonToString(json, text))
            {
                return expected("a string", json, error);
            }
            int64_t index = -1;
            std::string names;
            for(uint64_t i = 0; i < field.EnumValues.size(); ++i)
            {
                if(text == field.EnumValues[i].Name)
                {
                    index = static_cast<int64_t>(i);
                }
                names += (i == 0 ? "" : ", ") + std::string(field.EnumValues[i].Name);
            }
            if(index < 0)
            {
                //the text came from outside: quote at most a name's length of it
                error = "'" + text.substr(0, MaxNameLength) + "' is not one of: " + names;
                return false;
            }
            result = index;
            break;
        }
        case FieldType::UUID:
        case FieldType::ENTITY:
        {
            if(json.is_null())
            {
                result = Uuid();
                break;
            }
            std::string text;
            std::optional<Uuid> id;
            if(jsonToString(json, text))
            {
                id = Uuid::Parse(text);
            }
            if(!id)
            {
                return expected("an identifier (xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx) or null", json, error);
            }
            result = *id;
            break;
        }
        case FieldType::PROPERTIES:
        {
            if(!json.is_object())
            {
                return expected("an object", json, error);
            }
            PropertyList list;
            for(auto member = json.begin(); member != json.end(); ++member)
            {
                Property property;
                property.Name = member.key();
                bool flag = false;
                double number = 0.0;
                std::string text;
                if(jsonToBool(member.value(), flag))
                {
                    property.Value = flag;
                }
                else if(jsonToDouble(member.value(), number))
                {
                    property.Value = number;
                }
                else if(jsonToString(member.value(), text))
                {
                    property.Value = std::move(text);
                }
                else
                {
                    error = "'" + property.Name.substr(0, MaxNameLength) + "': expected true, false, a number or a string, found " + std::string(getJsonTypeName(member.value()));
                    return false;
                }
                list.push_back(std::move(property));
            }
            result = std::move(list);
            break;
        }
        case FieldType::ENTITIES:
        {
            //bounded before anything is read: the array came from outside
            if(!json.is_array())
            {
                return expected("an array of identifiers", json, error);
            }
            if(json.size() > field.MaxLength)
            {
                error = "more than " + std::to_string(field.MaxLength) + " entities";
                return false;
            }
            EntityList list;
            for(uint64_t i = 0; i < json.size(); ++i)
            {
                std::string text;
                const std::optional<Uuid> id = jsonToString(json[i], text) ? Uuid::Parse(text) : std::nullopt;
                if(!id.has_value())
                {
                    error = "element " + std::to_string(i) + ": expected an identifier (xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx), found " + std::string(getJsonTypeName(json[i]));
                    return false;
                }
                if(id->IsNil())
                {
                    error = "element " + std::to_string(i) + " is nil: a list holds entities only";
                    return false;
                }
                list.push_back(*id);
            }
            result = std::move(list);
            break;
        }
        }
        if(!checkFieldValue(field, result, false, error))
        {
            return false;
        }
        value = std::move(result);
        return true;
    }

    Json componentToJson(const ComponentInfo& component, const void* instance)
    {
        Json object = Json::object();
        for(const FieldInfo& field : component.Fields)
        {
            object[field.Name] = fieldValueToJson(field, field.Get(instance));
        }
        return object;
    }

    bool componentFromJson(const ComponentInfo& component, const Json& json, void* instance, std::vector<std::string>& unknownKeys, std::string& error)
    {
        if(!json.is_object())
        {
            return expected("an object", json, error);
        }
        for(auto member = json.begin(); member != json.end(); ++member)
        {
            const FieldInfo* field = findField(component, member.key());
            if(field == nullptr)
            {
                unknownKeys.push_back(member.key());
                continue;
            }
            FieldValue value;
            std::string reason;
            if(!fieldValueFromJson(*field, member.value(), value, reason) || !field->Set(instance, value))
            {
                error = std::string(field->Name) + ": " + (reason.empty() ? "the value cannot be stored" : reason);
                return false;
            }
        }
        return true;
    }

    ModeMask getMode(const SimSettings& settings)
    {
        if(settings.Dimension == ModelDimension::PLANAR)
        {
            return settings.Analysis == AnalysisType::KINEMATIC ? ModePlanarKinematic : ModePlanarDynamic;
        }
        return settings.Analysis == AnalysisType::KINEMATIC ? ModeSpatialKinematic : ModeSpatialDynamic;
    }

    bool getUnitPresetValues(UnitPreset preset, UnitPresetValues& values)
    {
        switch(preset)
        {
        case UnitPreset::IPS:
            values = {"in", "s", "lb", 386.0};
            return true;
        case UnitPreset::FPS:
            values = {"ft", "s", "lb", 32.174};
            return true;
        case UnitPreset::MKS:
            values = {"m", "s", "N", 9.81};
            return true;
        case UnitPreset::MMGS:
            values = {"mm", "s", "N", 9810.0};
            return true;
        case UnitPreset::CUSTOM:
            break;
        }
        return false;
    }
}
