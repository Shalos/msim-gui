#include "scenevalidation.h"

#include "mse/scene/attachment.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/blockwidths.h"
#include "mse/scene/fieldbinding.h"

#include <cmath>

namespace mse
{
    namespace
    {
        uint32_t ros2FixedChannelCount(Ros2MessageType type)
        {
            switch(type)
            {
            case Ros2MessageType::FLOAT64:
                return 1u;
            case Ros2MessageType::VECTOR3:
                return 3u;
            case Ros2MessageType::TWIST:
            case Ros2MessageType::WRENCH:
                return 6u;
            case Ros2MessageType::POSE:
                return 7u;
            case Ros2MessageType::IMU:
                return 10u;
            case Ros2MessageType::FLOAT64_MULTI_ARRAY:
            case Ros2MessageType::JOINT_STATE:
                return 0u;
            }
            return 0u;
        }

        const char* ros2MessageLabel(Ros2MessageType type)
        {
            switch(type)
            {
            case Ros2MessageType::FLOAT64:
                return "std_msgs/msg/Float64";
            case Ros2MessageType::VECTOR3:
                return "geometry_msgs/msg/Vector3";
            case Ros2MessageType::TWIST:
                return "geometry_msgs/msg/Twist";
            case Ros2MessageType::WRENCH:
                return "geometry_msgs/msg/Wrench";
            case Ros2MessageType::POSE:
                return "geometry_msgs/msg/Pose";
            case Ros2MessageType::IMU:
                return "sensor_msgs/msg/Imu";
            case Ros2MessageType::FLOAT64_MULTI_ARRAY:
                return "std_msgs/msg/Float64MultiArray";
            case Ros2MessageType::JOINT_STATE:
                return "sensor_msgs/msg/JointState";
            }
            return "ROS 2 message";
        }

        bool isFiniteVector(const Vec3& value)
        {
            return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
        }

        // A world matrix whose axes are not at right angles (a non-uniform scale of a parent turned against its
        // child: sheared) or that turns the hand of the frame (a negative scale: mirrored). A body's frame in a run
        // is a rotation, so for such a body what is drawn and what is simulated differ. Right angles within 1e-9 of
        // the axes' lengths (a rotation's own rounding is some 1e-16).
        bool isMirroredOrSheared(const Mat4& world)
        {
            const Vec3 axes[3] = {Vec3(world[0]), Vec3(world[1]), Vec3(world[2])};
            for(uint32_t a = 0; a < 3; ++a)
            {
                for(uint32_t b = a + 1; b < 3; ++b)
                {
                    if(std::abs(glm::dot(axes[a], axes[b])) > 1e-9 * glm::length(axes[a]) * glm::length(axes[b]))
                    {
                        return true;
                    }
                }
            }
            return glm::dot(glm::cross(axes[0], axes[1]), axes[2]) < 0.0;
        }

        const char* describeMode(ModeMask mode)
        {
            switch(mode)
            {
            case ModePlanarKinematic:
                return "a planar kinematic model";
            case ModePlanarDynamic:
                return "a planar dynamic model";
            case ModeSpatialKinematic:
                return "a spatial kinematic model";
            default:
                return "a spatial dynamic model";
            }
        }

        class Validator
        {
            public:
            explicit Validator(const Scene& scene)
                : mScene(scene),
                  mMode(scene.GetMode()),
                  mParameters(getExpressionParameters(scene.GetSettings()))
            {
            }

            std::vector<SceneIssue> Run()
            {
                CheckParameters();
                CheckComponent(Uuid(), getSettingsInfo(), &mScene.GetSettings());
                if(!mScene.GetStartState().IsNil())
                {
                    const SimStateSnapshot* start = mScene.FindState(mScene.GetStartState());
                    if(start == nullptr)
                    {
                        Add(IssueSeverity::WARNING, Uuid(), "SimSettings", "start_state", "Start state refers to a snapshot that does not exist");
                    }
                    else if(start->Dimension != mScene.GetSettings().Dimension)
                    {
                        Add(IssueSeverity::WARNING, Uuid(), "SimSettings", "start_state", "Start state dimension does not match model dimension");
                    }
                }
                for(Entity entity : mScene.GetEntitiesInOrder())
                {
                    for(const ComponentInfo& info : getComponentTable())
                    {
                        if(info.Singleton)
                        {
                            continue;
                        }
                        const void* instance = mScene.GetComponent(entity, info);
                        if(instance != nullptr)
                        {
                            CheckComponent(mScene.GetId(entity), info, instance);
                        }
                    }
                    if(const JointComponent* joint = mScene.TryGet<JointComponent>(entity))
                    {
                        if(!joint->BodyI.IsNil() && joint->BodyI == joint->BodyJ)
                        {
                            Add(IssueSeverity::ERROR, mScene.GetId(entity), "Joint", "body_j", "the joint connects a body with itself");
                        }
                    }
                    if(const ForceComponent* force = mScene.TryGet<ForceComponent>(entity))
                    {
                        const Uuid id = mScene.GetId(entity);
                        if((force->Type == ForceType::TORSIONAL_SPRING_DAMPER || force->Type == ForceType::BUSHING) && force->BodyJ.IsNil())
                        {
                            Add(IssueSeverity::ERROR, id, "Force", "body_j", "this force type requires a reaction body");
                        }
                        if(force->Type != ForceType::GRAVITY && !force->BodyI.IsNil() && !force->BodyJ.IsNil() && force->BodyI == force->BodyJ)
                        {
                            Add(IssueSeverity::ERROR, id, "Force", "body_j", "the force connects a body with itself");
                        }
                        if(force->Type == ForceType::TORSIONAL_SPRING_DAMPER)
                        {
                            if(mScene.GetSettings().Dimension == ModelDimension::SPATIAL && glm::length(force->AxisI) <= 1e-12)
                            {
                                Add(IssueSeverity::ERROR, id, "Force", "axis_i", "the action axis must not be zero");
                            }
                        }
                        else if(force->Type == ForceType::FRICTION)
                        {
                            if(mScene.GetSettings().Dimension == ModelDimension::SPATIAL)
                            {
                                if(glm::length(force->AxisI) <= 1e-12)
                                {
                                    Add(IssueSeverity::ERROR, id, "Force", "axis_i", "the action axis must not be zero");
                                }
                            }
                            else if(!force->Rotational && std::hypot(force->AxisI.x, force->AxisI.y) <= 1e-12)
                            {
                                Add(IssueSeverity::ERROR, id, "Force", "axis_i", "the planar sliding axis must have a non-zero x or y component");
                            }
                        }
                    }
                    if(const BindingsComponent* bindings = mScene.TryGet<BindingsComponent>(entity))
                    {
                        //one issue per key, at the key's place in the property list
                        for(BindingIssue& issue : checkBindings(mScene, entity, *bindings))
                        {
                            Add(IssueSeverity::ERROR, mScene.GetId(entity), "Bindings", "fields/" + issue.Key.substr(0, 128), std::move(issue.Message));
                        }
                    }
                    if(const BlockComponent* block = mScene.TryGet<BlockComponent>(entity))
                    {
                        for(BlockIssue& issue : checkBlock(mScene, *block))
                        {
                            Add(issue.Warning ? IssueSeverity::WARNING : IssueSeverity::ERROR, mScene.GetId(entity), "Block", std::move(issue.Field), std::move(issue.Message));
                        }
                    }
                    if(mScene.TryGet<AttachmentPointComponent>(entity) != nullptr && mScene.TryGet<BodyComponent>(entity) != nullptr)
                    {
                        Add(IssueSeverity::ERROR, mScene.GetId(entity), "AttachmentPoint", "", "an attachment point is a place on a body, not a body: put it on a child entity");
                    }
                    //the mechanism's shapes are of bodies, joints, spring-dampers, points of interest and attachment points
                    if(mScene.TryGet<VisualComponent>(entity) != nullptr && mScene.TryGet<BodyComponent>(entity) == nullptr && mScene.TryGet<JointComponent>(entity) == nullptr && mScene.TryGet<SpringDamperComponent>(entity) == nullptr
                       && mScene.TryGet<PointOfInterestComponent>(entity) == nullptr && mScene.TryGet<AttachmentPointComponent>(entity) == nullptr)
                    {
                        Add(IssueSeverity::WARNING, mScene.GetId(entity), "Visual", "", "the entity has no shape of the mechanism to change: a Visual takes effect on a body, joint, spring-damper, point of interest or attachment point");
                    }
                }
                for(ActuatorIssue& issue : checkActuators(mScene))
                {
                    Add(issue.Issue.Warning ? IssueSeverity::WARNING : IssueSeverity::ERROR, mScene.GetId(issue.Block), "Block", std::move(issue.Issue.Field), std::move(issue.Issue.Message));
                }
                //the widths of the blocks' signals (E1-E6 of mse/scene/blockwidths.h), only where there are blocks
                if(!mScene.GetRegistry().view<const BlockComponent>().empty())
                {
                    BlockWidths widths;
                    std::vector<WidthIssue> issues;
                    inferBlockWidths(mScene, widths, issues);
                    for(WidthIssue& issue : issues)
                    {
                        Add(IssueSeverity::ERROR, mScene.GetId(issue.Block), "Block", std::move(issue.Issue.Field), std::move(issue.Issue.Message));
                    }
                    // Warn when a fixed-width ROS 2 message schema receives a different number of wired channels.
                    for(uint32_t b = 0; b < widths.Blocks.size(); ++b)
                    {
                        const Entity entity = widths.Blocks[b];
                        const BlockComponent* block = mScene.TryGet<BlockComponent>(entity);
                        if(block == nullptr || block->Kind != BlockKind::ROS2_OUTPUT)
                        {
                            continue;
                        }
                        const uint32_t expected = ros2FixedChannelCount(block->Ros2MsgType);
                        const uint32_t actual = static_cast<uint32_t>(widths.Labels[b].size());
                        if(expected > 0u && actual > 0u && actual != expected)
                        {
                            Add(IssueSeverity::WARNING,
                                mScene.GetId(entity),
                                "Block",
                                "inputs",
                                std::string(ros2MessageLabel(block->Ros2MsgType)) + " expects " + std::to_string(expected) + (expected == 1u ? " channel, got " : " channels, got ") + std::to_string(actual) + " (missing channels will be zero-padded; extra channels ignored)");
                        }
                    }
                }
                return std::move(mIssues);
            }

            private:
            void Add(IssueSeverity severity, const Uuid& entity, const char* component, std::string field, std::string message)
            {
                if(mIssues.size() + 1 < MaxSceneIssues)
                {
                    mIssues.push_back({severity, entity, component, std::move(field), std::move(message)});
                }
                else if(mIssues.size() + 1 == MaxSceneIssues)
                {
                    mIssues.push_back({IssueSeverity::ERROR, Uuid(), "", "", "there are more issues than the " + std::to_string(MaxSceneIssues) + " that are reported"});
                }
            }

            void CheckParameters()
            {
                for(const Property& property : mScene.GetSettings().Parameters)
                {
                    if(!std::holds_alternative<double>(property.Value))
                    {
                        Add(IssueSeverity::WARNING, Uuid(), "SimSettings", "parameters", "the parameter '" + property.Name + "' is not a number and cannot be used in expressions");
                    }
                }
                //the names: Expression::Parse checks the parameter list before the text
                ExpressionError error;
                if(!Expression::Parse("0", mParameters, error).has_value())
                {
                    Add(IssueSeverity::ERROR, Uuid(), "SimSettings", "parameters", error.Message);
                    //expressions are then checked without parameters, so each reports only its own problems
                    mParameters.clear();
                }
            }

            void CheckComponent(const Uuid& entity, const ComponentInfo& info, const void* instance)
            {
                for(const FieldInfo& field : info.Fields)
                {
                    const FieldValue value = field.Get(instance);
                    std::string error;
                    if(!checkFieldValue(field, value, true, error))
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, field.Name, error);
                        continue;
                    }
                    const bool enabled = isFieldEnabled(info, field, instance, mMode);
                    if(field.Type == FieldType::ENTITY && !field.ReadOnly)
                    {
                        CheckReference(entity, info, field, field.Name, std::get<Uuid>(value), enabled);
                    }
                    else if(field.Type == FieldType::ENTITIES)
                    {
                        //every element as a reference of its own, at "<field>/<index>"
                        const EntityList& list = std::get<EntityList>(value);
                        for(uint64_t i = 0; i < list.size(); ++i)
                        {
                            CheckReference(entity, info, field, std::string(field.Name) + "/" + std::to_string(i), list[i], enabled);
                        }
                    }
                    else if(field.Type == FieldType::ENUM)
                    {
                        const EnumValueInfo& enumValue = field.EnumValues[static_cast<uint64_t>(std::get<int64_t>(value))];
                        if((enumValue.Modes & mMode) == 0)
                        {
                            Add(IssueSeverity::ERROR, entity, info.Name, field.Name, std::string("'") + enumValue.Name + "' cannot be used in " + describeMode(mMode));
                        }
                    }
                    else if(field.Type == FieldType::EXPRESSION && enabled)
                    {
                        ExpressionError expressionError;
                        if(!Expression::Parse(std::get<std::string>(value), mParameters, expressionError).has_value())
                        {
                            Add(IssueSeverity::ERROR, entity, info.Name, field.Name, "position " + std::to_string(expressionError.Position) + ": " + expressionError.Message);
                        }
                    }
                }
                CheckPoints(entity, info, instance);
            }

            // The point fields of a component (FieldInfo::BodyField): each point lies below the body its body field
            // names, and two points of one element are not on the same body.
            void CheckPoints(const Uuid& entity, const ComponentInfo& info, const void* instance)
            {
                Entity firstBody = NullEntity;
                std::string firstName;
                for(const FieldInfo& field : info.Fields)
                {
                    if(field.BodyField == nullptr || !isFieldEnabled(info, field, instance, mMode))
                    {
                        continue;
                    }
                    const Uuid point = std::get<Uuid>(field.Get(instance));
                    const FieldInfo* bodyField = findField(info, field.BodyField);
                    const std::string message = checkAttachmentPoint(mScene, point, std::get<Uuid>(bodyField->Get(instance)), field.BodyField);
                    if(!message.empty())
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, field.Name, message);
                        continue;
                    }
                    AttachedPoint resolved;
                    if(resolveAttachmentPoint(mScene, point, resolved) != AttachmentStatus::RESOLVED)
                    {
                        continue;
                    }
                    //finite fields can still give a point that is not (a scale of 1e200 times a position of 1e200)
                    const Vec3 second = getAttachmentSecondPoint(resolved);
                    if(!isFiniteVector(resolved.P) || !isFiniteVector(second))
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, field.Name, "the point '" + mScene.GetName(resolved.Point) + "' is at a position on '" + mScene.GetName(resolved.Body) + "' that is not finite (its position times the scales above it)");
                        continue;
                    }
                    //a mirrored or sheared body: the run's frame of the body cannot be the drawn one, so neither can the point
                    if(isMirroredOrSheared(mScene.GetWorldMatrix(resolved.Body)))
                    {
                        Add(IssueSeverity::WARNING, entity, info.Name, field.Name, "the body '" + mScene.GetName(resolved.Body) + "' is mirrored or sheared by its transform or a parent's: the point '" + mScene.GetName(resolved.Point) + "' is not drawn where the run puts it");
                    }
                    if(firstBody == NullEntity)
                    {
                        firstBody = resolved.Body;
                        firstName = mScene.GetName(resolved.Point);
                    }
                    else if(resolved.Body == firstBody)
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, field.Name, "the points '" + firstName + "' and '" + mScene.GetName(resolved.Point) + "' are both on '" + mScene.GetName(resolved.Body) + "': body i and body j are the same body");
                    }
                }
            }

            // One reference: `place` is the field's name, or "<field>/<index>" for an element of a list.
            void CheckReference(const Uuid& entity, const ComponentInfo& info, const FieldInfo& field, const std::string& place, const Uuid& target, bool enabled)
            {
                if(target.IsNil())
                {
                    if(field.Required && enabled)
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, place, "no entity is set");
                    }
                    return;
                }
                const Entity found = mScene.FindEntity(target);
                if(found == NullEntity)
                {
                    Add(IssueSeverity::ERROR, entity, info.Name, place, "references the entity " + target.ToString() + ", which does not exist");
                    return;
                }
                if(field.RequiredComponent != nullptr)
                {
                    const ComponentInfo* required = findComponent(field.RequiredComponent);
                    if(required != nullptr && !mScene.HasComponent(found, *required))
                    {
                        Add(IssueSeverity::ERROR, entity, info.Name, place, "references '" + mScene.GetName(found) + "' (" + target.ToString() + "), which has no " + field.RequiredComponent + " component");
                    }
                }
            }

            const Scene& mScene;
            ModeMask mMode;
            std::vector<ExpressionParameter> mParameters;
            std::vector<SceneIssue> mIssues;
        };
    }

    std::vector<SceneIssue> validateScene(const Scene& scene)
    {
        return Validator(scene).Run();
    }

    std::vector<ExpressionParameter> getExpressionParameters(const SimSettings& settings)
    {
        std::vector<ExpressionParameter> parameters;
        for(const Property& property : settings.Parameters)
        {
            if(const double* number = std::get_if<double>(&property.Value))
            {
                parameters.push_back({property.Name, *number});
            }
        }
        return parameters;
    }
}
