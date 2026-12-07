#include "modelcheck.h"

#include <cmath>
#include <numbers>
#include <unordered_map>

#include <glm/gtc/quaternion.hpp>

#include "mse/core/json.h"
#include "mse/scene/attachment.h"

#include "modelplan.h"

namespace mse
{
    namespace
    {
        // A root body's rotation is taken as it is stored if its length differs from 1 by at most this: a quaternion
        // written with full precision is within a few 1e-16, and normalizing it again would change its last bits
        // (and with them every number of the run).
        constexpr double UnitTolerance = 1e-12;
        // A planar body may be tilted out of the XY plane by at most this (the XY part of its Z axis): rounding of a
        // rotation built from an angle about Z stays far below it, a deliberate tilt far above.
        constexpr double TiltTolerance = 1e-9;
        // Body.angle and the angle of the transform's rotation may differ by this (apart from whole turns): the
        // conversion of an angle to a quaternion and back is exact to about 1e-15.
        constexpr double AngleTolerance = 1e-9;
        // msim-core refuses a kinematic tolerance of 5 or more: its Newton iteration starts from an update of 5.
        constexpr double KinematicToleranceLimit = 5.0;

        uint32_t findBody(const std::unordered_map<Uuid, uint32_t>& index, const Uuid& id, bool& found)
        {
            const auto it = index.find(id);
            found = it != index.end();
            return found ? it->second : 0;
        }

        // The point of an element on the body `body` (the body field's): an attachment point when the point field
        // is set (false if it does not resolve onto that body), else the typed vectors.
        bool resolvePoint(const Scene& scene, const Uuid& pointField, uint32_t body, const Uuid& bodyId, const Vec3& typedP, const Vec3& typedQ, ResolvedPoint& resolved)
        {
            resolved.Body = body;
            resolved.P = typedP;
            resolved.Q = typedQ;
            if(pointField.IsNil())
            {
                return true;
            }
            AttachedPoint point;
            if(resolveAttachmentPoint(scene, pointField, point) != AttachmentStatus::RESOLVED || scene.GetId(point.Body) != bodyId)
            {
                return false;
            }
            resolved.Set = true;
            resolved.P = point.P;
            resolved.Q = getAttachmentSecondPoint(point);
            return true;
        }

        const char* coordinateName(DriverCoordinate coordinate)
        {
            switch(coordinate)
            {
            case DriverCoordinate::X:
                return "x";
            case DriverCoordinate::Y:
                return "y";
            case DriverCoordinate::Z:
                return "z";
            case DriverCoordinate::PHI:
                return "phi";
            case DriverCoordinate::E1:
                return "e1";
            case DriverCoordinate::E2:
                return "e2";
            default:
                return "e3";
            }
        }

        std::string plural(uint32_t count, const char* singular, const char* pluralForm)
        {
            return std::to_string(count) + " " + (count == 1 ? singular : pluralForm);
        }

        class Checker
        {
            public:
            explicit Checker(const Scene& scene)
                : mScene(scene),
                  mSettings(scene.GetSettings()),
                  mPlanar(scene.GetSettings().Dimension == ModelDimension::PLANAR),
                  mKinematic(scene.GetSettings().Analysis == AnalysisType::KINEMATIC)
            {
            }

            ModelReport Run()
            {
                mReport.Issues = validateScene(mScene);
                const ModelPlan plan = planModel(mScene);
                CheckSettings();
                CheckGround(plan);
                CheckBodies(plan);
                CheckConstraints(plan);
                CheckForces();
                Count(plan);
                mReport.Valid = true;
                for(const SceneIssue& issue : mReport.Issues)
                {
                    mReport.Valid = mReport.Valid && issue.Severity != IssueSeverity::ERROR;
                }
                return std::move(mReport);
            }

            private:
            void Add(IssueSeverity severity, Entity entity, const char* component, const char* field, std::string message)
            {
                //the same bound as validateScene's, which may have filled the list already
                if(mReport.Issues.size() < MaxSceneIssues)
                {
                    mReport.Issues.push_back({severity, entity == NullEntity ? Uuid() : mScene.GetId(entity), component, field, std::move(message)});
                }
            }

            void Error(Entity entity, const char* component, const char* field, std::string message)
            {
                Add(IssueSeverity::ERROR, entity, component, field, std::move(message));
            }

            void CheckSettings()
            {
                if(!mPlanar && mKinematic)
                {
                    Error(NullEntity, "SimSettings", "analysis", "a spatial kinematic analysis is not available: the 3-D kinematic solver of msim-core is unfinished (msim-core bug B24). Use a dynamic analysis, or a planar model");
                }
                if(mPlanar && mKinematic && !(mSettings.KinematicTolerance < KinematicToleranceLimit))
                {
                    Error(NullEntity, "SimSettings", "kinematic_tolerance", "must be below 5: msim-core's position iteration starts from an update of 5 and would never run");
                }
            }

            void CheckGround(const ModelPlan& plan)
            {
                if(plan.GroundCount == 0)
                {
                    Error(NullEntity, "Body", "ground", "the model has no ground body: exactly one body must have 'ground' set (the simulation needs a fixed first body)");
                }
                else if(plan.GroundCount > 1)
                {
                    std::string names;
                    for(uint32_t i = 0; i < plan.GroundCount; ++i)
                    {
                        names += (i == 0 ? "'" : ", '") + mScene.GetName(plan.Bodies[i]) + "'";
                    }
                    Error(plan.Bodies[1], "Body", "ground", "the model has " + std::to_string(plan.GroundCount) + " ground bodies (" + names + "): exactly one body can be the ground");
                }
            }

            void CheckBodies(const ModelPlan& plan)
            {
                for(Entity body : plan.Bodies)
                {
                    const BodyPose pose = getBodyPose(mScene, body);
                    //finite fields can add up to a place that is not (a child at 1e308 of a parent at 1e308)
                    if(!std::isfinite(pose.Position.x) || !std::isfinite(pose.Position.y) || !std::isfinite(pose.Position.z))
                    {
                        Error(body, "Transform", "position", "the body's place in the world is not finite (its position and its parents' add up beyond the range of numbers)");
                        continue;
                    }
                    if(!mPlanar)
                    {
                        continue;
                    }
                    if(pose.Tilt > TiltTolerance)
                    {
                        Error(body, "Transform", "rotation", "the body is rotated out of the XY plane, which a planar model cannot represent: only a rotation about Z is possible");
                    }
                    //Body.angle and the transform must show the same direction (they may differ by whole turns)
                    else if(std::fabs(std::remainder(pose.Angle - pose.TransformAngle, 2.0 * std::numbers::pi)) > AngleTolerance)
                    {
                        Add(IssueSeverity::WARNING, body, "Body", "angle",
                            "the simulation starts the body at the angle " + formatDouble(pose.Angle) + " rad (Body.angle), but its transform shows it at " + formatDouble(pose.TransformAngle) + " rad: set the transform's rotation to the same angle, or switch use_angle off");
                    }
                }
            }

            void CheckConstraints(const ModelPlan& plan)
            {
                const std::vector<ExpressionParameter> parameters = getExpressionParameters(mSettings);
                //(body, coordinate) -> the driver that drives it
                std::unordered_map<uint64_t, Entity> driven;
                for(const PlannedConstraint& constraint : plan.Constraints)
                {
                    if(constraint.Kind == SimConstraintKind::JOINT)
                    {
                        CheckJoint(plan, constraint);
                    }
                    else if(constraint.Kind == SimConstraintKind::DRIVER)
                    {
                        const DriverComponent& driver = *mScene.TryGet<DriverComponent>(constraint.Source);
                        if(plan.HasGround && constraint.BodyI == 0)
                        {
                            Error(constraint.Source, "Driver", "body", "the driver drives the ground body, which is fixed");
                        }
                        const uint64_t key = (static_cast<uint64_t>(constraint.BodyI) << 8) | static_cast<uint64_t>(driver.Coordinate);
                        const auto [it, inserted] = driven.emplace(key, constraint.Source);
                        if(!inserted)
                        {
                            Error(constraint.Source, "Driver", "coordinate",
                                  std::string("the coordinate ") + coordinateName(driver.Coordinate) + " of '" + mScene.GetName(plan.Bodies[constraint.BodyI]) + "' is driven twice: also by '" + mScene.GetName(it->second) + "'");
                        }
                        ExpressionError parseError;
                        const std::optional<Expression> expression = Expression::Parse(driver.Expression, parameters, parseError);
                        //one that does not parse is validateScene's finding
                        if(expression.has_value() && !isFinite(expression->Evaluate(0.0)))
                        {
                            Error(constraint.Source, "Driver", "expression", "the expression or one of its first two derivatives is not finite at t = 0, where the run starts");
                        }
                    }
                }
            }

            void CheckJoint(const ModelPlan& plan, const PlannedConstraint& constraint)
            {
                const JointComponent& joint = *mScene.TryGet<JointComponent>(constraint.Source);
                //on the points the model uses: an attachment point's, or the typed vectors; a planar model takes their x and
                //y only (an axis along z, such as an attachment point's default, is no axis there: the review of Phase 21)
                const auto apart = [this](const ResolvedPoint& point)
                {
                    return mPlanar ? (point.Q.x != point.P.x || point.Q.y != point.P.y) : point.Q != point.P;
                };
                const bool axisI = apart(constraint.PointI);
                const bool axisJ = apart(constraint.PointJ);
                const auto noAxis = [&](bool i, const char* typed)
                {
                    const ResolvedPoint& point = i ? constraint.PointI : constraint.PointJ;
                    if(!point.Set)
                    {
                        Error(constraint.Source, "Joint", i ? "qi" : "qj", typed);
                        return;
                    }
                    const Uuid& id = i ? joint.PointI : joint.PointJ;
                    Error(constraint.Source, "Joint", i ? "point_i" : "point_j", "the point '" + mScene.GetName(mScene.FindEntity(id)) + "' has a zero axis: the joint has no axis on body " + (i ? "i" : "j") + (mPlanar ? " (a planar model takes the axis's x and y only)" : ""));
                };
                switch(joint.Type)
                {
                case JointType::FIXED:
                    if(plan.HasGround && constraint.BodyI == 0)
                    {
                        Error(constraint.Source, "Joint", "body_i", "body i of a fixed joint is the ground, which is fixed already: make the body to be held body i");
                    }
                    else if(plan.HasGround && constraint.BodyJ != 0)
                    {
                        Error(constraint.Source, "Joint", "body_j", "a fixed joint holds body i to the ground where it is defined: body j must be the ground body (msim-core has no joint that welds two moving bodies)");
                    }
                    break;
                case JointType::PRISMATIC:
                    if(!axisI)
                    {
                        noAxis(true, mPlanar ? "qi equals pi: the joint has no axis on body i (the line of translation runs through pi and qi; a planar model takes their x and y only)" : "qi equals pi: the joint has no axis on body i (the line of translation runs through pi and qi)");
                    }
                    if(!mPlanar && !axisJ)
                    {
                        noAxis(false, "qj equals pj: the joint has no axis on body j");
                    }
                    break;
                case JointType::REVOLUTE:
                case JointType::CYLINDRICAL:
                case JointType::UNIVERSAL:
                    //a planar revolute joint is a point: it has no axis to give
                    if(!mPlanar && !axisI)
                    {
                        noAxis(true, joint.Type == JointType::UNIVERSAL ? "qi equals pi: the joint has no arm on body i" : "qi equals pi: the joint has no axis on body i");
                    }
                    if(!mPlanar && !axisJ)
                    {
                        noAxis(false, joint.Type == JointType::UNIVERSAL ? "qj equals pj: the joint has no arm on body j" : "qj equals pj: the joint has no axis on body j");
                    }
                    break;
                case JointType::DISTANCE:
                    if(!(joint.Length > 0.0))
                    {
                        Error(constraint.Source, "Joint", "length", "the length of a distance joint must be greater than 0 (points that coincide are a spherical joint)");
                    }
                    break;
                default:
                    break;
                }
            }

            void CheckForces()
            {
                if(!mKinematic)
                {
                    return;
                }
                for(Entity entity : mScene.GetEntitiesInOrder())
                {
                    const ForceComponent* force = mScene.TryGet<ForceComponent>(entity);
                    if(force != nullptr && force->Enabled && force->Type != ForceType::GRAVITY)
                    {
                        Add(IssueSeverity::WARNING, entity, "Force", "type", "dynamic force element is ignored in a kinematic model (motion is prescribed by drivers)");
                    }
                }
            }

            void Count(const ModelPlan& plan)
            {
                const uint32_t perBody = mPlanar ? 3 : 6;
                mReport.Bodies = static_cast<uint32_t>(plan.Bodies.size());
                mReport.Coordinates = mReport.Bodies * perBody;
                mReport.SpringDampers = static_cast<uint32_t>(plan.SpringDampers.size());
                mReport.Points = static_cast<uint32_t>(plan.Points.size());
                uint32_t groundRows = 0;
                uint32_t jointRows = 0;
                for(const PlannedConstraint& constraint : plan.Constraints)
                {
                    switch(constraint.Kind)
                    {
                    case SimConstraintKind::GROUND:
                        groundRows += constraint.Rows;
                        break;
                    case SimConstraintKind::JOINT:
                        mReport.Joints++;
                        jointRows += constraint.Rows;
                        break;
                    default:
                        mReport.Drivers++;
                        break;
                    }
                }
                mReport.ConstraintEquations = groundRows + jointRows + mReport.Drivers;
                mReport.DegreesOfFreedom = static_cast<int32_t>(mReport.Coordinates) - static_cast<int32_t>(mReport.ConstraintEquations);
                const int32_t freedom = mReport.DegreesOfFreedom;

                std::string text = plural(mReport.Bodies, "body", "bodies") + " (the ground included) with " + std::to_string(perBody) + " coordinates each (" + (mPlanar ? "x, y and the angle" : "the position and three rotations") + "): "
                                   + std::to_string(mReport.Coordinates) + " coordinates. Constraint equations: " + std::to_string(groundRows) + " hold the ground, " + std::to_string(jointRows) + " come from " + plural(mReport.Joints, "joint", "joints") + ", "
                                   + std::to_string(mReport.Drivers) + " from " + plural(mReport.Drivers, "driver", "drivers") + ": " + std::to_string(mReport.ConstraintEquations) + " in all. Degrees of freedom: " + std::to_string(mReport.Coordinates) + " - "
                                   + std::to_string(mReport.ConstraintEquations) + " = " + std::to_string(freedom) + ". ";
                if(freedom == 0)
                {
                    text += mKinematic ? "The joints and drivers determine the motion completely, as a kinematic analysis needs." : "The joints and drivers determine the motion completely; the dynamic analysis computes the forces that motion needs.";
                }
                else if(freedom > 0)
                {
                    text += mKinematic ? "A kinematic analysis needs 0: the motion is not determined until " + plural(static_cast<uint32_t>(freedom), "more coordinate is", "more coordinates are") + " driven or constrained."
                                       : "The model can move in " + plural(static_cast<uint32_t>(freedom), "independent way", "independent ways") + " under its forces.";
                }
                else
                {
                    text += "There are more constraint equations than coordinates: some constraints repeat or contradict others, and msim-core cannot solve such a system.";
                }
                mReport.Explanation = std::move(text);

                if(mKinematic && freedom != 0)
                {
                    Error(NullEntity, "SimSettings", "analysis",
                          "a kinematic analysis needs as many constraint equations as coordinates: the model has " + std::to_string(mReport.Coordinates) + " coordinates and " + std::to_string(mReport.ConstraintEquations) + " constraint equations ("
                              + std::to_string(freedom) + " degrees of freedom)");
                }
                else if(!mKinematic && freedom < 0)
                {
                    Error(NullEntity, "SimSettings", "analysis",
                          "the model has more constraint equations (" + std::to_string(mReport.ConstraintEquations) + ") than coordinates (" + std::to_string(mReport.Coordinates) + "): constraints repeat or contradict each other, which msim-core cannot solve");
                }
            }

            const Scene& mScene;
            const SimSettings& mSettings;
            bool mPlanar;
            bool mKinematic;
            ModelReport mReport;
        };
    }

    ModelPlan planModel(const Scene& scene)
    {
        ModelPlan plan;
        const ModelDimension dimension = scene.GetSettings().Dimension;
        const std::vector<Entity> entities = scene.GetEntitiesInOrder();
        //the ground bodies first, then the others, each group in scene order
        for(Entity entity : entities)
        {
            const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body != nullptr && body->Ground)
            {
                plan.Bodies.push_back(entity);
            }
        }
        plan.GroundCount = static_cast<uint32_t>(plan.Bodies.size());
        plan.HasGround = plan.GroundCount == 1;
        for(Entity entity : entities)
        {
            const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body != nullptr && !body->Ground)
            {
                plan.Bodies.push_back(entity);
            }
        }
        std::unordered_map<Uuid, uint32_t> index;
        for(uint32_t i = 0; i < plan.Bodies.size(); ++i)
        {
            index.emplace(scene.GetId(plan.Bodies[i]), i);
        }

        for(uint32_t i = 0; i < plan.GroundCount; ++i)
        {
            plan.Constraints.push_back({plan.Bodies[i], SimConstraintKind::GROUND, i, i, getJointEquationCount(JointType::FIXED, dimension), {}, {}});
        }
        for(Entity entity : entities)
        {
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                bool foundI = false;
                bool foundJ = false;
                const uint32_t bodyI = findBody(index, joint->BodyI, foundI);
                const uint32_t bodyJ = findBody(index, joint->BodyJ, foundJ);
                PlannedConstraint planned{entity, SimConstraintKind::JOINT, bodyI, bodyJ, getJointEquationCount(joint->Type, dimension), {}, {}};
                //a fixed joint has no points: its point fields mean nothing
                const bool points = joint->Type != JointType::FIXED;
                const Uuid noPoint;
                if(foundI && foundJ && bodyI != bodyJ && resolvePoint(scene, points ? joint->PointI : noPoint, bodyI, joint->BodyI, joint->Pi, joint->Qi, planned.PointI)
                   && resolvePoint(scene, points ? joint->PointJ : noPoint, bodyJ, joint->BodyJ, joint->Pj, joint->Qj, planned.PointJ))
                {
                    plan.Constraints.push_back(planned);
                }
            }
            if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity))
            {
                bool found = false;
                const uint32_t body = findBody(index, driver->Body, found);
                if(found)
                {
                    plan.Constraints.push_back({entity, SimConstraintKind::DRIVER, body, body, 1, {}, {}});
                }
            }
            if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity))
            {
                bool foundI = false;
                bool foundJ = false;
                const uint32_t bodyI = findBody(index, spring->BodyI, foundI);
                const uint32_t bodyJ = findBody(index, spring->BodyJ, foundJ);
                PlannedSpringDamper planned{entity, bodyI, bodyJ, {}, {}};
                if(spring->Enabled && foundI && foundJ && resolvePoint(scene, spring->PointI, bodyI, spring->BodyI, spring->Pi, spring->Pi, planned.PointI) && resolvePoint(scene, spring->PointJ, bodyJ, spring->BodyJ, spring->Pj, spring->Pj, planned.PointJ))
                {
                    plan.SpringDampers.push_back(planned);
                }
            }
            if(const PointOfInterestComponent* point = scene.TryGet<PointOfInterestComponent>(entity))
            {
                bool found = false;
                const uint32_t body = findBody(index, point->Body, found);
                PlannedPoint planned{entity, body, {}};
                if(found && resolvePoint(scene, point->Point, body, point->Body, point->Position, point->Position, planned.Point))
                {
                    plan.Points.push_back(planned);
                }
            }
        }
        return plan;
    }

    BodyPose getBodyPose(const Scene& scene, Entity entity)
    {
        BodyPose pose;
        const TransformComponent& transform = *scene.TryGet<TransformComponent>(entity);
        const Mat4 world = scene.GetWorldMatrix(entity);
        if(scene.GetParent(entity) == NullEntity)
        {
            //a root: the numbers of the transform themselves, so that what a file says reaches the simulation unchanged
            pose.Position = transform.Position;
            const double length = glm::length(transform.Rotation);
            pose.Rotation = std::fabs(length - 1.0) <= UnitTolerance ? transform.Rotation : glm::normalize(transform.Rotation);
        }
        else
        {
            pose.Position = Vec3(world[3]);
            //the world matrix without its scale: each axis at length 1
            glm::dmat3 axes(world);
            for(int32_t column = 0; column < 3; ++column)
            {
                const double length = glm::length(axes[column]);
                if(length > 0.0)
                {
                    axes[column] /= length;
                }
            }
            pose.Rotation = glm::normalize(glm::quat_cast(axes));
        }
        const Vec3 zAxis = glm::mat3_cast(pose.Rotation)[2];
        pose.Tilt = std::sqrt(zAxis.x * zAxis.x + zAxis.y * zAxis.y);
        const Vec3 xAxis = glm::mat3_cast(pose.Rotation)[0];
        pose.TransformAngle = std::atan2(xAxis.y, xAxis.x);
        const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
        pose.Angle = body != nullptr && body->UseAngle ? body->Angle : pose.TransformAngle;
        return pose;
    }

    ModelReport checkModel(const Scene& scene)
    {
        return Checker(scene).Run();
    }
}
