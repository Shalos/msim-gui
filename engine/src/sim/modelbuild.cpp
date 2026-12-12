#include "modelbuild.h"

#include <cmath>
#include <iostream>
#include <limits>
#include <streambuf>
#include <unordered_map>
#include <vector>

#include <glm/gtc/quaternion.hpp>

#include "mse/core/expression.h"
#include "mse/core/json.h"
#include "mse/scene/fieldbinding.h"
#include "mse/scene/gravity.h"

#include "msim/2D/simenvironment2d.h"
#include "msim/3D/simenvironment.h"
#include "msim/results.h"
#include "msim/simulation.h"

#include "modelplan.h"

namespace mse
{
    namespace
    {
        // A violation of the constraints, or of their velocity form, above this at the start is reported as a
        // warning. Rounding of an assembled model stays many orders below it; a joint point off by a visible amount
        // is far above it in any unit system in use.
        constexpr double StartTolerance = 1e-6;
        // Characters kept of what msim-core prints during one call; its messages are one short line each.
        constexpr uint32_t CaptureCapacity = 240;

        // Collects what is written to a stream, up to CaptureCapacity characters; the rest is counted and dropped.
        class CaptureBuffer : public std::streambuf
        {
            public:
            void Reset()
            {
                mSize = 0;
            }

            bool IsEmpty() const
            {
                return mSize == 0;
            }

            // The first line of the text (msim-core repeats a message at every stage of a step).
            std::string GetText() const
            {
                uint32_t size = 0;
                while(size < mSize && mText[size] != '\n' && mText[size] != '\r')
                {
                    size++;
                }
                return std::string(mText, size);
            }

            protected:
            int_type overflow(int_type c) override
            {
                if(!traits_type::eq_int_type(c, traits_type::eof()) && mSize < CaptureCapacity)
                {
                    mText[mSize] = traits_type::to_char_type(c);
                    mSize++;
                }
                return traits_type::not_eof(c);
            }

            std::streamsize xsputn(const char* text, std::streamsize count) override
            {
                for(std::streamsize i = 0; i < count && mSize < CaptureCapacity; ++i)
                {
                    mText[mSize] = text[i];
                    mSize++;
                }
                return count;
            }

            private:
            char mText[CaptureCapacity] = {};
            uint32_t mSize = 0;
        };

        // While it lives, std::cout writes into the buffer.
        class CoutCapture
        {
            public:
            explicit CoutCapture(CaptureBuffer& buffer)
                : mPrevious(std::cout.rdbuf(&buffer))
            {
            }

            ~CoutCapture()
            {
                std::cout.rdbuf(mPrevious);
            }

            CoutCapture(const CoutCapture&) = delete;
            CoutCapture& operator=(const CoutCapture&) = delete;

            private:
            std::streambuf* mPrevious;
        };

        // The driver functions msim-core calls: the context is the driver's compiled expression.
        double driverValue(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).Value;
        }

        double driverFirst(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).First;
        }

        double driverSecond(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).Second;
        }

        ml::StaticMatrix<2, 1> toPlanar(const Vec3& v)
        {
            return ml::StaticMatrix<2, 1>(v.x, v.y);
        }

        ml::StaticMatrix<3, 1> toSpatial(const Vec3& v)
        {
            return ml::StaticMatrix<3, 1>(v.x, v.y, v.z);
        }

        // The joint's points are the plan's (modelplan.h ResolvedPoint): an attachment point's P and Q, or the
        // typed vectors.
        template <template <class> class J>
        void addPlanarJoint(msim::planar::SimEnvironment& env, msim::planar::body<double>& bodyI, msim::planar::body<double>& bodyJ, const PlannedConstraint& planned)
        {
            msim::planar::JointData<double>& data = env.CreateJoint<msim::planar::JointData, J>(bodyI, bodyJ);
            data.Pi = toPlanar(planned.PointI.P);
            data.Qi = toPlanar(planned.PointI.Q);
            data.Pj = toPlanar(planned.PointJ.P);
            data.Qj = toPlanar(planned.PointJ.Q);
        }

        template <template <class> class J>
        void addSpatialJoint(msim::spatial::SimEnvironment& env, msim::spatial::body<double>& bodyI, msim::spatial::body<double>& bodyJ, const PlannedConstraint& planned, const JointComponent& joint)
        {
            msim::spatial::JointData<double>& data = env.CreateJoint<msim::spatial::JointData, J>(bodyI, bodyJ);
            data.Pi = toSpatial(planned.PointI.P);
            data.Qi = toSpatial(planned.PointI.Q);
            data.Pj = toSpatial(planned.PointJ.P);
            data.Qj = toSpatial(planned.PointJ.Q);
            data.L = joint.Length;
        }

        void fillNaN(std::span<double> frame, uint32_t from)
        {
            for(uint32_t i = from; i < frame.size(); ++i)
            {
                frame[i] = std::numeric_limits<double>::quiet_NaN();
            }
        }

        void copyColumn(const ml::DynamicMatrix<double>& from, std::span<double> frame, uint32_t offset, uint32_t count)
        {
            for(uint32_t i = 0; i < count; ++i)
            {
                frame[offset + i] = from(i);
            }
        }

        uint32_t elementCount(const ml::DynamicMatrix<double>& matrix)
        {
            return matrix.getRows() * matrix.getCols();
        }
    }

    struct SimModel::Impl
    {
        SimModelInfo Info;
        SimFrameLayout Layout;
        // One of the two, by the model's dimension; Sim points at it.
        std::unique_ptr<msim::planar::SimEnvironment> Planar;
        std::unique_ptr<msim::spatial::SimEnvironment> Spatial;
        msim::Simulation* Sim = nullptr;
        // The drivers' compiled expressions: msim-core holds pointers to them as the drivers' contexts.
        std::vector<std::unique_ptr<Expression>> Expressions;
        // Planar bodies: the world z they are drawn at (the simulation has no z).
        std::vector<double> PlaneOffsets;
        CaptureBuffer Captured;
        std::string Error;
        uint64_t StepCount = 0;
        // msim-core's results of the last WriteFrame, while they are those of the current state (a kinematic
        // model's velocities are read from them); nullptr after a Step or Begin.
        const msim::Results* CurrentResults = nullptr;
        // Per body: the contact force and torque that are set on it in msim-core, and whether one is.
        std::vector<Vec3> ContactForces;
        std::vector<Vec3> ContactTorques;
        std::vector<uint8_t> HasContactForce;
        uint32_t ContactForceCount = 0;
        // The same for the force a script sets.
        std::vector<Vec3> ScriptForces;
        std::vector<Vec3> ScriptTorques;
        std::vector<uint8_t> HasScriptForce;
        uint32_t ScriptForceCount = 0;
        // And for the force the signal blocks' actuators set.
        std::vector<Vec3> BlockForces;
        std::vector<Vec3> BlockTorques;
        std::vector<uint8_t> HasBlockForce;
        uint32_t BlockForceCount = 0;
        // Layer 4: ForceComponent elements (mse/sim/forcerun.h).
        std::vector<Vec3> ElementForces;
        std::vector<Vec3> ElementTorques;
        std::vector<uint8_t> HasElementForce;
        uint32_t ElementForceCount = 0;
        // Layer 5: External host/SDK wrenches (RuntimePlayer / C SDK).
        std::vector<Vec3> ExternalForces;
        std::vector<Vec3> ExternalTorques;
        std::vector<uint8_t> HasExternalForce;
        uint32_t ExternalForceCount = 0;
        // msim-core's spring-dampers, by index (one of the two lists, by the dimension): it keeps them in a vector
        // that is reserved before the first is created and never grows afterwards, so the addresses stay valid.
        std::vector<msim::planar::SpringDamper<double>*> PlanarSprings;
        std::vector<msim::spatial::SpringDamper<double>*> SpatialSprings;
        // A spring-damper's values differ from the model as built (Begin puts them back).
        bool SpringsChanged = false;
        // Per constraint: the text its driver's expression was last compiled from (empty: no driver); the
        // parameters at their current values; whether either differs from the model as built.
        std::vector<std::string> DriverTexts;
        std::vector<ExpressionParameter> Parameters;
        bool DriversChanged = false;
        // Per body: the constant force and torque msim-core is given before contact and script forces are added
        // (ApplyTotalForce) - the body's own force and torque plus its weight, as built (Info.Bodies) until
        // SetBodyLoad changes them -, the body's own force and torque without the weight (what SetBodyLoad takes),
        // whether its weight is part of the force, and whether the load differs from the model as built.
        std::vector<Vec3> LoadForces;
        std::vector<Vec3> LoadTorques;
        std::vector<Vec3> OwnForces;
        std::vector<Vec3> OwnTorques;
        std::vector<Vec3> BuiltOwnForces;
        std::vector<uint8_t> HasWeight;
        std::vector<uint8_t> LoadChanged;
        bool LoadsChanged = false;
        // The bindings of the scene the model was built from (mse/scene/fieldbinding.h) whose fields msim-core
        // takes between steps (FieldBinding::RUN), in scene order: the parameter, the body or spring-damper
        // (index into Info.Bodies or Info.SpringDampers), the key. StartBindings: the parameters of the bindings
        // that only take effect at the start (FieldBinding::START), one entry per binding.
        struct RunBinding
        {
            std::string Parameter;
            bool Body = false;
            uint32_t Index = 0;
            BindingKey Key;
        };
        std::vector<RunBinding> RunBindings;
        std::vector<std::string> StartBindings;

        void BuildPlanar(const Scene& scene, const ModelPlan& plan);
        void BuildSpatial(const Scene& scene, const ModelPlan& plan);
        void FillInfo(const Scene& scene, const ModelPlan& plan);
        bool IsStateFinite() const;
        void ApplyBodyForce(uint32_t body, const Vec3& force, const Vec3& torque);
        void ApplyTotalForce(uint32_t body);
        bool CompileDriver(uint32_t constraint, std::string_view text, std::string& error);
        void RestoreParameters();
        void FillBindings(const Scene& scene, const ModelPlan& plan);
        // The value a binding gives its field now (the field's current value in the model with the parameter's
        // written into it), as a field value of the binding's component: written into `component`, which is a
        // BodyComponent or a SpringDamperComponent filled with the model's current values.
        void ReadCurrent(const RunBinding& binding, BodyComponent& body, SpringDamperComponent& spring) const;
    };

    // Tells msim-core the whole force and torque of a body. SetBodyForce replaces the body's own force, so the
    // caller gives the constant part with every value; a planar model takes the force's x and y and the torque's
    // z; a spatial body's torque is taken in the world frame for every body but the first (the ground, which is
    // never given a force here).
    void SimModel::Impl::ApplyBodyForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Captured.Reset();
        CoutCapture capture(Captured);
        Sim->SetBodyForce(body, toSpatial(force), toSpatial(torque));
    }

    // The whole force of a body as msim-core gets it: the constant part (LoadForces: the numbers the model was built
    // with until SetBodyLoad changes them), then the contact force, then the script force, then the blocks' force,
    // each added only if it is set. A body without either gets the very numbers of its constant part (nothing is added to them, not even a
    // zero, which would turn a -0 into +0), and a body with a contact force alone gets the sum "constant + contact"
    // it has always got.
    void SimModel::Impl::ApplyTotalForce(uint32_t body)
    {
        Vec3 force = LoadForces[body];
        Vec3 torque = LoadTorques[body];
        if(HasContactForce[body] != 0)
        {
            force = force + ContactForces[body];
            torque = torque + ContactTorques[body];
        }
        if(HasScriptForce[body] != 0)
        {
            force = force + ScriptForces[body];
            torque = torque + ScriptTorques[body];
        }
        if(HasBlockForce[body] != 0)
        {
            force = force + BlockForces[body];
            torque = torque + BlockTorques[body];
        }
        if(HasElementForce[body] != 0)
        {
            force = force + ElementForces[body];
            torque = torque + ElementTorques[body];
        }
        if(HasExternalForce[body] != 0)
        {
            force = force + ExternalForces[body];
            torque = torque + ExternalTorques[body];
        }
        ApplyBodyForce(body, force, torque);
        CurrentResults = nullptr;
    }

    // Compiles a driver's expression with the current parameters into the object msim-core holds a pointer to.
    bool SimModel::Impl::CompileDriver(uint32_t constraint, std::string_view text, std::string& error)
    {
        ExpressionError parseError;
        std::optional<Expression> parsed = Expression::Parse(text, Parameters, parseError);
        if(!parsed.has_value())
        {
            error = parseError.Message;
            return false;
        }
        *Expressions[constraint] = std::move(*parsed);
        DriverTexts[constraint] = std::string(text);
        CurrentResults = nullptr;
        return true;
    }

    void SimModel::Impl::RestoreParameters()
    {
        Parameters.clear();
        for(const auto& parameter : Info.Parameters)
        {
            Parameters.push_back({parameter.Name, parameter.Value});
        }
    }

    void SimModel::Impl::FillInfo(const Scene& scene, const ModelPlan& plan)
    {
        const SimSettings& settings = scene.GetSettings();
        Info.Dimension = settings.Dimension;
        Info.Analysis = settings.Analysis;
        Info.StepSize = settings.StepSize;
        Info.EndTime = settings.EndTime;
        Info.Stabilization = settings.Stabilization;
        Info.Alpha = settings.Alpha;
        Info.Beta = settings.Beta;
        Info.KinematicTolerance = settings.KinematicTolerance;
        Info.Gravity = resolveSceneGravity(scene).Effective;
        for(const ExpressionParameter& parameter : getExpressionParameters(settings))
        {
            Info.Parameters.push_back({parameter.Name, parameter.Value});
        }
        for(Entity entity : plan.Bodies)
        {
            const BodyComponent& body = *scene.TryGet<BodyComponent>(entity);
            SimBodyInfo info;
            info.Id = scene.GetId(entity);
            info.Name = scene.GetName(entity);
            info.Ground = body.Ground;
            if(!body.Ground)
            {
                info.Mass = body.Mass;
                info.Inertia = body.Inertia;
                info.Force = body.Force;
                if(body.Gravity)
                {
                    info.Force += body.Mass * Info.Gravity;
                }
                info.Torque = body.Torque;
            }
            BuiltOwnForces.push_back(body.Ground ? Vec3(0.0) : body.Force);
            OwnForces.push_back(BuiltOwnForces.back());
            OwnTorques.push_back(info.Torque);
            HasWeight.push_back(!body.Ground && body.Gravity ? 1 : 0);
            Info.Bodies.push_back(std::move(info));
        }
        uint32_t row = 0;
        for(const PlannedConstraint& planned : plan.Constraints)
        {
            SimConstraintInfo info;
            info.Id = scene.GetId(planned.Source);
            info.Name = scene.GetName(planned.Source);
            info.Kind = planned.Kind;
            info.BodyI = planned.BodyI;
            info.BodyJ = planned.BodyJ;
            info.FirstRow = row;
            info.RowCount = planned.Rows;
            row += planned.Rows;
            if(planned.Kind == SimConstraintKind::JOINT)
            {
                info.Type = scene.TryGet<JointComponent>(planned.Source)->Type;
            }
            else if(planned.Kind == SimConstraintKind::DRIVER)
            {
                const DriverComponent& driver = *scene.TryGet<DriverComponent>(planned.Source);
                info.Coordinate = driver.Coordinate;
                info.Expression = driver.Expression;
            }
            Info.Constraints.push_back(std::move(info));
        }
        for(const PlannedSpringDamper& planned : plan.SpringDampers)
        {
            const SpringDamperComponent& spring = *scene.TryGet<SpringDamperComponent>(planned.Source);
            Info.SpringDampers.push_back({scene.GetId(planned.Source), scene.GetName(planned.Source), planned.BodyI, planned.BodyJ, planned.PointI.P, planned.PointJ.P, spring.FreeLength, spring.Stiffness, spring.Damping, spring.ActuatorForce});
        }
        for(const PlannedPoint& planned : plan.Points)
        {
            Info.Points.push_back({scene.GetId(planned.Source), scene.GetName(planned.Source), planned.Body, planned.Point.P});
        }
        Layout = makeFrameLayout(Info, 0);
        ContactForces.assign(Info.Bodies.size(), Vec3(0.0));
        ContactTorques.assign(Info.Bodies.size(), Vec3(0.0));
        HasContactForce.assign(Info.Bodies.size(), 0);
        ScriptForces.assign(Info.Bodies.size(), Vec3(0.0));
        ScriptTorques.assign(Info.Bodies.size(), Vec3(0.0));
        HasScriptForce.assign(Info.Bodies.size(), 0);
        BlockForces.assign(Info.Bodies.size(), Vec3(0.0));
        BlockTorques.assign(Info.Bodies.size(), Vec3(0.0));
        HasBlockForce.assign(Info.Bodies.size(), 0);
        ElementForces.assign(Info.Bodies.size(), Vec3(0.0));
        ElementTorques.assign(Info.Bodies.size(), Vec3(0.0));
        HasElementForce.assign(Info.Bodies.size(), 0);
        ExternalForces.assign(Info.Bodies.size(), Vec3(0.0));
        ExternalTorques.assign(Info.Bodies.size(), Vec3(0.0));
        HasExternalForce.assign(Info.Bodies.size(), 0);
        for(const SimBodyInfo& body : Info.Bodies)
        {
            LoadForces.push_back(body.Force);
            LoadTorques.push_back(body.Torque);
        }
        LoadChanged.assign(Info.Bodies.size(), 0);
        RestoreParameters();
        for(const SimConstraintInfo& constraint : Info.Constraints)
        {
            DriverTexts.push_back(constraint.Kind == SimConstraintKind::DRIVER ? constraint.Expression : std::string());
        }
    }

    void SimModel::Impl::FillBindings(const Scene& scene, const ModelPlan& plan)
    {
        //which body and which spring-damper of the model an entity is
        std::unordered_map<Entity, uint32_t> bodies;
        std::unordered_map<Entity, uint32_t> springs;
        for(uint32_t i = 0; i < plan.Bodies.size(); ++i)
        {
            bodies[plan.Bodies[i]] = i;
        }
        for(uint32_t i = 0; i < plan.SpringDampers.size(); ++i)
        {
            springs[plan.SpringDampers[i].Source] = i;
        }
        const ComponentInfo* bodyInfo = findComponent("Body");
        const ComponentInfo* springInfo = findComponent("SpringDamper");
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
            if(bindings == nullptr)
            {
                continue;
            }
            //only valid bindings reach a model (checkModel refuses a scene with an invalid one)
            for(const Property& property : bindings->Fields)
            {
                BindingKey key;
                std::string ignored;
                const std::string* parameter = std::get_if<std::string>(&property.Value);
                if(parameter == nullptr || !parseBindingKey(property.Name, key, ignored))
                {
                    continue;
                }
                if(key.Field->Binding == FieldBinding::START)
                {
                    StartBindings.push_back(*parameter);
                    continue;
                }
                //RUN: the fields the model's setters take (SetBodyLoad, SetSpringDamper)
                const auto body = bodies.find(entity);
                const auto spring = springs.find(entity);
                if(key.Component == bodyInfo && body != bodies.end() && !Info.Bodies[body->second].Ground)
                {
                    RunBindings.push_back({*parameter, true, body->second, key});
                }
                else if(key.Component == springInfo && spring != springs.end())
                {
                    RunBindings.push_back({*parameter, false, spring->second, key});
                }
            }
        }
    }

    void SimModel::Impl::ReadCurrent(const RunBinding& binding, BodyComponent& body, SpringDamperComponent& spring) const
    {
        if(binding.Body)
        {
            body.Force = OwnForces[binding.Index];
            body.Torque = OwnTorques[binding.Index];
            return;
        }
        const SimSpringDamperInfo& info = Info.SpringDampers[binding.Index];
        double values[4] = {info.FreeLength, info.Stiffness, info.Damping, info.ActuatorForce};
        if(binding.Index < PlanarSprings.size())
        {
            const msim::planar::SpringDamper<double>& now = *PlanarSprings[binding.Index];
            values[0] = now.FreeLength;
            values[1] = now.Stiffness;
            values[2] = now.Damping;
            values[3] = now.ActuatorForce;
        }
        else if(binding.Index < SpatialSprings.size())
        {
            const msim::spatial::SpringDamper<double>& now = *SpatialSprings[binding.Index];
            values[0] = now.FreeLength;
            values[1] = now.Stiffness;
            values[2] = now.Damping;
            values[3] = now.ActuatorForce;
        }
        spring.FreeLength = values[0];
        spring.Stiffness = values[1];
        spring.Damping = values[2];
        spring.ActuatorForce = values[3];
    }

    void SimModel::Impl::BuildPlanar(const Scene& scene, const ModelPlan& plan)
    {
        Planar = std::make_unique<msim::planar::SimEnvironment>();
        Sim = Planar.get();
        msim::planar::SimEnvironment& env = *Planar;
        const bool dynamic = Info.Analysis == AnalysisType::DYNAMIC;
        //exactly what is created below, so the references msim-core hands out stay valid while the model is built
        env.ReserveSystemData(static_cast<uint32_t>(plan.Bodies.size()), static_cast<uint32_t>(plan.Constraints.size()), static_cast<uint32_t>(plan.SpringDampers.size()));
        env.SetSolver(dynamic);

        std::vector<msim::planar::body<double>*> bodies;
        for(uint32_t i = 0; i < plan.Bodies.size(); ++i)
        {
            const BodyComponent& component = *scene.TryGet<BodyComponent>(plan.Bodies[i]);
            const BodyPose pose = getBodyPose(scene, plan.Bodies[i]);
            msim::planar::body<double>& body = env.CreateBody<msim::planar::body>();
            body.Position = toPlanar(pose.Position);
            body.RZRotation = pose.Angle;
            PlaneOffsets.push_back(pose.Position.z);
            //the ground keeps msim-core's defaults: at rest, and its mass properties are never used
            if(!component.Ground)
            {
                if(dynamic)
                {
                    body.Velocity = toPlanar(component.LinearVelocity);
                    body.RZVelocity = component.AngularVelocity.z;
                }
                body.Mass = Info.Bodies[i].Mass;
                body.Inertia = Info.Bodies[i].Inertia.z;
                body.Forces = toPlanar(Info.Bodies[i].Force);
                body.Torque = Info.Bodies[i].Torque.z;
            }
            bodies.push_back(&body);
        }

        for(uint32_t c = 0; c < plan.Constraints.size(); ++c)
        {
            const PlannedConstraint& planned = plan.Constraints[c];
            msim::planar::body<double>& bodyI = *bodies[planned.BodyI];
            msim::planar::body<double>& bodyJ = *bodies[planned.BodyJ];
            if(planned.Kind == SimConstraintKind::GROUND)
            {
                env.CreateJoint<msim::planar::JointData, msim::planar::fixed>(bodyI);
            }
            else if(planned.Kind == SimConstraintKind::JOINT)
            {
                const JointComponent& joint = *scene.TryGet<JointComponent>(planned.Source);
                switch(joint.Type)
                {
                case JointType::REVOLUTE:
                    addPlanarJoint<msim::planar::revolute>(env, bodyI, bodyJ, planned);
                    break;
                case JointType::PRISMATIC:
                    addPlanarJoint<msim::planar::prismatic>(env, bodyI, bodyJ, planned);
                    break;
                default:
                    //fixed (checkModel refuses the spatial types in a planar model): body i held where it is
                    env.CreateJoint<msim::planar::JointData, msim::planar::fixed>(bodyI);
                    break;
                }
            }
            else
            {
                const DriverComponent& driver = *scene.TryGet<DriverComponent>(planned.Source);
                void* context = Expressions[c].get();
                switch(driver.Coordinate)
                {
                case DriverCoordinate::X:
                    env.CreateDriver<msim::planar::JointData, msim::planar::XDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                case DriverCoordinate::Y:
                    env.CreateDriver<msim::planar::JointData, msim::planar::YDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                default:
                    env.CreateDriver<msim::planar::JointData, msim::planar::RzDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                }
            }
        }

        for(uint32_t i = 0; i < plan.SpringDampers.size(); ++i)
        {
            const SimSpringDamperInfo& info = Info.SpringDampers[i];
            msim::planar::SpringDamper<double>& spring = env.CreateSpringDamper<msim::planar::body>(*bodies[info.BodyI], *bodies[info.BodyJ]);
            PlanarSprings.push_back(&spring);
            spring.Pi = toPlanar(info.Pi);
            spring.Pj = toPlanar(info.Pj);
            spring.FreeLength = info.FreeLength;
            spring.Stiffness = info.Stiffness;
            spring.Damping = info.Damping;
            spring.ActuatorForce = info.ActuatorForce;
        }
        if(!dynamic)
        {
            env.SetKinematicTolerance(Info.KinematicTolerance);
        }
    }

    void SimModel::Impl::BuildSpatial(const Scene& scene, const ModelPlan& plan)
    {
        Spatial = std::make_unique<msim::spatial::SimEnvironment>();
        Sim = Spatial.get();
        msim::spatial::SimEnvironment& env = *Spatial;
        env.ReserveSystemData(static_cast<uint32_t>(plan.Bodies.size()), static_cast<uint32_t>(plan.Constraints.size()), static_cast<uint32_t>(plan.SpringDampers.size()));
        env.SetSolver(Info.Analysis == AnalysisType::DYNAMIC);

        std::vector<msim::spatial::body<double>*> bodies;
        for(uint32_t i = 0; i < plan.Bodies.size(); ++i)
        {
            const BodyComponent& component = *scene.TryGet<BodyComponent>(plan.Bodies[i]);
            const BodyPose pose = getBodyPose(scene, plan.Bodies[i]);
            msim::spatial::body<double>& body = env.CreateBody<msim::spatial::body>();
            body.Position = toSpatial(pose.Position);
            body.ErulerP = ml::StaticMatrix<4, 1>(pose.Rotation.w, pose.Rotation.x, pose.Rotation.y, pose.Rotation.z);
            PlaneOffsets.push_back(0.0);
            if(!component.Ground)
            {
                body.Velocity = toSpatial(component.LinearVelocity);
                body.AngularVelocity = toSpatial(component.AngularVelocity);
                body.Mass = Info.Bodies[i].Mass;
                body.Inertia = toSpatial(Info.Bodies[i].Inertia);
                body.Forces = toSpatial(Info.Bodies[i].Force);
                body.Torques = toSpatial(Info.Bodies[i].Torque);
            }
            bodies.push_back(&body);
        }

        for(uint32_t c = 0; c < plan.Constraints.size(); ++c)
        {
            const PlannedConstraint& planned = plan.Constraints[c];
            msim::spatial::body<double>& bodyI = *bodies[planned.BodyI];
            msim::spatial::body<double>& bodyJ = *bodies[planned.BodyJ];
            if(planned.Kind == SimConstraintKind::GROUND)
            {
                env.CreateJoint<msim::spatial::JointData, msim::spatial::fixed>(bodyI);
            }
            else if(planned.Kind == SimConstraintKind::JOINT)
            {
                const JointComponent& joint = *scene.TryGet<JointComponent>(planned.Source);
                switch(joint.Type)
                {
                case JointType::REVOLUTE:
                    addSpatialJoint<msim::spatial::revolute>(env, bodyI, bodyJ, planned, joint);
                    break;
                case JointType::PRISMATIC:
                    addSpatialJoint<msim::spatial::prismatic>(env, bodyI, bodyJ, planned, joint);
                    break;
                case JointType::SPHERICAL:
                    addSpatialJoint<msim::spatial::spherical>(env, bodyI, bodyJ, planned, joint);
                    break;
                case JointType::CYLINDRICAL:
                    addSpatialJoint<msim::spatial::cylindrical>(env, bodyI, bodyJ, planned, joint);
                    break;
                case JointType::DISTANCE:
                    addSpatialJoint<msim::spatial::distance>(env, bodyI, bodyJ, planned, joint);
                    break;
                case JointType::UNIVERSAL:
                    addSpatialJoint<msim::spatial::universal>(env, bodyI, bodyJ, planned, joint);
                    break;
                default:
                    env.CreateJoint<msim::spatial::JointData, msim::spatial::fixed>(bodyI);
                    break;
                }
            }
            else
            {
                const DriverComponent& driver = *scene.TryGet<DriverComponent>(planned.Source);
                void* context = Expressions[c].get();
                switch(driver.Coordinate)
                {
                case DriverCoordinate::X:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::XDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                case DriverCoordinate::Y:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::YDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                case DriverCoordinate::Z:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::ZDriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                case DriverCoordinate::E1:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::E1DriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                case DriverCoordinate::E2:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::E2DriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                default:
                    env.CreateDriver<msim::spatial::JointData, msim::spatial::E3DriverJoint>(bodyI, driverValue, driverFirst, driverSecond, context);
                    break;
                }
            }
        }

        for(uint32_t i = 0; i < plan.SpringDampers.size(); ++i)
        {
            const SimSpringDamperInfo& info = Info.SpringDampers[i];
            msim::spatial::SpringDamper<double>& spring = env.CreateSpringDamper<msim::spatial::body>(*bodies[info.BodyI], *bodies[info.BodyJ]);
            SpatialSprings.push_back(&spring);
            spring.Pi = toSpatial(info.Pi);
            spring.Pj = toSpatial(info.Pj);
            spring.FreeLength = info.FreeLength;
            spring.Stiffness = info.Stiffness;
            spring.Damping = info.Damping;
            spring.ActuatorForce = info.ActuatorForce;
        }
    }

    bool SimModel::Impl::IsStateFinite() const
    {
        const ml::DynamicMatrix<double>& state = Sim->GetY();
        const uint32_t count = elementCount(state);
        for(uint32_t i = 0; i < count; ++i)
        {
            if(!std::isfinite(state(i)))
            {
                return false;
            }
        }
        const ml::DynamicMatrix<double>& q = Sim->GetQ();
        const uint32_t positions = elementCount(q);
        for(uint32_t i = 0; i < positions; ++i)
        {
            if(!std::isfinite(q(i)))
            {
                return false;
            }
        }
        return true;
    }

    SimModel::SimModel()
        : mImpl(std::make_unique<Impl>())
    {
    }

    SimModel::~SimModel() = default;

    std::unique_ptr<SimModel> SimModel::Create(const Scene& scene, ModelReport& report)
    {
        report = checkModel(scene);
        if(!report.Valid)
        {
            return nullptr;
        }
        const auto refuse = [&report](std::string message)
        {
            report.Valid = false;
            if(report.Issues.size() < MaxSceneIssues)
            {
                report.Issues.push_back({IssueSeverity::ERROR, Uuid(), "", "", std::move(message)});
            }
            return nullptr;
        };

        std::unique_ptr<SimModel> model(new SimModel());
        Impl& impl = *model->mImpl;
        const ModelPlan plan = planModel(scene);
        impl.FillInfo(scene, plan);
        impl.FillBindings(scene, plan);
        if(impl.Layout.Size > MaxFrameDoubles)
        {
            return refuse("the model is too large to record: one step has " + std::to_string(impl.Layout.Size) + " values, and at most " + std::to_string(MaxFrameDoubles) + " are recorded");
        }
        //the drivers' expressions, one per constraint (null for a joint), so a driver finds its own by position
        const std::vector<ExpressionParameter> parameters = getExpressionParameters(scene.GetSettings());
        for(const PlannedConstraint& planned : plan.Constraints)
        {
            std::unique_ptr<Expression> expression;
            if(planned.Kind == SimConstraintKind::DRIVER)
            {
                ExpressionError error;
                std::optional<Expression> parsed = Expression::Parse(scene.TryGet<DriverComponent>(planned.Source)->Expression, parameters, error);
                if(!parsed.has_value())
                {
                    //checkModel has parsed it already: this cannot happen, and must not be passed over if it does
                    return refuse("the expression of the driver '" + scene.GetName(planned.Source) + "' does not parse: " + error.Message);
                }
                expression = std::make_unique<Expression>(std::move(*parsed));
            }
            impl.Expressions.push_back(std::move(expression));
        }

        {
            CoutCapture capture(impl.Captured);
            if(impl.Info.Dimension == ModelDimension::PLANAR)
            {
                impl.BuildPlanar(scene, plan);
            }
            else
            {
                impl.BuildSpatial(scene, plan);
            }
            impl.Sim->SetStepSize(impl.Info.StepSize);
            if(impl.Info.Stabilization)
            {
                impl.Sim->SetStabilization(impl.Info.Alpha, impl.Info.Beta);
            }
            else
            {
                impl.Sim->SetStabilization(0.0, 0.0);
            }
            impl.Sim->SimBegin();
        }
        if(!impl.Captured.IsEmpty())
        {
            return refuse("msim-core refused the model: " + impl.Captured.GetText());
        }

        //how well the model starts assembled, from msim-core's own evaluation at the start
        std::vector<double> frame(impl.Layout.Size);
        if(model->WriteFrame(frame))
        {
            const uint32_t rows = impl.Info.GetRowCount();
            uint32_t worstRow = 0;
            uint32_t worstVelocityRow = 0;
            for(uint32_t row = 0; row < rows; ++row)
            {
                const double error = std::fabs(frame[impl.Layout.ConstraintError + row]);
                const double velocityError = std::fabs(frame[impl.Layout.ConstraintVelocityError + row]);
                if(error > report.InitialConstraintError)
                {
                    report.InitialConstraintError = error;
                    worstRow = row;
                }
                if(velocityError > report.InitialVelocityError)
                {
                    report.InitialVelocityError = velocityError;
                    worstVelocityRow = row;
                }
            }
            const auto owner = [&impl](uint32_t row) -> const SimConstraintInfo&
            {
                uint32_t index = 0;
                while(index + 1 < impl.Info.Constraints.size() && row >= impl.Info.Constraints[index].FirstRow + impl.Info.Constraints[index].RowCount)
                {
                    index++;
                }
                return impl.Info.Constraints[index];
            };
            const bool dynamic = impl.Info.Analysis == AnalysisType::DYNAMIC;
            if(report.InitialConstraintError > StartTolerance && report.Issues.size() < MaxSceneIssues)
            {
                const SimConstraintInfo& constraint = owner(worstRow);
                report.Issues.push_back({IssueSeverity::WARNING, constraint.Id, constraint.Kind == SimConstraintKind::DRIVER ? "Driver" : "Joint", "",
                                         "the model does not start assembled: '" + constraint.Name + "' is violated by " + formatDouble(report.InitialConstraintError)
                                             + (dynamic ? " at the start; the stabilization pulls the bodies together during the run" : " at the start; the first step moves the bodies into place")});
            }
            if(dynamic && report.InitialVelocityError > StartTolerance && report.Issues.size() < MaxSceneIssues)
            {
                const SimConstraintInfo& constraint = owner(worstVelocityRow);
                report.Issues.push_back({IssueSeverity::WARNING, constraint.Id, constraint.Kind == SimConstraintKind::DRIVER ? "Driver" : "Joint", "",
                                         "the start velocities do not fit the joints and drivers: '" + constraint.Name + "' is violated by " + formatDouble(report.InitialVelocityError) + " per time unit at the start; the stabilization removes the difference during the run"});
            }
        }
        else if(report.Issues.size() < MaxSceneIssues)
        {
            report.Issues.push_back({IssueSeverity::WARNING, Uuid(), "", "", "msim-core could not evaluate the model at its start: " + model->GetError()});
        }
        impl.Error.clear();
        return model;
    }

    const SimModelInfo& SimModel::GetInfo() const
    {
        return mImpl->Info;
    }

    const SimFrameLayout& SimModel::GetLayout() const
    {
        return mImpl->Layout;
    }

    void SimModel::Begin()
    {
        //the constant loads as built first, so that clearing a contact or script force gives msim-core those
        if(mImpl->LoadsChanged)
        {
            Impl& impl = *mImpl;
            for(uint32_t body = 0; body < impl.Info.Bodies.size(); ++body)
            {
                if(impl.LoadChanged[body] == 0)
                {
                    continue;
                }
                const SimBodyInfo& info = impl.Info.Bodies[body];
                impl.LoadForces[body] = info.Force;
                impl.LoadTorques[body] = info.Torque;
                impl.OwnForces[body] = impl.BuiltOwnForces[body];
                impl.OwnTorques[body] = info.Torque;
                impl.LoadChanged[body] = 0;
                impl.ApplyTotalForce(body);
            }
            impl.LoadsChanged = false;
        }
        ClearContactForces();
        ClearScriptForces();
        ClearBlockForces();
        ClearElementForces();
        ClearExternalForces();
        if(mImpl->SpringsChanged)
        {
            for(uint32_t index = 0; index < mImpl->Info.SpringDampers.size(); ++index)
            {
                const SimSpringDamperInfo& info = mImpl->Info.SpringDampers[index];
                SetSpringDamper(index, {info.FreeLength, info.Stiffness, info.Damping, info.ActuatorForce});
            }
            mImpl->SpringsChanged = false;
        }
        if(mImpl->DriversChanged)
        {
            mImpl->RestoreParameters();
            std::string ignored;
            for(uint32_t constraint = 0; constraint < mImpl->Info.Constraints.size(); ++constraint)
            {
                if(mImpl->Expressions[constraint] != nullptr)
                {
                    //the text the model was built from compiled then, so it compiles now
                    mImpl->CompileDriver(constraint, mImpl->Info.Constraints[constraint].Expression, ignored);
                }
            }
            mImpl->DriversChanged = false;
        }
        mImpl->CurrentResults = nullptr;
        {
            CoutCapture capture(mImpl->Captured);
            mImpl->Captured.Reset();
            mImpl->Sim->SimBegin();
        }
        mImpl->StepCount = 0;
        mImpl->Error.clear();
    }

    bool SimModel::Step()
    {
        Impl& impl = *mImpl;
        impl.Captured.Reset();
        impl.CurrentResults = nullptr;
        {
            CoutCapture capture(impl.Captured);
            impl.Sim->Step();
        }
        impl.StepCount++;
        if(!impl.Captured.IsEmpty())
        {
            impl.Error = "msim-core reported \"" + impl.Captured.GetText() + "\" in step " + std::to_string(impl.StepCount) + " (to t = " + formatDouble(impl.Sim->getTime())
                         + "): the system cannot be solved there (constraints that repeat or contradict each other, a mechanism at a dead point, a joint without an axis, or a position iteration that does not converge)";
            return false;
        }
        if(!impl.IsStateFinite())
        {
            impl.Error = "the state is no longer finite after step " + std::to_string(impl.StepCount) + " (to t = " + formatDouble(impl.Sim->getTime()) + "): the motion has diverged (a step size too large for the model, or a driver expression outside its domain)";
            return false;
        }
        impl.Error.clear();
        return true;
    }

    double SimModel::GetTime() const
    {
        return mImpl->Sim->getTime();
    }

    uint64_t SimModel::GetStepCount() const
    {
        return mImpl->StepCount;
    }

    bool SimModel::WriteFrame(std::span<double> frame)
    {
        Impl& impl = *mImpl;
        const SimFrameLayout& layout = impl.Layout;
        if(frame.size() != layout.Size)
        {
            impl.Error = "the frame has the wrong size";
            return false;
        }
        const uint32_t bodies = static_cast<uint32_t>(impl.Info.Bodies.size());
        const uint32_t constraints = static_cast<uint32_t>(impl.Info.Constraints.size());
        const uint32_t springs = static_cast<uint32_t>(impl.Info.SpringDampers.size());
        const uint32_t rows = impl.Info.GetRowCount();
        const uint32_t coordinates = bodies * layout.Velocities;

        frame[layout.Time] = impl.Sim->getTime();
        copyColumn(impl.Sim->GetQ(), frame, layout.Position, bodies * layout.Positions);

        impl.Captured.Reset();
        impl.CurrentResults = nullptr;
        const msim::Results* results = nullptr;
        {
            CoutCapture capture(impl.Captured);
            results = &impl.Sim->EvaluateResults();
        }
        const bool sized = results->Valid && elementCount(results->Qd) == coordinates && elementCount(results->Qdd) == coordinates && elementCount(results->AppliedForces) == coordinates && elementCount(results->ConstraintForces) == coordinates
                           && elementCount(results->Lambda) == rows && elementCount(results->ConstraintError) == rows && elementCount(results->ConstraintVelocityError) == rows && results->JointForces.getRows() == constraints
                           && results->JointForces.getCols() == 2 * layout.Velocities && elementCount(results->SpringDamperLength) == springs && elementCount(results->SpringDamperRate) == springs && elementCount(results->SpringDamperForce) == springs;
        if(!sized || !impl.Captured.IsEmpty())
        {
            fillNaN(frame, layout.Velocity);
            impl.Error = impl.Captured.IsEmpty() ? "msim-core has no results at this state" : "msim-core reported \"" + impl.Captured.GetText() + "\" when evaluating the results at t = " + formatDouble(impl.Sim->getTime());
            return false;
        }
        copyColumn(results->Qd, frame, layout.Velocity, coordinates);
        copyColumn(results->Qdd, frame, layout.Acceleration, coordinates);
        copyColumn(results->AppliedForces, frame, layout.AppliedForce, coordinates);
        copyColumn(results->ConstraintForces, frame, layout.ConstraintForce, coordinates);
        copyColumn(results->Lambda, frame, layout.Multiplier, rows);
        copyColumn(results->ConstraintError, frame, layout.ConstraintError, rows);
        copyColumn(results->ConstraintVelocityError, frame, layout.ConstraintVelocityError, rows);
        for(uint32_t constraint = 0; constraint < constraints; ++constraint)
        {
            for(uint32_t c = 0; c < 2 * layout.Velocities; ++c)
            {
                frame[layout.JointForce + constraint * 2 * layout.Velocities + c] = results->JointForces(constraint, c);
            }
        }
        copyColumn(results->SpringDamperLength, frame, layout.SpringLength, springs);
        copyColumn(results->SpringDamperRate, frame, layout.SpringRate, springs);
        copyColumn(results->SpringDamperForce, frame, layout.SpringForce, springs);
        impl.CurrentResults = results;
        impl.Error.clear();
        return true;
    }

    Vec3 SimModel::GetBodyPosition(uint32_t body) const
    {
        if(body >= mImpl->Info.Bodies.size())
        {
            return Vec3(0.0);
        }
        const ml::StaticMatrix<3, 1> position = mImpl->Sim->GetBodyWorldPosition(body);
        return Vec3(position(0), position(1), mImpl->Planar ? mImpl->PlaneOffsets[body] : position(2));
    }

    Quat SimModel::GetBodyRotation(uint32_t body) const
    {
        if(body >= mImpl->Info.Bodies.size())
        {
            return Quat(1.0, 0.0, 0.0, 0.0);
        }
        if(mImpl->Planar)
        {
            const double half = 0.5 * mImpl->Planar->GetBodyRotation(body);
            return Quat(std::cos(half), 0.0, 0.0, std::sin(half));
        }
        const ml::StaticMatrix<4, 1> e = mImpl->Spatial->GetBodyEulerParameters(body);
        return glm::normalize(Quat(e(0), e(1), e(2), e(3)));
    }

    Vec3 SimModel::GetBodyLinearVelocity(uint32_t body) const
    {
        const Impl& impl = *mImpl;
        if(body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground)
        {
            return Vec3(0.0);
        }
        const uint32_t first = body * impl.Layout.Velocities;
        if(impl.Info.Analysis != AnalysisType::DYNAMIC)
        {
            //the state holds the start velocities; the analysed ones are in the results of the current state
            if(impl.CurrentResults == nullptr)
            {
                return Vec3(0.0);
            }
            const ml::DynamicMatrix<double>& analysed = impl.CurrentResults->Qd;
            return Vec3(analysed(first), analysed(first + 1), impl.Planar ? 0.0 : analysed(first + 2));
        }
        const ml::DynamicMatrix<double>& qd = impl.Sim->GetQd();
        return Vec3(qd(first), qd(first + 1), impl.Planar ? 0.0 : qd(first + 2));
    }

    Vec3 SimModel::GetBodyAngularVelocity(uint32_t body) const
    {
        const Impl& impl = *mImpl;
        if(body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground)
        {
            return Vec3(0.0);
        }
        const uint32_t first = body * impl.Layout.Velocities;
        const bool dynamic = impl.Info.Analysis == AnalysisType::DYNAMIC;
        if(!dynamic && impl.CurrentResults == nullptr)
        {
            return Vec3(0.0);
        }
        const ml::DynamicMatrix<double>& qd = dynamic ? impl.Sim->GetQd() : impl.CurrentResults->Qd;
        if(impl.Planar)
        {
            return Vec3(0.0, 0.0, qd(first + 2));
        }
        //msim-core's angular velocity is in the body's coordinates
        return GetBodyRotation(body) * Vec3(qd(first + 3), qd(first + 4), qd(first + 5));
    }

    bool SimModel::SetContactForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) && std::isfinite(torque.y) && std::isfinite(torque.z);
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || impl.Info.Analysis != AnalysisType::DYNAMIC || !finite)
        {
            return false;
        }
        //what the model uses of it: a planar body has no force along z and no moment about x or y
        const Vec3 usedForce = impl.Planar ? Vec3(force.x, force.y, 0.0) : force;
        const Vec3 usedTorque = impl.Planar ? Vec3(0.0, 0.0, torque.z) : torque;
        impl.ContactForces[body] = usedForce;
        impl.ContactTorques[body] = usedTorque;
        if(impl.HasContactForce[body] == 0)
        {
            impl.HasContactForce[body] = 1;
            impl.ContactForceCount++;
        }
        impl.ApplyTotalForce(body);
        return true;
    }

    void SimModel::ClearContactForce(uint32_t body)
    {
        Impl& impl = *mImpl;
        if(body >= impl.HasContactForce.size() || impl.HasContactForce[body] == 0)
        {
            return;
        }
        impl.ContactForces[body] = Vec3(0.0);
        impl.ContactTorques[body] = Vec3(0.0);
        impl.HasContactForce[body] = 0;
        impl.ContactForceCount--;
        //without a script force: the constant force and torque alone, the very numbers the model was built with
        impl.ApplyTotalForce(body);
    }

    void SimModel::ClearContactForces()
    {
        for(uint32_t body = 0; mImpl->ContactForceCount > 0 && body < mImpl->HasContactForce.size(); ++body)
        {
            ClearContactForce(body);
        }
    }

    Vec3 SimModel::GetContactForce(uint32_t body) const
    {
        return body < mImpl->ContactForces.size() ? mImpl->ContactForces[body] : Vec3(0.0);
    }

    Vec3 SimModel::GetContactTorque(uint32_t body) const
    {
        return body < mImpl->ContactTorques.size() ? mImpl->ContactTorques[body] : Vec3(0.0);
    }

    bool SimModel::SetScriptForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) && std::isfinite(torque.y) && std::isfinite(torque.z);
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || impl.Info.Analysis != AnalysisType::DYNAMIC || !finite)
        {
            return false;
        }
        impl.ScriptForces[body] = impl.Planar ? Vec3(force.x, force.y, 0.0) : force;
        impl.ScriptTorques[body] = impl.Planar ? Vec3(0.0, 0.0, torque.z) : torque;
        if(impl.HasScriptForce[body] == 0)
        {
            impl.HasScriptForce[body] = 1;
            impl.ScriptForceCount++;
        }
        impl.ApplyTotalForce(body);
        return true;
    }

    void SimModel::ClearScriptForce(uint32_t body)
    {
        Impl& impl = *mImpl;
        if(body >= impl.HasScriptForce.size() || impl.HasScriptForce[body] == 0)
        {
            return;
        }
        impl.ScriptForces[body] = Vec3(0.0);
        impl.ScriptTorques[body] = Vec3(0.0);
        impl.HasScriptForce[body] = 0;
        impl.ScriptForceCount--;
        impl.ApplyTotalForce(body);
    }

    void SimModel::ClearScriptForces()
    {
        for(uint32_t body = 0; mImpl->ScriptForceCount > 0 && body < mImpl->HasScriptForce.size(); ++body)
        {
            ClearScriptForce(body);
        }
    }

    Vec3 SimModel::GetScriptForce(uint32_t body) const
    {
        return body < mImpl->ScriptForces.size() ? mImpl->ScriptForces[body] : Vec3(0.0);
    }

    Vec3 SimModel::GetScriptTorque(uint32_t body) const
    {
        return body < mImpl->ScriptTorques.size() ? mImpl->ScriptTorques[body] : Vec3(0.0);
    }

    bool SimModel::SetBlockForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) && std::isfinite(torque.y) && std::isfinite(torque.z);
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || impl.Info.Analysis != AnalysisType::DYNAMIC || !finite)
        {
            return false;
        }
        impl.BlockForces[body] = impl.Planar ? Vec3(force.x, force.y, 0.0) : force;
        impl.BlockTorques[body] = impl.Planar ? Vec3(0.0, 0.0, torque.z) : torque;
        if(impl.HasBlockForce[body] == 0)
        {
            impl.HasBlockForce[body] = 1;
            impl.BlockForceCount++;
        }
        impl.ApplyTotalForce(body);
        return true;
    }

    void SimModel::ClearBlockForce(uint32_t body)
    {
        Impl& impl = *mImpl;
        if(body >= impl.HasBlockForce.size() || impl.HasBlockForce[body] == 0)
        {
            return;
        }
        impl.BlockForces[body] = Vec3(0.0);
        impl.BlockTorques[body] = Vec3(0.0);
        impl.HasBlockForce[body] = 0;
        impl.BlockForceCount--;
        impl.ApplyTotalForce(body);
    }

    void SimModel::ClearBlockForces()
    {
        for(uint32_t body = 0; mImpl->BlockForceCount > 0 && body < mImpl->HasBlockForce.size(); ++body)
        {
            ClearBlockForce(body);
        }
    }

    Vec3 SimModel::GetBlockForce(uint32_t body) const
    {
        return body < mImpl->BlockForces.size() ? mImpl->BlockForces[body] : Vec3(0.0);
    }

    Vec3 SimModel::GetBlockTorque(uint32_t body) const
    {
        return body < mImpl->BlockTorques.size() ? mImpl->BlockTorques[body] : Vec3(0.0);
    }

    bool SimModel::SetElementForce(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) && std::isfinite(torque.y) && std::isfinite(torque.z);
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || impl.Info.Analysis != AnalysisType::DYNAMIC || !finite)
        {
            return false;
        }
        impl.ElementForces[body] = impl.Planar ? Vec3(force.x, force.y, 0.0) : force;
        impl.ElementTorques[body] = impl.Planar ? Vec3(0.0, 0.0, torque.z) : torque;
        if(impl.HasElementForce[body] == 0)
        {
            impl.HasElementForce[body] = 1;
            impl.ElementForceCount++;
        }
        impl.ApplyTotalForce(body);
        return true;
    }

    void SimModel::ClearElementForce(uint32_t body)
    {
        Impl& impl = *mImpl;
        if(body >= impl.HasElementForce.size() || impl.HasElementForce[body] == 0)
        {
            return;
        }
        impl.ElementForces[body] = Vec3(0.0);
        impl.ElementTorques[body] = Vec3(0.0);
        impl.HasElementForce[body] = 0;
        impl.ElementForceCount--;
        impl.ApplyTotalForce(body);
    }

    void SimModel::ClearElementForces()
    {
        for(uint32_t body = 0; mImpl->ElementForceCount > 0 && body < mImpl->HasElementForce.size(); ++body)
        {
            ClearElementForce(body);
        }
    }

    Vec3 SimModel::GetElementForce(uint32_t body) const
    {
        return body < mImpl->ElementForces.size() ? mImpl->ElementForces[body] : Vec3(0.0);
    }

    Vec3 SimModel::GetElementTorque(uint32_t body) const
    {
        return body < mImpl->ElementTorques.size() ? mImpl->ElementTorques[body] : Vec3(0.0);
    }

    bool SimModel::SetExternalWrench(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || impl.Info.Analysis != AnalysisType::DYNAMIC)
        {
            return false;
        }
        if(!std::isfinite(force.x) || !std::isfinite(force.y) || !std::isfinite(force.z) || !std::isfinite(torque.x) || !std::isfinite(torque.y) || !std::isfinite(torque.z))
        {
            return false;
        }
        const bool planar = impl.Info.Dimension == ModelDimension::PLANAR;
        impl.ExternalForces[body] = planar ? Vec3(force.x, force.y, 0.0) : force;
        impl.ExternalTorques[body] = planar ? Vec3(0.0, 0.0, torque.z) : torque;
        if(impl.HasExternalForce[body] == 0)
        {
            impl.HasExternalForce[body] = 1;
            impl.ExternalForceCount++;
        }
        impl.ApplyTotalForce(body);
        return true;
    }

    bool SimModel::SetExternalForce(uint32_t body, const Vec3& force)
    {
        const Vec3 currentTorque = GetExternalTorque(body);
        return SetExternalWrench(body, force, currentTorque);
    }

    bool SimModel::SetExternalTorque(uint32_t body, const Vec3& torque)
    {
        const Vec3 currentForce = GetExternalForce(body);
        return SetExternalWrench(body, currentForce, torque);
    }

    void SimModel::ClearExternalForce(uint32_t body)
    {
        Impl& impl = *mImpl;
        if(body >= impl.HasExternalForce.size() || impl.HasExternalForce[body] == 0)
        {
            return;
        }
        impl.ExternalForces[body] = Vec3(0.0);
        impl.ExternalTorques[body] = Vec3(0.0);
        impl.HasExternalForce[body] = 0;
        impl.ExternalForceCount--;
        impl.ApplyTotalForce(body);
    }

    void SimModel::ClearExternalForces()
    {
        for(uint32_t body = 0; mImpl->ExternalForceCount > 0 && body < mImpl->HasExternalForce.size(); ++body)
        {
            ClearExternalForce(body);
        }
    }

    Vec3 SimModel::GetExternalForce(uint32_t body) const
    {
        return body < mImpl->ExternalForces.size() ? mImpl->ExternalForces[body] : Vec3(0.0);
    }

    Vec3 SimModel::GetExternalTorque(uint32_t body) const
    {
        return body < mImpl->ExternalTorques.size() ? mImpl->ExternalTorques[body] : Vec3(0.0);
    }

    bool SimModel::GetBodyLoad(uint32_t body, Vec3& force, Vec3& torque) const
    {
        const Impl& impl = *mImpl;
        if(body >= impl.Info.Bodies.size())
        {
            return false;
        }
        force = impl.OwnForces[body];
        torque = impl.OwnTorques[body];
        return true;
    }

    bool SimModel::SetBodyLoad(uint32_t body, const Vec3& force, const Vec3& torque)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(force.x) && std::isfinite(force.y) && std::isfinite(force.z) && std::isfinite(torque.x) && std::isfinite(torque.y) && std::isfinite(torque.z);
        if(body == 0 || body >= impl.Info.Bodies.size() || impl.Info.Bodies[body].Ground || !finite)
        {
            return false;
        }
        //the constant part as FillInfo computes it from a body's fields: its own force, plus its weight
        Vec3 constant = force;
        if(impl.HasWeight[body] != 0)
        {
            constant += impl.Info.Bodies[body].Mass * impl.Info.Gravity;
        }
        impl.OwnForces[body] = force;
        impl.OwnTorques[body] = torque;
        impl.LoadForces[body] = constant;
        impl.LoadTorques[body] = torque;
        impl.LoadChanged[body] = 1;
        impl.LoadsChanged = true;
        impl.ApplyTotalForce(body);
        return true;
    }

    bool SimModel::CheckBindings(std::string_view parameter, double value, std::string& error) const
    {
        const Impl& impl = *mImpl;
        for(const Impl::RunBinding& binding : impl.RunBindings)
        {
            if(binding.Parameter != parameter)
            {
                continue;
            }
            BodyComponent body;
            SpringDamperComponent spring;
            impl.ReadCurrent(binding, body, spring);
            void* instance = binding.Body ? static_cast<void*>(&body) : static_cast<void*>(&spring);
            const FieldValue bound = getBoundValue(binding.Key, binding.Key.Field->Get(instance), value);
            std::string reason;
            if(!checkFieldValue(*binding.Key.Field, bound, true, reason))
            {
                const std::string& name = binding.Body ? impl.Info.Bodies[binding.Index].Name : impl.Info.SpringDampers[binding.Index].Name;
                error = "'" + name.substr(0, 64) + "' has " + makeBindingKey(*binding.Key.Component, *binding.Key.Field, binding.Key.Axis) + " bound to it, and " + reason;
                return false;
            }
        }
        return true;
    }

    uint32_t SimModel::ApplyBindings(std::string_view parameter)
    {
        Impl& impl = *mImpl;
        double value = 0.0;
        if(!GetParameter(parameter, value))
        {
            return 0;
        }
        uint32_t applied = 0;
        for(const Impl::RunBinding& binding : impl.RunBindings)
        {
            if(binding.Parameter != parameter)
            {
                continue;
            }
            BodyComponent body;
            SpringDamperComponent spring;
            impl.ReadCurrent(binding, body, spring);
            void* instance = binding.Body ? static_cast<void*>(&body) : static_cast<void*>(&spring);
            binding.Key.Field->Set(instance, getBoundValue(binding.Key, binding.Key.Field->Get(instance), value));
            const bool set = binding.Body ? SetBodyLoad(binding.Index, body.Force, body.Torque) : SetSpringDamper(binding.Index, {spring.FreeLength, spring.Stiffness, spring.Damping, spring.ActuatorForce});
            applied += set ? 1 : 0;
        }
        return applied;
    }

    uint32_t SimModel::GetStartBindingCount(std::string_view parameter) const
    {
        uint32_t count = 0;
        for(const std::string& name : mImpl->StartBindings)
        {
            count += name == parameter ? 1 : 0;
        }
        return count;
    }

    uint32_t SimModel::GetRunBindingCount(std::string_view parameter) const
    {
        uint32_t count = 0;
        for(const Impl::RunBinding& binding : mImpl->RunBindings)
        {
            count += binding.Parameter == parameter ? 1 : 0;
        }
        return count;
    }

    bool SimModel::GetSpringDamper(uint32_t index, SimSpringDamperValues& values) const
    {
        const Impl& impl = *mImpl;
        if(index < impl.PlanarSprings.size())
        {
            const msim::planar::SpringDamper<double>& spring = *impl.PlanarSprings[index];
            values = {spring.FreeLength, spring.Stiffness, spring.Damping, spring.ActuatorForce};
            return true;
        }
        if(index < impl.SpatialSprings.size())
        {
            const msim::spatial::SpringDamper<double>& spring = *impl.SpatialSprings[index];
            values = {spring.FreeLength, spring.Stiffness, spring.Damping, spring.ActuatorForce};
            return true;
        }
        return false;
    }

    bool SimModel::SetSpringDamper(uint32_t index, const SimSpringDamperValues& values)
    {
        Impl& impl = *mImpl;
        const bool finite = std::isfinite(values.FreeLength) && std::isfinite(values.Stiffness) && std::isfinite(values.Damping) && std::isfinite(values.ActuatorForce);
        if(!finite || values.FreeLength < 0.0 || values.Stiffness < 0.0 || values.Damping < 0.0)
        {
            return false;
        }
        if(index < impl.PlanarSprings.size())
        {
            msim::planar::SpringDamper<double>& spring = *impl.PlanarSprings[index];
            spring.FreeLength = values.FreeLength;
            spring.Stiffness = values.Stiffness;
            spring.Damping = values.Damping;
            spring.ActuatorForce = values.ActuatorForce;
        }
        else if(index < impl.SpatialSprings.size())
        {
            msim::spatial::SpringDamper<double>& spring = *impl.SpatialSprings[index];
            spring.FreeLength = values.FreeLength;
            spring.Stiffness = values.Stiffness;
            spring.Damping = values.Damping;
            spring.ActuatorForce = values.ActuatorForce;
        }
        else
        {
            return false;
        }
        impl.SpringsChanged = true;
        impl.CurrentResults = nullptr;
        return true;
    }

    bool SimModel::SetDriverExpression(uint32_t constraint, std::string_view text, std::string& error)
    {
        Impl& impl = *mImpl;
        if(constraint >= impl.Expressions.size() || impl.Expressions[constraint] == nullptr)
        {
            error = "the constraint is not a driver";
            return false;
        }
        if(!impl.CompileDriver(constraint, text, error))
        {
            return false;
        }
        impl.DriversChanged = true;
        return true;
    }

    const std::string& SimModel::GetDriverExpression(uint32_t constraint) const
    {
        static const std::string none;
        return constraint < mImpl->DriverTexts.size() ? mImpl->DriverTexts[constraint] : none;
    }

    bool SimModel::SetParameter(std::string_view name, double value, std::string& error)
    {
        Impl& impl = *mImpl;
        if(!std::isfinite(value))
        {
            error = "the value is not finite";
            return false;
        }
        for(ExpressionParameter& parameter : impl.Parameters)
        {
            if(parameter.Name != name)
            {
                continue;
            }
            parameter.Value = value;
            std::string ignored;
            for(uint32_t constraint = 0; constraint < impl.Expressions.size(); ++constraint)
            {
                if(impl.Expressions[constraint] != nullptr)
                {
                    //the text compiled with these names before: only a value has changed
                    impl.CompileDriver(constraint, std::string(impl.DriverTexts[constraint]), ignored);
                }
            }
            impl.DriversChanged = true;
            return true;
        }
        error = "the settings have no parameter '" + std::string(name) + "'";
        return false;
    }

    bool SimModel::GetParameter(std::string_view name, double& value) const
    {
        for(const ExpressionParameter& parameter : mImpl->Parameters)
        {
            if(parameter.Name == name)
            {
                value = parameter.Value;
                return true;
            }
        }
        return false;
    }

    Vec3 SimModel::GetConstraintPosition(uint32_t constraint) const
    {
        if(constraint >= mImpl->Info.Constraints.size())
        {
            return Vec3(0.0);
        }
        const ml::StaticMatrix<3, 1> position = mImpl->Sim->GetJointWorldPosition(constraint);
        return Vec3(position(0), position(1), mImpl->Planar ? mImpl->PlaneOffsets[mImpl->Info.Constraints[constraint].BodyI] : position(2));
    }

    std::span<const double> SimModel::GetPositions() const
    {
        const ml::DynamicMatrix<double>& q = mImpl->Sim->GetQ();
        return std::span<const double>(q.data(), elementCount(q));
    }

    std::span<const double> SimModel::GetVelocities() const
    {
        const ml::DynamicMatrix<double>& qd = mImpl->Sim->GetQd();
        return std::span<const double>(qd.data(), elementCount(qd));
    }

    std::span<const double> SimModel::GetState() const
    {
        const ml::DynamicMatrix<double>& state = mImpl->Sim->GetY();
        return std::span<const double>(state.data(), elementCount(state));
    }

    const std::string& SimModel::GetError() const
    {
        return mImpl->Error;
    }
}
