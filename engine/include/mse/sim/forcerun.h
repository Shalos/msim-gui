#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "mse/core/expression.h"
#include "mse/scene/components.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/recording.h"

namespace mse
{
    class Scene;
    class SimModel;

    // Instantaneous kinematic state of one body used by ForceSystem evaluation.
    struct ForceBodyState
    {
        Vec3 Position = Vec3(0.0);
        Quat Rotation = Quat(1.0, 0.0, 0.0, 0.0);
        double Angle = 0.0;
        Vec3 LinearVelocity = Vec3(0.0);
        // Angular velocity in world coordinates.
        Vec3 AngularVelocity = Vec3(0.0);
    };

    // Accumulated world-frame force and torque on one body from ForceComponent elements.
    struct ForceBodyWrench
    {
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
        bool Touched = false;
    };

    // Evaluates all enabled non-gravity ForceComponent elements in a dynamic simulation run (applied force/torque,
    // torsional spring-damper, 6-DOF bushing, aerodynamic drag, and friction), applies their summed wrenches via
    // SimModel::SetElementForce, and writes each force's evaluated (Fx, Fy, Fz, Tx, Ty, Tz) into the step frame.
    //
    // Prepare() resolves bodies, attachment points, normalized axes, compiled expressions, and pre-allocates all
    // scratch storage. Evaluate() performs zero heap allocations on the success path.
    class ForceSystem
    {
        public:
        bool Prepare(const Scene& scene, const SimModelInfo& info, ModelReport& report, std::vector<SimForceInfo>& recordedForces, bool skipInvalid = false);

        // Resets continuous internal state (unwrapped RSDA angles and touched-body tracking) from the model's t = 0
        // poses. Called at run start and on SimRunner::Reset().
        void Reset(const SimModel& model);

        // Evaluates all prepared force elements at `time`, writes per-force (Fx, Fy, Fz, Tx, Ty, Tz) into `frame` at
        // layout.Forces, and updates SimModel Layer 4 element forces. Zero heap allocations unless returning false.
        bool Evaluate(double time, double stepSize, SimModel& model, std::span<double> frame, const SimFrameLayout& layout, std::string& error);

        // Pure initial-state (t = 0) evaluation sharing the exact same force laws as Evaluate(), without mutating
        // internal state or requiring a SimModel. Used by SimJacobianModel for t = 0 force inspection.
        bool EvaluateInitialWrenches(double stepSize, std::span<const ForceBodyState> states, std::vector<ForceBodyWrench>& outWrenches, std::string& error) const;

        uint32_t GetForceCount() const;

        private:
        struct PreparedForce
        {
            Uuid Entity;
            std::string Name;
            ForceType Type = ForceType::APPLIED_FORCE;
            uint32_t BodyI = NoBody;
            uint32_t BodyJ = NoBody;
            Vec3 Pi = Vec3(0.0);
            Vec3 Pj = Vec3(0.0);
            ForceFrame Frame = ForceFrame::WORLD;
            Vec3 Force = Vec3(0.0);
            Vec3 Torque = Vec3(0.0);
            std::optional<Expression> ScalarExpression;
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
            // Spatial RSDA continuous unwrapped angle state.
            double PrevWrappedAngle = 0.0;
            double UnwrappedAngle = 0.0;
        };

        bool EvaluateForceElement(const PreparedForce& entry, double time, double stepSize, std::span<const ForceBodyState> states, double spatialTheta, std::vector<ForceBodyWrench>& wrenches, Vec3& recordedForce, Vec3& recordedTorque, std::string& error) const;

        bool mPlanar = true;
        std::vector<PreparedForce> mForces;
        std::vector<ForceBodyState> mStates;
        std::vector<ForceBodyWrench> mWrenches;
        std::vector<uint8_t> mHadForce;
    };
}
