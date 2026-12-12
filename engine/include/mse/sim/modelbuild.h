#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>

#include "mse/scene/scene.h"
#include "mse/sim/modelcheck.h"
#include "mse/sim/recording.h"

namespace mse
{
    // What a spring-damper computes its force from; SimModel::SetSpringDamper changes them during a run.
    struct SimSpringDamperValues
    {
        double FreeLength = 0.0;
        double Stiffness = 0.0;
        double Damping = 0.0;
        double ActuatorForce = 0.0;
    };

    // A scene as an msim-core model: built once, then stepped. It keeps nothing of the scene but what it copied
    // (SimModelInfo), so the scene may change or go away afterwards.
    //
    // How the scene is read:
    //   - order: the ground is body 0, then the bodies, joints, drivers and spring-dampers in scene order
    //     (modelplan.h); msim-core's results depend on that order at rounding level, so the same scene always gives
    //     the same numbers, and a scene authored in the order of an msim-core example model gives that model's
    //     numbers bit for bit;
    //   - a body starts at its entity's world transform (a root entity's position and rotation bit for bit, a planar
    //     body's angle from Body.angle if Body.use_angle is set); the ground keeps msim-core's default mass
    //     properties; a kinematic model starts with all velocities 0;
    //   - a body's force is Body.force, plus mass times the settings' gravity if Body.gravity is set;
    //   - a driver's expression is compiled once (with the settings' parameters) and kept for the model's life;
    //     msim-core calls it with its first and second derivative through its context-pointer drivers, without
    //     allocation;
    //   - stabilization off is msim-core's SetStabilization(0, 0); the kinematic tolerance is set for a planar
    //     kinematic model.
    // msim-core prints its errors to standard output; while it runs, that output is captured, and a message makes
    // the call fail with the text in GetError (nothing reaches the program's standard output, which the agent
    // protocol owns).
    class SimModel
    {
        public:
        ~SimModel();
        SimModel(const SimModel&) = delete;
        SimModel& operator=(const SimModel&) = delete;

        // Builds the model of a scene and takes it to its start (time 0). `report` receives checkModel's report; if
        // the model is built, also the largest constraint and velocity-constraint violation at the start, each with
        // a warning if it is above 1e-6 (the model does not start assembled, or its start velocities do not fit its
        // joints and drivers). Returns nullptr if the report has an error, if a step's frame would be larger than
        // MaxFrameDoubles, or if msim-core refuses the model: report.Valid is then false and the reason an issue.
        static std::unique_ptr<SimModel> Create(const Scene& scene, ModelReport& report);

        const SimModelInfo& GetInfo() const;
        const SimFrameLayout& GetLayout() const;

        // Back to the start: time 0, the bodies where the scene had them, no contact, script or block force on any
        // body, the bodies' loads, the spring-dampers, driver expressions and parameters as the model was built.
        void Begin();
        // Advances by one step of the settings' step size. Returns false if msim-core reported a problem (a singular
        // system, an iteration that did not converge) or the state is no longer finite; GetError says which. A model
        // that failed must not be stepped again before Begin.
        bool Step();
        // The time the state is at, and the steps taken since Begin.
        double GetTime() const;
        uint64_t GetStepCount() const;

        // Writes the frame of the current state (GetLayout().Size doubles; recording.h): the state, and msim-core's
        // results at it. Returns false if msim-core could not evaluate the results: the time and the positions are
        // written, every other value is NaN, and GetError says why. Does not change the state or any later step.
        bool WriteFrame(std::span<double> frame);

        // The pose of a body at the current state, world frame. The rotation is a unit quaternion (a planar body's
        // about Z by its angle).
        Vec3 GetBodyPosition(uint32_t body) const;
        Quat GetBodyRotation(uint32_t body) const;

        // The velocity of a body's origin and the body's angular velocity at the current state, world frame. A
        // planar body's are (vx, vy, 0) and (0, 0, omega); a spatial body's angular velocity, which msim-core keeps
        // in the body's coordinates, is turned into the world frame. A kinematic model: msim-core analyses its
        // velocities only with the results, so these are the analysed velocities once WriteFrame has succeeded at
        // the current state, and 0 before that (after a Step or Begin without a WriteFrame). The ground and an
        // index that is no body give 0.
        Vec3 GetBodyLinearVelocity(uint32_t body) const;
        Vec3 GetBodyAngularVelocity(uint32_t body) const;

        // A force on a body from outside the model (a contact), world frame, with its moment about the body's
        // origin: it is added to the body's constant force and torque (its own and its weight) and acts from the
        // next Step on, constant over every following step until it is set again or cleared. A planar model takes
        // the force's x and y and the torque's z. Returns false, and changes nothing, for the ground, an index
        // that is no body, a kinematic model (its motion is prescribed) and values that are not finite.
        // msim-core is told only here and in the functions below (the script's force, the blocks' force, the load): a
        // model on which none is called is stepped exactly as before.
        bool SetContactForce(uint32_t body, const Vec3& force, const Vec3& torque);
        // Removes it again: the body is back at its constant force and torque, bit for bit. ClearContactForces
        // does so for every body that has one; Begin does it too.
        void ClearContactForce(uint32_t body);
        void ClearContactForces();
        // What SetContactForce has set on a body and not cleared (the parts the model uses); 0 otherwise.
        Vec3 GetContactForce(uint32_t body) const;
        Vec3 GetContactTorque(uint32_t body) const;

        // A second force from outside the model, the one a script sets (mse/script), with the same rules as the
        // contact force and its own storage: the body gets its constant force and torque, plus the contact force
        // if one is set, plus this one, in that order - so a model on which this is never called is stepped
        // exactly as before, and a body with only a contact force gets the very sum it got before this existed.
        // It acts from the next Step on until it is set again or cleared. Returns false, and changes nothing,
        // for the ground, an index that is no body, a kinematic model and values that are not finite.
        // The energy signals (mse/analysis/signals.h) know nothing of it, as they know nothing of contact forces:
        // a recorded applied force and acceleration include it, the potential and the balance do not.
        bool SetScriptForce(uint32_t body, const Vec3& force, const Vec3& torque);
        // Removes it again; ClearScriptForces does so for every body that has one; Begin does it too.
        void ClearScriptForce(uint32_t body);
        void ClearScriptForces();
        Vec3 GetScriptForce(uint32_t body) const;
        Vec3 GetScriptTorque(uint32_t body) const;

        // A third force from outside the model, the one signal blocks' actuators set (mse/analysis/blockrun.h), with
        // the rules and storage of the script force's: added after it (constant, contact, script, block, each only
        // where it is set), so a model on which this is never called is stepped exactly as before. It acts from the
        // next Step on until it is set again or cleared; Begin clears it. Returns false, and changes nothing, for the
        // ground, an index that is no body, a kinematic model and values that are not finite.
        bool SetBlockForce(uint32_t body, const Vec3& force, const Vec3& torque);
        void ClearBlockForce(uint32_t body);
        void ClearBlockForces();
        Vec3 GetBlockForce(uint32_t body) const;
        Vec3 GetBlockTorque(uint32_t body) const;

        // A fourth force layer from outside the model, set by ForceComponent elements (mse/sim/forcerun.h), stacked
        // after BlockForces (constant + contact + script + block + element, each only where set) so models without
        // force elements step bit-for-bit identically. Refuses ground, out-of-range, kinematic models, and non-finite
        // values. Cleared in Begin().
        bool SetElementForce(uint32_t body, const Vec3& force, const Vec3& torque);
        void ClearElementForce(uint32_t body);
        void ClearElementForces();
        Vec3 GetElementForce(uint32_t body) const;
        Vec3 GetElementTorque(uint32_t body) const;

        // A fifth additive force layer for host/SDK external wrenches (RuntimePlayer / C SDK), stacked after
        // ElementForces (constant + contact + script + block + element + external, each only where set) so models
        // that never call SetExternal* step bit-for-bit identically. Refuses ground, out-of-range, kinematic models,
        // and non-finite values. Cleared in Begin().
        bool SetExternalForce(uint32_t body, const Vec3& force);
        bool SetExternalTorque(uint32_t body, const Vec3& torque);
        bool SetExternalWrench(uint32_t body, const Vec3& force, const Vec3& torque);
        void ClearExternalForce(uint32_t body);
        void ClearExternalForces();
        Vec3 GetExternalForce(uint32_t body) const;
        Vec3 GetExternalTorque(uint32_t body) const;

        // The constant force and torque of a body as the model uses them now: the body's own (Body.force, Body.torque,
        // without its weight), world frame. SetBodyLoad replaces them between two steps - msim-core then gets the
        // new force plus the body's weight if Body.gravity is set, computed as the model's build computes it, so a
        // model whose load is set to a body's values steps as the model built with them, bit for bit -, and contact
        // and script forces are still added to it (ApplyTotalForce). It acts from the next Step on. Returns false,
        // and changes nothing, for the ground, an index that is no body and values that are not finite; a
        // kinematic model takes it (its forces give the reactions). Begin puts the loads the model was built with
        // back. GetInfo() keeps describing the model as built (the energy signals use those forces).
        bool GetBodyLoad(uint32_t body, Vec3& force, Vec3& torque) const;
        bool SetBodyLoad(uint32_t body, const Vec3& force, const Vec3& torque);

        // The bindings of the scene the model was built from (the Bindings component, mse/scene/fieldbinding.h):
        // the model keeps those whose fields it can change between steps (FieldBinding::RUN: a body's force and
        // torque, a spring-damper's four values) and counts the others (START). ApplyBindings writes the current
        // value of a parameter (SetParameter) into the fields bound to it, through SetBodyLoad and SetSpringDamper,
        // with the function that gave the start values (getBoundValue); it returns how many it changed.
        // CheckBindings says whether a value would give every such field a value in its range (a negative
        // stiffness would not); false with the reason. A model without bindings has none of either.
        bool CheckBindings(std::string_view parameter, double value, std::string& error) const;
        uint32_t ApplyBindings(std::string_view parameter);
        uint32_t GetRunBindingCount(std::string_view parameter) const;
        uint32_t GetStartBindingCount(std::string_view parameter) const;

        // The parameters of a spring-damper as msim-core uses them now (SimSpringDamperValues), and a change of
        // them between two steps: msim-core reads them at every evaluation, so the new values act from the next
        // Step on. Returns false, and changes nothing, for an index that is no spring-damper, values that are not
        // finite and a negative free length, stiffness or damping. Begin puts back the values the model was built
        // with. GetInfo() keeps describing the model as built: the energy signals (elastic energy, dissipated
        // power) are computed with those constants and do not follow a change made here.
        bool GetSpringDamper(uint32_t index, SimSpringDamperValues& values) const;
        bool SetSpringDamper(uint32_t index, const SimSpringDamperValues& values);

        // Replaces the expression of a driver (`constraint` is its index in GetInfo().Constraints) from the next
        // evaluation on: msim-core calls the driver's function at every evaluation, so the new target acts in
        // the next Step. The text is compiled with the model's parameters at their current values. A target that
        // jumps is the caller's concern: the model then no longer satisfies the driver, and the next step fails
        // or pulls the model there, as the solver does with any constraint error. Returns false with the reason,
        // and changes nothing, if the constraint is no driver or the text does not compile. Begin puts the
        // expressions the model was built with back.
        bool SetDriverExpression(uint32_t constraint, std::string_view text, std::string& error);
        // The text a driver's expression was last compiled from (empty for a constraint that is no driver).
        const std::string& GetDriverExpression(uint32_t constraint) const;
        // Changes the value of one of the settings' expression parameters and compiles every driver's current
        // expression again with it. Returns false with the reason, and changes nothing, if there is no such
        // parameter or the value is not finite. Begin puts the values the model was built with back.
        bool SetParameter(std::string_view name, double value, std::string& error);
        // The current value of a parameter; false if there is none of that name.
        bool GetParameter(std::string_view name, double& value) const;

        // The world position of a constraint's point pi on its body i at the current state (where a joint is drawn).
        Vec3 GetConstraintPosition(uint32_t constraint) const;

        // msim-core's own vectors at the current state, valid until the next Step or Begin: the positions q
        // (GetInfo().GetPositionCount() per body), the velocities (GetVelocityCount() per body; a kinematic model
        // keeps its start velocities here, the analysed ones are in the frame) and the integrator's state.
        std::span<const double> GetPositions() const;
        std::span<const double> GetVelocities() const;
        std::span<const double> GetState() const;

        // What went wrong in the last call that failed; empty after one that succeeded.
        const std::string& GetError() const;

        private:
        struct Impl;
        SimModel();

        std::unique_ptr<Impl> mImpl;
    };
}
