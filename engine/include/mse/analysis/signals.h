#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mse/sim/recording.h"

// The signals of a recording: every quantity over time that a recorded run offers, by a stable name, computed from
// the recorded frames alone (nothing is simulated again). docs/results-format.md lists the names.
namespace mse
{
    // How the values of a signal are obtained. Internal to the catalogue.
    enum class SignalSource : uint8_t
    {
        // a value of the frame
        FRAME,
        // a value of the frame with the opposite sign
        NEGATED_FRAME,
        // a point of interest: Index is the point, Component 0..2 the position, 3..5 the velocity, 6..8 the
        // acceleration
        POINT,
        // a spring-damper's elastic energy or dissipated power: Index is the spring-damper, Component 0 or 1
        SPRING,
        // a driver's expression, its first or its second derivative: Index is the constraint, Component 0..2
        DRIVER_TARGET,
        // the energy of the system: Component is the row of EnergySeries
        ENERGY,
        // Euclidean magnitude of a recorded Force element: Index is the force in SimModelInfo::Forces
        FORCE_MAGNITUDE
    };

    // One signal of the catalogue.
    struct SignalInfo
    {
        // "<object>.<property>.<variable>", or "time". Unique in the catalogue.
        std::string Name;
        // The object: the entity's name if no other object of the recording has it (and it is not "system" or
        // "time"), else its identifier; "system" for the signals of the model as a whole.
        std::string Object;
        // The entity's identifier as text; empty for "system".
        std::string Id;
        // "system", "body", "joint", "driver", "spring_damper", "force", "point" or "block".
        std::string Kind;
        std::string Property;
        std::string Variable;
        // What the values measure: "time", "length", "angle", "velocity", "angular_velocity", "acceleration",
        // "angular_acceleration", "force", "torque", "energy", "power" or "none" (Euler parameters, multipliers).
        std::string Unit;

        SignalSource Source = SignalSource::FRAME;
        uint32_t Index = 0;
        uint32_t Component = 0;
    };

    // Position, velocity and acceleration of a point fixed to a body, world frame, one entry per sample. A planar
    // model's z components are 0.
    struct PointKinematics
    {
        std::vector<double> Position[3];
        std::vector<double> Velocity[3];
        std::vector<double> Acceleration[3];
    };

    // Computes them from the recorded motion of the body, without simulating again. With R the body's origin, A its
    // rotation matrix and s the point in body coordinates:
    //   planar    r = R + A s,  v = R' + phi' B s,  a = R'' + phi'' B s - phi'^2 A s      (B = dA/dphi)
    //   spatial   r = R + A s,  v = R' + A (w x s),  a = R'' + A (w' x s + w x (w x s))   (w in body coordinates)
    // Returns false if the body does not exist.
    bool evaluatePoint(const SimRecording& recording, uint32_t body, const Vec3& point, PointKinematics& kinematics);
    // The same at one state, from the body's coordinates q, velocities v and accelerations a (their parts of a frame,
    // or of the model's state): out[0..2] the position, [3..5] the velocity, [6..8] the acceleration (left alone if
    // `a` is nullptr). evaluatePoint computes every sample with it.
    void evaluatePointAt(bool planar, const double* q, const double* v, const double* a, const Vec3& point, double out[9]);

    // A spring-damper's elastic energy k (L - L0)^2 / 2 and the power its damper dissipates, c L'^2 (the signals
    // spring_damper.energy and .power).
    double getSpringEnergy(const SimSpringDamperInfo& spring, double length);
    double getSpringPower(const SimSpringDamperInfo& spring, double rate);

    // The energy of the model over the run, one entry per sample.
    //   Kinetic       sum over the bodies of m |R'|^2 / 2 + the rotation's (planar I phi'^2 / 2; spatial w.(I w) / 2)
    //   Potential     of the bodies' constant forces (their weight included): -F.R, in a planar model also -T phi
    //   Elastic       of the spring-dampers: k (L - L0)^2 / 2, and -f L for the constant actuator force
    //   Mechanical    the sum of the three
    //   Dissipated    what the dampers have taken out since the start: the integral of c L'^2
    //   ExternalWork  what the drivers (and, in a spatial model, the bodies' constant torques) have put in since the
    //                 start: the integral of the constraint forces' power, sum of constraint force . velocity
    //   Balance       Mechanical + Dissipated - ExternalWork: constant over a run but for the error of the time
    //                 integration and of the two integrals, which use the trapezoidal rule over the recorded steps
    //                 (error of the order of the sample period squared)
    // Contact forces (the penalty response of a run with colliders, mse/sim/contactresponse.h) are not part of
    // this: they are neither constant forces nor spring-dampers nor constraints. A body's recorded applied force
    // and acceleration include them, but Potential is that of the constant forces alone, and the work of a contact
    // appears in no term: while a contact lasts, Mechanical and Balance fall by what the contact has stored, and
    // after it they stay lower by what the contact dissipated (its damping, and the loss of its time stepping).
    // Balance is constant only between contacts.
    struct EnergySeries
    {
        std::vector<double> Kinetic;
        std::vector<double> Potential;
        std::vector<double> Elastic;
        std::vector<double> Mechanical;
        std::vector<double> Dissipated;
        std::vector<double> ExternalWork;
        std::vector<double> Balance;
    };

    EnergySeries computeEnergy(const SimRecording& recording);

    // Most variables a derived expression takes.
    inline constexpr uint32_t MaxDerivedVariables = 16;
    // Largest text writeSignalsCsv produces (256 MiB); a request for more is refused before anything is written.
    inline constexpr uint64_t MaxCsvBytes = 256ull * 1024 * 1024;

    // The list of a recording's signals and their values.
    //
    // Names: "time"; "<object>.<property>.<variable>" otherwise. Properties and variables:
    //   body            position (x, y, phi | x, y, z, e0, e1, e2, e3), velocity and acceleration (x, y, phi | x, y,
    //                   z, wx, wy, wz: the angular velocity in body coordinates), applied_force and constraint_force
    //                   (fx, fy, tz | fx, fy, fz, tx, ty, tz: moments in body coordinates, at the body's origin);
    //                   applied_force is the body's constant force and weight, the spring-dampers' and, in a run
    //                   with colliders, the contact forces set at that step (they act from it to the next)
    //   joint           joint_error, joint_velocity_error (c1 ... cn, one per constraint equation), joint_multiplier
    //                   (l1 ... ln), joint_force_i and joint_force_j (the joint's force on its bodies, as a body's)
    //   the ground      ground_error, ground_velocity_error, ground_multiplier, ground_force: its fixed joint
    //   driver          driver_error.c1, driver_velocity_error.c1, driver_multiplier.l1, driver_effort.value (the
    //                   generalized force the driver applies along its coordinate), driver_target (value, rate,
    //                   acceleration: the expression the model was built with and its derivatives, with the
    //                   parameters' values at the start - a change by sim.set_driver or sim.set_parameter during
    //                   the run is not in the recording, so the target then differs from what was driven)
    //   spring_damper   spring_damper (length, rate, force, energy, power: the dissipated power c L'^2)
    //   point           point_position, point_velocity, point_acceleration (x, y | x, y, z)
    //   system          energy (kinetic, potential, elastic, mechanical, dissipated, external_work, balance)
    //   block           a signal block's output: "block.<name>.value" (object "block", property the block's name -
    //                   or its identifier where another block has the name, it is empty, or one of its names is
    //                   taken -, variable "value"; a vector of n values: variables "value1" ... "value<n>");
    //                   "block.<identifier>.value..." too
    // The list is in model order: time, the system's, then per body, constraint, spring-damper, point and block.
    class SignalCatalogue
    {
        public:
        explicit SignalCatalogue(std::shared_ptr<const SimRecording> recording);

        const SimRecording& GetRecording() const;
        const std::vector<SignalInfo>& GetSignals() const;
        // By name; an object may also be given by its identifier where the catalogue lists its name. nullptr if
        // there is no such signal.
        const SignalInfo* Find(std::string_view name) const;

        // The values of a signal, one per sample. A sample whose results could not be evaluated gives NaN.
        std::vector<double> GetValues(const SignalInfo& signal) const;
        // The times of the samples.
        std::vector<double> GetTimes() const;

        // Evaluates an expression sample by sample: `t` is the sample's time, each variable the value of a signal
        // at that sample, and the settings' parameters of the run can be used as in a driver's expression.
        // `variables` are (name in the expression, signal name) pairs. Returns false and sets `error` if the
        // expression does not parse, a signal does not exist or there are more than MaxDerivedVariables variables.
        bool EvaluateExpression(std::string_view expression, std::span<const std::pair<std::string, std::string>> variables, std::vector<double>& values, std::string& error) const;

        // The signals as CSV text: a header line with "time" and the names (quoted where a name needs it), then one
        // line per sample; numbers with the digits that read back as the same double, an empty field for a value
        // that is not finite. `names` empty: every signal. Returns false and sets `error` if a signal does not exist
        // or the text would be larger than MaxCsvBytes.
        bool WriteCsv(std::span<const std::string> names, std::string& text, std::string& error) const;

        private:
        void Add(std::string object, std::string id, const char* kind, const char* property, std::string variable, const char* unit, SignalSource source, uint32_t index, uint32_t component);
        const EnergySeries& GetEnergy() const;

        std::shared_ptr<const SimRecording> mRecording;
        std::vector<SignalInfo> mSignals;
        std::unordered_map<std::string, uint32_t> mByName;  // names, and the same with the identifier as the object
        mutable std::unique_ptr<EnergySeries> mEnergy;  // computed when an energy signal is first read
    };
}
