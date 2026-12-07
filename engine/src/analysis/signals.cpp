#include "signals.h"

#include <cmath>
#include <limits>
#include <optional>

#include "mse/core/expression.h"
#include "mse/core/json.h"

namespace mse
{
    namespace
    {
        const char* const PlanarPosition[] = {"x", "y", "phi"};
        const char* const PlanarPositionUnit[] = {"length", "length", "angle"};
        const char* const PlanarVelocityUnit[] = {"velocity", "velocity", "angular_velocity"};
        const char* const PlanarAccelerationUnit[] = {"acceleration", "acceleration", "angular_acceleration"};
        const char* const PlanarForce[] = {"fx", "fy", "tz"};
        const char* const PlanarForceUnit[] = {"force", "force", "torque"};
        const char* const SpatialPosition[] = {"x", "y", "z", "e0", "e1", "e2", "e3"};
        const char* const SpatialPositionUnit[] = {"length", "length", "length", "none", "none", "none", "none"};
        const char* const SpatialVelocity[] = {"x", "y", "z", "wx", "wy", "wz"};
        const char* const SpatialVelocityUnit[] = {"velocity", "velocity", "velocity", "angular_velocity", "angular_velocity", "angular_velocity"};
        const char* const SpatialAccelerationUnit[] = {"acceleration", "acceleration", "acceleration", "angular_acceleration", "angular_acceleration", "angular_acceleration"};
        const char* const SpatialForce[] = {"fx", "fy", "fz", "tx", "ty", "tz"};
        const char* const SpatialForceUnit[] = {"force", "force", "force", "torque", "torque", "torque"};
        const char* const PointAxis[] = {"x", "y", "z"};
        const char* const EnergyNames[] = {"kinetic", "potential", "elastic", "mechanical", "dissipated", "external_work", "balance"};
        const char* const EnergyUnits[] = {"energy", "energy", "energy", "energy", "energy", "energy", "energy"};

        constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

        // The rotation matrix of Euler parameters (e0, e1, e2, e3), row by row: A = (2 e0^2 - 1) I + 2 (e e' + e0 e~),
        // the formula msim-core's joints use, without normalizing e.
        void rotationMatrix(const double* e, double A[3][3])
        {
            const double e0 = e[0];
            const double e1 = e[1];
            const double e2 = e[2];
            const double e3 = e[3];
            const double d = 2.0 * e0 * e0 - 1.0;
            A[0][0] = d + 2.0 * e1 * e1;
            A[0][1] = 2.0 * (e1 * e2 - e0 * e3);
            A[0][2] = 2.0 * (e1 * e3 + e0 * e2);
            A[1][0] = 2.0 * (e1 * e2 + e0 * e3);
            A[1][1] = d + 2.0 * e2 * e2;
            A[1][2] = 2.0 * (e2 * e3 - e0 * e1);
            A[2][0] = 2.0 * (e1 * e3 - e0 * e2);
            A[2][1] = 2.0 * (e2 * e3 + e0 * e1);
            A[2][2] = d + 2.0 * e3 * e3;
        }

        void cross(const double a[3], const double b[3], double out[3])
        {
            out[0] = a[1] * b[2] - a[2] * b[1];
            out[1] = a[2] * b[0] - a[0] * b[2];
            out[2] = a[0] * b[1] - a[1] * b[0];
        }

        // The integral of `power` over the samples' times from the first sample on, by the trapezoidal rule.
        std::vector<double> integrate(const SimRecording& recording, const std::vector<double>& power)
        {
            std::vector<double> integral(power.size(), 0.0);
            for(uint32_t sample = 1; sample < power.size(); ++sample)
            {
                const double dt = recording.GetTime(sample) - recording.GetTime(sample - 1);
                integral[sample] = integral[sample - 1] + 0.5 * (power[sample - 1] + power[sample]) * dt;
            }
            return integral;
        }

        std::string csvField(const std::string& name)
        {
            if(name.find_first_of(",\"\n\r") == std::string::npos)
            {
                return name;
            }
            std::string quoted = "\"";
            for(char c : name)
            {
                quoted += c;
                if(c == '"')
                {
                    quoted += '"';
                }
            }
            return quoted + "\"";
        }
    }

    bool evaluatePoint(const SimRecording& recording, uint32_t body, const Vec3& point, PointKinematics& kinematics)
    {
        const SimModelInfo& info = recording.GetInfo();
        if(body >= info.Bodies.size())
        {
            return false;
        }
        const SimFrameLayout& layout = recording.GetLayout();
        const uint32_t samples = recording.GetSampleCount();
        for(uint32_t axis = 0; axis < 3; ++axis)
        {
            kinematics.Position[axis].assign(samples, 0.0);
            kinematics.Velocity[axis].assign(samples, 0.0);
            kinematics.Acceleration[axis].assign(samples, 0.0);
        }
        const bool planar = info.Dimension == ModelDimension::PLANAR;
        double values[9] = {};
        for(uint32_t sample = 0; sample < samples; ++sample)
        {
            const std::span<const double> frame = recording.GetFrame(sample);
            const double* q = frame.data() + layout.Position + body * layout.Positions;
            const double* v = frame.data() + layout.Velocity + body * layout.Velocities;
            const double* a = frame.data() + layout.Acceleration + body * layout.Velocities;
            evaluatePointAt(planar, q, v, a, point, values);
            for(uint32_t axis = 0; axis < (planar ? 2u : 3u); ++axis)
            {
                kinematics.Position[axis][sample] = values[axis];
                kinematics.Velocity[axis][sample] = values[3 + axis];
                kinematics.Acceleration[axis][sample] = values[6 + axis];
            }
        }
        return true;
    }

    void evaluatePointAt(bool planar, const double* q, const double* v, const double* a, const Vec3& point, double out[9])
    {
        const double s[3] = {point.x, point.y, point.z};
        if(planar)
        {
            const double c = std::cos(q[2]);
            const double n = std::sin(q[2]);
            //A s and B s, B = dA/dphi
            const double As[2] = {c * s[0] - n * s[1], n * s[0] + c * s[1]};
            const double Bs[2] = {-n * s[0] - c * s[1], c * s[0] - n * s[1]};
            for(uint32_t axis = 0; axis < 2; ++axis)
            {
                out[axis] = q[axis] + As[axis];
                out[3 + axis] = v[axis] + v[2] * Bs[axis];
                if(a != nullptr)
                {
                    out[6 + axis] = a[axis] + a[2] * Bs[axis] - v[2] * v[2] * As[axis];
                }
            }
            //a planar model's z components
            out[2] = 0.0;
            out[5] = 0.0;
            if(a != nullptr)
            {
                out[8] = 0.0;
            }
            return;
        }
        double A[3][3];
        rotationMatrix(q + 3, A);
        const double* w = v + 3;
        double ws[3];
        double wws[3];
        cross(w, s, ws);
        cross(w, ws, wws);
        double wds[3] = {};
        if(a != nullptr)
        {
            cross(a + 3, s, wds);
        }
        for(uint32_t axis = 0; axis < 3; ++axis)
        {
            out[axis] = q[axis] + A[axis][0] * s[0] + A[axis][1] * s[1] + A[axis][2] * s[2];
            out[3 + axis] = v[axis] + A[axis][0] * ws[0] + A[axis][1] * ws[1] + A[axis][2] * ws[2];
            if(a != nullptr)
            {
                out[6 + axis] = a[axis] + A[axis][0] * (wds[0] + wws[0]) + A[axis][1] * (wds[1] + wws[1]) + A[axis][2] * (wds[2] + wws[2]);
            }
        }
    }

    double getSpringEnergy(const SimSpringDamperInfo& spring, double length)
    {
        return 0.5 * spring.Stiffness * (length - spring.FreeLength) * (length - spring.FreeLength);
    }

    double getSpringPower(const SimSpringDamperInfo& spring, double rate)
    {
        return spring.Damping * rate * rate;
    }

    EnergySeries computeEnergy(const SimRecording& recording)
    {
        const SimModelInfo& info = recording.GetInfo();
        const SimFrameLayout& layout = recording.GetLayout();
        const uint32_t samples = recording.GetSampleCount();
        const bool planar = info.Dimension == ModelDimension::PLANAR;
        EnergySeries energy;
        energy.Kinetic.assign(samples, 0.0);
        energy.Potential.assign(samples, 0.0);
        energy.Elastic.assign(samples, 0.0);
        energy.Mechanical.assign(samples, 0.0);
        std::vector<double> dissipation(samples, 0.0);
        std::vector<double> external(samples, 0.0);
        for(uint32_t sample = 0; sample < samples; ++sample)
        {
            const std::span<const double> frame = recording.GetFrame(sample);
            for(uint32_t body = 0; body < info.Bodies.size(); ++body)
            {
                const SimBodyInfo& b = info.Bodies[body];
                const double* q = frame.data() + layout.Position + body * layout.Positions;
                const double* v = frame.data() + layout.Velocity + body * layout.Velocities;
                const double* fc = frame.data() + layout.ConstraintForce + body * layout.Velocities;
                //the constraints' power on the body: zero for a joint whose velocity equations hold, the driver's power
                //for a driver
                for(uint32_t c = 0; c < layout.Velocities; ++c)
                {
                    external[sample] += fc[c] * v[c];
                }
                if(b.Ground)
                {
                    continue;
                }
                if(planar)
                {
                    energy.Kinetic[sample] += 0.5 * b.Mass * (v[0] * v[0] + v[1] * v[1]) + 0.5 * b.Inertia.z * v[2] * v[2];
                    energy.Potential[sample] += -(b.Force.x * q[0] + b.Force.y * q[1]) - b.Torque.z * q[2];
                }
                else
                {
                    energy.Kinetic[sample] += 0.5 * b.Mass * (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) + 0.5 * (b.Inertia.x * v[3] * v[3] + b.Inertia.y * v[4] * v[4] + b.Inertia.z * v[5] * v[5]);
                    energy.Potential[sample] += -(b.Force.x * q[0] + b.Force.y * q[1] + b.Force.z * q[2]);
                    //a constant torque in the world frame has no potential: its power, with the torque turned into the
                    //body's coordinates (A' T), counts as work from outside
                    double A[3][3];
                    rotationMatrix(q + 3, A);
                    for(uint32_t axis = 0; axis < 3; ++axis)
                    {
                        external[sample] += (A[0][axis] * b.Torque.x + A[1][axis] * b.Torque.y + A[2][axis] * b.Torque.z) * v[3 + axis];
                    }
                }
            }
            for(uint32_t spring = 0; spring < info.SpringDampers.size(); ++spring)
            {
                const SimSpringDamperInfo& s = info.SpringDampers[spring];
                const double length = frame[layout.SpringLength + spring];
                const double rate = frame[layout.SpringRate + spring];
                energy.Elastic[sample] += 0.5 * s.Stiffness * (length - s.FreeLength) * (length - s.FreeLength) - s.ActuatorForce * length;
                dissipation[sample] += s.Damping * rate * rate;
            }
            energy.Mechanical[sample] = energy.Kinetic[sample] + energy.Potential[sample] + energy.Elastic[sample];
        }
        energy.Dissipated = integrate(recording, dissipation);
        energy.ExternalWork = integrate(recording, external);
        energy.Balance.assign(samples, 0.0);
        for(uint32_t sample = 0; sample < samples; ++sample)
        {
            energy.Balance[sample] = energy.Mechanical[sample] + energy.Dissipated[sample] - energy.ExternalWork[sample];
        }
        return energy;
    }

    SignalCatalogue::SignalCatalogue(std::shared_ptr<const SimRecording> recording)
        : mRecording(std::move(recording))
    {
        const SimModelInfo& info = mRecording->GetInfo();
        const SimFrameLayout& layout = mRecording->GetLayout();
        const bool planar = info.Dimension == ModelDimension::PLANAR;

        //an object is named by its entity's name if no other entity among the objects has the same
        std::unordered_map<std::string, std::string> owner;  // name -> identifier, or "" once two entities share it
        const auto count = [&owner](const std::string& name, const Uuid& id)
        {
            const std::string text = id.ToString();
            const auto [it, inserted] = owner.emplace(name, text);
            if(!inserted && it->second != text)
            {
                it->second.clear();
            }
        };
        for(const SimBodyInfo& body : info.Bodies)
        {
            count(body.Name, body.Id);
        }
        for(const SimConstraintInfo& constraint : info.Constraints)
        {
            count(constraint.Name, constraint.Id);
        }
        for(const SimSpringDamperInfo& spring : info.SpringDampers)
        {
            count(spring.Name, spring.Id);
        }
        for(const SimPointInfo& point : info.Points)
        {
            count(point.Name, point.Id);
        }
        for(const SimForceInfo& force : info.Forces)
        {
            count(force.Name, force.Entity);
        }
        const auto key = [&owner](const std::string& name, const Uuid& id)
        {
            const bool usable = !name.empty() && name != "system" && name != "time" && !owner[name].empty();
            return usable ? name : id.ToString();
        };

        Add("system", "", "system", "time", "t", "time", SignalSource::FRAME, layout.Time, 0);
        for(uint32_t i = 0; i < 7; ++i)
        {
            Add("system", "", "system", "energy", EnergyNames[i], EnergyUnits[i], SignalSource::ENERGY, 0, i);
        }

        const char* const* positionNames = planar ? PlanarPosition : SpatialPosition;
        const char* const* positionUnits = planar ? PlanarPositionUnit : SpatialPositionUnit;
        const char* const* velocityNames = planar ? PlanarPosition : SpatialVelocity;
        const char* const* velocityUnits = planar ? PlanarVelocityUnit : SpatialVelocityUnit;
        const char* const* accelerationUnits = planar ? PlanarAccelerationUnit : SpatialAccelerationUnit;
        const char* const* forceNames = planar ? PlanarForce : SpatialForce;
        const char* const* forceUnits = planar ? PlanarForceUnit : SpatialForceUnit;
        for(uint32_t body = 0; body < info.Bodies.size(); ++body)
        {
            const std::string object = key(info.Bodies[body].Name, info.Bodies[body].Id);
            const std::string id = info.Bodies[body].Id.ToString();
            for(uint32_t c = 0; c < layout.Positions; ++c)
            {
                Add(object, id, "body", "position", positionNames[c], positionUnits[c], SignalSource::FRAME, layout.Position + body * layout.Positions + c, 0);
            }
            for(uint32_t c = 0; c < layout.Velocities; ++c)
            {
                Add(object, id, "body", "velocity", velocityNames[c], velocityUnits[c], SignalSource::FRAME, layout.Velocity + body * layout.Velocities + c, 0);
            }
            for(uint32_t c = 0; c < layout.Velocities; ++c)
            {
                Add(object, id, "body", "acceleration", velocityNames[c], accelerationUnits[c], SignalSource::FRAME, layout.Acceleration + body * layout.Velocities + c, 0);
            }
            for(uint32_t c = 0; c < layout.Velocities; ++c)
            {
                Add(object, id, "body", "applied_force", forceNames[c], forceUnits[c], SignalSource::FRAME, layout.AppliedForce + body * layout.Velocities + c, 0);
            }
            for(uint32_t c = 0; c < layout.Velocities; ++c)
            {
                Add(object, id, "body", "constraint_force", forceNames[c], forceUnits[c], SignalSource::FRAME, layout.ConstraintForce + body * layout.Velocities + c, 0);
            }
        }

        for(uint32_t index = 0; index < info.Constraints.size(); ++index)
        {
            const SimConstraintInfo& constraint = info.Constraints[index];
            const std::string object = key(constraint.Name, constraint.Id);
            const std::string id = constraint.Id.ToString();
            const char* kind = constraint.Kind == SimConstraintKind::DRIVER ? "driver" : (constraint.Kind == SimConstraintKind::GROUND ? "body" : "joint");
            const std::string prefix = constraint.Kind == SimConstraintKind::DRIVER ? "driver" : (constraint.Kind == SimConstraintKind::GROUND ? "ground" : "joint");
            const std::string error = prefix + "_error";
            const std::string velocityError = prefix + "_velocity_error";
            const std::string multiplier = prefix + "_multiplier";
            for(uint32_t row = 0; row < constraint.RowCount; ++row)
            {
                Add(object, id, kind, error.c_str(), "c" + std::to_string(row + 1), "none", SignalSource::FRAME, layout.ConstraintError + constraint.FirstRow + row, 0);
            }
            for(uint32_t row = 0; row < constraint.RowCount; ++row)
            {
                Add(object, id, kind, velocityError.c_str(), "c" + std::to_string(row + 1), "none", SignalSource::FRAME, layout.ConstraintVelocityError + constraint.FirstRow + row, 0);
            }
            for(uint32_t row = 0; row < constraint.RowCount; ++row)
            {
                Add(object, id, kind, multiplier.c_str(), "l" + std::to_string(row + 1), "none", SignalSource::FRAME, layout.Multiplier + constraint.FirstRow + row, 0);
            }
            const uint32_t forces = layout.JointForce + index * 2 * layout.Velocities;
            if(constraint.Kind == SimConstraintKind::DRIVER)
            {
                const bool angle = constraint.Coordinate == DriverCoordinate::PHI;
                const bool parameter = constraint.Coordinate == DriverCoordinate::E1 || constraint.Coordinate == DriverCoordinate::E2 || constraint.Coordinate == DriverCoordinate::E3;
                //the force along the driven coordinate is minus the multiplier: the constraint is coordinate - f(t)
                Add(object, id, kind, "driver_effort", "value", parameter ? "none" : (angle ? "torque" : "force"), SignalSource::NEGATED_FRAME, layout.Multiplier + constraint.FirstRow, 0);
                Add(object, id, kind, "driver_target", "value", parameter ? "none" : (angle ? "angle" : "length"), SignalSource::DRIVER_TARGET, index, 0);
                Add(object, id, kind, "driver_target", "rate", parameter ? "none" : (angle ? "angular_velocity" : "velocity"), SignalSource::DRIVER_TARGET, index, 1);
                Add(object, id, kind, "driver_target", "acceleration", parameter ? "none" : (angle ? "angular_acceleration" : "acceleration"), SignalSource::DRIVER_TARGET, index, 2);
            }
            else if(constraint.Kind == SimConstraintKind::GROUND)
            {
                for(uint32_t c = 0; c < layout.Velocities; ++c)
                {
                    Add(object, id, kind, "ground_force", forceNames[c], forceUnits[c], SignalSource::FRAME, forces + c, 0);
                }
            }
            else
            {
                for(uint32_t c = 0; c < layout.Velocities; ++c)
                {
                    Add(object, id, kind, "joint_force_i", forceNames[c], forceUnits[c], SignalSource::FRAME, forces + c, 0);
                }
                for(uint32_t c = 0; c < layout.Velocities; ++c)
                {
                    Add(object, id, kind, "joint_force_j", forceNames[c], forceUnits[c], SignalSource::FRAME, forces + layout.Velocities + c, 0);
                }
            }
        }

        for(uint32_t spring = 0; spring < info.SpringDampers.size(); ++spring)
        {
            const std::string object = key(info.SpringDampers[spring].Name, info.SpringDampers[spring].Id);
            const std::string id = info.SpringDampers[spring].Id.ToString();
            Add(object, id, "spring_damper", "spring_damper", "length", "length", SignalSource::FRAME, layout.SpringLength + spring, 0);
            Add(object, id, "spring_damper", "spring_damper", "rate", "velocity", SignalSource::FRAME, layout.SpringRate + spring, 0);
            Add(object, id, "spring_damper", "spring_damper", "force", "force", SignalSource::FRAME, layout.SpringForce + spring, 0);
            Add(object, id, "spring_damper", "spring_damper", "energy", "energy", SignalSource::SPRING, spring, 0);
            Add(object, id, "spring_damper", "spring_damper", "power", "power", SignalSource::SPRING, spring, 1);
        }

        const char* const forceVectorNames[] = {"fx", "fy", "fz"};
        const char* const torqueVectorNames[] = {"tx", "ty", "tz"};
        for(uint32_t f = 0; f < info.Forces.size(); ++f)
        {
            const SimForceInfo& force = info.Forces[f];
            const std::string object = key(force.Name, force.Entity);
            const std::string id = force.Entity.ToString();
            const uint32_t base = layout.Forces + f * 6u;
            for(uint32_t c = 0; c < 3; ++c)
            {
                Add(object, id, "force", "force", forceVectorNames[c], "force", SignalSource::FRAME, base + c, 0);
            }
            for(uint32_t c = 0; c < 3; ++c)
            {
                Add(object, id, "force", "torque", torqueVectorNames[c], "torque", SignalSource::FRAME, base + 3u + c, 0);
            }
            const bool pureTorque = force.Type == ForceType::APPLIED_TORQUE || force.Type == ForceType::TORSIONAL_SPRING_DAMPER;
            Add(object, id, "force", "magnitude", "value", pureTorque ? "torque" : "force", SignalSource::FORCE_MAGNITUDE, f, 0);
        }

        const uint32_t axes = planar ? 2 : 3;
        for(uint32_t point = 0; point < info.Points.size(); ++point)
        {
            const std::string object = key(info.Points[point].Name, info.Points[point].Id);
            const std::string id = info.Points[point].Id.ToString();
            for(uint32_t axis = 0; axis < axes; ++axis)
            {
                Add(object, id, "point", "point_position", PointAxis[axis], "length", SignalSource::POINT, point, axis);
            }
            for(uint32_t axis = 0; axis < axes; ++axis)
            {
                Add(object, id, "point", "point_velocity", PointAxis[axis], "velocity", SignalSource::POINT, point, 3 + axis);
            }
            for(uint32_t axis = 0; axis < axes; ++axis)
            {
                Add(object, id, "point", "point_acceleration", PointAxis[axis], "acceleration", SignalSource::POINT, point, 6 + axis);
            }
        }

        //the block outputs: "block.<name>.value" (a vector's "block.<name>.value1" ... "value<n>"), the name standing for
        //the block if no other block has it, it is no block's identifier (whose channels "block.<id>.value..." always
        //are that block's) and no signal has any of its names already - decided once per block
        std::unordered_map<std::string, uint32_t> blockNames;
        for(const SimBlockInfo& block : info.Blocks)
        {
            blockNames[block.Name]++;
            blockNames[block.Id.ToString()] += 2;
        }
        uint32_t value = layout.Blocks;
        for(uint32_t block = 0; block < info.Blocks.size(); ++block)
        {
            const SimBlockInfo& b = info.Blocks[block];
            const std::string id = b.Id.ToString();
            const auto variable = [&b](uint32_t e)
            {
                return b.Width == 1 ? std::string("value") : "value" + std::to_string(e + 1);
            };
            bool usable = !b.Name.empty() && blockNames[b.Name] == 1;
            for(uint32_t e = 0; usable && e < b.Width; ++e)
            {
                usable = !mByName.contains("block." + b.Name + "." + variable(e));
            }
            for(uint32_t e = 0; e < b.Width; ++e)
            {
                Add("block", id, "block", usable ? b.Name.c_str() : id.c_str(), variable(e), "none", SignalSource::FRAME, value++, 0);
            }
        }
    }

    void SignalCatalogue::Add(std::string object, std::string id, const char* kind, const char* property, std::string variable, const char* unit, SignalSource source, uint32_t index, uint32_t component)
    {
        SignalInfo signal;
        const bool time = source == SignalSource::FRAME && std::string_view(kind) == "system" && std::string_view(property) == "time";
        signal.Name = time ? "time" : object + "." + property + "." + variable;
        signal.Object = std::move(object);
        signal.Id = std::move(id);
        signal.Kind = kind;
        signal.Property = property;
        signal.Variable = std::move(variable);
        signal.Unit = unit;
        signal.Source = source;
        signal.Index = index;
        signal.Component = component;
        const uint32_t position = static_cast<uint32_t>(mSignals.size());
        mByName.emplace(signal.Name, position);
        //the same signal with the identifier for the name (a block's stands in the property's place)
        const bool block = signal.Kind == "block";
        if(!signal.Id.empty() && (block ? signal.Property : signal.Object) != signal.Id)
        {
            mByName.emplace(block ? "block." + signal.Id + "." + signal.Variable : signal.Id + "." + signal.Property + "." + signal.Variable, position);
        }
        mSignals.push_back(std::move(signal));
    }

    const SimRecording& SignalCatalogue::GetRecording() const
    {
        return *mRecording;
    }

    const std::vector<SignalInfo>& SignalCatalogue::GetSignals() const
    {
        return mSignals;
    }

    const SignalInfo* SignalCatalogue::Find(std::string_view name) const
    {
        const auto it = mByName.find(std::string(name));
        return it != mByName.end() ? &mSignals[it->second] : nullptr;
    }

    const EnergySeries& SignalCatalogue::GetEnergy() const
    {
        if(mEnergy == nullptr)
        {
            mEnergy = std::make_unique<EnergySeries>(computeEnergy(*mRecording));
        }
        return *mEnergy;
    }

    std::vector<double> SignalCatalogue::GetTimes() const
    {
        std::vector<double> times(mRecording->GetSampleCount());
        for(uint32_t sample = 0; sample < times.size(); ++sample)
        {
            times[sample] = mRecording->GetTime(sample);
        }
        return times;
    }

    std::vector<double> SignalCatalogue::GetValues(const SignalInfo& signal) const
    {
        const SimModelInfo& info = mRecording->GetInfo();
        const SimFrameLayout& layout = mRecording->GetLayout();
        const uint32_t samples = mRecording->GetSampleCount();
        std::vector<double> values(samples, NaN);
        switch(signal.Source)
        {
        case SignalSource::FRAME:
        case SignalSource::NEGATED_FRAME:
        {
            const double sign = signal.Source == SignalSource::FRAME ? 1.0 : -1.0;
            for(uint32_t sample = 0; sample < samples; ++sample)
            {
                values[sample] = sign * mRecording->GetValue(sample, signal.Index);
            }
            break;
        }
        case SignalSource::POINT:
        {
            PointKinematics kinematics;
            if(signal.Index < info.Points.size() && evaluatePoint(*mRecording, info.Points[signal.Index].Body, info.Points[signal.Index].Position, kinematics))
            {
                const uint32_t axis = signal.Component % 3;
                values = signal.Component < 3 ? kinematics.Position[axis] : (signal.Component < 6 ? kinematics.Velocity[axis] : kinematics.Acceleration[axis]);
            }
            break;
        }
        case SignalSource::SPRING:
            if(signal.Index < info.SpringDampers.size())
            {
                const SimSpringDamperInfo& spring = info.SpringDampers[signal.Index];
                for(uint32_t sample = 0; sample < samples; ++sample)
                {
                    const double length = mRecording->GetValue(sample, layout.SpringLength + signal.Index);
                    const double rate = mRecording->GetValue(sample, layout.SpringRate + signal.Index);
                    values[sample] = signal.Component == 0 ? getSpringEnergy(spring, length) : getSpringPower(spring, rate);
                }
            }
            break;
        case SignalSource::DRIVER_TARGET:
            if(signal.Index < info.Constraints.size())
            {
                std::vector<ExpressionParameter> parameters;
                parameters.reserve(info.Parameters.size());
                for(const SimParameterInfo& parameter : info.Parameters)
                {
                    parameters.push_back({parameter.Name, parameter.Value});
                }
                ExpressionError error;
                const std::optional<Expression> expression = Expression::Parse(info.Constraints[signal.Index].Expression, parameters, error);
                for(uint32_t sample = 0; expression.has_value() && sample < samples; ++sample)
                {
                    const ExpressionValue value = expression->Evaluate(mRecording->GetTime(sample));
                    values[sample] = signal.Component == 0 ? value.Value : (signal.Component == 1 ? value.First : value.Second);
                }
            }
            break;
        case SignalSource::ENERGY:
        {
            const EnergySeries& energy = GetEnergy();
            const std::vector<double>* const rows[] = {&energy.Kinetic, &energy.Potential, &energy.Elastic, &energy.Mechanical, &energy.Dissipated, &energy.ExternalWork, &energy.Balance};
            values = *rows[signal.Component % 7];
            break;
        }
        case SignalSource::FORCE_MAGNITUDE:
            if(signal.Index < info.Forces.size())
            {
                const SimForceInfo& f = info.Forces[signal.Index];
                const uint32_t base = layout.Forces + signal.Index * 6u;
                const bool pureTorque = f.Type == ForceType::APPLIED_TORQUE || f.Type == ForceType::TORSIONAL_SPRING_DAMPER;
                for(uint32_t sample = 0; sample < samples; ++sample)
                {
                    const double fx = mRecording->GetValue(sample, base + 0u);
                    const double fy = mRecording->GetValue(sample, base + 1u);
                    const double fz = mRecording->GetValue(sample, base + 2u);
                    const double tx = mRecording->GetValue(sample, base + 3u);
                    const double ty = mRecording->GetValue(sample, base + 4u);
                    const double tz = mRecording->GetValue(sample, base + 5u);
                    const double fMag = std::sqrt(fx * fx + fy * fy + fz * fz);
                    const double tMag = std::sqrt(tx * tx + ty * ty + tz * tz);
                    values[sample] = pureTorque ? tMag : (fMag > 0.0 || tMag == 0.0 ? fMag : tMag);
                }
            }
            break;
        }
        return values;
    }

    bool SignalCatalogue::EvaluateExpression(std::string_view expression, std::span<const std::pair<std::string, std::string>> variables, std::vector<double>& values, std::string& error) const
    {
        if(variables.size() > MaxDerivedVariables)
        {
            error = "an expression takes at most " + std::to_string(MaxDerivedVariables) + " variables";
            return false;
        }
        std::vector<std::string> names;
        std::vector<std::vector<double>> columns;
        for(const std::pair<std::string, std::string>& variable : variables)
        {
            const SignalInfo* signal = Find(variable.second);
            if(signal == nullptr)
            {
                error = "the variable '" + variable.first.substr(0, 64) + "': there is no signal '" + variable.second.substr(0, 128) + "'";
                return false;
            }
            names.push_back(variable.first);
            columns.push_back(GetValues(*signal));
        }
        std::vector<ExpressionParameter> parameters;
        for(const SimParameterInfo& parameter : mRecording->GetInfo().Parameters)
        {
            //a variable of the same name hides the run's parameter
            bool hidden = false;
            for(const std::string& name : names)
            {
                hidden = hidden || name == parameter.Name;
            }
            if(!hidden)
            {
                parameters.push_back({parameter.Name, parameter.Value});
            }
        }
        ExpressionError parseError;
        const std::optional<Expression> parsed = Expression::Parse(expression, parameters, names, parseError);
        if(!parsed.has_value())
        {
            error = "position " + std::to_string(parseError.Position) + ": " + parseError.Message;
            return false;
        }
        const uint32_t samples = mRecording->GetSampleCount();
        values.assign(samples, 0.0);
        double row[MaxDerivedVariables] = {};
        for(uint32_t sample = 0; sample < samples; ++sample)
        {
            for(uint32_t i = 0; i < columns.size(); ++i)
            {
                row[i] = columns[i][sample];
            }
            values[sample] = parsed->Evaluate(mRecording->GetTime(sample), std::span<const double>(row, columns.size())).Value;
        }
        return true;
    }

    bool SignalCatalogue::WriteCsv(std::span<const std::string> names, std::string& text, std::string& error) const
    {
        std::vector<const SignalInfo*> chosen;
        if(names.empty())
        {
            for(const SignalInfo& signal : mSignals)
            {
                if(signal.Name != "time")
                {
                    chosen.push_back(&signal);
                }
            }
        }
        for(const std::string& name : names)
        {
            const SignalInfo* signal = Find(name);
            if(signal == nullptr)
            {
                error = "there is no signal '" + name.substr(0, 128) + "'";
                return false;
            }
            chosen.push_back(signal);
        }
        const uint64_t samples = mRecording->GetSampleCount();
        //a number takes at most 24 characters and its separator
        constexpr uint64_t BytesPerValue = 25;
        if((samples + 1) * (chosen.size() + 1) * BytesPerValue > MaxCsvBytes)
        {
            error = "the table of " + std::to_string(samples) + " samples and " + std::to_string(chosen.size()) + " signals would be larger than " + std::to_string(MaxCsvBytes) + " bytes: choose fewer signals";
            return false;
        }
        std::vector<std::vector<double>> columns;
        columns.push_back(GetTimes());
        text = "time";
        for(const SignalInfo* signal : chosen)
        {
            text += "," + csvField(signal->Name);
            columns.push_back(GetValues(*signal));
        }
        text += "\n";
        for(uint64_t sample = 0; sample < samples; ++sample)
        {
            for(uint64_t column = 0; column < columns.size(); ++column)
            {
                if(column > 0)
                {
                    text += ',';
                }
                const double value = columns[column][sample];
                if(std::isfinite(value))
                {
                    text += formatDouble(value);
                }
            }
            text += '\n';
        }
        return true;
    }
}
