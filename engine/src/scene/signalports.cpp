#include "signalports.h"

namespace mse
{
    namespace
    {
        // The catalogue's names and units (mse/analysis/signals.cpp), by dimension.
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

        void add(std::vector<SignalProperty>& properties, const char* name, const char* const* variables, const char* const* units, uint32_t count)
        {
            SignalProperty property;
            property.Name = name;
            for(uint32_t i = 0; i < count; ++i)
            {
                property.Variables.push_back({variables[i], units[i]});
            }
            properties.push_back(std::move(property));
        }

        // A constraint's three properties of one variable per row: "<prefix>_error" (c1 ...), "_velocity_error",
        // "_multiplier" (l1 ...).
        void addRows(std::vector<SignalProperty>& properties, const std::string& prefix, uint32_t rows)
        {
            const char* const suffixes[] = {"_error", "_velocity_error", "_multiplier"};
            for(uint32_t p = 0; p < 3; ++p)
            {
                SignalProperty property;
                property.Name = prefix + suffixes[p];
                for(uint32_t row = 0; row < rows; ++row)
                {
                    property.Variables.push_back({(p == 2 ? "l" : "c") + std::to_string(row + 1), "none"});
                }
                properties.push_back(std::move(property));
            }
        }
    }

    uint32_t getJointEquationCount(JointType type, ModelDimension dimension)
    {
        const bool planar = dimension == ModelDimension::PLANAR;
        switch(type)
        {
        case JointType::REVOLUTE:
        case JointType::PRISMATIC:
            return planar ? 2 : 5;
        case JointType::FIXED:
            return planar ? 3 : 6;
        case JointType::SPHERICAL:
            return 3;
        case JointType::CYLINDRICAL:
        case JointType::UNIVERSAL:
            return 4;
        default:
            return 1;
        }
    }

    std::vector<SignalProperty> getSignalProperties(const Scene& scene, Entity entity)
    {
        std::vector<SignalProperty> properties;
        if(entity == NullEntity || !scene.IsValid(entity))
        {
            return properties;
        }
        const ModelDimension dimension = scene.GetSettings().Dimension;
        const bool planar = dimension == ModelDimension::PLANAR;
        const uint32_t positions = planar ? 3 : 7;
        const uint32_t velocities = planar ? 3 : 6;
        const char* const* velocityNames = planar ? PlanarPosition : SpatialVelocity;
        const char* const* forceNames = planar ? PlanarForce : SpatialForce;
        const char* const* forceUnits = planar ? PlanarForceUnit : SpatialForceUnit;
        //the catalogue's order: the bodies, then the constraints (the ground's fixed joint, the joints and drivers),
        //the spring-dampers, the points
        const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
        if(body != nullptr)
        {
            add(properties, "position", planar ? PlanarPosition : SpatialPosition, planar ? PlanarPositionUnit : SpatialPositionUnit, positions);
            add(properties, "velocity", velocityNames, planar ? PlanarVelocityUnit : SpatialVelocityUnit, velocities);
            add(properties, "acceleration", velocityNames, planar ? PlanarAccelerationUnit : SpatialAccelerationUnit, velocities);
            add(properties, "applied_force", forceNames, forceUnits, velocities);
            add(properties, "constraint_force", forceNames, forceUnits, velocities);
            if(body->Ground)
            {
                addRows(properties, "ground", getJointEquationCount(JointType::FIXED, dimension));
                add(properties, "ground_force", forceNames, forceUnits, velocities);
            }
        }
        if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
        {
            addRows(properties, "joint", getJointEquationCount(joint->Type, dimension));
            add(properties, "joint_force_i", forceNames, forceUnits, velocities);
            add(properties, "joint_force_j", forceNames, forceUnits, velocities);
        }
        if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity))
        {
            const bool angle = driver->Coordinate == DriverCoordinate::PHI;
            const bool parameter = driver->Coordinate == DriverCoordinate::E1 || driver->Coordinate == DriverCoordinate::E2 || driver->Coordinate == DriverCoordinate::E3;
            addRows(properties, "driver", 1);
            const char* const effort[] = {"value"};
            const char* const effortUnit[] = {parameter ? "none" : (angle ? "torque" : "force")};
            add(properties, "driver_effort", effort, effortUnit, 1);
            const char* const target[] = {"value", "rate", "acceleration"};
            const char* const targetUnits[] = {parameter ? "none" : (angle ? "angle" : "length"), parameter ? "none" : (angle ? "angular_velocity" : "velocity"), parameter ? "none" : (angle ? "angular_acceleration" : "acceleration")};
            add(properties, "driver_target", target, targetUnits, 3);
        }
        if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity); spring != nullptr && spring->Enabled)
        {
            const char* const variables[] = {"length", "rate", "force", "energy", "power"};
            const char* const units[] = {"length", "velocity", "force", "energy", "power"};
            add(properties, "spring_damper", variables, units, 5);
        }
        if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity); force != nullptr && force->Enabled && force->Type != ForceType::GRAVITY && scene.GetSettings().Analysis == AnalysisType::DYNAMIC)
        {
            const char* const forceVars[] = {"fx", "fy", "fz"};
            const char* const forceUnits3[] = {"force", "force", "force"};
            const char* const torqueVars[] = {"tx", "ty", "tz"};
            const char* const torqueUnits3[] = {"torque", "torque", "torque"};
            const char* const magVars[] = {"value"};
            const bool pureTorque = force->Type == ForceType::APPLIED_TORQUE || force->Type == ForceType::TORSIONAL_SPRING_DAMPER;
            const char* const magUnits[] = {pureTorque ? "torque" : "force"};
            add(properties, "force", forceVars, forceUnits3, 3);
            add(properties, "torque", torqueVars, torqueUnits3, 3);
            add(properties, "magnitude", magVars, magUnits, 1);
        }
        if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
        {
            const uint32_t axes = planar ? 2 : 3;
            const char* const length[] = {"length", "length", "length"};
            const char* const velocity[] = {"velocity", "velocity", "velocity"};
            const char* const acceleration[] = {"acceleration", "acceleration", "acceleration"};
            add(properties, "point_position", PointAxis, length, axes);
            add(properties, "point_velocity", PointAxis, velocity, axes);
            add(properties, "point_acceleration", PointAxis, acceleration, axes);
        }
        return properties;
    }

    const SignalProperty* findSignalProperty(std::span<const SignalProperty> properties, std::string_view name)
    {
        for(const SignalProperty& property : properties)
        {
            if(property.Name == name)
            {
                return &property;
            }
        }
        return nullptr;
    }

    uint32_t getSignalPortCount(std::span<const SignalProperty> properties)
    {
        uint32_t ports = 0;
        for(const SignalProperty& property : properties)
        {
            ports += static_cast<uint32_t>(property.Variables.size()) + (property.Variables.size() > 1 ? 1u : 0u);
        }
        return ports;
    }
}
