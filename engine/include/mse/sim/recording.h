#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/physics/contact.h"
#include "mse/scene/components.h"

// What a simulation run leaves behind: a description of the model as it was simulated (SimModelInfo) and one frame
// of numbers per recorded step (SimRecording). Everything the analysis module computes - signals, points of
// interest, energy, spectra - comes from these two, so results can be analysed without the model and without
// running again, and a results file (resultsfile.h) holds exactly this.
namespace mse
{
    class SimJacobianModel;

    // A body of the simulated model. Index 0 is the ground.
    struct SimBodyInfo
    {
        Uuid Id;
        std::string Name;
        bool Ground = false;
        double Mass = 0.0;
        // Principal moments of inertia; a planar model uses z.
        Vec3 Inertia = Vec3(0.0);
        // The constant force and torque the model was built with: the body's own plus its weight. World frame; a
        // planar model uses the force's x and y and the torque's z.
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
    };

    enum class SimConstraintKind : uint8_t
    {
        // the fixed joint that holds the ground body
        GROUND,
        // a Joint component
        JOINT,
        // a Driver component
        DRIVER
    };

    // A constraint of the simulated model, in the order the model was built (msim-core's joint order): the ground's
    // fixed joint first, then the joints and drivers in scene order.
    struct SimConstraintInfo
    {
        Uuid Id;
        std::string Name;
        SimConstraintKind Kind = SimConstraintKind::JOINT;
        // JOINT: the joint type. GROUND: FIXED.
        JointType Type = JointType::FIXED;
        // DRIVER: the driven coordinate and the expression's text.
        DriverCoordinate Coordinate = DriverCoordinate::X;
        std::string Expression;
        // Indices into SimModelInfo::Bodies. A driver and the ground's joint have BodyJ = BodyI.
        uint32_t BodyI = 0;
        uint32_t BodyJ = 0;
        // The constraint equations of this joint: FirstRow ... FirstRow + RowCount - 1 of the model's rows.
        uint32_t FirstRow = 0;
        uint32_t RowCount = 0;
    };

    struct SimSpringDamperInfo
    {
        Uuid Id;
        std::string Name;
        uint32_t BodyI = 0;
        uint32_t BodyJ = 0;
        Vec3 Pi = Vec3(0.0);
        Vec3 Pj = Vec3(0.0);
        double FreeLength = 0.0;
        double Stiffness = 0.0;
        double Damping = 0.0;
        double ActuatorForce = 0.0;
    };

    // A point of interest: a point fixed to a body, in the body's coordinates.
    struct SimPointInfo
    {
        Uuid Id;
        std::string Name;
        uint32_t Body = 0;
        Vec3 Position = Vec3(0.0);
    };

    struct SimParameterInfo
    {
        std::string Name;
        double Value = 0.0;
    };

    // Most block outputs a recording holds: a run evaluates at most this many blocks (mse/analysis/blockplan.h,
    // MaxBlocks), and a results file with more is refused.
    inline constexpr uint32_t MaxRecordedBlocks = 1024;

    // Most block values a frame holds: MaxRecordedBlocks blocks of MaxSignalWidth values each; a results file with more
    // is refused.
    inline constexpr uint32_t MaxRecordedBlockValues = MaxRecordedBlocks * MaxSignalWidth;

    // Most non-gravity Force elements a recording holds (6 doubles per force: Fx, Fy, Fz, Tx, Ty, Tz).
    inline constexpr uint32_t MaxRecordedForces = 1024;

    // A non-gravity Force element evaluated during a run (mse/sim/forcerun.h): its entity, name, type, and body
    // indices in SimModelInfo::Bodies (NoBody if BodyJ is unset).
    struct SimForceInfo
    {
        Uuid Entity;
        std::string Name;
        ForceType Type = ForceType::APPLIED_FORCE;
        uint32_t BodyI = NoBody;
        uint32_t BodyJ = NoBody;
    };

    // A signal block whose output the frames hold (mse/analysis/blockrun.h): its entity, its name and its width (the
    // values of its signal, 1 ... MaxSignalWidth; mse/scene/blockwidths.h).
    struct SimBlockInfo
    {
        Uuid Id;
        std::string Name;
        uint32_t Width = 1;
    };

    // The values the blocks put into a frame: the sum of their widths.
    uint32_t getBlockValueCount(const std::vector<SimBlockInfo>& blocks);

    // The simulated model: what was built from the scene, with the numbers that went into msim-core.
    struct SimModelInfo
    {
        ModelDimension Dimension = ModelDimension::PLANAR;
        AnalysisType Analysis = AnalysisType::DYNAMIC;
        double StepSize = 0.01;
        double EndTime = 0.0;
        bool Stabilization = true;
        double Alpha = 0.0;
        double Beta = 0.0;
        double KinematicTolerance = 0.0;
        Vec3 Gravity = Vec3(0.0);
        // The expression parameters of the settings (the drivers' expressions use them).
        std::vector<SimParameterInfo> Parameters;
        std::vector<SimBodyInfo> Bodies;
        std::vector<SimConstraintInfo> Constraints;
        std::vector<SimSpringDamperInfo> SpringDampers;
        std::vector<SimPointInfo> Points;
        // The enabled non-gravity Force elements in scene order (the Forces part of SimFrameLayout: 6 doubles per
        // force: Fx, Fy, Fz, Tx, Ty, Tz). Empty in SimModel::GetInfo(); populated by SimRunner::Start.
        std::vector<SimForceInfo> Forces;
        // The signal blocks with an output, in the order of their values at the end of every frame (the Blocks part
        // of SimFrameLayout: each block's Width values in element order). A model's own description (SimModel::GetInfo) has none: a run with blocks adds them to
        // its recording's (SimRunner::Start).
        std::vector<SimBlockInfo> Blocks;

        // Position coordinates per body: 3 in a planar model (x, y, phi), 7 in a spatial one (x, y, z, e0, e1, e2,
        // e3: the Euler parameters).
        uint32_t GetPositionCount() const;
        // Velocity coordinates per body, and the size of a force on a body: 3 (x, y, the rotation about z) or 6 (x,
        // y, z, then the angular velocity or the moment in the body's own coordinates).
        uint32_t GetVelocityCount() const;
        // Constraint equations of all joints and drivers together.
        uint32_t GetRowCount() const;
    };

    // Where the values of one recorded step are in its frame (a flat array of doubles), by index:
    //   Time                                        1
    //   Position       + body * positions + c       the coordinates q
    //   Velocity       + body * velocities + c      their rates (spatial: the angular velocity in body coordinates)
    //   Acceleration   + body * velocities + c
    //   AppliedForce   + body * velocities + c      the bodies' own forces, the spring-dampers' and the contacts'
    //                                               (the penalty response: mse/sim/contactresponse.h)
    //   ConstraintForce + body * velocities + c     all joints' forces on the body, at its origin
    //   Multiplier     + row                        the Lagrange multipliers
    //   ConstraintError + row                       C
    //   ConstraintVelocityError + row               Cq qd + Ct
    //   JointForce     + constraint * 2 * velocities + c    the joint's force on its body i, then on its body j
    //   SpringLength, SpringRate, SpringForce + spring-damper
    //   Blocks         + value                      the outputs of the signal blocks, each block's values in element
    //                                               order (a run with blocks only; BlockCount counts values)
    // msim-core's sign convention holds: M qdd = applied force + constraint force.
    struct SimFrameLayout
    {
        uint32_t Positions = 3;
        uint32_t Velocities = 3;
        uint32_t Time = 0;
        uint32_t Position = 0;
        uint32_t Velocity = 0;
        uint32_t Acceleration = 0;
        uint32_t AppliedForce = 0;
        uint32_t ConstraintForce = 0;
        uint32_t Multiplier = 0;
        uint32_t ConstraintError = 0;
        uint32_t ConstraintVelocityError = 0;
        uint32_t JointForce = 0;
        uint32_t SpringLength = 0;
        uint32_t SpringRate = 0;
        uint32_t SpringForce = 0;
        uint32_t Forces = 0;
        uint32_t ForceCount = 0;
        uint32_t Blocks = 0;
        uint32_t BlockCount = 0;
        // Doubles per frame.
        uint32_t Size = 0;
    };

    // The layout of a frame of the model with `blockCount` block values at its end: 0 for the model's own frame
    // (SimModel::WriteFrame), getBlockValueCount(info.Blocks) for a recording's.
    SimFrameLayout makeFrameLayout(const SimModelInfo& info, uint32_t blockCount);

    // The memory a recording may use for its frames unless a run asks for another limit: 256 MiB, about 4000 steps
    // of a model with 1000 bodies, or 700,000 steps of the slider-crank of the tests.
    inline constexpr uint64_t DefaultRecordingBytes = 256ull * 1024 * 1024;
    // The largest limit a run can ask for (1 GiB) and the smallest (64 KiB: at least a few frames of any model that
    // fits MaxRecordedFrameDoubles).
    inline constexpr uint64_t MaxRecordingBytes = 1024ull * 1024 * 1024;
    inline constexpr uint64_t MinRecordingBytes = 64ull * 1024;
    // Largest frame a recording takes: 1,000,000 doubles (8 MB per step), far beyond any model msim-core steps in
    // useful time. A model with a larger frame is refused before its run starts.
    inline constexpr uint32_t MaxFrameDoubles = 1000000;

    // The frames of a run. Memory policy: the limit is fixed when the recording is made, and it is a hard bound -
    // Append refuses a frame that would exceed it. A run that would not fit records only every n-th step instead
    // (SimRunner chooses n when the run starts and says so); the refusal is what is left if a caller appends more
    // than it announced. Frames are stored in blocks, so appending never copies what is already recorded.
    class SimRecording
    {
        public:
        // `memoryLimit` is clamped to MinRecordingBytes ... MaxRecordingBytes. `recordEvery` (at least 1) is the
        // number of simulation steps between two frames; the recording only reports it.
        SimRecording(SimModelInfo info, uint64_t memoryLimit, uint32_t recordEvery);

        const SimModelInfo& GetInfo() const;
        const SimFrameLayout& GetLayout() const;

        // Appends one frame of GetLayout().Size doubles. Returns false, and stores nothing, if the frame has another
        // size or the recording is full (GetSampleCount() == GetCapacity()).
        bool Append(std::span<const double> frame);
        // Forgets every frame and every contact event; the model description, the limits and the log's colliders
        // stay.
        void Clear();

        uint32_t GetSampleCount() const;
        // Most frames the memory limit allows.
        uint32_t GetCapacity() const;
        // Bytes of frame storage in use, and the limit.
        uint64_t GetMemoryBytes() const;
        uint64_t GetMemoryLimit() const;
        // Simulation steps between two frames, and the time between them (step size times that).
        uint32_t GetRecordEvery() const;
        double GetSamplePeriod() const;

        // One frame; `sample` must be below GetSampleCount() (an empty span otherwise).
        std::span<const double> GetFrame(uint32_t sample) const;
        // One value of one frame: 0 if the sample or the index does not exist.
        double GetValue(uint32_t sample, uint32_t index) const;
        // The time of a sample.
        double GetTime(uint32_t sample) const;

        // Frames whose results msim-core could not evaluate (their result values are NaN; the state is recorded).
        uint32_t GetInvalidCount() const;
        void CountInvalid();

        // The contact events of the run: the BEGIN and END of every contact, in the order of the steps and within a
        // step of the pairs, with the table of the colliders their indices name. Every step is looked at, whatever
        // GetRecordEvery says. A run without colliders (and a recording made by hand) has an empty log with no
        // colliders and capacity 0. The run that fills the log sets it up when the recording begins.
        ContactLog& GetContactLog();
        const ContactLog& GetContactLog() const;

        // Optional in-memory Jacobian evaluator attached by the editor when starting a run. Not part of the results
        // file (.msimres), frame layout or checksum, and preserved across Clear().
        void SetJacobianModel(std::shared_ptr<const SimJacobianModel> model);
        const std::shared_ptr<const SimJacobianModel>& GetJacobianModel() const;

        private:
        SimModelInfo mInfo;
        SimFrameLayout mLayout;
        uint64_t mMemoryLimit = DefaultRecordingBytes;
        uint32_t mRecordEvery = 1;
        uint32_t mFramesPerBlock = 1;
        uint32_t mCapacity = 0;
        uint32_t mSampleCount = 0;
        uint32_t mInvalidCount = 0;
        ContactLog mContactLog{0};
        std::vector<std::unique_ptr<double[]>> mBlocks;  // each mFramesPerBlock frames; at most mCapacity frames in all
        std::shared_ptr<const SimJacobianModel> mJacobian;
    };
}
