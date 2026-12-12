#pragma once

#include <cstdint>
#include <cstdio>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mse/analysis/blockplan.h"
#include "mse/analysis/mqttclient.h"
#include "mse/analysis/outputformat.h"
#include "mse/analysis/ros2client.h"
#include "mse/core/netsocket.h"
#include "mse/sim/simhooks.h"
#include "mse/sim/simrunner.h"

// The signal blocks of a run: the hooks of the run (mse/sim/simhooks.h) that evaluate the plan (blockplan.h) once
// at the start state and once after every step, after the scripts and before the frame is recorded, and write the
// outputs into the frame's block part (SimRunner::GetBlockValues), so that the recording holds them as the channels
// block.<name>.value (a vector's block.<name>.value1 ... value<n>). A pass, per block in the plan's order (u the
// inputs' outputs of this pass, h the step size), and for a vector signal per element: element i of the output by the
// formula below on element i of each input - the one value of an input of width 1, or the element an input takes
// (Block.elements) - with the same parameters and a state per element, so a vector block computes what n scalar blocks
// compute, bit for bit:
//   source      the signal at the state (the model's coordinates and velocities, or the evaluated frame)
//   constant    value; parameter: the parameter's current value (SimModel::GetParameter)
//   gain        gain * u1; bias: u1 + bias
//   sum         s1 u1, then + s_k u_k for k = 2, 3, ... (s = +1 or -1); product: u1, then * u_k; min, max: u1, then
//               the smaller (larger) of it and u_k, by < (>) - a NaN input is kept only where it comes first
//   divide      u1 / u2 (a zero divisor gives inf or NaN, and a warning once per block and run)
//   abs         |u1|; saturation: u1 below lower is lower, above upper is upper; dead_zone: u1 minus that
//   derivative  (u1 - u1 of the last pass) / h; 0 at the start
//   integrator  its state x: initial at the start, then x + h * u1 after each pass (then held to [lower, upper]
//               when limited)
//   low_pass    its state x: initial at the start, then x + (h / (time_constant + h)) * (u1 - x) after each pass
//   expression  the compiled expression of u1 ... u<n>, t and the parameters' current values
//   combine     the values of u1, then of u2, ...: element i is the i-th of them
//   scope       nothing (it has no output)
//   actuator    nothing (no output): after the pass, u1 is written into the model - a body's force or torque
//               component (SimRunner::SetBlockForce; several actuators on one body add up in the order of the pass,
//               each component starting from 0), a spring-damper's value (SimModel::SetSpringDamper) or a parameter
//               with the fields bound to it (setRunParameter, mse/sim/bindings.h; skipped while the value's bits do
//               not change) -, where it acts from this state to the next step (held, as a script's force). A value the
//               model refuses (not finite, a negative stiffness, a value out of a bound field's range) fails the run.
// A pass allocates nothing, except that a parameter actuator whose value changes compiles the drivers again
// (SimModel::SetParameter). The frame is evaluated only when a source needs it (BlockPlan::NeedsFrame), through
// SimRunner::GetCurrentFrame, which the recording then reuses: no evaluation beyond the recording's on a recorded
// step, one on a step that is not recorded - unless an actuator changes the model after the pass (a force or torque
// whose bits differ from those it holds, a spring-damper's value, a parameter): then the frame is stale and the
// recording evaluates it again, so a source that reads the frame (an acceleration, a force) sees the actuators' values
// of the step before - one step behind the recorded signal of the same name, the delay of every loop from a force to
// an acceleration (actuator_test part 9).
namespace mse
{
    // Describes one BlockKind::SCRIPT block for a BlockScriptEvaluator (no Lua headers in mse/analysis).
    struct ScriptBlockBinding
    {
        Uuid Id;
        std::string Name;
        std::string ScriptCode;
        std::string ScriptAsset;
        std::vector<uint32_t> InputWidths;
        uint32_t OutputWidth = 1;
    };

    // Pure-virtual evaluator interface for BlockKind::SCRIPT blocks, implemented in engine/src/script so mse/analysis
    // never depends on Lua or mse/script.
    class BlockScriptEvaluator
    {
        public:
        virtual ~BlockScriptEvaluator() = default;

        virtual bool Prepare(const std::vector<ScriptBlockBinding>& bindings, ModelReport& report) = 0;
        virtual bool Reset(std::string& error) = 0;
        virtual bool Step(uint32_t bindingIndex, double time, double dt, std::span<const std::span<const double>> inputs, std::span<double> output, std::string& error) = 0;
        virtual void End() = 0;
    };

    // Pre-allocated zero-alloc rolling ring buffer for live BlockKind::SCOPE plotting even when SimRecording is OFF.
    struct ScopeRing
    {
        static constexpr uint32_t Capacity = 2048;

        Uuid BlockId;
        uint32_t Width = 0;
        uint32_t Head = 0;
        uint32_t Count = 0;
        uint64_t WriteCount = 0;
        std::vector<double> Times;
        std::vector<double> Values;  // flat Capacity * Width

        void Reserve(Uuid blockId, uint32_t width);
        void Clear();
        void Push(double time, std::span<const double> values);
        // Copies oldest-to-newest monotonically ordered timestamps and flat (Count * Width) values for UI plotting.
        void CopyOrdered(std::vector<double>& outTimes, std::vector<double>& outValues) const;
    };

    class BlockRun : public SimRunHooks
    {
        public:
        explicit BlockRun(std::shared_ptr<BlockScriptEvaluator> scriptEvaluator = {}, BlockOutputOptions outputOptions = {});
        ~BlockRun() override;

        bool OnPrepare(const Scene& scene, const SimModelInfo& info, std::vector<SimBlockInfo>& blocks, ModelReport& report) override;
        bool OnRunBegin(SimRunner& runner, std::string& error) override;
        bool OnStep(SimRunner& runner, std::string& error) override;
        bool OnFrame(SimRunner& runner, double seconds, std::string& error) override;
        void OnRunFinish(SimRunner& runner) override;
        void OnRunEnd(SimRunner& runner) override;

        const BlockPlan& GetPlan() const;
        // The outputs of the last pass: the plan's blocks' values one after the other (PlannedBlock::Offset, Width; a
        // scope or an actuator has none); the passes since the run began.
        std::span<const double> GetOutputs() const;
        uint64_t GetPassCount() const;
        // Telemetry for all external signal output blocks in plan order (empty if none exist).
        const std::vector<OutputStatus>& GetOutputStatuses() const;
        // Live rolling ring buffer for a BlockKind::SCOPE entity, or nullptr if absent.
        const ScopeRing* FindScopeRing(Uuid blockId) const;

        private:
        struct PidState
        {
            double Integral = 0.0;
            double PrevError = 0.0;
            double Deriv = 0.0;
        };

        struct DelayRing
        {
            uint32_t Capacity = 0;
            uint32_t Width = 1;
            uint32_t Head = 0;
            uint32_t Count = 0;
            std::vector<double> Times;
            std::vector<double> Values;
        };

        struct OutputRuntimeState
        {
            uint32_t BlockIndex = 0;
            std::vector<double> Values;
            std::string TextBuf;
            std::vector<uint8_t> PacketBuf;
            std::vector<uint8_t> WireBuf;
            std::FILE* File = nullptr;
            NetSocket Socket;
            MqttClient Mqtt;
            Ros2Client Ros2;
            std::string DecodedDelimiter;
            std::string NormalizedTopic;
            uint16_t EffectivePort = 9000;
            uint16_t DryRunPacketId = 1;
            double LastEmitTime = 0.0;
            bool HasEmitted = false;
            bool Warned = false;
        };

        bool Pass(SimRunner& runner, bool start, std::string& error);
        bool Actuate(SimRunner& runner, std::string& error);
        bool InitOutputs(std::string& error);
        bool EmitOutputs(SimRunner& runner, bool start, std::string& error);
        void CloseOutputs();

        BlockPlan mPlan;
        BlockOutputOptions mOutputOptions;
        std::vector<OutputRuntimeState> mOutputStates;
        std::vector<OutputStatus> mOutputStatuses;
        std::vector<ScopeRing> mScopeRings;
        std::vector<uint32_t> mScopeBlockIndices;
        std::vector<double> mScopeScratch;
        uint32_t mFirstValue = 0;  // the plan's first value among the frame's block values
        double mStepSize = 0.0;
        std::vector<double> mOutputs;  // per value of the plan (BlockPlan::ValueCount): the outputs of this pass
        std::vector<double> mStates;  // per value: integrator/low-pass/unit-delay/rate-limiter/zoh state, derivative's last input
        std::vector<uint32_t> mPidOffsets;  // per block: index into mPidStates (only for PID blocks)
        std::vector<PidState> mPidStates;  // compact per-lane PID state (0 bytes if no PID blocks)
        std::vector<uint8_t> mRelayOn;  // per value: relay hysteresis state (0 off, 1 on)
        std::vector<uint64_t> mZohSampleIndex;  // per block: last latched integer sample index for ZOH
        std::vector<uint32_t> mDelayIndex;  // per block: index into mDelayRings (UINT32_MAX if not TIME_DELAY)
        std::vector<DelayRing> mDelayRings;  // pre-allocated circular history buffers for TIME_DELAY blocks
        std::shared_ptr<BlockScriptEvaluator> mScriptEvaluator;
        std::vector<uint32_t> mScriptIndex;  // per block: index into script evaluator bindings (UINT32_MAX if not SCRIPT)
        std::vector<std::span<const double>> mScriptInputs;  // pre-allocated scratch span array for SCRIPT blocks
        bool mHasScriptBlocks = false;
        std::vector<double> mVariables;  // workspace of an expression block: its inputs, then its parameters
        std::vector<uint8_t> mWarned;  // per block: the divide's warning was given in this run
        std::vector<Vec3> mWrenches;  // per actuated body (BlockPlan::ActuatedBodies): the force, then the torque
        std::vector<Vec3> mAppliedWrenches;  // the same, as last given to the model
        std::vector<uint8_t> mApplied;  // per actuated body: mAppliedWrenches holds what the model has
        uint64_t mPasses = 0;
    };

    // Appends a BlockRun to the hooks of a run if the scene has blocks (hasBlocks); a scene without leaves the options
    // as they are and returns nullptr. startScriptedRun calls it after it put the scripts first.
    std::shared_ptr<BlockRun> addBlockRun(const Scene& scene, SimStartOptions& options, std::shared_ptr<BlockScriptEvaluator> scriptEvaluator = {}, BlockOutputOptions outputOptions = {});
}
