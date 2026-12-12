#include "blockrun.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <filesystem>
#include <format>
#include <limits>

#include "mse/analysis/signals.h"
#include "mse/core/filesource.h"
#include "mse/core/log.h"
#include "mse/scene/blockrules.h"
#include "mse/sim/bindings.h"

namespace mse
{
    namespace
    {
        constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
        constexpr double TwoPi = 6.283185307179586476925286766559;
        constexpr uint32_t InvalidIndex = ~0u;

        // u below lower is lower, above upper is upper (saturation, a limited integrator, PID, rate limiter).
        double limit(double u, double lower, double upper)
        {
            return u < lower ? lower : (u > upper ? upper : u);
        }

        std::FILE* openBinaryOutputFile(const std::filesystem::path& path, bool append)
        {
#ifdef _WIN32
            return _wfopen(path.c_str(), append ? L"ab" : L"wb");
#else
            return std::fopen(path.c_str(), append ? "ab" : "wb");
#endif
        }
    }

    void ScopeRing::Reserve(Uuid blockId, uint32_t width)
    {
        BlockId = blockId;
        Width = width;
        Head = 0;
        Count = 0;
        WriteCount = 0;
        Times.assign(Capacity, 0.0);
        Values.assign(static_cast<uint64_t>(Capacity) * width, 0.0);
    }

    void ScopeRing::Clear()
    {
        Head = 0;
        Count = 0;
        WriteCount++;
    }

    void ScopeRing::Push(double time, std::span<const double> values)
    {
        if(Width == 0 || Times.size() < Capacity)
        {
            return;
        }
        Times[Head] = time;
        const uint64_t row = static_cast<uint64_t>(Head) * Width;
        const uint32_t n = std::min<uint32_t>(Width, static_cast<uint32_t>(values.size()));
        for(uint32_t i = 0; i < n; ++i)
        {
            Values[row + i] = values[i];
        }
        for(uint32_t i = n; i < Width; ++i)
        {
            Values[row + i] = NaN;
        }
        Head = (Head + 1u) % Capacity;
        if(Count < Capacity)
        {
            Count++;
        }
        WriteCount++;
    }

    void ScopeRing::CopyOrdered(std::vector<double>& outTimes, std::vector<double>& outValues) const
    {
        outTimes.resize(Count);
        outValues.resize(static_cast<uint64_t>(Count) * Width);
        if(Count == 0 || Width == 0)
        {
            return;
        }
        const uint32_t oldest = (Count < Capacity) ? 0u : Head;
        for(uint32_t i = 0; i < Count; ++i)
        {
            const uint32_t slot = (oldest + i) % Capacity;
            outTimes[i] = Times[slot];
            const uint64_t srcRow = static_cast<uint64_t>(slot) * Width;
            const uint64_t dstRow = static_cast<uint64_t>(i) * Width;
            for(uint32_t w = 0; w < Width; ++w)
            {
                outValues[dstRow + w] = Values[srcRow + w];
            }
        }
    }

    BlockRun::BlockRun(std::shared_ptr<BlockScriptEvaluator> scriptEvaluator, BlockOutputOptions outputOptions)
        : mOutputOptions(std::move(outputOptions)), mScriptEvaluator(std::move(scriptEvaluator))
    {
    }

    BlockRun::~BlockRun()
    {
        CloseOutputs();
    }

    bool BlockRun::OnPrepare(const Scene& scene, const SimModelInfo& info, std::vector<SimBlockInfo>& blocks, ModelReport& report)
    {
        if(!buildBlockPlan(scene, info, mPlan, report.Issues))
        {
            return false;
        }
        // Pre-allocate bounded circular delay buffers, compact PID states, and script block bindings.
        mPidOffsets.assign(mPlan.Blocks.size(), InvalidIndex);
        mDelayIndex.assign(mPlan.Blocks.size(), InvalidIndex);
        mScriptIndex.assign(mPlan.Blocks.size(), InvalidIndex);
        mDelayRings.clear();
        mHasScriptBlocks = false;
        std::vector<ScriptBlockBinding> scriptBindings;
        uint32_t maxScriptInputs = 0;
        uint32_t pidSlots = 0;
        for(uint32_t i = 0; i < mPlan.Blocks.size(); ++i)
        {
            const PlannedBlock& block = mPlan.Blocks[i];
            if(block.Kind == BlockKind::PID)
            {
                mPidOffsets[i] = pidSlots;
                pidSlots += block.Width;
            }
            else if(block.Kind == BlockKind::TIME_DELAY)
            {
                const double stepsDouble = block.DelayTime > 0.0 && info.StepSize > 0.0 ? std::ceil(block.DelayTime / info.StepSize) : 0.0;
                if(!std::isfinite(stepsDouble) || stepsDouble < 0.0 || stepsDouble + 2.0 > static_cast<double>(MaxDelaySamples))
                {
                    if(report.Issues.size() < MaxSceneIssues)
                    {
                        report.Issues.push_back({IssueSeverity::ERROR, block.Id, "Block", "delay_time",
                                                 std::format("time_delay '{}' requires more than {} buffered samples at step size {} (delay_time {})", block.Name, MaxDelaySamples, info.StepSize, block.DelayTime)});
                    }
                    return false;
                }
                const uint32_t capacity = static_cast<uint32_t>(stepsDouble) + 2u;
                DelayRing ring;
                ring.Capacity = capacity;
                ring.Width = block.Width;
                ring.Times.assign(capacity, 0.0);
                ring.Values.assign(static_cast<uint64_t>(capacity) * block.Width, 0.0);
                mDelayIndex[i] = static_cast<uint32_t>(mDelayRings.size());
                mDelayRings.push_back(std::move(ring));
            }
            else if(block.Kind == BlockKind::SCRIPT)
            {
                mScriptIndex[i] = static_cast<uint32_t>(scriptBindings.size());
                ScriptBlockBinding binding;
                binding.Id = block.Id;
                binding.Name = block.Name;
                binding.ScriptCode = block.ScriptCode;
                binding.ScriptAsset = block.ScriptAsset;
                binding.InputWidths = block.InputWidths;
                binding.OutputWidth = block.Width;
                maxScriptInputs = std::max(maxScriptInputs, static_cast<uint32_t>(binding.InputWidths.size()));
                scriptBindings.push_back(std::move(binding));
            }
        }
        if(!scriptBindings.empty())
        {
            if(mScriptEvaluator == nullptr)
            {
                if(report.Issues.size() < MaxSceneIssues)
                {
                    report.Issues.push_back({IssueSeverity::ERROR, scriptBindings[0].Id, "Block", "kind",
                                             std::format("script block '{}' requires a script evaluator (start the run with startScriptedRun)", scriptBindings[0].Name)});
                }
                return false;
            }
            if(!mScriptEvaluator->Prepare(scriptBindings, report))
            {
                return false;
            }
            mHasScriptBlocks = true;
            mScriptInputs.resize(maxScriptInputs);
        }
        mFirstValue = getBlockValueCount(blocks);
        blocks.insert(blocks.end(), mPlan.Channels.begin(), mPlan.Channels.end());
        mStepSize = info.StepSize;
        mOutputs.assign(mPlan.ValueCount, NaN);
        mStates.assign(mPlan.ValueCount, 0.0);
        mPidStates.assign(pidSlots, PidState{});
        mRelayOn.assign(mPlan.ValueCount, 0);
        mZohSampleIndex.assign(mPlan.Blocks.size(), 0);
        mWarned.assign(mPlan.Blocks.size(), 0);
        uint64_t variables = 0;
        for(const PlannedBlock& block : mPlan.Blocks)
        {
            variables = std::max<uint64_t>(variables, block.Inputs.size() + block.ExpressionParameters.size());
        }
        mVariables.assign(variables, 0.0);
        mWrenches.assign(2 * mPlan.ActuatedBodies.size(), Vec3(0.0));
        mAppliedWrenches.assign(2 * mPlan.ActuatedBodies.size(), Vec3(0.0));
        mApplied.assign(mPlan.ActuatedBodies.size(), 0);
        // Pre-allocate scratch buffers and telemetry slots for all external output blocks (0 bytes if none exist).
        mOutputStates.clear();
        mOutputStatuses.clear();
        mOutputStates.reserve(mPlan.ExternalOutputs.size());
        mOutputStatuses.reserve(mPlan.ExternalOutputs.size());
        for(const uint32_t blockIdx : mPlan.ExternalOutputs)
        {
            const PlannedBlock& block = mPlan.Blocks[blockIdx];
            uint32_t channels = 0;
            for(const uint32_t w : block.InputWidths)
            {
                channels += w;
            }
            OutputRuntimeState state;
            state.BlockIndex = blockIdx;
            state.Values.assign(channels, 0.0);
            const uint64_t reserveBytes = std::max<uint64_t>(4096u, static_cast<uint64_t>(channels) * 128u + 256u);
            state.TextBuf.reserve(reserveBytes);
            state.PacketBuf.reserve(reserveBytes);
            state.WireBuf.reserve(reserveBytes + 512u);
            if(block.Kind == BlockKind::SOCKET_OUTPUT)
            {
                state.EffectivePort = static_cast<uint16_t>(block.Port == 0 ? 9000 : block.Port);
                decodeEscapeDelimiter(block.Delimiter, state.DecodedDelimiter);
            }
            else if(block.Kind == BlockKind::MQTT_OUTPUT)
            {
                state.EffectivePort = static_cast<uint16_t>(block.Port == 0 ? 1883 : block.Port);
            }
            else if(block.Kind == BlockKind::ROS2_OUTPUT)
            {
                state.EffectivePort = static_cast<uint16_t>(block.Port == 0 ? 9090 : block.Port);
                normalizeRos2Topic(block.Topic, state.NormalizedTopic);
            }
            mOutputStates.push_back(std::move(state));

            OutputStatus status;
            status.Name = block.Name;
            status.Kind = block.Kind;
            status.Enabled = mOutputOptions.EnableExternalOutputs;
            status.Connected = false;
            if(block.Kind == BlockKind::SOCKET_OUTPUT)
            {
                const uint16_t port = static_cast<uint16_t>(block.Port == 0 ? 9000 : block.Port);
                status.Target = std::string(block.SocketProto == SocketProtocol::TCP_CLIENT ? "tcp://" : "udp://") + block.Host + ":" + std::to_string(port);
            }
            else if(block.Kind == BlockKind::MQTT_OUTPUT)
            {
                const uint16_t port = static_cast<uint16_t>(block.Port == 0 ? 1883 : block.Port);
                status.Target = "mqtt://" + block.Host + ":" + std::to_string(port) + "/" + block.Topic + (block.Retain ? "?retain=1" : "");
            }
            else if(block.Kind == BlockKind::ROS2_OUTPUT)
            {
                const uint16_t port = static_cast<uint16_t>(block.Port == 0 ? 9090 : block.Port);
                status.Target = std::string(block.Ros2Proto == Ros2Transport::ROSBRIDGE ? "ws://" : "udp://") + block.Host + ":" + std::to_string(port) + mOutputStates.back().NormalizedTopic;
                status.FormatLabel = std::string(ros2TypeName(block.Ros2MsgType));
            }
            else
            {
                status.Target = block.FilePath;
            }
            status.Format = block.OutputFormat;
            status.Channels = channels;
            mOutputStatuses.push_back(std::move(status));
        }
        // Pre-allocate zero-alloc live ScopeRing buffers for all BlockKind::SCOPE blocks.
        mScopeRings.clear();
        mScopeBlockIndices.clear();
        uint32_t maxScopeWidth = 0;
        for(uint32_t i = 0; i < mPlan.Blocks.size(); ++i)
        {
            const PlannedBlock& block = mPlan.Blocks[i];
            if(block.Kind != BlockKind::SCOPE)
            {
                continue;
            }
            uint32_t totalW = 0;
            for(const uint32_t w : block.InputWidths)
            {
                totalW += w;
            }
            ScopeRing ring;
            ring.Reserve(block.Id, totalW);
            mScopeRings.push_back(std::move(ring));
            mScopeBlockIndices.push_back(i);
            maxScopeWidth = std::max(maxScopeWidth, totalW);
        }
        mScopeScratch.assign(maxScopeWidth, 0.0);
        return true;
    }

    bool BlockRun::OnRunBegin(SimRunner& runner, std::string& error)
    {
        CloseOutputs();
        for(uint32_t i = 0; i < mPlan.Blocks.size(); ++i)
        {
            const PlannedBlock& block = mPlan.Blocks[i];
            for(uint32_t e = 0; e < block.Width; ++e)
            {
                mStates[block.Offset + e] = isDelayingBlock(block.Kind) ? block.Initial : 0.0;
                mRelayOn[block.Offset + e] = 0;
            }
            if(mPidOffsets[i] != InvalidIndex)
            {
                for(uint32_t e = 0; e < block.Width; ++e)
                {
                    mPidStates[mPidOffsets[i] + e] = PidState{block.Initial, 0.0, 0.0};
                }
            }
            if(mDelayIndex[i] != InvalidIndex)
            {
                DelayRing& ring = mDelayRings[mDelayIndex[i]];
                ring.Head = 0;
                ring.Count = 0;
            }
            mZohSampleIndex[i] = 0;
            mWarned[i] = 0;
        }
        mPasses = 0;
        for(ScopeRing& ring : mScopeRings)
        {
            ring.Clear();
        }
        //the model starts without a block force (SimModel::Begin)
        std::fill(mApplied.begin(), mApplied.end(), static_cast<uint8_t>(0));
        if(mHasScriptBlocks && mScriptEvaluator != nullptr)
        {
            if(!mScriptEvaluator->Reset(error))
            {
                return false;
            }
        }
        if(!InitOutputs(error))
        {
            CloseOutputs();
            return false;
        }
        if(!Pass(runner, true, error))
        {
            return false;
        }
        if(!Actuate(runner, error))
        {
            return false;
        }
        return EmitOutputs(runner, true, error);
    }

    bool BlockRun::OnStep(SimRunner& runner, std::string& error)
    {
        if(!Pass(runner, false, error))
        {
            return false;
        }
        if(!Actuate(runner, error))
        {
            return false;
        }
        return EmitOutputs(runner, false, error);
    }

    bool BlockRun::OnFrame(SimRunner&, double, std::string&)
    {
        return true;
    }

    void BlockRun::OnRunFinish(SimRunner&)
    {
        CloseOutputs();
    }

    void BlockRun::OnRunEnd(SimRunner&)
    {
        CloseOutputs();
        if(mHasScriptBlocks && mScriptEvaluator != nullptr)
        {
            mScriptEvaluator->End();
        }
    }

    const BlockPlan& BlockRun::GetPlan() const
    {
        return mPlan;
    }

    std::span<const double> BlockRun::GetOutputs() const
    {
        return mOutputs;
    }

    uint64_t BlockRun::GetPassCount() const
    {
        return mPasses;
    }

    const std::vector<OutputStatus>& BlockRun::GetOutputStatuses() const
    {
        return mOutputStatuses;
    }

    const ScopeRing* BlockRun::FindScopeRing(Uuid blockId) const
    {
        for(const ScopeRing& ring : mScopeRings)
        {
            if(ring.BlockId == blockId)
            {
                return &ring;
            }
        }
        return nullptr;
    }

    bool BlockRun::Pass(SimRunner& runner, bool start, std::string& error)
    {
        (void)error;
        const SimModel& model = *runner.GetModel();
        const std::shared_ptr<SimRecording> recording = runner.GetRecording();
        const SimModelInfo& info = recording != nullptr ? recording->GetInfo() : model.GetInfo();
        const SimFrameLayout& layout = recording != nullptr ? recording->GetLayout() : model.GetLayout();
        const bool planar = info.Dimension == ModelDimension::PLANAR;
        //the frame only if a source needs it: the recording reuses it on a recorded step
        std::span<const double> frame;
        if(mPlan.NeedsFrame)
        {
            bool valid = false;
            frame = runner.GetCurrentFrame(valid);
        }
        const std::span<const double> positions = model.GetPositions();
        const std::span<const double> velocities = model.GetVelocities();
        const double t = model.GetTime();
        const double h = mStepSize;
        for(const uint32_t index : mPlan.Order)
        {
            const PlannedBlock& block = mPlan.Blocks[index];
            //input k's value for element e: its own element e, its one value (scalar expansion), or the element it takes
            const auto u = [this, &block](uint32_t k, uint32_t e)
            {
                return mOutputs[block.InputValues[k] + e * block.InputSteps[k]];
            };
            const uint32_t inputs = static_cast<uint32_t>(block.Inputs.size());
            double* const out = mOutputs.data() + block.Offset;
            if(block.Kind == BlockKind::SCRIPT)
            {
                for(uint32_t k = 0; k < inputs; ++k)
                {
                    mScriptInputs[k] = std::span<const double>(mOutputs.data() + block.InputValues[k], block.InputWidths[k]);
                }
                const std::span<double> outputSpan(out, block.Width);
                if(!mScriptEvaluator->Step(mScriptIndex[index], t, h, std::span<const std::span<const double>>(mScriptInputs.data(), inputs), outputSpan, error))
                {
                    return false;
                }
                for(uint32_t e = 0; e < block.Width; ++e)
                {
                    if(!std::isfinite(out[e]))
                    {
                        error = std::format("script block '{}': output element {} is not finite", block.Name, e + 1);
                        return false;
                    }
                }
                continue;
            }
            // Precompute per-block ZOH latch flag so every lane of a vector ZOH latches synchronously.
            bool zohLatch = false;
            if(block.Kind == BlockKind::ZOH)
            {
                const uint64_t idx = block.SampleTime > 0.0 ? static_cast<uint64_t>(std::floor((t + 1e-9 * h) / block.SampleTime)) : 0ull;
                zohLatch = start || idx > mZohSampleIndex[index];
                if(zohLatch)
                {
                    mZohSampleIndex[index] = idx;
                }
            }
            // Precompute TIME_DELAY bracket once per block (shared across all lanes of a vector TIME_DELAY).
            bool delayUseInitial = true;
            uint32_t delaySlotLo = 0;
            uint32_t delaySlotHi = 0;
            double delayAlpha = 0.0;
            if(block.Kind == BlockKind::TIME_DELAY)
            {
                const DelayRing& ring = mDelayRings[mDelayIndex[index]];
                if(ring.Count > 0)
                {
                    const double targetTime = t - block.DelayTime;
                    const uint32_t oldest = (ring.Head + ring.Capacity - ring.Count) % ring.Capacity;
                    const uint32_t newest = (ring.Head + ring.Capacity - 1u) % ring.Capacity;
                    const double tOldest = ring.Times[oldest];
                    const double tNewest = ring.Times[newest];
                    if(targetTime < tOldest - 1e-12)
                    {
                        delayUseInitial = true;
                    }
                    else if(targetTime <= tOldest + 1e-12)
                    {
                        delayUseInitial = false;
                        delaySlotLo = oldest;
                        delaySlotHi = oldest;
                        delayAlpha = 0.0;
                    }
                    else if(targetTime >= tNewest - 1e-12)
                    {
                        delayUseInitial = false;
                        delaySlotLo = newest;
                        delaySlotHi = newest;
                        delayAlpha = 0.0;
                    }
                    else
                    {
                        // Binary search over monotonic ring timestamps [0 .. ring.Count - 1].
                        uint32_t lo = 0;
                        uint32_t hi = ring.Count - 1u;
                        while(lo + 1u < hi)
                        {
                            const uint32_t mid = lo + (hi - lo) / 2u;
                            const uint32_t slot = (oldest + mid) % ring.Capacity;
                            if(ring.Times[slot] <= targetTime)
                            {
                                lo = mid;
                            }
                            else
                            {
                                hi = mid;
                            }
                        }
                        delayUseInitial = false;
                        delaySlotLo = (oldest + lo) % ring.Capacity;
                        delaySlotHi = (oldest + hi) % ring.Capacity;
                        const double tLo = ring.Times[delaySlotLo];
                        const double tHi = ring.Times[delaySlotHi];
                        delayAlpha = tHi > tLo ? (targetTime - tLo) / (tHi - tLo) : 0.0;
                    }
                }
            }
            //element e of every kind by the scalar formula on element e of the inputs (blockrun.h)
            for(uint32_t e = 0; e < block.Width; ++e)
            {
                double y = NaN;
                switch(block.Kind)
                {
                case BlockKind::SOURCE:
                {
                    const PlannedSourceElement& source = block.SourceElements[e];
                    switch(source.Source)
                    {
                    case BlockSourceKind::POSITION:
                        y = positions[source.Index];
                        break;
                    case BlockSourceKind::VELOCITY:
                        y = velocities[source.Index];
                        break;
                    case BlockSourceKind::FRAME:
                        y = frame[source.Index];
                        break;
                    case BlockSourceKind::NEGATED_FRAME:
                        //as the catalogue: the frame's value times -1
                        y = -1.0 * frame[source.Index];
                        break;
                    case BlockSourceKind::POINT:
                    {
                        double point[9] = {};
                        if(source.FromState)
                        {
                            evaluatePointAt(planar, positions.data() + block.Body * layout.Positions, velocities.data() + block.Body * layout.Velocities, nullptr, block.Point, point);
                        }
                        else
                        {
                            evaluatePointAt(planar, frame.data() + layout.Position + block.Body * layout.Positions, frame.data() + layout.Velocity + block.Body * layout.Velocities, frame.data() + layout.Acceleration + block.Body * layout.Velocities, block.Point, point);
                        }
                        y = point[source.Component];
                        break;
                    }
                    case BlockSourceKind::SPRING:
                    {
                        const SimSpringDamperInfo& spring = info.SpringDampers[source.Index];
                        y = source.Component == 0 ? getSpringEnergy(spring, frame[layout.SpringLength + source.Index]) : getSpringPower(spring, frame[layout.SpringRate + source.Index]);
                        break;
                    }
                    case BlockSourceKind::DRIVER_TARGET:
                        //a plan with a driver's source has its expression (buildBlockPlan refuses one that does not compile)
                        if(block.Target.has_value())
                        {
                            const ExpressionValue value = block.Target->Evaluate(t);
                            y = source.Component == 0 ? value.Value : (source.Component == 1 ? value.First : value.Second);
                        }
                        break;
                    case BlockSourceKind::FORCE_MAGNITUDE:
                        if(source.Index < info.Forces.size())
                        {
                            const SimForceInfo& f = info.Forces[source.Index];
                            const uint32_t base = layout.Forces + source.Index * 6u;
                            const bool pureTorque = f.Type == ForceType::APPLIED_TORQUE || f.Type == ForceType::TORSIONAL_SPRING_DAMPER;
                            const double fx = frame[base + 0u];
                            const double fy = frame[base + 1u];
                            const double fz = frame[base + 2u];
                            const double tx = frame[base + 3u];
                            const double ty = frame[base + 4u];
                            const double tz = frame[base + 5u];
                            const double fMag = std::sqrt(fx * fx + fy * fy + fz * fz);
                            const double tMag = std::sqrt(tx * tx + ty * ty + tz * tz);
                            y = pureTorque ? tMag : (fMag > 0.0 || tMag == 0.0 ? fMag : tMag);
                        }
                        break;
                    }
                    break;
                }
                case BlockKind::CONSTANT:
                    y = block.Value;
                    break;
                case BlockKind::PARAMETER:
                    if(!model.GetParameter(block.Parameter, y))
                    {
                        y = NaN;
                    }
                    break;
                case BlockKind::GAIN:
                    y = block.Gain * u(0, e);
                    break;
                case BlockKind::BIAS:
                    y = u(0, e) + block.Bias;
                    break;
                case BlockKind::SUM:
                    y = block.Signs[0] * u(0, e);
                    for(uint32_t k = 1; k < inputs; ++k)
                    {
                        y = y + block.Signs[k] * u(k, e);
                    }
                    break;
                case BlockKind::PRODUCT:
                    y = u(0, e);
                    for(uint32_t k = 1; k < inputs; ++k)
                    {
                        y = y * u(k, e);
                    }
                    break;
                case BlockKind::DIVIDE:
                    y = u(0, e) / u(1, e);
                    if(u(1, e) == 0.0 && mWarned[index] == 0)
                    {
                        mWarned[index] = 1;
                        logWarn("sim", "the block '{}' divides by zero at t = {}: its output is {}", block.Name, t, y);
                    }
                    break;
                case BlockKind::ABS:
                    y = std::fabs(u(0, e));
                    break;
                case BlockKind::MIN:
                    y = u(0, e);
                    for(uint32_t k = 1; k < inputs; ++k)
                    {
                        y = u(k, e) < y ? u(k, e) : y;
                    }
                    break;
                case BlockKind::MAX:
                    y = u(0, e);
                    for(uint32_t k = 1; k < inputs; ++k)
                    {
                        y = u(k, e) > y ? u(k, e) : y;
                    }
                    break;
                case BlockKind::SATURATION:
                    y = limit(u(0, e), block.Lower, block.Upper);
                    break;
                case BlockKind::DEAD_ZONE:
                    y = u(0, e) - limit(u(0, e), block.Lower, block.Upper);
                    break;
                case BlockKind::DERIVATIVE:
                    y = start ? 0.0 : (u(0, e) - mStates[block.Offset + e]) / h;
                    break;
                case BlockKind::INTEGRATOR:
                case BlockKind::LOW_PASS:
                case BlockKind::UNIT_DELAY:
                    y = mStates[block.Offset + e];
                    break;
                case BlockKind::STEP:
                    y = t < block.DelayTime - 1e-12 ? block.Initial : block.Amplitude;
                    break;
                case BlockKind::RAMP:
                    y = t < block.DelayTime - 1e-12 ? block.Initial : block.Initial + block.Gain * std::max(0.0, t - block.DelayTime);
                    break;
                case BlockKind::SINE:
                    y = block.Bias + block.Amplitude * std::sin(TwoPi * block.Frequency * t + block.Phase);
                    break;
                case BlockKind::PULSE:
                {
                    if(t < block.DelayTime - 1e-12)
                    {
                        y = block.Bias;
                        break;
                    }
                    const double period = 1.0 / block.Frequency;
                    const double elapsed = std::max(0.0, t - block.DelayTime);
                    double phase = std::fmod(elapsed, period);
                    if(phase >= period - 1e-12 * period)
                    {
                        phase = 0.0;
                    }
                    y = block.DutyCycle > 0.0 && phase < block.DutyCycle * period - 1e-12 * period ? (block.Bias + block.Amplitude) : block.Bias;
                    break;
                }
                case BlockKind::CLOCK:
                    y = t;
                    break;
                case BlockKind::PID:
                {
                    PidState& st = mPidStates[mPidOffsets[index] + e];
                    const double err = u(0, e);
                    double deriv = 0.0;
                    if(!start)
                    {
                        if(block.TimeConstant > 0.0)
                        {
                            deriv = (block.TimeConstant * st.Deriv + (err - st.PrevError)) / (block.TimeConstant + h);
                        }
                        else
                        {
                            deriv = (err - st.PrevError) / h;
                        }
                    }
                    const double uUnsat = block.Kp * err + st.Integral + block.Kd * deriv;
                    y = limit(uUnsat, block.Lower, block.Upper);
                    st.PrevError = err;
                    st.Deriv = deriv;
                    const double kiErr = block.Ki * err;
                    const bool integrate = (uUnsat >= block.Lower && uUnsat <= block.Upper) || (uUnsat > block.Upper && kiErr < 0.0) || (uUnsat < block.Lower && kiErr > 0.0);
                    if(integrate)
                    {
                        st.Integral = st.Integral + kiErr * h;
                    }
                    break;
                }
                case BlockKind::RATE_LIMITER:
                {
                    const double inVal = u(0, e);
                    double& state = mStates[block.Offset + e];
                    y = start ? inVal : limit(inVal, state + block.Lower * h, state + block.Upper * h);
                    state = y;
                    break;
                }
                case BlockKind::RELAY:
                {
                    const double inVal = u(0, e);
                    uint8_t& on = mRelayOn[block.Offset + e];
                    if(start)
                    {
                        on = inVal >= block.Upper ? 1u : 0u;
                    }
                    else if(on != 0 && inVal <= block.Lower)
                    {
                        on = 0u;
                    }
                    else if(on == 0 && inVal >= block.Upper)
                    {
                        on = 1u;
                    }
                    y = on != 0 ? block.OutputHigh : block.OutputLow;
                    break;
                }
                case BlockKind::SWITCH:
                    y = u(1, e) >= block.Threshold ? u(0, e) : u(2, e);
                    break;
                case BlockKind::TIME_DELAY:
                {
                    if(delayUseInitial)
                    {
                        y = block.Initial;
                    }
                    else
                    {
                        const DelayRing& ring = mDelayRings[mDelayIndex[index]];
                        const double vLo = ring.Values[static_cast<uint64_t>(delaySlotLo) * ring.Width + e];
                        const double vHi = ring.Values[static_cast<uint64_t>(delaySlotHi) * ring.Width + e];
                        y = delaySlotLo == delaySlotHi ? vLo : (1.0 - delayAlpha) * vLo + delayAlpha * vHi;
                    }
                    break;
                }
                case BlockKind::ZOH:
                {
                    double& latched = mStates[block.Offset + e];
                    if(zohLatch)
                    {
                        latched = u(0, e);
                    }
                    y = latched;
                    break;
                }
                case BlockKind::EXPRESSION:
                {
                    for(uint32_t k = 0; k < inputs; ++k)
                    {
                        mVariables[k] = u(k, e);
                    }
                    for(uint32_t p = 0; p < block.ExpressionParameters.size(); ++p)
                    {
                        double value = NaN;
                        model.GetParameter(block.ExpressionParameters[p], value);
                        mVariables[inputs + p] = value;
                    }
                    if(block.Compiled.has_value())
                    {
                        y = block.Compiled->Evaluate(t, std::span<const double>(mVariables.data(), inputs + block.ExpressionParameters.size())).Value;
                    }
                    break;
                }
                case BlockKind::COMBINE:
                {
                    //the inputs' values one after the other: element e is element j of input k
                    uint32_t k = 0;
                    uint32_t j = e;
                    while(k < inputs)
                    {
                        const uint32_t count = block.InputSteps[k] != 0 ? mPlan.Blocks[block.Inputs[k]].Width : 1;
                        if(j < count)
                        {
                            break;
                        }
                        j -= count;
                        k++;
                    }
                    y = k < inputs ? u(k, j) : NaN;
                    break;
                }
                case BlockKind::SCOPE:
                case BlockKind::ACTUATOR:
                case BlockKind::SCRIPT:
                case BlockKind::FILE_OUTPUT:
                case BlockKind::SOCKET_OUTPUT:
                case BlockKind::MQTT_OUTPUT:
                case BlockKind::ROS2_OUTPUT:
                    break;
                }
                out[e] = y;
            }
        }
        //the states of the next pass, from this pass's inputs (element by element)
        for(uint32_t index = 0; index < mPlan.Blocks.size(); ++index)
        {
            const PlannedBlock& block = mPlan.Blocks[index];
            if(block.Kind == BlockKind::TIME_DELAY)
            {
                DelayRing& ring = mDelayRings[mDelayIndex[index]];
                ring.Times[ring.Head] = t;
                const uint64_t row = static_cast<uint64_t>(ring.Head) * ring.Width;
                for(uint32_t e = 0; e < block.Width; ++e)
                {
                    ring.Values[row + e] = mOutputs[block.InputValues[0] + e * block.InputSteps[0]];
                }
                ring.Head = (ring.Head + 1u) % ring.Capacity;
                if(ring.Count < ring.Capacity)
                {
                    ring.Count++;
                }
                continue;
            }
            //only the kinds with a post-pass state read their input here (a combine's input 1 is narrower than the combine)
            if(block.Kind != BlockKind::DERIVATIVE && block.Kind != BlockKind::INTEGRATOR && block.Kind != BlockKind::LOW_PASS && block.Kind != BlockKind::UNIT_DELAY)
            {
                continue;
            }
            for(uint32_t e = 0; e < block.Width; ++e)
            {
                double& state = mStates[block.Offset + e];
                const double input = mOutputs[block.InputValues[0] + e * block.InputSteps[0]];
                switch(block.Kind)
                {
                case BlockKind::DERIVATIVE:
                case BlockKind::UNIT_DELAY:
                    state = input;
                    break;
                case BlockKind::INTEGRATOR:
                    state = state + h * input;
                    if(block.Limited)
                    {
                        state = limit(state, block.Lower, block.Upper);
                    }
                    break;
                case BlockKind::LOW_PASS:
                    state = state + (h / (block.TimeConstant + h)) * (input - state);
                    break;
                default:
                    break;
                }
            }
        }
        //the frame's block part holds the pass's values in the same order
        const std::span<double> values = runner.GetBlockValues();
        for(uint32_t v = 0; v < mPlan.ValueCount; ++v)
        {
            values[mFirstValue + v] = mOutputs[v];
        }
        runner.SetBlockValuesWritten();
        // Push latest scope input values into pre-allocated live ScopeRing buffers (0 heap allocations).
        for(uint32_t s = 0; s < mScopeRings.size(); ++s)
        {
            ScopeRing& ring = mScopeRings[s];
            const PlannedBlock& block = mPlan.Blocks[mScopeBlockIndices[s]];
            uint32_t dst = 0;
            for(uint32_t k = 0; k < block.Inputs.size(); ++k)
            {
                const uint32_t w = block.InputWidths[k];
                const uint32_t base = block.InputValues[k];
                const uint32_t stride = block.InputSteps[k];
                for(uint32_t e = 0; e < w && dst < ring.Width; ++e)
                {
                    mScopeScratch[dst++] = mOutputs[base + e * stride];
                }
            }
            ring.Push(t, std::span<const double>(mScopeScratch.data(), ring.Width));
        }
        mPasses++;
        return true;
    }

    // The actuators of the pass, in its order (blockrun.h).
    bool BlockRun::Actuate(SimRunner& runner, std::string& error)
    {
        if(mPlan.Actuators.empty())
        {
            return true;
        }
        SimModel* model = runner.GetMutableModel();
        if(model == nullptr)
        {
            error = "the run has no model for the actuators";
            return false;
        }
        for(Vec3& wrench : mWrenches)
        {
            wrench = Vec3(0.0);
        }
        bool changed = false;
        for(const uint32_t index : mPlan.Actuators)
        {
            const PlannedBlock& block = mPlan.Blocks[index];
            const double u = mOutputs[block.InputValues[0]];
            switch(getActuatorTarget(block.Quantity))
            {
            case ActuatorTarget::BODY:
            {
                if(!std::isfinite(u))
                {
                    error = std::format("the actuator '{}' gave the body '{}' the {} {}, which it does not take (a value that is not finite)", block.Name, model->GetInfo().Bodies[block.TargetIndex].Name, getActuatorQuantityName(block.Quantity), u);
                    return false;
                }
                //the force's or the torque's component, from 0: as a script's sim.add_force sums onto a zero vector
                const uint32_t axis = getActuatorAxis(block.Quantity);
                Vec3& wrench = mWrenches[2 * block.Slot + axis / 3];
                wrench[static_cast<int32_t>(axis % 3)] = wrench[static_cast<int32_t>(axis % 3)] + u;
                break;
            }
            case ActuatorTarget::SPRING_DAMPER:
            {
                SimSpringDamperValues values;
                model->GetSpringDamper(block.TargetIndex, values);
                double& value = block.Quantity == ActuatorQuantity::SPRING_STIFFNESS ? values.Stiffness : (block.Quantity == ActuatorQuantity::SPRING_DAMPING ? values.Damping : values.ActuatorForce);
                value = u;
                if(!model->SetSpringDamper(block.TargetIndex, values))
                {
                    error = std::format("the actuator '{}' gave the spring-damper '{}' the {} {}, which it does not take (a value that is not finite, or a negative stiffness or damping)", block.Name, model->GetInfo().SpringDampers[block.TargetIndex].Name, getActuatorQuantityName(block.Quantity), u);
                    return false;
                }
                changed = true;
                break;
            }
            case ActuatorTarget::PARAMETER:
            {
                //the drivers are compiled again only when the value changes
                double current = 0.0;
                if(model->GetParameter(block.Parameter, current) && std::bit_cast<uint64_t>(current) == std::bit_cast<uint64_t>(u))
                {
                    break;
                }
                ParameterChange change;
                std::string reason;
                if(!setRunParameter(*model, block.Parameter, u, change, reason))
                {
                    error = std::format("the actuator '{}' could not set the parameter '{}' to {}: {}", block.Name, block.Parameter, u, reason);
                    return false;
                }
                changed = true;
                break;
            }
            }
        }
        for(uint32_t slot = 0; slot < mPlan.ActuatedBodies.size(); ++slot)
        {
            const uint32_t body = mPlan.ActuatedBodies[slot];
            //what the model holds already (the same bits) is not set again: the frame stays current
            const auto same = [](const Vec3& a, const Vec3& b)
            {
                return std::bit_cast<uint64_t>(a.x) == std::bit_cast<uint64_t>(b.x) && std::bit_cast<uint64_t>(a.y) == std::bit_cast<uint64_t>(b.y) && std::bit_cast<uint64_t>(a.z) == std::bit_cast<uint64_t>(b.z);
            };
            if(mApplied[slot] != 0 && same(mWrenches[2 * slot], mAppliedWrenches[2 * slot]) && same(mWrenches[2 * slot + 1], mAppliedWrenches[2 * slot + 1]))
            {
                continue;
            }
            mAppliedWrenches[2 * slot] = mWrenches[2 * slot];
            mAppliedWrenches[2 * slot + 1] = mWrenches[2 * slot + 1];
            mApplied[slot] = 1;
            if(!runner.SetBlockForce(body, mWrenches[2 * slot], mWrenches[2 * slot + 1]))
            {
                error = std::format("the model refused the actuators' force on the body '{}' (a value that is not finite?)", model->GetInfo().Bodies[body].Name);
                return false;
            }
        }
        if(changed)
        {
            runner.InvalidateFrame();
        }
        return true;
    }

    bool BlockRun::InitOutputs(std::string& error)
    {
        for(uint32_t o = 0; o < mOutputStates.size(); ++o)
        {
            OutputRuntimeState& state = mOutputStates[o];
            OutputStatus& status = mOutputStatuses[o];
            const PlannedBlock& block = mPlan.Blocks[state.BlockIndex];
            state.File = nullptr;
            state.LastEmitTime = 0.0;
            state.HasEmitted = false;
            state.Warned = false;
            status.Enabled = mOutputOptions.EnableExternalOutputs;
            status.Connected = false;
            status.Sent = 0;
            status.Bytes = 0;
            status.Dropped = 0;
            status.LastError.clear();

            if(block.Kind == BlockKind::SOCKET_OUTPUT)
            {
                status.Target = std::string(block.SocketProto == SocketProtocol::TCP_CLIENT ? "tcp://" : "udp://") + block.Host + ":" + std::to_string(state.EffectivePort);
                if(block.Host.empty())
                {
                    if(mOutputOptions.EnableExternalOutputs)
                    {
                        status.LastError = "host is empty";
                        if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                        {
                            error = std::format("socket_output '{}': host is empty", block.Name);
                            return false;
                        }
                        state.Warned = true;
                        logWarn("sim", "socket_output '{}': host is empty; no packets will be sent", block.Name);
                    }
                    continue;
                }
                if(!mOutputOptions.EnableExternalOutputs)
                {
                    continue;
                }
                std::string sockErr;
                bool ok = false;
                if(block.SocketProto == SocketProtocol::UDP)
                {
                    ok = state.Socket.OpenUdp(block.Host, state.EffectivePort, sockErr);
                }
                else
                {
                    const uint32_t timeoutMs = block.OnError == BlockIoErrorPolicy::FAIL_RUN ? 500u : 25u;
                    ok = state.Socket.ConnectTcp(block.Host, state.EffectivePort, timeoutMs, sockErr);
                }
                if(!ok)
                {
                    status.LastError = sockErr;
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("socket_output '{}': {}", block.Name, sockErr);
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "socket_output '{}': {}; samples will be dropped", block.Name, sockErr);
                    continue;
                }
                status.Connected = true;
                continue;
            }
            if(block.Kind == BlockKind::MQTT_OUTPUT)
            {
                state.DryRunPacketId = 1u;
                status.Target = "mqtt://" + block.Host + ":" + std::to_string(state.EffectivePort) + "/" + block.Topic + (block.Retain ? "?retain=1" : "");
                if(block.Host.empty() || block.Topic.empty())
                {
                    const char* reason = block.Host.empty() ? "host is empty" : "topic is empty";
                    if(mOutputOptions.EnableExternalOutputs)
                    {
                        status.LastError = reason;
                        if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                        {
                            error = std::format("mqtt_output '{}': {}", block.Name, reason);
                            return false;
                        }
                        state.Warned = true;
                        logWarn("sim", "mqtt_output '{}': {}; no messages will be published", block.Name, reason);
                    }
                    continue;
                }
                if(!mOutputOptions.EnableExternalOutputs)
                {
                    // Dry-run mode: encode CONNECT packet in scratch buffer so wire bytes reflect client_id/username/password hermetically.
                    if(encodeMqttConnect(block.ClientId, block.Username, block.Password, 60u, state.WireBuf))
                    {
                        status.Bytes += state.WireBuf.size();
                    }
                    continue;
                }
                std::string mqttErr;
                uint64_t connectBytes = 0;
                const uint32_t timeoutMs = block.OnError == BlockIoErrorPolicy::FAIL_RUN ? 500u : 25u;
                if(!state.Mqtt.Connect(block.Host, state.EffectivePort, block.ClientId, block.Username, block.Password, 60u, timeoutMs, state.WireBuf, connectBytes, mqttErr))
                {
                    status.LastError = mqttErr;
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("mqtt_output '{}': {}", block.Name, mqttErr);
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "mqtt_output '{}': {}; samples will be dropped", block.Name, mqttErr);
                    continue;
                }
                status.Connected = true;
                status.Bytes += connectBytes;
                continue;
            }
            if(block.Kind == BlockKind::ROS2_OUTPUT)
            {
                status.Target = std::string(block.Ros2Proto == Ros2Transport::ROSBRIDGE ? "ws://" : "udp://") + block.Host + ":" + std::to_string(state.EffectivePort) + state.NormalizedTopic;
                status.FormatLabel = std::string(ros2TypeName(block.Ros2MsgType));
                if(block.Host.empty() || state.NormalizedTopic.empty())
                {
                    const char* reason = block.Host.empty() ? "host is empty" : "topic is empty";
                    if(mOutputOptions.EnableExternalOutputs)
                    {
                        status.LastError = reason;
                        if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                        {
                            error = std::format("ros2_output '{}': {}", block.Name, reason);
                            return false;
                        }
                        state.Warned = true;
                        logWarn("sim", "ros2_output '{}': {}; no ROS 2 messages will be published", block.Name, reason);
                    }
                    continue;
                }
                if(!mOutputOptions.EnableExternalOutputs)
                {
                    if(block.Ros2Proto == Ros2Transport::ROSBRIDGE)
                    {
                        formatRosbridgeAdvertise(state.NormalizedTopic, block.Ros2MsgType, state.TextBuf);
                        const std::span<const uint8_t> advBytes(reinterpret_cast<const uint8_t*>(state.TextBuf.data()), state.TextBuf.size());
                        encodeWebSocketFrame(WsOpcodeText, advBytes, 0x13572468u, state.WireBuf);
                        status.Bytes += state.WireBuf.size();
                    }
                    continue;
                }
                std::string rosErr;
                uint64_t connectBytes = 0;
                bool ok = false;
                if(block.Ros2Proto == Ros2Transport::ROSBRIDGE)
                {
                    const uint32_t timeoutMs = block.OnError == BlockIoErrorPolicy::FAIL_RUN ? 500u : 25u;
                    ok = state.Ros2.ConnectRosbridge(block.Host, state.EffectivePort, state.NormalizedTopic, block.Ros2MsgType, timeoutMs, state.TextBuf, state.WireBuf, connectBytes, rosErr);
                }
                else
                {
                    ok = state.Ros2.OpenUdp(block.Host, state.EffectivePort, rosErr);
                }
                if(!ok)
                {
                    status.LastError = rosErr;
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("ros2_output '{}': {}", block.Name, rosErr);
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "ros2_output '{}': {}; samples will be dropped", block.Name, rosErr);
                    continue;
                }
                status.Connected = true;
                status.Bytes += connectBytes;
                continue;
            }
            status.Target = block.FilePath;
            if(block.Kind != BlockKind::FILE_OUTPUT)
            {
                continue;
            }
            const bool csvLike = block.OutputFormat == BlockOutputFormat::CSV || block.OutputFormat == BlockOutputFormat::TSV;
            const char delimiter = block.OutputFormat == BlockOutputFormat::TSV ? '\t' : ',';
            if(block.FilePath.empty())
            {
                if(mOutputOptions.EnableExternalOutputs)
                {
                    status.LastError = "file_path is empty";
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("file_output '{}': file_path is empty", block.Name);
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "file_output '{}': file_path is empty; no file will be written", block.Name);
                }
                continue;
            }
            const std::filesystem::path rawPath(block.FilePath);
            const std::filesystem::path resolved = rawPath.is_absolute() || mOutputOptions.BaseDirectory.empty() ? rawPath : (mOutputOptions.BaseDirectory / rawPath);
            if(!mOutputOptions.EnableExternalOutputs)
            {
                // Dry-run mode: never touch disk, still format header so telemetry reflects wire bytes.
                if(csvLike && block.WriteHeader)
                {
                    formatCsvHeader(block.OutputChannels, block.IncludeTime, delimiter, state.TextBuf);
                    status.Bytes += state.TextBuf.size();
                }
                continue;
            }
            if(!mOutputOptions.SandboxDirectory.empty() && !isPathInside(resolved, mOutputOptions.SandboxDirectory))
            {
                status.LastError = "path escapes sandbox directory";
                error = std::format("file_output '{}': '{}' lies outside the sandbox directory", block.Name, block.FilePath);
                return false;
            }
            std::error_code ec;
            if(!resolved.parent_path().empty())
            {
                std::filesystem::create_directories(resolved.parent_path(), ec);
                if(ec)
                {
                    status.LastError = "cannot create parent directory";
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("file_output '{}': cannot create parent directory for '{}': {}", block.Name, block.FilePath, ec.message());
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "file_output '{}': cannot create parent directory for '{}': {}", block.Name, block.FilePath, ec.message());
                    continue;
                }
            }
            bool writeHeader = csvLike && block.WriteHeader;
            if(writeHeader && block.FileAppend)
            {
                std::error_code sizeEc;
                if(std::filesystem::exists(resolved, sizeEc) && !sizeEc)
                {
                    const uint64_t existingSize = std::filesystem::file_size(resolved, sizeEc);
                    if(!sizeEc && existingSize > 0)
                    {
                        writeHeader = false;
                    }
                }
            }
            state.File = openBinaryOutputFile(resolved, block.FileAppend);
            if(state.File == nullptr)
            {
                status.LastError = "cannot open file for writing";
                if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                {
                    error = std::format("file_output '{}': cannot open '{}' for writing", block.Name, block.FilePath);
                    return false;
                }
                state.Warned = true;
                logWarn("sim", "file_output '{}': cannot open '{}' for writing; samples will be dropped", block.Name, block.FilePath);
                continue;
            }
            status.Connected = true;
            if(writeHeader)
            {
                formatCsvHeader(block.OutputChannels, block.IncludeTime, delimiter, state.TextBuf);
                const size_t written = std::fwrite(state.TextBuf.data(), 1, state.TextBuf.size(), state.File);
                if(written != state.TextBuf.size() || (block.FlushEachStep && std::fflush(state.File) != 0))
                {
                    status.Connected = false;
                    status.LastError = "failed to write header";
                    std::fclose(state.File);
                    state.File = nullptr;
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        error = std::format("file_output '{}': failed to write header to '{}'", block.Name, block.FilePath);
                        return false;
                    }
                    state.Warned = true;
                    logWarn("sim", "file_output '{}': failed to write header to '{}'; samples will be dropped", block.Name, block.FilePath);
                    continue;
                }
                status.Bytes += state.TextBuf.size();
            }
        }
        return true;
    }

    bool BlockRun::EmitOutputs(SimRunner& runner, bool start, std::string& error)
    {
        if(mOutputStates.empty())
        {
            return true;
        }
        const SimModel& model = *runner.GetModel();
        const double t = model.GetTime();
        const uint64_t step = model.GetStepCount();
        for(uint32_t o = 0; o < mOutputStates.size(); ++o)
        {
            OutputRuntimeState& state = mOutputStates[o];
            OutputStatus& status = mOutputStatuses[o];
            const PlannedBlock& block = mPlan.Blocks[state.BlockIndex];
            if(!start && state.HasEmitted && block.OutputInterval > 0.0 && (t - state.LastEmitTime) < block.OutputInterval - 1e-12)
            {
                continue;
            }
            uint32_t dst = 0;
            for(uint32_t k = 0; k < block.Inputs.size(); ++k)
            {
                const uint32_t w = block.InputWidths[k];
                const uint32_t base = block.InputValues[k];
                const uint32_t stride = block.InputSteps[k];
                for(uint32_t e = 0; e < w && dst < state.Values.size(); ++e)
                {
                    state.Values[dst++] = mOutputs[base + e * stride];
                }
            }
            if(block.Kind == BlockKind::ROS2_OUTPUT)
            {
                state.LastEmitTime = t;
                state.HasEmitted = true;
                if(!mOutputOptions.EnableExternalOutputs || !state.Ros2.IsConnected())
                {
                    if(block.Ros2Proto == Ros2Transport::ROSBRIDGE)
                    {
                        formatRosbridgePublish(state.NormalizedTopic, block.Ros2MsgType, t, block.FrameId, block.OutputChannels, state.Values, state.TextBuf);
                        const std::span<const uint8_t> pubBytes(reinterpret_cast<const uint8_t*>(state.TextBuf.data()), state.TextBuf.size());
                        encodeWebSocketFrame(WsOpcodeText, pubBytes, 0x24681357u, state.WireBuf);
                        status.Bytes += state.WireBuf.size();
                    }
                    else
                    {
                        formatRos2UdpEnvelope(state.NormalizedTopic, block.Ros2MsgType, t, block.FrameId, block.OutputChannels, state.Values, state.TextBuf);
                        status.Bytes += state.TextBuf.size();
                    }
                    status.Dropped++;
                    continue;
                }
                uint64_t txBytes = 0;
                std::string pubErr;
                const bool ok = state.Ros2.Publish(state.NormalizedTopic, block.Ros2MsgType, t, block.FrameId, block.OutputChannels, state.Values, state.TextBuf, state.WireBuf, txBytes, pubErr);
                status.Bytes += txBytes;
                if(!ok)
                {
                    status.Dropped++;
                    if(block.Ros2Proto == Ros2Transport::ROSBRIDGE)
                    {
                        status.Connected = false;
                    }
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        status.LastError = pubErr;
                        error = std::format("ros2_output '{}': {}", block.Name, pubErr);
                        CloseOutputs();
                        return false;
                    }
                    if(!state.Warned)
                    {
                        state.Warned = true;
                        status.LastError = pubErr;
                        logWarn("sim", "ros2_output '{}': {}; dropping further samples", block.Name, pubErr);
                    }
                    continue;
                }
                status.Sent++;
                continue;
            }
            const bool binary = isBinaryOutputFormat(block.OutputFormat);
            switch(block.OutputFormat)
            {
            case BlockOutputFormat::CSV:
                formatCsvRow(t, state.Values, block.IncludeTime, ',', state.TextBuf);
                break;
            case BlockOutputFormat::TSV:
                formatCsvRow(t, state.Values, block.IncludeTime, '\t', state.TextBuf);
                break;
            case BlockOutputFormat::JSON_OBJECT:
                formatJsonObject(t, step, block.OutputChannels, state.Values, block.IncludeTime, state.TextBuf);
                break;
            case BlockOutputFormat::JSON_ARRAY:
                formatJsonArray(t, step, state.Values, block.IncludeTime, state.TextBuf);
                break;
            case BlockOutputFormat::BINARY_F64:
                formatBinaryFrame(t, step, state.Values, block.IncludeTime, false, state.PacketBuf);
                break;
            case BlockOutputFormat::BINARY_F32:
                formatBinaryFrame(t, step, state.Values, block.IncludeTime, true, state.PacketBuf);
                break;
            }
            if(block.Kind == BlockKind::SOCKET_OUTPUT && !binary)
            {
                // Replace default trailing '\n' from text formatters with configured decoded delimiter.
                if(!state.TextBuf.empty() && state.TextBuf.back() == '\n')
                {
                    state.TextBuf.pop_back();
                }
                state.TextBuf.append(state.DecodedDelimiter);
            }
            else if(block.Kind == BlockKind::MQTT_OUTPUT && !binary)
            {
                // MQTT PUBLISH frames payloads by remaining length; omit trailing newline from text payloads.
                if(!state.TextBuf.empty() && state.TextBuf.back() == '\n')
                {
                    state.TextBuf.pop_back();
                }
            }
            const uint64_t payloadBytes = binary ? state.PacketBuf.size() : state.TextBuf.size();
            state.LastEmitTime = t;
            state.HasEmitted = true;

            if(block.Kind == BlockKind::MQTT_OUTPUT)
            {
                const std::span<const uint8_t> payloadSpan(binary ? state.PacketBuf.data() : reinterpret_cast<const uint8_t*>(state.TextBuf.data()), payloadBytes);
                if(!mOutputOptions.EnableExternalOutputs || !state.Mqtt.IsConnected())
                {
                    const uint16_t pid = block.Qos == 1 ? state.DryRunPacketId++ : static_cast<uint16_t>(0u);
                    if(state.DryRunPacketId == 0)
                    {
                        state.DryRunPacketId = 1u;
                    }
                    if(encodeMqttPublish(block.Topic, payloadSpan, block.Qos, block.Retain, pid, state.WireBuf))
                    {
                        status.Bytes += state.WireBuf.size();
                    }
                    status.Dropped++;
                    continue;
                }
                std::string pubErr;
                const bool ok = state.Mqtt.Publish(block.Topic, payloadSpan, block.Qos, block.Retain, state.WireBuf, pubErr);
                status.Bytes += state.WireBuf.size();
                if(!ok)
                {
                    status.Dropped++;
                    status.Connected = false;
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        status.LastError = pubErr;
                        error = std::format("mqtt_output '{}': {}", block.Name, pubErr);
                        CloseOutputs();
                        return false;
                    }
                    if(!state.Warned)
                    {
                        state.Warned = true;
                        status.LastError = pubErr;
                        logWarn("sim", "mqtt_output '{}': {}; dropping further samples", block.Name, pubErr);
                    }
                    continue;
                }
                status.Sent++;
                continue;
            }
            if(!mOutputOptions.EnableExternalOutputs)
            {
                status.Bytes += payloadBytes;
                status.Dropped++;
                continue;
            }
            const void* data = binary ? static_cast<const void*>(state.PacketBuf.data()) : static_cast<const void*>(state.TextBuf.data());
            if(block.Kind == BlockKind::SOCKET_OUTPUT)
            {
                status.Bytes += payloadBytes;
                if(!state.Socket.IsOpen())
                {
                    status.Dropped++;
                    continue;
                }
                std::string sendErr;
                const bool ok = block.SocketProto == SocketProtocol::UDP ? state.Socket.SendUdp(data, payloadBytes, sendErr) : state.Socket.SendTcpNonBlocking(data, payloadBytes, 0u, sendErr);
                if(!ok)
                {
                    status.Dropped++;
                    if(block.SocketProto == SocketProtocol::TCP_CLIENT)
                    {
                        state.Socket.Close();
                        status.Connected = false;
                    }
                    if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                    {
                        status.LastError = sendErr;
                        error = std::format("socket_output '{}': {}", block.Name, sendErr);
                        CloseOutputs();
                        return false;
                    }
                    if(!state.Warned)
                    {
                        state.Warned = true;
                        status.LastError = sendErr;
                        logWarn("sim", "socket_output '{}': {}; dropping further samples", block.Name, sendErr);
                    }
                    continue;
                }
                status.Sent++;
                continue;
            }
            if(state.File == nullptr)
            {
                status.Dropped++;
                continue;
            }
            const size_t written = std::fwrite(data, 1, payloadBytes, state.File);
            bool ok = written == payloadBytes;
            if(ok && block.FlushEachStep)
            {
                ok = std::fflush(state.File) == 0;
            }
            if(!ok)
            {
                status.Dropped++;
                status.Connected = false;
                if(block.OnError == BlockIoErrorPolicy::FAIL_RUN)
                {
                    status.LastError = "write failed";
                    error = std::format("file_output '{}': write failed on '{}'", block.Name, block.FilePath);
                    CloseOutputs();
                    return false;
                }
                if(!state.Warned)
                {
                    state.Warned = true;
                    status.LastError = "write failed";
                    logWarn("sim", "file_output '{}': write failed on '{}'; dropping further samples", block.Name, block.FilePath);
                }
                continue;
            }
            status.Sent++;
            status.Bytes += payloadBytes;
        }
        return true;
    }

    void BlockRun::CloseOutputs()
    {
        for(uint32_t o = 0; o < mOutputStates.size(); ++o)
        {
            OutputRuntimeState& state = mOutputStates[o];
            if(state.File != nullptr)
            {
                std::fflush(state.File);
                std::fclose(state.File);
                state.File = nullptr;
            }
            state.Socket.Close();
            state.Mqtt.Disconnect();
            state.Ros2.Disconnect(state.NormalizedTopic, state.TextBuf, state.WireBuf);
            if(o < mOutputStatuses.size())
            {
                mOutputStatuses[o].Connected = false;
            }
        }
    }

    std::shared_ptr<BlockRun> addBlockRun(const Scene& scene, SimStartOptions& options, std::shared_ptr<BlockScriptEvaluator> scriptEvaluator, BlockOutputOptions outputOptions)
    {
        if(!hasBlocks(scene))
        {
            return nullptr;
        }
        std::shared_ptr<BlockRun> blockRun = std::make_shared<BlockRun>(std::move(scriptEvaluator), std::move(outputOptions));
        options.Hooks.push_back(blockRun);
        return blockRun;
    }
}
