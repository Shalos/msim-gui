#include "recording.h"

#include <algorithm>
#include <cstring>

namespace mse
{
    namespace
    {
        // Frames are kept in blocks of about this many bytes (a block is never larger than what is left of the
        // memory limit): small enough that an unfinished block wastes little, large enough that a long run needs
        // few allocations.
        constexpr uint64_t BlockBytes = 1024ull * 1024;
    }

    uint32_t SimModelInfo::GetPositionCount() const
    {
        return Dimension == ModelDimension::PLANAR ? 3 : 7;
    }

    uint32_t SimModelInfo::GetVelocityCount() const
    {
        return Dimension == ModelDimension::PLANAR ? 3 : 6;
    }

    uint32_t SimModelInfo::GetRowCount() const
    {
        uint32_t rows = 0;
        for(const SimConstraintInfo& constraint : Constraints)
        {
            rows += constraint.RowCount;
        }
        return rows;
    }

    uint32_t getBlockValueCount(const std::vector<SimBlockInfo>& blocks)
    {
        uint32_t values = 0;
        for(const SimBlockInfo& block : blocks)
        {
            values += block.Width;
        }
        return values;
    }

    SimFrameLayout makeFrameLayout(const SimModelInfo& info, uint32_t blockCount)
    {
        SimFrameLayout layout;
        layout.Positions = info.GetPositionCount();
        layout.Velocities = info.GetVelocityCount();
        const uint32_t bodies = static_cast<uint32_t>(info.Bodies.size());
        const uint32_t constraints = static_cast<uint32_t>(info.Constraints.size());
        const uint32_t springs = static_cast<uint32_t>(info.SpringDampers.size());
        const uint32_t rows = info.GetRowCount();
        uint32_t next = 0;
        layout.Time = next;
        next += 1;
        layout.Position = next;
        next += bodies * layout.Positions;
        layout.Velocity = next;
        next += bodies * layout.Velocities;
        layout.Acceleration = next;
        next += bodies * layout.Velocities;
        layout.AppliedForce = next;
        next += bodies * layout.Velocities;
        layout.ConstraintForce = next;
        next += bodies * layout.Velocities;
        layout.Multiplier = next;
        next += rows;
        layout.ConstraintError = next;
        next += rows;
        layout.ConstraintVelocityError = next;
        next += rows;
        layout.JointForce = next;
        next += constraints * 2 * layout.Velocities;
        layout.SpringLength = next;
        next += springs;
        layout.SpringRate = next;
        next += springs;
        layout.SpringForce = next;
        next += springs;
        layout.Forces = next;
        layout.ForceCount = static_cast<uint32_t>(info.Forces.size());
        next += layout.ForceCount * 6u;
        layout.Blocks = next;
        layout.BlockCount = blockCount;
        next += blockCount;
        layout.Size = next;
        return layout;
    }

    SimRecording::SimRecording(SimModelInfo info, uint64_t memoryLimit, uint32_t recordEvery)
        : mInfo(std::move(info)),
          mLayout(makeFrameLayout(mInfo, getBlockValueCount(mInfo.Blocks))),
          mMemoryLimit(std::clamp(memoryLimit, MinRecordingBytes, MaxRecordingBytes)),
          mRecordEvery(std::max<uint32_t>(recordEvery, 1))
    {
        const uint64_t frameBytes = static_cast<uint64_t>(mLayout.Size) * sizeof(double);
        //a frame larger than the limit leaves a capacity of 0: every Append is then refused
        mCapacity = static_cast<uint32_t>(std::min<uint64_t>(mMemoryLimit / frameBytes, 0xffffffffu));
        mFramesPerBlock = static_cast<uint32_t>(std::max<uint64_t>(BlockBytes / frameBytes, 1));
    }

    const SimModelInfo& SimRecording::GetInfo() const
    {
        return mInfo;
    }

    const SimFrameLayout& SimRecording::GetLayout() const
    {
        return mLayout;
    }

    bool SimRecording::Append(std::span<const double> frame)
    {
        if(frame.size() != mLayout.Size || mSampleCount >= mCapacity)
        {
            return false;
        }
        const uint32_t block = mSampleCount / mFramesPerBlock;
        if(block == mBlocks.size())
        {
            //the last block holds only what the limit still allows
            const uint32_t frames = std::min(mFramesPerBlock, mCapacity - mSampleCount);
            mBlocks.push_back(std::make_unique<double[]>(static_cast<uint64_t>(frames) * mLayout.Size));
        }
        const uint32_t slot = mSampleCount % mFramesPerBlock;
        std::memcpy(mBlocks[block].get() + static_cast<uint64_t>(slot) * mLayout.Size, frame.data(), frame.size() * sizeof(double));
        mSampleCount++;
        return true;
    }

    void SimRecording::Clear()
    {
        mBlocks.clear();
        mSampleCount = 0;
        mInvalidCount = 0;
        mContactLog.Clear();
    }

    uint32_t SimRecording::GetSampleCount() const
    {
        return mSampleCount;
    }

    uint32_t SimRecording::GetCapacity() const
    {
        return mCapacity;
    }

    uint64_t SimRecording::GetMemoryBytes() const
    {
        if(mBlocks.empty())
        {
            return 0;
        }
        //every block is full-sized except possibly the last, which was cut to the capacity
        const uint64_t fullBlocks = mBlocks.size() - 1;
        const uint32_t lastFrames = std::min(mFramesPerBlock, mCapacity - static_cast<uint32_t>(fullBlocks) * mFramesPerBlock);
        return (fullBlocks * mFramesPerBlock + lastFrames) * mLayout.Size * sizeof(double);
    }

    uint64_t SimRecording::GetMemoryLimit() const
    {
        return mMemoryLimit;
    }

    uint32_t SimRecording::GetRecordEvery() const
    {
        return mRecordEvery;
    }

    double SimRecording::GetSamplePeriod() const
    {
        return mInfo.StepSize * static_cast<double>(mRecordEvery);
    }

    std::span<const double> SimRecording::GetFrame(uint32_t sample) const
    {
        if(sample >= mSampleCount)
        {
            return {};
        }
        const double* block = mBlocks[sample / mFramesPerBlock].get();
        return std::span<const double>(block + static_cast<uint64_t>(sample % mFramesPerBlock) * mLayout.Size, mLayout.Size);
    }

    double SimRecording::GetValue(uint32_t sample, uint32_t index) const
    {
        if(sample >= mSampleCount || index >= mLayout.Size)
        {
            return 0.0;
        }
        return mBlocks[sample / mFramesPerBlock][static_cast<uint64_t>(sample % mFramesPerBlock) * mLayout.Size + index];
    }

    double SimRecording::GetTime(uint32_t sample) const
    {
        return GetValue(sample, mLayout.Time);
    }

    uint32_t SimRecording::GetInvalidCount() const
    {
        return mInvalidCount;
    }

    void SimRecording::CountInvalid()
    {
        mInvalidCount++;
    }

    ContactLog& SimRecording::GetContactLog()
    {
        return mContactLog;
    }

    const ContactLog& SimRecording::GetContactLog() const
    {
        return mContactLog;
    }

    void SimRecording::SetJacobianModel(std::shared_ptr<const SimJacobianModel> model)
    {
        mJacobian = std::move(model);
    }

    const std::shared_ptr<const SimJacobianModel>& SimRecording::GetJacobianModel() const
    {
        return mJacobian;
    }
}
