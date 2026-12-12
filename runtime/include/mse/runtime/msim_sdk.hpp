#pragma once

#include "msim_sdk.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace msim
{
    struct Options
    {
        uint32_t Seed = 0;
        int32_t AllowExternalOutputs = -1;
        int32_t Loop = -1;
        int32_t StartPaused = -1;
        double Speed = 0.0;
        std::string OutputBaseDir;
        std::string SandboxDir;
        int32_t Infinite = -1;
        int32_t Record = -1;

        msim_options ToC() const
        {
            msim_options raw;
            msim_options_init(&raw);
            raw.seed = Seed;
            raw.allow_external_outputs = AllowExternalOutputs;
            raw.loop = Loop;
            raw.start_paused = StartPaused;
            raw.speed = Speed;
            raw.output_base_dir = OutputBaseDir.empty() ? nullptr : OutputBaseDir.c_str();
            raw.sandbox_dir = SandboxDir.empty() ? nullptr : SandboxDir.c_str();
            raw.infinite = Infinite;
            raw.record = Record;
            return raw;
        }
    };

    // Move-only, exception-free RAII wrapper around msim_handle*.
    class Model
    {
        public:
        Model() = default;
        ~Model()
        {
            close();
        }
        Model(const Model&) = delete;
        Model& operator=(const Model&) = delete;
        Model(Model&& other) noexcept
            : mHandle(other.mHandle)
        {
            other.mHandle = nullptr;
        }
        Model& operator=(Model&& other) noexcept
        {
            if(this != &other)
            {
                close();
                mHandle = other.mHandle;
                other.mHandle = nullptr;
            }
            return *this;
        }

        static Model openFile(const std::string& packPath, const Options& opts = {}, std::string* errorOut = nullptr)
        {
            char buf[512] = {};
            const msim_options raw = opts.ToC();
            msim_handle* h = msim_create_from_file(packPath.c_str(), &raw, buf, sizeof(buf));
            if(h == nullptr && errorOut != nullptr)
            {
                *errorOut = buf;
            }
            return Model(h);
        }

        static Model openMemory(const uint8_t* bytes, size_t size, const Options& opts = {}, std::string* errorOut = nullptr)
        {
            char buf[512] = {};
            const msim_options raw = opts.ToC();
            msim_handle* h = msim_create_from_memory(bytes, size, &raw, buf, sizeof(buf));
            if(h == nullptr && errorOut != nullptr)
            {
                *errorOut = buf;
            }
            return Model(h);
        }

        static Model openMemory(const std::vector<uint8_t>& bytes, const Options& opts = {}, std::string* errorOut = nullptr)
        {
            return openMemory(bytes.data(), bytes.size(), opts, errorOut);
        }

        // Adopts ownership of an existing msim_handle* (e.g. returned by a generated msim_<id>_create factory).
        static Model adopt(msim_handle* h) noexcept
        {
            return Model(h);
        }

        void close()
        {
            if(mHandle != nullptr)
            {
                msim_destroy(mHandle);
                mHandle = nullptr;
            }
        }

        bool isOpen() const
        {
            return mHandle != nullptr;
        }

        explicit operator bool() const
        {
            return mHandle != nullptr;
        }

        msim_handle* raw()
        {
            return mHandle;
        }

        const msim_handle* raw() const
        {
            return mHandle;
        }

        bool info(msim_info& outInfo) const
        {
            outInfo = {};
            outInfo.struct_size = static_cast<uint32_t>(sizeof(msim_info));
            return msim_get_info(mHandle, &outInfo) == MSIM_OK;
        }

        bool start()
        {
            return msim_start(mHandle) == MSIM_OK;
        }

        bool restart()
        {
            return msim_restart(mHandle) == MSIM_OK;
        }

        bool stop()
        {
            return msim_stop(mHandle) == MSIM_OK;
        }

        bool step(uint64_t steps = 1)
        {
            return msim_step(mHandle, steps) == MSIM_OK;
        }

        bool advance(double seconds, uint64_t* outSteps = nullptr)
        {
            return msim_advance(mHandle, seconds, outSteps) == MSIM_OK;
        }

        bool runToEnd(uint64_t maxSteps = 100000000ull, double maxSeconds = 0.0)
        {
            return msim_run_to_end(mHandle, maxSteps, maxSeconds) == MSIM_OK;
        }

        bool runRealtime(double maxWallSeconds = 0.0)
        {
            return msim_run_realtime(mHandle, maxWallSeconds) == MSIM_OK;
        }

        bool play()
        {
            return msim_play(mHandle) == MSIM_OK;
        }

        bool pause()
        {
            return msim_pause(mHandle) == MSIM_OK;
        }

        bool setSpeed(double factor)
        {
            return msim_set_speed(mHandle, factor) == MSIM_OK;
        }

        double speed() const
        {
            return msim_get_speed(mHandle);
        }

        bool setLoop(bool enabled)
        {
            return msim_set_loop(mHandle, enabled ? 1 : 0) == MSIM_OK;
        }

        bool isLoop() const
        {
            return msim_is_loop(mHandle) != 0;
        }

        bool setInfinite(bool infinite)
        {
            return msim_set_infinite(mHandle, infinite ? 1 : 0) == MSIM_OK;
        }

        bool isInfinite() const
        {
            return msim_is_infinite(mHandle) != 0;
        }

        bool setRecording(bool record)
        {
            return msim_set_recording(mHandle, record ? 1 : 0) == MSIM_OK;
        }

        bool isRecording() const
        {
            return msim_is_recording(mHandle) != 0;
        }

        bool isRecordingFull() const
        {
            return msim_is_recording_full(mHandle) != 0;
        }

        msim_state state() const
        {
            return msim_get_state(mHandle);
        }

        double time() const
        {
            return msim_get_time(mHandle);
        }

        double endTime() const
        {
            return msim_get_end_time(mHandle);
        }

        uint64_t stepCount() const
        {
            return msim_get_step_count(mHandle);
        }

        uint64_t totalSteps() const
        {
            return msim_get_total_steps(mHandle);
        }

        std::string error() const
        {
            const char* e = msim_get_error(mHandle);
            return e != nullptr ? std::string(e) : std::string();
        }

        uint32_t signalCount() const
        {
            return msim_get_signal_count(mHandle);
        }

        std::string_view signalName(uint32_t index) const
        {
            const char* name = msim_get_signal_name(mHandle, index);
            return name != nullptr ? std::string_view(name) : std::string_view();
        }

        bool findSignal(const std::string& name, uint32_t& outIndex) const
        {
            return msim_find_signal(mHandle, name.c_str(), &outIndex) == MSIM_OK;
        }

        bool signalValue(uint32_t index, double& outValue) const
        {
            return msim_get_signal_value(mHandle, index, &outValue) == MSIM_OK;
        }

        bool signalValue(const std::string& name, double& outValue) const
        {
            return msim_get_signal_by_name(mHandle, name.c_str(), &outValue) == MSIM_OK;
        }

        bool parameter(const std::string& name, double& outValue) const
        {
            return msim_get_parameter(mHandle, name.c_str(), &outValue) == MSIM_OK;
        }

        bool setParameter(const std::string& name, double value, std::string* errorOut = nullptr)
        {
            char buf[512] = {};
            const msim_status st = msim_set_parameter(mHandle, name.c_str(), value, buf, sizeof(buf));
            if(st != MSIM_OK && errorOut != nullptr)
            {
                *errorOut = buf;
            }
            return st == MSIM_OK;
        }

        bool bodyPose(const std::string& bodyName, msim_body_pose& outPose) const
        {
            return msim_get_body_pose(mHandle, bodyName.c_str(), &outPose) == MSIM_OK;
        }

        bool setBodyForce(const std::string& bodyName, double fx, double fy, double fz)
        {
            return msim_set_body_force(mHandle, bodyName.c_str(), fx, fy, fz) == MSIM_OK;
        }

        bool setBodyTorque(const std::string& bodyName, double tx, double ty, double tz)
        {
            return msim_set_body_torque(mHandle, bodyName.c_str(), tx, ty, tz) == MSIM_OK;
        }

        bool clearBodyForces()
        {
            return msim_clear_body_forces(mHandle) == MSIM_OK;
        }

        std::vector<msim_output_status> outputStatuses() const
        {
            std::vector<msim_output_status> result;
            const uint32_t count = msim_get_output_count(mHandle);
            result.reserve(count);
            for(uint32_t i = 0; i < count; ++i)
            {
                msim_output_status st = {};
                if(msim_get_output_status(mHandle, i, &st) == MSIM_OK)
                {
                    result.push_back(st);
                }
            }
            return result;
        }

        private:
        explicit Model(msim_handle* h)
            : mHandle(h)
        {
        }

        msim_handle* mHandle = nullptr;
    };
}
