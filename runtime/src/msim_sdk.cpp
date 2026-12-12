#include "msim_sdk.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "mse/app/application.h"
#include "mse/core/pack.h"
#include "mse/core/version.h"
#include "mse/runtime/player.h"
#include "mse/runtime/playerlayer.h"
#include "mse/scene/blockrules.h"

struct msim_handle
{
    std::unique_ptr<mse::runtime::RuntimePlayer> Player;
    std::vector<std::string> SignalNames;
    std::string LastError;
};

namespace
{
    void writeErr(char* err, size_t errCap, std::string_view message)
    {
        if(err == nullptr || errCap == 0)
        {
            return;
        }
        const size_t n = std::min(message.size(), errCap - 1u);
        if(n > 0)
        {
            std::memcpy(err, message.data(), n);
        }
        err[n] = '\0';
    }

    template <size_t N>
    void copyFixed(char (&dst)[N], std::string_view src)
    {
        const size_t n = std::min(src.size(), N - 1u);
        if(n > 0)
        {
            std::memcpy(dst, src.data(), n);
        }
        dst[n] = '\0';
    }

    msim_state toCState(mse::SimState state)
    {
        switch(state)
        {
        case mse::SimState::IDLE:
            return MSIM_STATE_STOPPED;
        case mse::SimState::RUNNING:
            return MSIM_STATE_RUNNING;
        case mse::SimState::PAUSED:
            return MSIM_STATE_PAUSED;
        case mse::SimState::FINISHED:
            return MSIM_STATE_FINISHED;
        case mse::SimState::FAILED:
            return MSIM_STATE_FAILED;
        }
        return MSIM_STATE_STOPPED;
    }

    void refreshSignalNames(msim_handle& handle)
    {
        handle.SignalNames.clear();
        if(handle.Player == nullptr)
        {
            return;
        }
        const uint32_t count = handle.Player->GetSignalCount();
        handle.SignalNames.reserve(count);
        for(uint32_t i = 0; i < count; ++i)
        {
            handle.SignalNames.emplace_back(handle.Player->GetSignalName(i));
        }
    }

    msim_handle* createFromPack(std::shared_ptr<const mse::PackReader> reader, const msim_options* opts, char* err, size_t errCap)
    {
        if(opts != nullptr && opts->struct_size != sizeof(msim_options))
        {
            writeErr(err, errCap, "msim_options.struct_size does not match sizeof(msim_options); call msim_options_init()");
            return nullptr;
        }
        mse::runtime::PackInfo info;
        mse::PackError kind = mse::PackError::NONE;
        std::string loadErr;
        if(!mse::runtime::readPackInfo(*reader, info, kind, loadErr))
        {
            writeErr(err, errCap, loadErr);
            return nullptr;
        }
        mse::runtime::PlayerOptions playerOpts;
        playerOpts.Paused = info.StartPaused;
        playerOpts.Speed = info.Speed;
        playerOpts.Loop = info.Loop;
        playerOpts.Infinite = info.Infinite;
        playerOpts.Record = info.Record;
        playerOpts.AllowExternalOutputs = info.AllowExternalOutputs;
        if(opts != nullptr)
        {
            if(opts->seed != 0u)
            {
                playerOpts.HasSeed = true;
                playerOpts.Seed = static_cast<uint64_t>(opts->seed);
            }
            if(opts->allow_external_outputs >= 0)
            {
                playerOpts.AllowExternalOutputs = opts->allow_external_outputs != 0;
            }
            if(opts->loop >= 0)
            {
                playerOpts.Loop = opts->loop != 0;
            }
            if(opts->start_paused >= 0)
            {
                playerOpts.Paused = opts->start_paused != 0;
            }
            if(opts->speed > 0.0)
            {
                playerOpts.Speed = opts->speed;
            }
            if(opts->output_base_dir != nullptr && opts->output_base_dir[0] != '\0')
            {
                playerOpts.OutputBaseDirectory = std::filesystem::path(opts->output_base_dir);
            }
            if(opts->sandbox_dir != nullptr && opts->sandbox_dir[0] != '\0')
            {
                playerOpts.SandboxDirectory = std::filesystem::path(opts->sandbox_dir);
            }
            if(opts->infinite >= 0)
            {
                playerOpts.Infinite = opts->infinite != 0;
            }
            if(opts->record >= 0)
            {
                playerOpts.Record = opts->record != 0;
            }
        }
        std::unique_ptr<mse::runtime::RuntimePlayer> player = mse::runtime::RuntimePlayer::Create(reader, playerOpts, kind, loadErr);
        if(player == nullptr)
        {
            writeErr(err, errCap, loadErr);
            return nullptr;
        }
        auto handle = std::make_unique<msim_handle>();
        handle->Player = std::move(player);
        return handle.release();
    }

    msim_status runViewerPack(std::shared_ptr<const mse::PackReader> reader, int32_t controls, int32_t hud, int32_t allowExternalOutputs, char* err, size_t errCap)
    {
        mse::runtime::PackInfo info;
        mse::PackError kind = mse::PackError::NONE;
        std::string loadErr;
        if(!mse::runtime::readPackInfo(*reader, info, kind, loadErr))
        {
            writeErr(err, errCap, loadErr);
            return MSIM_ERR_LOAD;
        }
        mse::runtime::PlayerOptions playerOpts;
        playerOpts.Paused = info.StartPaused;
        playerOpts.Speed = info.Speed;
        playerOpts.Loop = info.Loop;
        playerOpts.Infinite = info.Infinite;
        playerOpts.Record = info.Record;
        playerOpts.AllowExternalOutputs = allowExternalOutputs >= 0 ? (allowExternalOutputs != 0) : info.AllowExternalOutputs;

        const std::unique_ptr<mse::runtime::RuntimePlayer> player = mse::runtime::RuntimePlayer::Create(reader, playerOpts, kind, loadErr);
        if(player == nullptr)
        {
            writeErr(err, errCap, loadErr);
            return MSIM_ERR_LOAD;
        }

        const mse::RenderQuality quality = mse::getQualityPreset(info.Quality);
        mse::ApplicationDesc appDesc;
        appDesc.Name = info.Title.empty() ? std::string("msim-sdk") : info.Title;
        appDesc.Headless = false;
        appDesc.Width = info.Width;
        appDesc.Height = info.Height;
        appDesc.Fullscreen = info.Fullscreen;
        appDesc.VSync = quality.VSync && info.VSync;

        const std::unique_ptr<mse::Application> app = mse::Application::Create(appDesc);
        if(app == nullptr)
        {
            writeErr(err, errCap, "cannot create interactive viewer window or graphics device");
            return MSIM_ERR_RUNTIME;
        }
        app->SetFrameCap(quality.FrameCap);
        player->Start(&app->GetInput());

        mse::runtime::PlayerLayerOptions layerOpts;
        layerOpts.Hud = hud >= 0 ? (hud != 0) : info.Hud;
        layerOpts.Controls = controls >= 0 ? (controls != 0) : info.Controls;
        layerOpts.AllowCameraControl = info.AllowCameraControl;
        layerOpts.Mechanism = info.Mechanism;
        layerOpts.Quality = quality;
        app->PushLayer(std::make_unique<mse::runtime::PlayerLayer>(*app, *player, layerOpts));

        const bool ok = app->Run();
        player->Stop();
        if(!ok)
        {
            writeErr(err, errCap, "viewer rendering failed");
            return MSIM_ERR_RUNTIME;
        }
        if(player->GetState() == mse::SimState::FAILED)
        {
            writeErr(err, errCap, player->GetFailure());
            return MSIM_ERR_RUNTIME;
        }
        return MSIM_OK;
    }
}

extern "C"
{
    MSIM_SDK_API const char* msim_sdk_version(void)
    {
        return "0.1.0";
    }

    MSIM_SDK_API uint32_t msim_sdk_abi_version(void)
    {
        return MSIM_SDK_ABI_VERSION;
    }

    MSIM_SDK_API void msim_options_init(msim_options* opts)
    {
        if(opts == nullptr)
        {
            return;
        }
        std::memset(opts, 0, sizeof(*opts));
        opts->struct_size = static_cast<uint32_t>(sizeof(msim_options));
        opts->seed = 0u;
        opts->allow_external_outputs = -1;
        opts->loop = -1;
        opts->start_paused = -1;
        opts->speed = 0.0;
        opts->output_base_dir = nullptr;
        opts->sandbox_dir = nullptr;
        opts->infinite = -1;
        opts->record = -1;
    }

    MSIM_SDK_API msim_handle* msim_create_from_file(const char* pack_path, const msim_options* opts, char* err, size_t err_cap)
    {
        try
        {
            writeErr(err, err_cap, "");
            if(pack_path == nullptr || pack_path[0] == '\0')
            {
                writeErr(err, err_cap, "pack_path must not be null or empty");
                return nullptr;
            }
            mse::PackError kind = mse::PackError::NONE;
            std::string openErr;
            const std::shared_ptr<mse::PackReader> reader = mse::PackReader::Open(std::filesystem::path(pack_path), 0, 0, kind, openErr);
            if(reader == nullptr)
            {
                writeErr(err, err_cap, openErr);
                return nullptr;
            }
            return createFromPack(reader, opts, err, err_cap);
        }
        catch(const std::exception& e)
        {
            writeErr(err, err_cap, e.what());
            return nullptr;
        }
        catch(...)
        {
            writeErr(err, err_cap, "unknown internal error");
            return nullptr;
        }
    }

    MSIM_SDK_API msim_handle* msim_create_from_memory(const uint8_t* pack_bytes, size_t pack_size, const msim_options* opts, char* err, size_t err_cap)
    {
        try
        {
            writeErr(err, err_cap, "");
            if(pack_bytes == nullptr || pack_size == 0)
            {
                writeErr(err, err_cap, "pack_bytes must not be null and pack_size must be > 0");
                return nullptr;
            }
            mse::PackError kind = mse::PackError::NONE;
            std::string openErr;
            std::vector<uint8_t> ownedBytes(pack_bytes, pack_bytes + pack_size);
            const std::shared_ptr<mse::PackReader> reader = mse::PackReader::OpenMemory(std::move(ownedBytes), "memory.msimpak", kind, openErr);
            if(reader == nullptr)
            {
                writeErr(err, err_cap, openErr);
                return nullptr;
            }
            return createFromPack(reader, opts, err, err_cap);
        }
        catch(const std::exception& e)
        {
            writeErr(err, err_cap, e.what());
            return nullptr;
        }
        catch(...)
        {
            writeErr(err, err_cap, "unknown internal error");
            return nullptr;
        }
    }

    MSIM_SDK_API void msim_destroy(msim_handle* h)
    {
        try
        {
            if(h != nullptr)
            {
                if(h->Player != nullptr)
                {
                    h->Player->Stop();
                }
                delete h;
            }
        }
        catch(...)
        {
        }
    }

    MSIM_SDK_API msim_status msim_get_info(const msim_handle* h, msim_info* out_info)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || out_info == nullptr || out_info->struct_size != sizeof(msim_info))
            {
                return MSIM_ERR_INVALID_ARG;
            }
            const mse::runtime::PackInfo& pi = h->Player->GetInfo();
            const mse::SimSettings& settings = h->Player->GetPackScene().GetSettings();
            std::memset(out_info, 0, sizeof(*out_info));
            out_info->struct_size = static_cast<uint32_t>(sizeof(msim_info));
            copyFixed(out_info->name, pi.Name);
            copyFixed(out_info->title, pi.Title);
            out_info->step_size = settings.StepSize;
            out_info->end_time = settings.EndTime;
            out_info->total_steps = h->Player->IsInfinite() ? 0u : (h->Player->GetTotalSteps() > 0 ? h->Player->GetTotalSteps() : (settings.StepSize > 0.0 ? static_cast<uint64_t>(std::floor(settings.EndTime / settings.StepSize)) : 0u));
            out_info->visualization = pi.Visualization ? 1 : 0;
            out_info->controls = pi.Controls ? 1 : 0;
            out_info->loop = pi.Loop ? 1 : 0;
            out_info->allow_external_outputs = pi.AllowExternalOutputs ? 1 : 0;
            out_info->default_speed = pi.Speed;
            out_info->signal_count = h->Player->GetSignalCount();
            out_info->output_count = static_cast<uint32_t>(h->Player->GetOutputStatuses().size());
            out_info->infinite = h->Player->IsInfinite() ? 1 : 0;
            out_info->record = h->Player->IsRecording() ? 1 : 0;
            out_info->recording_full = h->Player->IsRecordingFull() ? 1 : 0;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_start(msim_handle* h)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            h->LastError.clear();
            const bool ok = h->Player->Start(nullptr);
            refreshSignalNames(*h);
            if(!ok)
            {
                h->LastError = h->Player->GetFailure();
                return MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_restart(msim_handle* h)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            h->LastError.clear();
            const bool ok = h->Player->Restart();
            refreshSignalNames(*h);
            if(!ok)
            {
                h->LastError = h->Player->GetFailure();
                return MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_stop(msim_handle* h)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            h->Player->Stop();
            h->SignalNames.clear();
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_step(msim_handle* h, uint64_t steps)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            if(h->Player->GetState() == mse::SimState::IDLE)
            {
                const msim_status st = msim_start(h);
                if(st != MSIM_OK)
                {
                    return st;
                }
            }
            const mse::SimStepOutcome outcome = h->Player->Step(steps);
            if(outcome.Failed || h->Player->GetState() == mse::SimState::FAILED)
            {
                h->LastError = h->Player->GetFailure();
                return MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_advance(msim_handle* h, double seconds, uint64_t* out_steps)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || !(seconds >= 0.0) || !std::isfinite(seconds))
            {
                return MSIM_ERR_INVALID_ARG;
            }
            const mse::SimStepOutcome outcome = h->Player->Advance(seconds);
            if(out_steps != nullptr)
            {
                *out_steps = outcome.Steps;
            }
            if(outcome.Failed || h->Player->GetState() == mse::SimState::FAILED)
            {
                h->LastError = h->Player->GetFailure();
                return MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_run_to_end(msim_handle* h, uint64_t max_steps, double max_seconds)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || !(max_seconds >= 0.0) || !std::isfinite(max_seconds))
            {
                return MSIM_ERR_INVALID_ARG;
            }
            if(h->Player->GetState() == mse::SimState::IDLE)
            {
                const msim_status st = msim_start(h);
                if(st != MSIM_OK)
                {
                    return st;
                }
            }
            const uint64_t limit = max_steps == 0u ? mse::MaxRunSteps : max_steps;
            const mse::SimStepOutcome outcome = h->Player->RunToEnd(limit, max_seconds);
            if(outcome.Failed || h->Player->GetState() == mse::SimState::FAILED)
            {
                h->LastError = h->Player->GetFailure();
                return MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_run_realtime(msim_handle* h, double max_wall_seconds)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || !std::isfinite(max_wall_seconds))
            {
                return MSIM_ERR_INVALID_ARG;
            }
            if(h->Player->GetState() == mse::SimState::IDLE)
            {
                const msim_status st = msim_start(h);
                if(st != MSIM_OK)
                {
                    return st;
                }
            }
            if(h->Player->GetState() == mse::SimState::PAUSED)
            {
                h->Player->Play();
            }
            const auto startClock = std::chrono::steady_clock::now();
            auto last = startClock;
            while(true)
            {
                const mse::SimState state = h->Player->GetState();
                if(state == mse::SimState::FAILED)
                {
                    h->LastError = h->Player->GetFailure();
                    return MSIM_ERR_RUNTIME;
                }
                if(!h->Player->IsLoop() && state == mse::SimState::FINISHED)
                {
                    return MSIM_OK;
                }
                const auto now = std::chrono::steady_clock::now();
                const double elapsed = std::chrono::duration<double>(now - startClock).count();
                if(max_wall_seconds > 0.0 && elapsed >= max_wall_seconds)
                {
                    return MSIM_OK;
                }
                const double dt = std::min(0.1, std::chrono::duration<double>(now - last).count());
                last = now;
                if(dt > 0.0)
                {
                    h->Player->Advance(dt);
                }
                const mse::SimState after = h->Player->GetState();
                if(after == mse::SimState::FAILED)
                {
                    h->LastError = h->Player->GetFailure();
                    return MSIM_ERR_RUNTIME;
                }
                if(!h->Player->IsLoop() && after == mse::SimState::FINISHED)
                {
                    return MSIM_OK;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        }
        catch(const std::exception& e)
        {
            if(h != nullptr)
            {
                h->LastError = e.what();
            }
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_play(msim_handle* h)
    {
        if(h == nullptr || h->Player == nullptr)
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->Play();
        return MSIM_OK;
    }

    MSIM_SDK_API msim_status msim_pause(msim_handle* h)
    {
        if(h == nullptr || h->Player == nullptr)
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->Pause();
        return MSIM_OK;
    }

    MSIM_SDK_API msim_status msim_set_speed(msim_handle* h, double speed)
    {
        if(h == nullptr || h->Player == nullptr || !(speed > 0.0) || !std::isfinite(speed))
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->SetSpeed(speed);
        return MSIM_OK;
    }

    MSIM_SDK_API double msim_get_speed(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetSpeed() : 0.0;
    }

    MSIM_SDK_API msim_status msim_set_loop(msim_handle* h, int32_t loop)
    {
        if(h == nullptr || h->Player == nullptr)
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->SetLoop(loop != 0);
        return MSIM_OK;
    }

    MSIM_SDK_API int32_t msim_is_loop(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr && h->Player->IsLoop()) ? 1 : 0;
    }

    MSIM_SDK_API msim_status msim_set_infinite(msim_handle* h, int32_t infinite)
    {
        if(h == nullptr || h->Player == nullptr)
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->SetInfinite(infinite != 0);
        return MSIM_OK;
    }

    MSIM_SDK_API int32_t msim_is_infinite(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr && h->Player->IsInfinite()) ? 1 : 0;
    }

    MSIM_SDK_API msim_status msim_set_recording(msim_handle* h, int32_t record)
    {
        if(h == nullptr || h->Player == nullptr)
        {
            return MSIM_ERR_INVALID_ARG;
        }
        h->Player->SetRecording(record != 0);
        return MSIM_OK;
    }

    MSIM_SDK_API int32_t msim_is_recording(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr && h->Player->IsRecording()) ? 1 : 0;
    }

    MSIM_SDK_API int32_t msim_is_recording_full(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr && h->Player->IsRecordingFull()) ? 1 : 0;
    }

    MSIM_SDK_API msim_state msim_get_state(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? toCState(h->Player->GetState()) : MSIM_STATE_STOPPED;
    }

    MSIM_SDK_API double msim_get_time(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetTime() : 0.0;
    }

    MSIM_SDK_API double msim_get_end_time(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetEndTime() : 0.0;
    }

    MSIM_SDK_API uint64_t msim_get_step_count(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetStepCount() : 0u;
    }

    MSIM_SDK_API uint64_t msim_get_total_steps(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetTotalSteps() : 0u;
    }

    MSIM_SDK_API const char* msim_get_error(const msim_handle* h)
    {
        if(h == nullptr)
        {
            return "";
        }
        if(!h->LastError.empty())
        {
            return h->LastError.c_str();
        }
        return (h->Player != nullptr) ? h->Player->GetFailure().c_str() : "";
    }

    MSIM_SDK_API uint32_t msim_get_signal_count(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? h->Player->GetSignalCount() : 0u;
    }

    MSIM_SDK_API const char* msim_get_signal_name(const msim_handle* h, uint32_t index)
    {
        if(h == nullptr || index >= h->SignalNames.size())
        {
            return nullptr;
        }
        return h->SignalNames[index].c_str();
    }

    MSIM_SDK_API msim_status msim_find_signal(const msim_handle* h, const char* name, uint32_t* out_index)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || name == nullptr || out_index == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            uint32_t idx = 0;
            if(!h->Player->FindSignal(name, idx))
            {
                return MSIM_ERR_NOT_FOUND;
            }
            *out_index = idx;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_get_signal_value(const msim_handle* h, uint32_t index, double* out_value)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || out_value == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            double val = 0.0;
            if(!h->Player->GetSignalValue(index, val))
            {
                return MSIM_ERR_NOT_FOUND;
            }
            *out_value = val;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_get_signal_by_name(const msim_handle* h, const char* name, double* out_value)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || name == nullptr || out_value == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            double val = 0.0;
            if(!h->Player->GetSignalValue(name, val))
            {
                return MSIM_ERR_NOT_FOUND;
            }
            *out_value = val;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_get_parameter(const msim_handle* h, const char* name, double* out_value)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || name == nullptr || out_value == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            double val = 0.0;
            if(!h->Player->GetParameter(name, val))
            {
                return MSIM_ERR_NOT_FOUND;
            }
            *out_value = val;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_set_parameter(msim_handle* h, const char* name, double value, char* err, size_t err_cap)
    {
        try
        {
            writeErr(err, err_cap, "");
            if(h == nullptr || h->Player == nullptr || name == nullptr)
            {
                writeErr(err, err_cap, "invalid argument");
                return MSIM_ERR_INVALID_ARG;
            }
            std::string paramErr;
            if(!h->Player->SetParameter(name, value, paramErr))
            {
                h->LastError = paramErr;
                writeErr(err, err_cap, paramErr);
                return paramErr.find("no parameter") != std::string::npos ? MSIM_ERR_NOT_FOUND : MSIM_ERR_RUNTIME;
            }
            return MSIM_OK;
        }
        catch(const std::exception& e)
        {
            writeErr(err, err_cap, e.what());
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_get_body_pose(const msim_handle* h, const char* body_name, msim_body_pose* out_pose)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || body_name == nullptr || out_pose == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            mse::Vec3 pos(0.0);
            mse::Quat rot(1.0, 0.0, 0.0, 0.0);
            mse::Vec3 linVel(0.0);
            mse::Vec3 angVel(0.0);
            if(!h->Player->GetBodyPose(body_name, pos, rot, linVel, angVel))
            {
                return MSIM_ERR_NOT_FOUND;
            }
            out_pose->position[0] = pos.x;
            out_pose->position[1] = pos.y;
            out_pose->position[2] = pos.z;
            out_pose->rotation[0] = rot.w;
            out_pose->rotation[1] = rot.x;
            out_pose->rotation[2] = rot.y;
            out_pose->rotation[3] = rot.z;
            out_pose->linear_velocity[0] = linVel.x;
            out_pose->linear_velocity[1] = linVel.y;
            out_pose->linear_velocity[2] = linVel.z;
            out_pose->angular_velocity[0] = angVel.x;
            out_pose->angular_velocity[1] = angVel.y;
            out_pose->angular_velocity[2] = angVel.z;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_set_body_force(msim_handle* h, const char* body_name, double fx, double fy, double fz)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || body_name == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            return h->Player->SetBodyForce(body_name, mse::Vec3(fx, fy, fz)) ? MSIM_OK : MSIM_ERR_NOT_FOUND;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_set_body_torque(msim_handle* h, const char* body_name, double tx, double ty, double tz)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || body_name == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            return h->Player->SetBodyTorque(body_name, mse::Vec3(tx, ty, tz)) ? MSIM_OK : MSIM_ERR_NOT_FOUND;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_clear_body_forces(msim_handle* h)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            h->Player->ClearBodyExternalForces();
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API uint32_t msim_get_output_count(const msim_handle* h)
    {
        return (h != nullptr && h->Player != nullptr) ? static_cast<uint32_t>(h->Player->GetOutputStatuses().size()) : 0u;
    }

    MSIM_SDK_API msim_status msim_get_output_status(const msim_handle* h, uint32_t index, msim_output_status* out_status)
    {
        try
        {
            if(h == nullptr || h->Player == nullptr || out_status == nullptr)
            {
                return MSIM_ERR_INVALID_ARG;
            }
            const std::vector<mse::OutputStatus>& list = h->Player->GetOutputStatuses();
            if(index >= list.size())
            {
                return MSIM_ERR_NOT_FOUND;
            }
            const mse::OutputStatus& src = list[index];
            std::memset(out_status, 0, sizeof(*out_status));
            copyFixed(out_status->name, src.Name);
            copyFixed(out_status->kind, mse::getBlockKindName(src.Kind));
            copyFixed(out_status->target, src.Target);
            copyFixed(out_status->format, src.FormatLabel.empty() ? mse::getBlockOutputFormatName(src.Format) : std::string_view(src.FormatLabel));
            copyFixed(out_status->last_error, src.LastError);
            out_status->enabled = src.Enabled ? 1 : 0;
            out_status->connected = src.Connected ? 1 : 0;
            out_status->channels = src.Channels;
            out_status->sent = src.Sent;
            out_status->bytes = src.Bytes;
            out_status->dropped = src.Dropped;
            return MSIM_OK;
        }
        catch(...)
        {
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_run_viewer_from_file(const char* pack_path, int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap)
    {
        try
        {
            writeErr(err, err_cap, "");
            if(pack_path == nullptr || pack_path[0] == '\0')
            {
                writeErr(err, err_cap, "pack_path must not be null or empty");
                return MSIM_ERR_INVALID_ARG;
            }
            mse::PackError kind = mse::PackError::NONE;
            std::string openErr;
            const std::shared_ptr<mse::PackReader> reader = mse::PackReader::Open(std::filesystem::path(pack_path), 0, 0, kind, openErr);
            if(reader == nullptr)
            {
                writeErr(err, err_cap, openErr);
                return MSIM_ERR_LOAD;
            }
            return runViewerPack(reader, controls, hud, allow_external_outputs, err, err_cap);
        }
        catch(const std::exception& e)
        {
            writeErr(err, err_cap, e.what());
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            writeErr(err, err_cap, "unknown internal error");
            return MSIM_ERR_RUNTIME;
        }
    }

    MSIM_SDK_API msim_status msim_run_viewer_from_memory(const uint8_t* pack_bytes, size_t pack_size, int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap)
    {
        try
        {
            writeErr(err, err_cap, "");
            if(pack_bytes == nullptr || pack_size == 0)
            {
                writeErr(err, err_cap, "pack_bytes must not be null and pack_size must be > 0");
                return MSIM_ERR_INVALID_ARG;
            }
            mse::PackError kind = mse::PackError::NONE;
            std::string openErr;
            std::vector<uint8_t> ownedBytes(pack_bytes, pack_bytes + pack_size);
            const std::shared_ptr<mse::PackReader> reader = mse::PackReader::OpenMemory(std::move(ownedBytes), "memory.msimpak", kind, openErr);
            if(reader == nullptr)
            {
                writeErr(err, err_cap, openErr);
                return MSIM_ERR_LOAD;
            }
            return runViewerPack(reader, controls, hud, allow_external_outputs, err, err_cap);
        }
        catch(const std::exception& e)
        {
            writeErr(err, err_cap, e.what());
            return MSIM_ERR_RUNTIME;
        }
        catch(...)
        {
            writeErr(err, err_cap, "unknown internal error");
            return MSIM_ERR_RUNTIME;
        }
    }
}
