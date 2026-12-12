#ifndef MSIM_SDK_H
#define MSIM_SDK_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32)
    #if defined(MSIM_SDK_EXPORTS)
        #define MSIM_SDK_API __declspec(dllexport)
    #elif defined(MSIM_SDK_STATIC)
        #define MSIM_SDK_API
    #else
        #define MSIM_SDK_API __declspec(dllimport)
    #endif
#elif defined(__GNUC__) || defined(__clang__)
    #define MSIM_SDK_API __attribute__((visibility("default")))
#else
    #define MSIM_SDK_API
#endif

#define MSIM_SDK_ABI_VERSION 1u

#ifdef __cplusplus
extern "C" {
#endif

typedef struct msim_handle msim_handle;

typedef enum msim_state
{
    MSIM_STATE_STOPPED = 0,
    MSIM_STATE_RUNNING = 1,
    MSIM_STATE_PAUSED = 2,
    MSIM_STATE_FINISHED = 3,
    MSIM_STATE_FAILED = 4
} msim_state;

typedef enum msim_status
{
    MSIM_OK = 0,
    MSIM_ERR_INVALID_ARG = 1,
    MSIM_ERR_LOAD = 2,
    MSIM_ERR_RUNTIME = 3,
    MSIM_ERR_NOT_FOUND = 4,
    MSIM_ERR_BUFFER_TOO_SMALL = 5
} msim_status;

typedef struct msim_options
{
    uint32_t struct_size;
    uint32_t seed;                   /* 0 = use pack default */
    int32_t allow_external_outputs;  /* -1 = pack default, 0 = force off, 1 = force on */
    int32_t loop;                    /* -1 = pack default, 0 = force off, 1 = force on */
    int32_t start_paused;            /* -1 = pack default, 0 = force off, 1 = force on */
    double speed;                    /* <= 0.0 = pack default */
    const char* output_base_dir;     /* nullable: base dir for relative file_output paths */
    const char* sandbox_dir;         /* nullable: hard sandbox fence for file_output paths */
    int32_t infinite;                /* -1 = pack default, 0 = force off, 1 = force on */
    int32_t record;                  /* -1 = pack default, 0 = force off, 1 = force on */
} msim_options;

typedef struct msim_info
{
    uint32_t struct_size;
    char name[128];
    char title[128];
    double step_size;
    double end_time;
    uint64_t total_steps;
    int32_t visualization;
    int32_t controls;
    int32_t loop;
    int32_t allow_external_outputs;
    double default_speed;
    uint32_t signal_count;
    uint32_t output_count;
    int32_t infinite;
    int32_t record;
    int32_t recording_full;
} msim_info;

typedef struct msim_body_pose
{
    double position[3];         /* world position [x, y, z] */
    double rotation[4];         /* world unit quaternion scalar-first [w, x, y, z] */
    double linear_velocity[3];  /* world linear velocity [vx, vy, vz] */
    double angular_velocity[3]; /* world angular velocity [wx, wy, wz] */
} msim_body_pose;

typedef struct msim_output_status
{
    char name[128];
    char kind[32];
    char target[256];
    char format[64];
    char last_error[256];
    int32_t enabled;
    int32_t connected;
    uint32_t channels;
    uint64_t sent;
    uint64_t bytes;
    uint64_t dropped;
} msim_output_status;

/* Version & option helpers */
MSIM_SDK_API const char* msim_sdk_version(void);
MSIM_SDK_API uint32_t msim_sdk_abi_version(void);
MSIM_SDK_API void msim_options_init(msim_options* opts);

/* Creation & destruction (pass NULL opts for pack defaults) */
MSIM_SDK_API msim_handle* msim_create_from_file(const char* pack_path, const msim_options* opts, char* err, size_t err_cap);
MSIM_SDK_API msim_handle* msim_create_from_memory(const uint8_t* pack_bytes, size_t pack_size, const msim_options* opts, char* err, size_t err_cap);
MSIM_SDK_API void msim_destroy(msim_handle* h);

/* Metadata */
MSIM_SDK_API msim_status msim_get_info(const msim_handle* h, msim_info* out_info);

/* Simulation lifecycle */
MSIM_SDK_API msim_status msim_start(msim_handle* h);
MSIM_SDK_API msim_status msim_restart(msim_handle* h);
MSIM_SDK_API msim_status msim_stop(msim_handle* h);
MSIM_SDK_API msim_status msim_step(msim_handle* h, uint64_t steps);
MSIM_SDK_API msim_status msim_advance(msim_handle* h, double seconds, uint64_t* out_steps);
MSIM_SDK_API msim_status msim_run_to_end(msim_handle* h, uint64_t max_steps, double max_seconds);
MSIM_SDK_API msim_status msim_run_realtime(msim_handle* h, double max_wall_seconds);

/* Playback control */
MSIM_SDK_API msim_status msim_play(msim_handle* h);
MSIM_SDK_API msim_status msim_pause(msim_handle* h);
MSIM_SDK_API msim_status msim_set_speed(msim_handle* h, double speed);
MSIM_SDK_API double msim_get_speed(const msim_handle* h);
MSIM_SDK_API msim_status msim_set_loop(msim_handle* h, int32_t loop);
MSIM_SDK_API int32_t msim_is_loop(const msim_handle* h);
MSIM_SDK_API msim_status msim_set_infinite(msim_handle* h, int32_t infinite);
MSIM_SDK_API int32_t msim_is_infinite(const msim_handle* h);
MSIM_SDK_API msim_status msim_set_recording(msim_handle* h, int32_t record);
MSIM_SDK_API int32_t msim_is_recording(const msim_handle* h);
MSIM_SDK_API int32_t msim_is_recording_full(const msim_handle* h);

/* State inspection */
MSIM_SDK_API msim_state msim_get_state(const msim_handle* h);
MSIM_SDK_API double msim_get_time(const msim_handle* h);
MSIM_SDK_API double msim_get_end_time(const msim_handle* h);
MSIM_SDK_API uint64_t msim_get_step_count(const msim_handle* h);
MSIM_SDK_API uint64_t msim_get_total_steps(const msim_handle* h);
MSIM_SDK_API const char* msim_get_error(const msim_handle* h);

/* Signals (O(1) latest-sample access) */
MSIM_SDK_API uint32_t msim_get_signal_count(const msim_handle* h);
MSIM_SDK_API const char* msim_get_signal_name(const msim_handle* h, uint32_t index);
MSIM_SDK_API msim_status msim_find_signal(const msim_handle* h, const char* name, uint32_t* out_index);
MSIM_SDK_API msim_status msim_get_signal_value(const msim_handle* h, uint32_t index, double* out_value);
MSIM_SDK_API msim_status msim_get_signal_by_name(const msim_handle* h, const char* name, double* out_value);

/* Parameters */
MSIM_SDK_API msim_status msim_get_parameter(const msim_handle* h, const char* name, double* out_value);
MSIM_SDK_API msim_status msim_set_parameter(msim_handle* h, const char* name, double value, char* err, size_t err_cap);

/* Bodies & 5th additive external force layer */
MSIM_SDK_API msim_status msim_get_body_pose(const msim_handle* h, const char* body_name, msim_body_pose* out_pose);
MSIM_SDK_API msim_status msim_set_body_force(msim_handle* h, const char* body_name, double fx, double fy, double fz);
MSIM_SDK_API msim_status msim_set_body_torque(msim_handle* h, const char* body_name, double tx, double ty, double tz);
MSIM_SDK_API msim_status msim_clear_body_forces(msim_handle* h);

/* External signal outputs telemetry */
MSIM_SDK_API uint32_t msim_get_output_count(const msim_handle* h);
MSIM_SDK_API msim_status msim_get_output_status(const msim_handle* h, uint32_t index, msim_output_status* out_status);

/* Optional interactive 3D viewer runner (controls/hud/allow_external_outputs: -1 = pack default, 0 = off, 1 = on) */
MSIM_SDK_API msim_status msim_run_viewer_from_file(const char* pack_path, int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap);
MSIM_SDK_API msim_status msim_run_viewer_from_memory(const uint8_t* pack_bytes, size_t pack_size, int32_t controls, int32_t hud, int32_t allow_external_outputs, char* err, size_t err_cap);

#ifdef __cplusplus
}
#endif

#endif /* MSIM_SDK_H */
