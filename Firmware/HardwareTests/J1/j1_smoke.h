#ifndef J1_SMOKE_H
#define J1_SMOKE_H
#include <stdbool.h>
#include <stdint.h>
#include "../../BSP/bsp_status.h"
/* Only the dedicated Keil bench project defines J1_BENCH_ENABLED=1. */
#ifndef J1_BENCH_ENABLED
#define J1_BENCH_ENABLED 0
#endif
enum { J1_IDLE, J1_FORWARD, J1_STOP_1, J1_REVERSE, J1_STOP_2,
       J1_COMPLETE, J1_ABORTED, J1_FAULT, J1_MEASURING, J1_CAL_BASELINE, J1_CAL_READY, J1_CAL_DRIVE, J1_CAL_SETTLE, J1_CAL_STABLE, J1_CAL_DONE, J1_VEL_BASELINE, J1_VEL_RAMP, J1_VEL_HOLD, J1_VEL_DECEL, J1_VEL_SETTLE, J1_VEL_DONE, J1_POSITION_BASELINE, J1_POSITION_MOVING, J1_POSITION_SETTLE, J1_POSITION_DONE, J1_POSITION_BRAKING, J1_TRAJECTORY_BASELINE, J1_TRAJECTORY_TRACKING, J1_TRAJECTORY_TERMINAL, J1_TRAJECTORY_SETTLE, J1_TRAJECTORY_DONE };
enum { J1_OK, J1_USER_STOP, J1_LINK, J1_HEARTBEAT, J1_TIMEOUT,
       J1_ENCODER, J1_NO_COUNTS, J1_TRAVEL, J1_DRIVER, J1_TIMING, J1_INTERLOCK, J1_POSITION, J1_NOT_STOPPED, J1_COUNTER, J1_ESTIMATOR, J1_PI, J1_POSITION_FINAL };
#define J1_DEFAULT_CYCLES 10U
#define J1_MAX_CYCLES 10U
#define J1_DRIVE_MS 1000U
#define J1_STOP_MS 500U
#define J1_STILL_MS 150U
#define J1_CAL_RUN_MAX_MS 60000U
#define J1_CAL_SESSION_MS 180000U
/* Independent hard ceiling, never extended by heartbeat or phase changes. */
#define J1_TEST_TIMEOUT_MS 30500U
#define J1_MAX_PATH_COUNTS 256U
#define J1_DEFAULT_POSITION_COUNTS 256U
#define J1_MAX_STEP_COUNTS 32U
/* Representation/validation ceiling derived from step bound and run budget.
 * This is NOT a confirmed mechanical travel envelope. Defaults stay 256. */
#define J1_CONFIG_LIMIT_COUNTS (J1_TEST_TIMEOUT_MS * J1_MAX_STEP_COUNTS)
#define J1_MEASURE_TIMEOUT_MS 60500U
typedef struct {
 void *context;
 bsp_status_t (*read)(void *, uint32_t *);
 bsp_status_t (*enable)(void *);
 bsp_status_t (*write)(void *, float, float *);
 bsp_status_t (*disable)(void *);
} j1_io_t;
typedef struct {
 j1_io_t io;
 uint8_t state, reason, target_cycles; /* cycle = fully completed cycles */
 uint64_t cycle, path;
 bool step_response;
 uint32_t step_duration;
 bool calibration;
 float cal_pwm;
 uint32_t cal_duration, cal_jogs;
 bool continuous;
 uint32_t stop_ms;
 bool used, sampled, heartbeat_valid, ping_verified, tracking;
 uint32_t now, entered, started, last_step, heartbeat, raw, leg_path, last_motion;
 int32_t delta;
 int8_t direction;
 int64_t accumulated;
 uint32_t travel_limit, position_limit, forward_ms, reverse_ms;
 float requested, applied;
 bsp_status_t driver_status;
} j1_smoke_t;
void j1_smoke_initialize(j1_smoke_t *t, const j1_io_t *io);
bool j1_smoke_start(j1_smoke_t *t, uint32_t now);
bool j1_smoke_configure(j1_smoke_t *t, uint8_t cycles, uint32_t travel, uint32_t position, uint32_t forward_ms, uint32_t reverse_ms);
bool j1_smoke_measure(j1_smoke_t *t, uint32_t now);
void j1_smoke_stop(j1_smoke_t *t, uint8_t reason);
bool j1_cal_arm(j1_smoke_t *t, uint32_t now, float pwm, uint32_t travel, uint32_t position);
bool j1_cal_move(j1_smoke_t *t, uint32_t now, uint32_t duration, bool jog);
bool j1_smoke_prepare(j1_smoke_t *t, uint32_t now);
bool j1_smoke_sample(j1_smoke_t *t);
void j1_smoke_step(j1_smoke_t *t, uint32_t now, bool link, bool timing_ok);
#if J1_BENCH_ENABLED && (!defined(TASKS_HOST_TEST) || defined(J1_BENCH_RUNTIME_TEST))
void j1_bench_run(void);
#endif
#endif
