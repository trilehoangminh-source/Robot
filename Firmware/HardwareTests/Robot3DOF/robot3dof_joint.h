#ifndef ROBOT3DOF_JOINT_H
#define ROBOT3DOF_JOINT_H

#include <stdbool.h>
#include <stdint.h>
#include "robot3dof_config.h"
#include "../J1/j1_scurve.h"
#include "../../BSP/bsp_status.h"
#include "../../Algorithm/kalman.h"
#include "../../Algorithm/pid.h"

/* Per-joint hardware abstraction callbacks (reused for STM32 HAL/BSP and native sim). */
typedef struct {
    void *context;
    bsp_status_t (*read_encoder)(void *ctx, uint8_t joint, uint32_t *raw);
    bsp_status_t (*read_limit)(void *ctx, uint8_t joint, bool *pin_high);
    bsp_status_t (*enable_motor)(void *ctx, uint8_t joint);
    bsp_status_t (*write_pwm)(void *ctx, uint8_t joint, float u, float *applied);
    bsp_status_t (*disable_motor)(void *ctx, uint8_t joint);
} robot3dof_io_t;

typedef struct {
    bool fault_seen;
    uint8_t fault_reason;
    uint8_t fault_state;
    uint32_t fault_ms;
    int64_t fault_count;
    float fault_theta;
    float fault_omega;
    float fault_reference;
    float fault_requested;
    float fault_applied;
    float fault_p;
    float fault_i;
    float fault_u_ff;
    bool off_seen;
    uint32_t off_ms;
    int64_t off_count;
} robot3dof_joint_diag_t;

typedef struct {
    robot3dof_joint_params_t params;

    /* State & fault latching */
    uint8_t state;
    uint8_t reason;
    bool active_in_session;
    bool zero_displacement;
    float start_rad;
    float target_rad;
    uint32_t entered_ms;
    uint32_t ready_ms;
    uint32_t last_motion_ms;
    uint32_t timeout_ms;

    /* Encoder & limit state */
    bool sampled;
    bool tracking;
    uint32_t raw;
    int32_t delta;
    int8_t direction;
    int64_t accumulated;
    uint64_t path;
    bool limit_read_ok;
    bool limit_raw_high;

    /* Estimator (Kalman filter) state - NO embedded trace array! */
    kalman_t filter;
    bool est_enabled;
    bool est_valid;
    bool est_seen;
    bool quiet_seen;
    uint32_t est_last_ms;
    uint32_t quiet_ms;
    uint32_t off_ms;
    uint32_t invalid_count;
    uint32_t lifecycle_invalid_count;
    uint32_t invalid_cause;
    uint32_t missed_ticks;
    float theta_raw;
    float omega_raw;
    float innovation;

    /* Cascade P-PI + Model-based FF state */
    robot_pid_t pi;
    bool baseline_ready;
    bool arrival_candidate;
    uint32_t outer_ticks;
    uint32_t outer_updates;
    float position_error;
    float outer_request;
    float outer_limited;
    float trajectory_command;
    float reference;
    float vel_error;
    float p_term;
    float i_term;
    float unsaturated;
    bool ff_active;
    float ff_velocity;
    float ff_acceleration;
    float u_ff;
    float requested;
    float applied;
    uint32_t inhibit_ticks;
    uint32_t flags;
    bsp_status_t driver_status;

    /* Startup & desired reference snapshot */
    j1_scurve_sample_t desired;
    bool first_pwm_seen;
    bool first_count_seen;
    uint32_t first_pwm_ms;
    uint32_t first_count_ms;
    int64_t first_count;
    robot3dof_joint_diag_t diag;

    /* Per-joint DWT timing breakdown */
    uint32_t est_cycles;
    uint32_t est_max_cycles;
    uint32_t outer_cycles;
    uint32_t outer_max_cycles;
    uint32_t pi_cycles;
    uint32_t pi_max_cycles;
    uint32_t total_cycles;
    uint32_t total_max_cycles;
} robot3dof_joint_t;

float robot3dof_joint_count_to_rad(const robot3dof_joint_params_t *p, int64_t count);
bool robot3dof_joint_params_valid(const robot3dof_joint_params_t *p, bool require_actuation);

void robot3dof_joint_init(robot3dof_joint_t *j, uint8_t joint_id, const robot3dof_joint_params_t *override_params);
void robot3dof_joint_stop(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms, uint8_t reason, bool coordinated);

bool robot3dof_joint_prepare_passive(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms);
bool robot3dof_joint_arm_tracking(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms,
                                  float start_rad, float target_rad, uint32_t timeout_ms);
float robot3dof_joint_current_angle_rad(const robot3dof_joint_t *j);

bool robot3dof_joint_sample(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms);
bool robot3dof_joint_step_estimator(robot3dof_joint_t *j, uint32_t now_ms, bool tick_ok);
bool robot3dof_joint_baseline_check(robot3dof_joint_t *j, uint32_t now_ms, uint32_t started_ms);
void robot3dof_joint_commit_origin(robot3dof_joint_t *j, uint32_t now_ms);
bool robot3dof_joint_enable_for_tracking(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms);

/* Portable PI + Model-based FF computation with shifted-window total anti-windup (J1B15). */
bool robot3dof_joint_compute_velocity_control(robot3dof_joint_t *j, float feedback, bool permitted, float *output);
bool robot3dof_joint_at_target(const robot3dof_joint_t *j);

/* Execute one 1 ms control tick for an active tracking/terminal/settle joint.
 * Returns true if healthy, false if this joint faulted (caller triggers coordinated stop). */
bool robot3dof_joint_step_control(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms,
                                  const j1_scurve_sample_t *desired, uint32_t (*cycles)(void));

#endif
