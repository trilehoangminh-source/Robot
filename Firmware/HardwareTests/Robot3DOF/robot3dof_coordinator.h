#ifndef ROBOT3DOF_COORDINATOR_H
#define ROBOT3DOF_COORDINATOR_H

#include <stdbool.h>
#include <stdint.h>
#include "robot3dof_config.h"
#include "robot3dof_joint.h"
#include "robot3dof_sync.h"

/* Compact coherent 3-joint 1 kHz trace sample (68 bytes).
 * Single shared buffer (500 x 68 B = 34,000 B) avoids tripling J1's 56 KB trace buffer. */
typedef struct {
    uint32_t time_ms;
    uint8_t mode;
    uint8_t state[R3D_JOINT_COUNT];
    int32_t count[R3D_JOINT_COUNT];
    int16_t delta[R3D_JOINT_COUNT];
    uint16_t flags[R3D_JOINT_COUNT];
    float theta[R3D_JOINT_COUNT];
    float omega[R3D_JOINT_COUNT];
    float applied[R3D_JOINT_COUNT];
} robot3dof_trace_sample_t;

typedef struct {
    uint8_t window;
    bool capture_started;
    bool frozen;
    uint32_t count;
    uint32_t truncated;
    uint32_t capture_ms;
    robot3dof_trace_sample_t samples[R3D_TRACE_CAPACITY];
} robot3dof_trace_t;

typedef struct {
    robot3dof_io_t io;
    robot3dof_joint_t joints[R3D_JOINT_COUNT];
    robot3dof_sync_plan_t sync_plan;
    robot3dof_waypoint_traj_t waypoint_traj;
    bool use_waypoint_traj;

    uint8_t mode;
    uint8_t active_mask;
    uint8_t fault_joint;        /* 0..2 for joint fault, 0xFF for global, 0xFE for none */
    uint8_t fault_reason;
    uint8_t fault_state;
    uint32_t fault_ms;
    uint8_t last_reject_cmd;
    uint8_t last_reject_detail;
    uint32_t last_reject_hb_age_ms;

    bool used;
    bool ping_verified;
    bool heartbeat_valid;
    bool tracking_started;
    bool step_seen;
    uint32_t now_ms;
    uint32_t started_ms;
    uint32_t last_step_ms;
    uint32_t heartbeat_ms;
    uint32_t encoder_only_duration_ms;
    uint32_t sync_start_ms;
    uint8_t dominant_phase;
    uint8_t polarity_joint;
    float polarity_pwm;
    uint32_t polarity_duration_ms;
    uint32_t polarity_max_counts;

    /* Real-time diagnostics */
    uint32_t total_cycles;
    uint32_t total_max_cycles;
    uint32_t shared_cycles;
    uint32_t shared_max_cycles;
    uint32_t wake_latency_cycles;
    uint32_t max_wake_latency_cycles;
    uint32_t jitter_cycles;
    uint32_t max_jitter_cycles;
    uint32_t deadline_misses;
    uint32_t notification_overruns;
    uint32_t missed_ticks;
    uint32_t stack_high_water_words;
    uint32_t min_free_heap_bytes;

    /* Single shared bounded trace buffer (NEVER memset inside 1 ms ARM tick!) */
    robot3dof_trace_t trace;
} robot3dof_coordinator_t;

void robot3dof_coordinator_init(robot3dof_coordinator_t *c,
                                const robot3dof_io_t *io,
                                const robot3dof_joint_params_t *override_params /* optional array[3] or NULL */);

/* Coordinated stop across ALL 3 joints immediately. */
void robot3dof_coordinator_stop_all(robot3dof_coordinator_t *c, uint32_t now_ms,
                                    uint8_t trigger_joint, uint8_t reason);

/* Mode 1 (B1.1 priority): Passive encoder-only across all 3 joints; PWM strictly disabled. */
bool robot3dof_coordinator_start_encoder_only(robot3dof_coordinator_t *c, uint32_t now_ms,
                                              uint32_t duration_ms, uint8_t trace_window);

/* Controlled single-joint open-loop polarity micro-pulse (<=15% PWM, <=250 ms, <=200 counts).
 * Respects gravity lock (requires holding_policy_verified on gravity-loaded joints). */
bool robot3dof_coordinator_start_polarity_pulse(robot3dof_coordinator_t *c, uint32_t now_ms,
                                                uint8_t joint_id, float pwm_duty,
                                                uint32_t duration_ms, uint32_t max_counts);

/* Mode 2/3: Single-joint or multi-joint synchronized S-curve + optional Model-based FF. */
bool robot3dof_coordinator_arm_sync(robot3dof_coordinator_t *c, uint32_t now_ms,
                                    uint8_t joint_mask,
                                    const float target[R3D_JOINT_COUNT],
                                    uint32_t timeout_ms,
                                    uint8_t trace_window,
                                    bool multi_joint_mode);

/* Multi-waypoint continuous pass-through ARM (no stop at interior waypoints). */
bool robot3dof_coordinator_arm_waypoints(robot3dof_coordinator_t *c, uint32_t now_ms,
                                         uint8_t joint_mask,
                                         uint8_t waypoint_count,
                                         const float waypoints[][R3D_JOINT_COUNT],
                                         uint32_t timeout_ms,
                                         uint8_t trace_window);

void robot3dof_coordinator_step(robot3dof_coordinator_t *c, uint32_t now_ms,
                                bool link_ok, bool tick_ok, uint32_t (*cycles)(void));

bool robot3dof_coordinator_is_terminal(const robot3dof_coordinator_t *c);
bool robot3dof_coordinator_trace_safe(const robot3dof_coordinator_t *c);
uint8_t robot3dof_coordinator_lock_mask(const robot3dof_coordinator_t *c);

#endif
