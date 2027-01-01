#include "robot3dof_coordinator.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static bool session_active(const robot3dof_coordinator_t *c)
{
    unsigned i;
    if (!c || c->mode == R3D_MODE_IDLE) return false;
    if (c->mode == R3D_MODE_ENCODER_ONLY)
        return c->joints[0].state == R3D_STATE_ENCODER_ONLY;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if ((c->active_mask & (1U << i)) != 0U) {
            uint8_t s = c->joints[i].state;
            if (s == R3D_STATE_BASELINE || s == R3D_STATE_TRACKING ||
                s == R3D_STATE_TERMINAL || s == R3D_STATE_HOLDING ||
                s == R3D_STATE_SETTLE || s == R3D_STATE_POLARITY_PULSE)
                return true;
        }
    }
    return false;
}

static void reset_trace_o1(robot3dof_trace_t *t, uint8_t window)
{
    /* O(1) trace reset: NEVER memset the 34 KB sample buffer inside the 1 ms Control tick! */
    t->window = window;
    t->capture_started = false;
    t->frozen = false;
    t->count = 0U;
    t->truncated = 0U;
    t->capture_ms = 0U;
}

static void capture_trace_sample(robot3dof_coordinator_t *c, uint32_t now_ms)
{
    robot3dof_trace_t *t = &c->trace;
    bool trigger = false;
    unsigned i;

    if (t->window == 0U || t->frozen) return;

    if (!t->capture_started) {
        if (t->window == 1U) {
            trigger = true;
        } else if (t->window == 2U) {
            if (c->tracking_started) {
                uint32_t dur = c->use_waypoint_traj ? c->waypoint_traj.duration_ms : c->sync_plan.duration_ms;
                uint32_t start_off = dur > 250U ? (dur - 250U) : 0U;
                if ((uint32_t)(now_ms - c->sync_start_ms) >= start_off)
                    trigger = true;
            }
        } else if (t->window == 3U) {
            for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                if ((c->active_mask & (1U << i)) != 0U &&
                    (c->joints[i].state == R3D_STATE_TERMINAL || c->joints[i].state == R3D_STATE_SETTLE)) {
                    trigger = true;
                    break;
                }
            }
        }
        if (trigger) {
            t->capture_started = true;
            t->capture_ms = now_ms;
        }
    }

    if (t->capture_started) {
        if (t->count < R3D_TRACE_CAPACITY) {
            robot3dof_trace_sample_t *s = &t->samples[t->count++];
            s->time_ms = now_ms;
            s->mode = c->mode;
            for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                const robot3dof_joint_t *j = &c->joints[i];
                int64_t acc = j->accumulated;
                if (acc > INT32_MAX) acc = INT32_MAX;
                if (acc < INT32_MIN) acc = INT32_MIN;
                s->state[i] = j->state;
                s->count[i] = (int32_t)acc;
                s->delta[i] = (int16_t)j->delta;
                s->flags[i] = (uint16_t)(j->flags & 0xFFFFU);
                s->theta[i] = j->filter.initialized ? j->filter.q : 0.0f;
                s->omega[i] = j->filter.initialized ? j->filter.w : 0.0f;
                s->applied[i] = j->applied;
            }
        } else {
            t->truncated++;
            t->frozen = true;
        }
    }
}

void robot3dof_coordinator_init(robot3dof_coordinator_t *c,
                                const robot3dof_io_t *io,
                                const robot3dof_joint_params_t *override_params)
{
    unsigned i;
    if (!c || !io) return;
    /* Only zero control/metadata fields; trace array does not need zeroing at runtime. */
    memset(c, 0, offsetof(robot3dof_coordinator_t, trace));
    reset_trace_o1(&c->trace, 0U);
    c->io = *io;
    c->mode = R3D_MODE_IDLE;
    c->fault_joint = 0xFEU;
    c->fault_reason = R3D_REASON_OK;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        robot3dof_joint_init(&c->joints[i], (uint8_t)i,
                             override_params ? &override_params[i] : NULL);
    }
}

void robot3dof_coordinator_stop_all(robot3dof_coordinator_t *c, uint32_t now_ms,
                                    uint8_t trigger_joint, uint8_t reason)
{
    unsigned i;
    if (!c) return;

    if (c->fault_joint == 0xFEU && reason != R3D_REASON_OK) {
        c->fault_joint = trigger_joint;
        c->fault_reason = reason;
        c->fault_ms = now_ms;
        c->fault_state = (trigger_joint < R3D_JOINT_COUNT)
                             ? c->joints[trigger_joint].state
                             : c->mode;
    }

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        bool is_coordinated = (trigger_joint < R3D_JOINT_COUNT && i != trigger_joint &&
                               reason != R3D_REASON_USER_STOP);
        uint8_t j_reason = is_coordinated ? R3D_REASON_COORDINATED_STOP : reason;
        robot3dof_joint_stop(&c->joints[i], &c->io, now_ms, j_reason, is_coordinated);
    }
    c->used = true;
}

static void record_reject(robot3dof_coordinator_t *c, uint8_t cmd, uint8_t detail, uint32_t now_ms)
{
    if (!c) return;
    c->last_reject_cmd = cmd;
    c->last_reject_detail = detail;
    c->last_reject_hb_age_ms = c->heartbeat_valid ? (uint32_t)(now_ms - c->heartbeat_ms) : UINT32_MAX;
}

static bool common_arm_precheck(robot3dof_coordinator_t *c, uint8_t cmd, uint32_t now_ms, uint8_t trace_window)
{
    unsigned i;
    if (!c) return false;
    if (c->mode != R3D_MODE_IDLE) {
        record_reject(c, cmd, R3D_REJECT_MODE_NOT_IDLE, now_ms);
        return false;
    }
    if (c->used) {
        record_reject(c, cmd, R3D_REJECT_ALREADY_USED, now_ms);
        return false;
    }
    if (!c->ping_verified) {
        record_reject(c, cmd, R3D_REJECT_PING_NOT_VERIFIED, now_ms);
        return false;
    }
    if (trace_window > 3U) {
        record_reject(c, cmd, R3D_REJECT_BAD_WINDOW, now_ms);
        return false;
    }
    if (!c->heartbeat_valid) {
        record_reject(c, cmd, R3D_REJECT_NO_HEARTBEAT, now_ms);
        return false;
    }
    if ((uint32_t)(now_ms - c->heartbeat_ms) >= R3D_HEARTBEAT_TIMEOUT_MS) {
        record_reject(c, cmd, R3D_REJECT_HEARTBEAT_STALE, now_ms);
        return false;
    }
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!c->joints[i].sampled) {
            record_reject(c, cmd, R3D_REJECT_ENCODER_NOT_SAMPLED, now_ms);
            return false;
        }
    }
    return true;
}

bool robot3dof_coordinator_start_encoder_only(robot3dof_coordinator_t *c, uint32_t now_ms,
                                              uint32_t duration_ms, uint8_t trace_window)
{
    unsigned i;
    if (!common_arm_precheck(c, R3D_CMD_ENCODER_ONLY, now_ms, trace_window)) return false;
    if (duration_ms < 1000U || duration_ms > R3D_ENCODER_ONLY_MAX_MS) {
        record_reject(c, R3D_CMD_ENCODER_ONLY, R3D_REJECT_DURATION_RANGE, now_ms);
        return false;
    }

    c->used = true;
    c->mode = R3D_MODE_ENCODER_ONLY;
    c->active_mask = 0U; /* ZERO motors active; all 3 strictly passive. */
    c->started_ms = now_ms;
    c->last_step_ms = now_ms;
    c->step_seen = false;
    c->encoder_only_duration_ms = duration_ms;
    c->tracking_started = false;
    reset_trace_o1(&c->trace, trace_window);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!robot3dof_joint_prepare_passive(&c->joints[i], &c->io, now_ms)) {
            record_reject(c, R3D_CMD_ENCODER_ONLY, R3D_REJECT_PREPARE_FAILED, now_ms);
            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i, c->joints[i].reason);
            return false;
        }
    }
    return true;
}

bool robot3dof_coordinator_start_polarity_pulse(robot3dof_coordinator_t *c, uint32_t now_ms,
                                                uint8_t joint_id, float pwm_duty,
                                                uint32_t duration_ms, uint32_t max_counts)
{
    unsigned i;
    if (!common_arm_precheck(c, R3D_CMD_POLARITY_PULSE, now_ms, 1U)) return false;
    if (joint_id >= R3D_JOINT_COUNT || !isfinite(pwm_duty) || pwm_duty == 0.0f ||
        fabsf(pwm_duty) > R3D_J2_POLARITY_MAX_PWM ||
        duration_ms < 20U || duration_ms > R3D_J2_POLARITY_MAX_MS ||
        max_counts < 10U || max_counts > R3D_J2_POLARITY_MAX_COUNTS) {
        record_reject(c, R3D_CMD_POLARITY_PULSE, R3D_REJECT_INVALID_PARAMS, now_ms);
        return false;
    }
    if (c->joints[joint_id].params.gravity_loaded && !c->joints[joint_id].params.holding_policy_verified) {
        c->fault_joint = joint_id;
        c->fault_reason = R3D_REASON_GRAVITY_LOCK;
        record_reject(c, R3D_CMD_POLARITY_PULSE, R3D_REJECT_GRAVITY_LOCK, now_ms);
        return false;
    }

    c->used = true;
    c->mode = R3D_MODE_POLARITY_PULSE;
    c->active_mask = (uint8_t)(1U << joint_id);
    c->started_ms = now_ms;
    c->last_step_ms = now_ms;
    c->step_seen = false;
    c->tracking_started = false;
    c->polarity_joint = joint_id;
    c->polarity_pwm = pwm_duty;
    c->polarity_duration_ms = duration_ms;
    c->polarity_max_counts = max_counts;
    reset_trace_o1(&c->trace, 1U);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!robot3dof_joint_prepare_passive(&c->joints[i], &c->io, now_ms)) {
            record_reject(c, R3D_CMD_POLARITY_PULSE, R3D_REJECT_PREPARE_FAILED, now_ms);
            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i, c->joints[i].reason);
            return false;
        }
    }
    c->joints[joint_id].active_in_session = true;
    c->joints[joint_id].zero_displacement = false;
    c->joints[joint_id].driver_status = c->io.enable_motor(c->io.context, joint_id);
    if (c->joints[joint_id].driver_status != BSP_OK) {
        record_reject(c, R3D_CMD_POLARITY_PULSE, R3D_REJECT_PREPARE_FAILED, now_ms);
        robot3dof_coordinator_stop_all(c, now_ms, joint_id, R3D_REASON_DRIVER);
        return false;
    }
    c->joints[joint_id].state = R3D_STATE_POLARITY_PULSE;
    c->joints[joint_id].entered_ms = now_ms;
    c->joints[joint_id].last_motion_ms = now_ms;
    return true;
}

bool robot3dof_coordinator_arm_sync(robot3dof_coordinator_t *c, uint32_t now_ms,
                                    uint8_t joint_mask,
                                    const float target[R3D_JOINT_COUNT],
                                    uint32_t timeout_ms,
                                    uint8_t trace_window,
                                    bool multi_joint_mode)
{
    float start[R3D_JOINT_COUNT] = {0.0f, 0.0f, 0.0f};
    float eff_target[R3D_JOINT_COUNT] = {0.0f, 0.0f, 0.0f};
    float cruise[R3D_JOINT_COUNT];
    float accel[R3D_JOINT_COUNT];
    float jerk[R3D_JOINT_COUNT];
    unsigned i, count_selected = 0U;
    uint32_t min_timeout_ms = 0U;

    uint8_t cmd = multi_joint_mode ? R3D_CMD_MULTI_SYNC : R3D_CMD_SINGLE_SCURVE;

    if (!target || !common_arm_precheck(c, cmd, now_ms, trace_window)) return false;
    if (joint_mask == 0U || (joint_mask & ~0x07U) != 0U) {
        record_reject(c, cmd, R3D_REJECT_INVALID_PARAMS, now_ms);
        return false;
    }
    if (timeout_ms == 0U || timeout_ms > R3D_MAX_TRAJECTORY_TIMEOUT_MS) {
        record_reject(c, cmd, R3D_REJECT_DURATION_RANGE, now_ms);
        return false;
    }

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        float cur_q = robot3dof_joint_current_angle_rad(&c->joints[i]);
        start[i] = cur_q;
        cruise[i] = c->joints[i].params.cruise_velocity;
        accel[i] = c->joints[i].params.profile_accel;
        jerk[i] = c->joints[i].params.profile_jerk;
        if ((joint_mask & (1U << i)) != 0U) {
            count_selected++;
            if (!isfinite(target[i]) || fabsf(target[i] - cur_q) > 1.5f) {
                record_reject(c, cmd, R3D_REJECT_INVALID_PARAMS, now_ms);
                return false;
            }
            /* Enforce lift-only relative to CURRENT position (not just target > 0) and angle bounds. */
            if (c->joints[i].params.lift_only &&
                (target[i] <= cur_q || cur_q < c->joints[i].params.min_angle_rad - R3D_J2_BOUND_MARGIN_RAD)) {
                record_reject(c, cmd, R3D_REJECT_DIRECTION_FORBIDDEN, now_ms);
                return false;
            }
            if (target[i] < c->joints[i].params.min_angle_rad ||
                target[i] > c->joints[i].params.max_angle_rad) {
                record_reject(c, cmd, R3D_REJECT_ANGLE_BOUNDS, now_ms);
                return false;
            }
            /* Check gravity lock and sign BEFORE planning/arming! */
            if (c->joints[i].params.encoder_sign != 1 && c->joints[i].params.encoder_sign != -1) {
                c->fault_joint = (uint8_t)i;
                c->fault_reason = R3D_REASON_SIGN_UNVERIFIED;
                record_reject(c, cmd, R3D_REJECT_SIGN_UNVERIFIED, now_ms);
                return false;
            }
            if (c->joints[i].params.gravity_loaded && !c->joints[i].params.holding_policy_verified) {
                c->fault_joint = (uint8_t)i;
                c->fault_reason = R3D_REASON_GRAVITY_LOCK;
                record_reject(c, cmd, R3D_REJECT_GRAVITY_LOCK, now_ms);
                return false;
            }
            if (!robot3dof_joint_params_valid(&c->joints[i].params, true)) {
                record_reject(c, cmd, R3D_REJECT_INVALID_PARAMS, now_ms);
                return false;
            }
            eff_target[i] = target[i];
        } else {
            eff_target[i] = cur_q;
        }
    }

    if (!multi_joint_mode && count_selected != 1U) {
        record_reject(c, cmd, R3D_REJECT_INVALID_PARAMS, now_ms);
        return false;
    }

    /* Plan directly into c->sync_plan (single ControlTask owner) to keep Control stack lean. */
    if (!robot3dof_sync_plan(&c->sync_plan, start, eff_target, cruise, accel, jerk, now_ms)) {
        record_reject(c, cmd, R3D_REJECT_PLAN_INFEASIBLE, now_ms);
        return false;
    }

    /* Ensure timeout covers synchronized duration + velocity ramp margin. */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if ((joint_mask & (1U << i)) != 0U) {
            uint32_t need = c->sync_plan.duration_ms +
                            (uint32_t)ceilf(1000.0f * c->joints[i].params.velocity_limit / c->joints[i].params.accel_limit);
            if (need > min_timeout_ms) min_timeout_ms = need;
        }
    }
    if (timeout_ms < min_timeout_ms) {
        c->sync_plan.configured = false;
        record_reject(c, cmd, R3D_REJECT_DURATION_RANGE, now_ms);
        return false;
    }

    /* Arm active joints; keep unselected joints strictly passive (PWM disabled, encoder active). */
    c->used = true;
    c->mode = multi_joint_mode ? R3D_MODE_MULTI_SYNC : R3D_MODE_SINGLE_JOINT;
    c->active_mask = joint_mask;
    c->use_waypoint_traj = false;
    c->started_ms = now_ms;
    c->last_step_ms = now_ms;
    c->step_seen = false;
    c->tracking_started = false;
    c->dominant_phase = 0U;
    reset_trace_o1(&c->trace, trace_window);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        bool ok;
        if ((joint_mask & (1U << i)) != 0U) {
            ok = robot3dof_joint_arm_tracking(&c->joints[i], &c->io, now_ms, start[i], eff_target[i], timeout_ms);
        } else {
            ok = robot3dof_joint_prepare_passive(&c->joints[i], &c->io, now_ms);
        }
        if (!ok) {
            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                           c->joints[i].reason ? c->joints[i].reason : R3D_REASON_DRIVER);
            return false;
        }
    }
    return true;
}

bool robot3dof_coordinator_arm_waypoints(robot3dof_coordinator_t *c, uint32_t now_ms,
                                         uint8_t joint_mask,
                                         uint8_t waypoint_count,
                                         const float waypoints[][R3D_JOINT_COUNT],
                                         uint32_t timeout_ms,
                                         uint8_t trace_window)
{
    float cruise[R3D_JOINT_COUNT];
    float accel[R3D_JOINT_COUNT];
    float jerk[R3D_JOINT_COUNT];
    robot3dof_waypoint_traj_t traj;
    unsigned i;

    if (!waypoints || !common_arm_precheck(c, R3D_CMD_MULTI_SYNC, now_ms, trace_window)) return false;
    if (joint_mask == 0U || (joint_mask & ~0x07U) != 0U) return false;
    if (timeout_ms == 0U || timeout_ms > R3D_MAX_TRAJECTORY_TIMEOUT_MS) return false;

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        cruise[i] = c->joints[i].params.cruise_velocity;
        accel[i] = c->joints[i].params.profile_accel;
        jerk[i] = c->joints[i].params.profile_jerk;
        if ((joint_mask & (1U << i)) != 0U) {
            if (c->joints[i].params.encoder_sign != 1 && c->joints[i].params.encoder_sign != -1)
                return false;
            if (c->joints[i].params.gravity_loaded && !c->joints[i].params.holding_policy_verified)
                return false;
            if (!robot3dof_joint_params_valid(&c->joints[i].params, true)) return false;
        }
    }

    if (!robot3dof_waypoint_plan(&traj, waypoint_count, waypoints, cruise, accel, jerk, now_ms))
        return false;
    if (timeout_ms < traj.duration_ms + 500U) return false;

    c->used = true;
    c->mode = R3D_MODE_MULTI_SYNC;
    c->active_mask = joint_mask;
    c->waypoint_traj = traj;
    c->use_waypoint_traj = true;
    c->started_ms = now_ms;
    c->last_step_ms = now_ms;
    c->step_seen = false;
    c->tracking_started = false;
    c->dominant_phase = 0U;
    reset_trace_o1(&c->trace, trace_window);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        bool ok;
        if ((joint_mask & (1U << i)) != 0U) {
            float start_q = waypoints[0][i];
            float final_q = waypoints[waypoint_count - 1U][i];
            ok = robot3dof_joint_arm_tracking(&c->joints[i], &c->io, now_ms, start_q, final_q, timeout_ms);
        } else {
            ok = robot3dof_joint_prepare_passive(&c->joints[i], &c->io, now_ms);
        }
        if (!ok) {
            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                           c->joints[i].reason ? c->joints[i].reason : R3D_REASON_DRIVER);
            return false;
        }
    }
    return true;
}

void robot3dof_coordinator_step(robot3dof_coordinator_t *c, uint32_t now_ms,
                                bool link_ok, bool tick_ok, uint32_t (*cycles)(void))
{
    uint32_t tick_begin = cycles ? cycles() : 0U;
    uint32_t joints_sum_cycles = 0U;
    bool active;
    unsigned i;

    if (!c) return;
    c->now_ms = now_ms;
    active = session_active(c);

    /* Global link, heartbeat, timing, and hard wall-clock ceiling checks. */
    if (active) {
        if (!link_ok) {
            robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_LINK);
            active = false;
        } else if (!tick_ok || (c->step_seen && (uint32_t)(now_ms - c->last_step_ms) != 1U)) {
            c->missed_ticks++;
            robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_TIMING);
            active = false;
        } else if (!c->heartbeat_valid || (uint32_t)(now_ms - c->heartbeat_ms) >= R3D_HEARTBEAT_TIMEOUT_MS) {
            robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_HEARTBEAT);
            active = false;
        } else {
            uint32_t ceiling = (c->mode == R3D_MODE_ENCODER_ONLY)
                                   ? (c->encoder_only_duration_ms + 500U)
                                   : R3D_SESSION_HARD_TIMEOUT_MS;
            if ((uint32_t)(now_ms - c->started_ms) >= ceiling) {
                robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_TIMEOUT);
                active = false;
            }
        }
    }
    c->last_step_ms = now_ms;
    if (c->mode != R3D_MODE_IDLE) c->step_seen = true;

    /* Step 1: Sample all 3 encoders & limit pins + update per-joint estimators. */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        uint32_t j_begin = cycles ? cycles() : 0U;
        uint32_t e_begin;
        bool sample_ok;
        robot3dof_joint_t *j = &c->joints[i];
        j->est_cycles = 0U;
        j->outer_cycles = 0U;
        j->pi_cycles = 0U;

        sample_ok = robot3dof_joint_sample(j, &c->io, now_ms);
        if (!sample_ok) {
            if (active) {
                robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                               j->reason ? j->reason : R3D_REASON_ENCODER);
                active = false;
            }
        } else if (j->est_enabled) {
            bool est_ok;
            e_begin = cycles ? cycles() : 0U;
            est_ok = robot3dof_joint_step_estimator(j, now_ms, tick_ok);
            j->est_cycles = cycles ? (cycles() - e_begin) : 0U;
            if (j->est_cycles > j->est_max_cycles) j->est_max_cycles = j->est_cycles;
            if (!est_ok && active && (c->active_mask & (1U << i)) != 0U) {
                robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                               j->missed_ticks ? R3D_REASON_TIMING : R3D_REASON_ESTIMATOR);
                active = false;
            }
        }
        j->total_cycles = cycles ? (cycles() - j_begin) : 0U;
    }

    /* Step 2: Mode-specific logic. */
    if (active && c->mode == R3D_MODE_ENCODER_ONLY) {
        /* Guarantee all PWMs stay zero in encoder-only mode. */
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            if (c->joints[i].requested != 0.0f || c->joints[i].applied != 0.0f) {
                robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i, R3D_REASON_DRIVER);
                active = false;
                break;
            }
        }
        if (active && (uint32_t)(now_ms - c->started_ms) >= c->encoder_only_duration_ms) {
            for (i = 0; i < R3D_JOINT_COUNT; ++i)
                c->joints[i].state = R3D_STATE_DONE;
            active = false;
        }
    } else if (active && c->mode == R3D_MODE_POLARITY_PULSE) {
        robot3dof_joint_t *pj = &c->joints[c->polarity_joint];
        if (pj->path >= c->polarity_max_counts) {
            robot3dof_coordinator_stop_all(c, now_ms, c->polarity_joint, R3D_REASON_TRAVEL);
            active = false;
        } else if ((uint32_t)(now_ms - pj->entered_ms) >= c->polarity_duration_ms) {
            pj->requested = 0.0f;
            pj->driver_status = c->io.disable_motor(c->io.context, c->polarity_joint);
            pj->applied = 0.0f;
            if (pj->driver_status != BSP_OK) {
                robot3dof_coordinator_stop_all(c, now_ms, c->polarity_joint, R3D_REASON_DRIVER);
            } else {
                pj->state = R3D_STATE_DONE;
            }
            active = false;
        } else {
            pj->requested = c->polarity_pwm;
            pj->driver_status = c->io.write_pwm(c->io.context, c->polarity_joint, c->polarity_pwm, &pj->applied);
            if (pj->driver_status != BSP_OK || pj->applied != c->polarity_pwm ||
                fabsf(pj->applied) > R3D_J2_POLARITY_MAX_PWM) {
                robot3dof_coordinator_stop_all(c, now_ms, c->polarity_joint, R3D_REASON_DRIVER);
                active = false;
            } else if ((uint32_t)(now_ms - pj->last_motion_ms) >= R3D_NO_COUNTS_TIMEOUT_MS) {
                robot3dof_coordinator_stop_all(c, now_ms, c->polarity_joint, R3D_REASON_NO_COUNTS);
                active = false;
            }
        }
    } else if (active && (c->mode == R3D_MODE_SINGLE_JOINT || c->mode == R3D_MODE_MULTI_SYNC)) {
        /* Check if active joints are still in synchronized BASELINE. */
        bool any_baseline = false;
        bool all_baseline_ready = true;
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            if ((c->active_mask & (1U << i)) != 0U && c->joints[i].state == R3D_STATE_BASELINE) {
                any_baseline = true;
                if (!robot3dof_joint_baseline_check(&c->joints[i], now_ms, c->started_ms))
                    all_baseline_ready = false;
            }
        }

        if (any_baseline) {
            if (all_baseline_ready) {
                /* Commit relative origin and start synchronized trajectory at exact same tick! */
                c->sync_start_ms = now_ms;
                c->tracking_started = true;
                if (c->use_waypoint_traj)
                    c->waypoint_traj.start_ms = now_ms;
                else
                    robot3dof_sync_set_start_ms(&c->sync_plan, now_ms);

                for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                    if ((c->active_mask & (1U << i)) != 0U) {
                        robot3dof_joint_commit_origin(&c->joints[i], now_ms);
                        if (!robot3dof_joint_enable_for_tracking(&c->joints[i], &c->io, now_ms)) {
                            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                                           c->joints[i].reason ? c->joints[i].reason : R3D_REASON_DRIVER);
                            active = false;
                            break;
                        }
                    }
                }
            } else if ((uint32_t)(now_ms - c->started_ms) >= R3D_BASELINE_TIMEOUT_MS) {
                robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_NOT_STOPPED);
                active = false;
            }
        }

        /* Evaluate synchronized trajectory once per tick and step each active joint independently. */
        if (active && c->tracking_started) {
            robot3dof_sync_sample_t sync_sample;
            bool eval_ok = c->use_waypoint_traj
                               ? robot3dof_waypoint_evaluate(&c->waypoint_traj, now_ms, &sync_sample)
                               : robot3dof_sync_evaluate(&c->sync_plan, now_ms, &sync_sample);
            if (!eval_ok) {
                robot3dof_coordinator_stop_all(c, now_ms, 0xFFU, R3D_REASON_TIMING);
                active = false;
            } else {
                c->dominant_phase = sync_sample.dominant_phase;
                for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                    if ((c->active_mask & (1U << i)) != 0U) {
                        uint32_t c_begin = cycles ? cycles() : 0U;
                        bool ok = robot3dof_joint_step_control(&c->joints[i], &c->io, now_ms,
                                                               &sync_sample.joint[i], cycles);
                        c->joints[i].total_cycles += cycles ? (cycles() - c_begin) : 0U;
                        if (!ok) {
                            robot3dof_coordinator_stop_all(c, now_ms, (uint8_t)i,
                                                           c->joints[i].reason ? c->joints[i].reason : R3D_REASON_DRIVER);
                            active = false;
                            break;
                        }
                    }
                }
            }
        }
    }

    /* Update per-joint and shared cycle metrics. */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (c->joints[i].total_cycles > c->joints[i].total_max_cycles)
            c->joints[i].total_max_cycles = c->joints[i].total_cycles;
        joints_sum_cycles += c->joints[i].total_cycles;
    }

    if (c->mode != R3D_MODE_IDLE)
        capture_trace_sample(c, now_ms);

    if (cycles) {
        c->total_cycles = cycles() - tick_begin;
        if (c->total_cycles > c->total_max_cycles) c->total_max_cycles = c->total_cycles;
        c->shared_cycles = (c->total_cycles > joints_sum_cycles)
                               ? (c->total_cycles - joints_sum_cycles)
                               : 0U;
        if (c->shared_cycles > c->shared_max_cycles) c->shared_max_cycles = c->shared_cycles;
    }
}

bool robot3dof_coordinator_is_terminal(const robot3dof_coordinator_t *c)
{
    unsigned i;
    if (!c || c->mode == R3D_MODE_IDLE) return false;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        uint8_t s = c->joints[i].state;
        if (c->mode == R3D_MODE_ENCODER_ONLY || (c->active_mask & (1U << i)) != 0U) {
            if (s != R3D_STATE_DONE && s != R3D_STATE_ABORTED &&
                s != R3D_STATE_FAULT && s != R3D_STATE_COORDINATED_STOP)
                return false;
        }
    }
    return true;
}

bool robot3dof_coordinator_trace_safe(const robot3dof_coordinator_t *c)
{
    unsigned i;
    if (!c || !robot3dof_coordinator_is_terminal(c)) return false;
    if (c->fault_reason == R3D_REASON_ENCODER ||
        c->fault_reason == R3D_REASON_DRIVER ||
        c->fault_reason == R3D_REASON_NOT_STOPPED)
        return false;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        const robot3dof_joint_t *j = &c->joints[i];
        if (j->requested != 0.0f || j->applied != 0.0f) return false;
        if (c->mode != R3D_MODE_ENCODER_ONLY && (c->active_mask & (1U << i)) != 0U) {
            if ((uint32_t)(c->now_ms - j->quiet_ms) < R3D_STILL_MS ||
                (uint32_t)(c->now_ms - j->off_ms) < R3D_SETTLE_MIN_MS)
                return false;
        }
    }
    return true;
}

uint8_t robot3dof_coordinator_lock_mask(const robot3dof_coordinator_t *c)
{
    uint8_t mask = 0U;
    unsigned i;
    if (!c) return 0x07U;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (robot3dof_joint_actuation_locked(&c->joints[i].params))
            mask |= (uint8_t)(1U << i);
    }
    return mask;
}
