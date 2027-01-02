#include "robot3dof_joint.h"
#include "../../BSP/bsp_encoder.h"
#include <math.h>
#include <string.h>

#define R3D_TWO_PI 6.2831853071795864769

static float clampf_val(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static float velocity_ramp(float current, float target, float accel)
{
    float step = accel * 0.001f;
    if (target > current) return fminf(current + step, target);
    return fmaxf(current - step, target);
}

float robot3dof_joint_count_to_rad(const robot3dof_joint_params_t *p, int64_t count)
{
    double scale;
    if (!p || p->cpr == 0U || (p->encoder_sign != 1 && p->encoder_sign != -1))
        return 0.0f;
    scale = (R3D_TWO_PI * (double)p->encoder_sign) / (double)p->cpr;
    return (float)(scale * (double)count);
}

float robot3dof_joint_current_angle_rad(const robot3dof_joint_t *j)
{
    if (!j) return 0.0f;
    if (j->filter.initialized && isfinite(j->filter.q)) return j->filter.q;
    return robot3dof_joint_count_to_rad(&j->params, j->accumulated);
}

bool robot3dof_joint_params_valid(const robot3dof_joint_params_t *p, bool require_actuation)
{
    if (!p || p->joint_id >= R3D_JOINT_COUNT) return false;
    if (p->encoder_bits != 16U && p->encoder_bits != 32U) return false;
    if (p->cpr == 0U || p->cpr > 1000000U) return false;
    if (p->encoder_sign != -1 && p->encoder_sign != 0 && p->encoder_sign != 1) return false;
    if (p->hardware_validated) return false; /* Never allow asserting validated in B1. */

    if (!require_actuation)
        return true;

    if (p->encoder_sign != -1 && p->encoder_sign != 1) return false;
    if (p->gravity_loaded && !p->holding_policy_verified) return false;
    if (!isfinite(p->model_k) || p->model_k <= 0.1f || p->model_k > 100.0f) return false;
    if (!isfinite(p->model_tau) || p->model_tau <= 0.001f || p->model_tau > 5.0f) return false;
    if (!isfinite(p->kalman_sa) || p->kalman_sa < 0.0f || p->kalman_sa > 100.0f) return false;
    if (!isfinite(p->kalman_r) || p->kalman_r <= 0.0f) return false;
    if (!isfinite(p->vel_kp) || p->vel_kp < 0.0f || p->vel_kp > 0.5f) return false;
    if (!isfinite(p->vel_ki) || p->vel_ki < 0.0f || p->vel_ki > 5.0f) return false;
    if (p->vel_kp == 0.0f && p->vel_ki == 0.0f) return false;
    if (!isfinite(p->pos_kp) || p->pos_kp < 0.1f || p->pos_kp > 4.0f) return false;
    if (!isfinite(p->velocity_limit) || p->velocity_limit <= 0.0f || p->velocity_limit > 0.6f) return false;
    if (!isfinite(p->accel_limit) || p->accel_limit < 0.1f || p->accel_limit > 2.0f) return false;
    if (!isfinite(p->cruise_velocity) || p->cruise_velocity <= 0.0f || p->cruise_velocity > p->velocity_limit) return false;
    if (!isfinite(p->profile_accel) || p->profile_accel <= 0.0f || p->profile_accel > p->accel_limit) return false;
    if (!isfinite(p->profile_jerk) || p->profile_jerk <= 0.0f || p->profile_jerk > 1000.0f) return false;
    if (!isfinite(p->pwm_limit) || p->pwm_limit <= 0.0f || p->pwm_limit > 0.15f) return false;
    if (!isfinite(p->position_tolerance) || p->position_tolerance < 0.001f || p->position_tolerance > 0.01f) return false;
    if (!isfinite(p->arrival_velocity) || p->arrival_velocity <= 0.0f || p->arrival_velocity > 0.05f) return false;
    if (p->travel_limit == 0U || p->travel_limit > R3D_CONFIG_LIMIT_COUNTS) return false;
    if (p->position_limit == 0U || p->position_limit > R3D_CONFIG_LIMIT_COUNTS) return false;
    if (!isfinite(p->min_angle_rad) || !isfinite(p->max_angle_rad) || p->min_angle_rad > p->max_angle_rad)
        return false;
    if (p->hold_on_complete && (p->hold_timeout_ms == 0U || p->hold_timeout_ms > R3D_J2_MAX_HOLD_MS))
        return false;
    return true;
}

static void reset_control_state(robot3dof_joint_t *j)
{
    if (j->pi.configured) (void)pid_reset(&j->pi);
    j->reference = 0.0f;
    j->vel_error = 0.0f;
    j->p_term = 0.0f;
    j->i_term = 0.0f;
    j->unsaturated = 0.0f;
    j->ff_active = false;
    j->ff_velocity = 0.0f;
    j->ff_acceleration = 0.0f;
    j->u_ff = 0.0f;
    j->outer_request = 0.0f;
    j->outer_limited = 0.0f;
    j->trajectory_command = 0.0f;
    j->flags = R3D_FLAG_INHIBITED | R3D_FLAG_ANTI_WINDUP;
}

static void record_first_fault(robot3dof_joint_t *j, uint32_t now_ms, uint8_t reason)
{
    robot3dof_joint_diag_t *d = &j->diag;
    if (d->fault_seen) return;
    d->fault_seen = true;
    d->fault_reason = reason;
    d->fault_state = j->state;
    d->fault_ms = now_ms;
    d->fault_count = j->accumulated;
    d->fault_theta = j->filter.initialized ? j->filter.q : 0.0f;
    d->fault_omega = j->filter.initialized ? j->filter.w : 0.0f;
    d->fault_reference = j->reference;
    d->fault_requested = j->requested;
    d->fault_applied = j->applied;
    d->fault_p = j->p_term;
    d->fault_i = j->i_term;
    d->fault_u_ff = j->u_ff;
}

static void refresh_status_flags(robot3dof_joint_t *j)
{
    if (j->params.model_ff) j->flags |= R3D_FLAG_MODEL_FF;
    if (j->ff_active) j->flags |= R3D_FLAG_FF_ACTIVE;
    if (j->est_valid) j->flags |= R3D_FLAG_KF_VALID;
    if (j->filter.initialized) j->flags |= R3D_FLAG_KF_INIT;
    if (j->params.gravity_loaded && !j->params.holding_policy_verified)
        j->flags |= R3D_FLAG_GRAVITY_LOCKED;
    if (j->params.encoder_sign == 0)
        j->flags |= R3D_FLAG_SIGN_UNVERIFIED;
    if (j->limit_read_ok && j->limit_raw_high)
        j->flags |= R3D_FLAG_LIMIT_HIGH;
    if (j->active_in_session)
        j->flags |= R3D_FLAG_ACTIVE_JOINT;
    if (j->zero_displacement)
        j->flags |= R3D_FLAG_ZERO_DISP;
}

void robot3dof_joint_init(robot3dof_joint_t *j, uint8_t joint_id, const robot3dof_joint_params_t *override_params)
{
    if (!j || joint_id >= R3D_JOINT_COUNT) return;
    memset(j, 0, sizeof *j);
    if (override_params) {
        j->params = *override_params;
        j->params.joint_id = joint_id;
        j->params.hardware_validated = false;
    } else {
        robot3dof_default_joint_params(joint_id, &j->params);
    }
    j->state = R3D_STATE_IDLE;
    j->reason = R3D_REASON_OK;
    refresh_status_flags(j);
}

void robot3dof_joint_stop(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms, uint8_t reason, bool coordinated)
{
    bool preserve;
    if (!j || !io || !io->disable_motor) return;

    preserve = (j->state == R3D_STATE_DONE || j->state == R3D_STATE_ABORTED ||
                j->state == R3D_STATE_FAULT || j->state == R3D_STATE_COORDINATED_STOP) &&
               j->requested == 0.0f && j->applied == 0.0f;

    if (!preserve)
        record_first_fault(j, now_ms, reason);

    j->requested = 0.0f;
    j->driver_status = io->disable_motor(io->context, j->params.joint_id);
    j->applied = 0.0f;
    reset_control_state(j);

    if (!j->diag.off_seen) {
        j->diag.off_seen = true;
        j->diag.off_ms = now_ms;
        j->diag.off_count = j->accumulated;
    }

    if (!preserve) {
        j->reason = reason;
        if (coordinated)
            j->state = R3D_STATE_COORDINATED_STOP;
        else if (reason == R3D_REASON_USER_STOP)
            j->state = R3D_STATE_ABORTED;
        else
            j->state = R3D_STATE_FAULT;
    }

    if (j->driver_status != BSP_OK) {
        j->reason = R3D_REASON_DRIVER;
        j->state = R3D_STATE_FAULT;
    }
    if (j->est_valid && (j->state == R3D_STATE_FAULT || j->state == R3D_STATE_COORDINATED_STOP)) {
        j->est_valid = false;
        j->invalid_cause = 4U;
        j->lifecycle_invalid_count++;
    }
    refresh_status_flags(j);
}

bool robot3dof_joint_prepare_passive(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms)
{
    uint32_t raw;
    if (!j || !io || !io->read_encoder || !io->disable_motor) return false;
    if (!robot3dof_joint_params_valid(&j->params, false)) return false;

    j->driver_status = io->disable_motor(io->context, j->params.joint_id);
    j->requested = 0.0f;
    j->applied = 0.0f;
    if (j->driver_status != BSP_OK) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
        return false;
    }
    if (io->read_encoder(io->context, j->params.joint_id, &raw) != BSP_OK) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_ENCODER, false);
        return false;
    }
    j->raw = raw;
    j->delta = 0;
    j->direction = 0;
    j->accumulated = 0;
    j->path = 0;
    j->sampled = true;
    j->tracking = true;
    j->active_in_session = false;
    j->zero_displacement = true;
    j->entered_ms = now_ms;
    j->last_motion_ms = now_ms;
    j->state = R3D_STATE_ENCODER_ONLY;
    j->reason = R3D_REASON_OK;

    /* Enable KF in encoder-only mode ONLY if encoder_sign is verified (+1 or -1). */
    j->est_enabled = false;
    j->est_valid = false;
    if (j->params.encoder_sign == 1 || j->params.encoder_sign == -1) {
        kalman_config_t kc = {0};
        kc.sa = j->params.kalman_sa;
        kc.r = j->params.kalman_r;
        kc.p00 = j->params.kalman_r;
        kc.p11 = 0.01f;
        if (kalman_covariance_valid(kc.p00, 0.0f, kc.p11) && kalman_initialize(&j->filter, &kc)) {
            j->est_enabled = true;
            j->est_valid = true;
            j->est_seen = false;
            j->quiet_seen = false;
            j->quiet_ms = now_ms;
            j->off_ms = now_ms;
        }
    }
    reset_control_state(j);
    refresh_status_flags(j);
    return true;
}

bool robot3dof_joint_arm_tracking(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms,
                                  float start_rad, float target_rad, uint32_t timeout_ms)
{
    pid_config_t pc = {0};
    kalman_config_t kc = {0};
    uint32_t raw;
    float count_rad_abs;
    float disp_rad;

    if (!j || !io || !io->read_encoder || !io->disable_motor) return false;
    if (!isfinite(start_rad) || !isfinite(target_rad) ||
        fabsf(target_rad - start_rad) > 1.5f ||
        timeout_ms == 0U || timeout_ms > R3D_MAX_TRAJECTORY_TIMEOUT_MS)
        return false;
    /* Enforce lift-only relative to CURRENT position (not just target > 0) and angle bounds. */
    if (j->params.lift_only && (target_rad <= start_rad || start_rad < j->params.min_angle_rad - R3D_J2_BOUND_MARGIN_RAD))
        return false;
    if (target_rad < j->params.min_angle_rad || target_rad > j->params.max_angle_rad)
        return false;

    /* Enforce explicit gravity lock and sign verification BEFORE touching actuator! */
    if (j->params.encoder_sign != 1 && j->params.encoder_sign != -1) {
        j->reason = R3D_REASON_SIGN_UNVERIFIED;
        return false;
    }
    if (j->params.gravity_loaded && !j->params.holding_policy_verified) {
        j->reason = R3D_REASON_GRAVITY_LOCK;
        return false;
    }
    if (!robot3dof_joint_params_valid(&j->params, true)) return false;

    count_rad_abs = (float)(R3D_TWO_PI / (double)j->params.cpr);
    disp_rad = fabsf(target_rad - start_rad);
    if (disp_rad >= (float)j->params.travel_limit * count_rad_abs ||
        disp_rad >= (float)j->params.position_limit * count_rad_abs)
        return false;

    pc.kp = j->params.vel_kp;
    pc.ki = j->params.vel_ki;
    pc.kd = 0.0f;
    pc.dt = 0.001f;
    pc.out_min = -j->params.pwm_limit;
    pc.out_max = j->params.pwm_limit;
    pc.i_min = -j->params.pwm_limit;
    pc.i_max = j->params.pwm_limit;

    kc.sa = j->params.kalman_sa;
    kc.r = j->params.kalman_r;
    kc.p00 = j->params.kalman_r;
    kc.p11 = 0.01f;

    if (!pid_initialize(&j->pi, &pc) ||
        !kalman_covariance_valid(kc.p00, 0.0f, kc.p11) ||
        !kalman_initialize(&j->filter, &kc))
        return false;

    j->driver_status = io->disable_motor(io->context, j->params.joint_id);
    j->requested = 0.0f;
    j->applied = 0.0f;
    if (j->driver_status != BSP_OK) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
        return false;
    }
    if (io->read_encoder(io->context, j->params.joint_id, &raw) != BSP_OK) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_ENCODER, false);
        return false;
    }

    j->raw = raw;
    j->delta = 0;
    j->direction = 0;
    j->accumulated = 0;
    j->path = 0;
    j->sampled = true;
    j->tracking = true;
    j->active_in_session = true;
    j->zero_displacement = (target_rad == start_rad);
    j->start_rad = start_rad;
    j->target_rad = target_rad;
    j->timeout_ms = timeout_ms;
    j->entered_ms = now_ms;
    j->ready_ms = now_ms;
    j->last_motion_ms = now_ms;
    j->est_enabled = true;
    j->est_valid = true;
    j->est_seen = false;
    j->quiet_seen = false;
    j->quiet_ms = now_ms;
    j->off_ms = now_ms;
    j->baseline_ready = false;
    j->arrival_candidate = false;
    j->outer_ticks = 0U;
    j->outer_updates = 0U;
    j->inhibit_ticks = 0U;
    j->first_pwm_seen = false;
    j->first_count_seen = false;
    memset(&j->diag, 0, sizeof j->diag);
    memset(&j->desired, 0, sizeof j->desired);

    j->state = R3D_STATE_BASELINE;
    j->reason = R3D_REASON_OK;
    reset_control_state(j);
    refresh_status_flags(j);
    return true;
}

bool robot3dof_joint_sample(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms)
{
    uint32_t raw;
    uint32_t magnitude;
    int32_t delta = 0;

    if (!j || !io || !io->read_encoder) return false;

    if (io->read_limit) {
        bool pin_high = false;
        j->limit_read_ok = (io->read_limit(io->context, j->params.joint_id, &pin_high) == BSP_OK);
        j->limit_raw_high = pin_high;
    } else {
        j->limit_read_ok = false;
        j->limit_raw_high = false;
    }

    /* Critical: pass per-joint encoder_bits (32 for TIM2/J1, 16 for TIM3/TIM4 J2/J3)! */
    if (io->read_encoder(io->context, j->params.joint_id, &raw) != BSP_OK ||
        (j->sampled && bsp_encoder_delta(j->raw, raw, j->params.encoder_bits, &delta) != BSP_OK)) {
        if (j->est_valid) j->invalid_count++;
        j->est_valid = false;
        j->invalid_cause = 2U;
        j->quiet_ms = now_ms;
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_ENCODER, false);
        return false;
    }

    j->raw = raw;
    j->delta = delta;
    j->direction = delta > 0 ? 1 : (delta < 0 ? -1 : 0);
    j->sampled = true;

    if (j->tracking && (delta > (int32_t)R3D_MAX_STEP_COUNTS || delta < -(int32_t)R3D_MAX_STEP_COUNTS)) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_ENCODER, false);
        return false;
    }

    magnitude = (uint32_t)(delta < 0 ? -(int64_t)delta : delta);
    if (j->tracking) {
        if ((delta > 0 && j->accumulated > INT64_MAX - delta) ||
            (delta < 0 && j->accumulated < INT64_MIN - delta) ||
            j->path > UINT64_MAX - magnitude) {
            j->tracking = false;
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_COUNTER, false);
            return false;
        }
        j->accumulated += delta;
        j->path += magnitude;
    }
    if (delta != 0) j->last_motion_ms = now_ms;
    return true;
}

bool robot3dof_joint_step_estimator(robot3dof_joint_t *j, uint32_t now_ms, bool tick_ok)
{
    uint32_t dt;
    float z;

    if (!j || !j->est_enabled) return true;
    dt = j->est_seen ? (uint32_t)(now_ms - j->est_last_ms) : 1U;
    z = j->start_rad + robot3dof_joint_count_to_rad(&j->params, j->accumulated);

    if (!j->quiet_seen) {
        j->quiet_seen = true;
        j->quiet_ms = now_ms;
        j->off_ms = now_ms;
    }
    if (j->delta != 0) j->quiet_ms = now_ms;
    if (j->applied != 0.0f) j->off_ms = now_ms;

    if (!tick_ok || dt != 1U) {
        j->missed_ticks += dt > 1U ? (dt - 1U) : 1U;
        j->invalid_cause = 1U;
        if (j->est_valid) j->invalid_count++;
        j->est_valid = false;
    }

    j->theta_raw = z;
    j->omega_raw = (dt == 1U) ? (robot3dof_joint_count_to_rad(&j->params, j->delta) / 0.001f) : NAN;

    if ((j->state == R3D_STATE_FAULT || j->state == R3D_STATE_COORDINATED_STOP) && j->est_valid) {
        j->est_valid = false;
        j->invalid_cause = 4U;
        j->lifecycle_invalid_count++;
    }

    if (j->est_valid) {
        if (!j->filter.initialized) {
            if ((uint32_t)(now_ms - j->quiet_ms) >= R3D_STILL_MS && j->applied == 0.0f) {
                if (!kalman_reset(&j->filter, z)) {
                    j->invalid_cause = 3U;
                    j->invalid_count++;
                    j->est_valid = false;
                }
            }
        } else {
            j->innovation = z - (j->filter.q + 0.001f * j->filter.w);
            if (!kalman_update(&j->filter, 0.001f, z)) {
                j->invalid_cause = 3U;
                j->invalid_count++;
                j->est_valid = false;
            }
        }
    }

    j->est_seen = true;
    j->est_last_ms = now_ms;
    refresh_status_flags(j);
    return j->est_valid;
}

bool robot3dof_joint_baseline_check(robot3dof_joint_t *j, uint32_t now_ms, uint32_t started_ms)
{
    if (!j || j->state != R3D_STATE_BASELINE) return false;
    if (!j->filter.initialized || (uint32_t)(now_ms - j->last_motion_ms) < R3D_STILL_MS) {
        j->baseline_ready = false;
    } else if (!j->baseline_ready) {
        j->baseline_ready = true;
        j->ready_ms = now_ms;
    }
    if (j->baseline_ready && (uint32_t)(now_ms - j->ready_ms) >= R3D_BASELINE_WAIT_MS)
        return true;
    (void)started_ms;
    return false;
}

void robot3dof_joint_commit_origin(robot3dof_joint_t *j, uint32_t now_ms)
{
    if (!j) return;
    /* Translate relative coordinate origin to start_rad without resetting KF velocity/covariance. */
    j->filter.q = j->filter.q - j->theta_raw + j->start_rad;
    j->theta_raw = j->start_rad;
    j->accumulated = 0;
    j->path = 0;
    j->ready_ms = now_ms;
    j->entered_ms = now_ms;
    j->last_motion_ms = now_ms;
    j->position_error = j->desired.theta - j->filter.q;
}

bool robot3dof_joint_enable_for_tracking(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms)
{
    if (!j || !io || !io->enable_motor) return false;
    if (j->params.gravity_loaded && !j->params.holding_policy_verified) {
        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_GRAVITY_LOCK, false);
        return false;
    }
    if (!j->zero_displacement) {
        j->driver_status = io->enable_motor(io->context, j->params.joint_id);
        if (j->driver_status != BSP_OK) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
            return false;
        }
    }
    j->state = R3D_STATE_TRACKING;
    j->entered_ms = now_ms;
    j->last_motion_ms = now_ms;
    j->ready_ms = now_ms;
    refresh_status_flags(j);
    return true;
}

bool robot3dof_joint_compute_velocity_control(robot3dof_joint_t *j, float feedback, bool permitted, float *output)
{
    float lo, hi, increment, candidate, old_lo, old_hi;
    bool ok, held;

    if (!j || !output || !isfinite(feedback) || !isfinite(j->reference))
        return false;

    j->flags = j->params.model_ff ? R3D_FLAG_MODEL_FF : 0U;
    j->vel_error = j->reference - feedback;
    j->p_term = j->params.vel_kp * j->vel_error;
    j->ff_velocity = (j->params.model_ff && j->ff_active) ? (j->desired.omega / j->params.model_k) : 0.0f;
    j->ff_acceleration = (j->params.model_ff && j->ff_active) ? (j->params.model_tau * j->desired.alpha / j->params.model_k) : 0.0f;
    j->u_ff = j->ff_velocity + j->ff_acceleration;

    if (!permitted) {
        (void)pid_reset(&j->pi);
        j->i_term = j->unsaturated = j->ff_velocity = j->ff_acceleration = j->u_ff = 0.0f;
        *output = 0.0f;
        j->flags |= R3D_FLAG_INHIBITED | R3D_FLAG_ANTI_WINDUP;
        return true;
    }
    if (!isfinite(j->u_ff) || !isfinite(j->p_term))
        return false;

    /* Determine allowed total actuator window:
     * Only inhibit opposite-direction PWM if configured (true for J1, NOT mechanically
     * forced on gravity-loaded J2/J3). */
    if (j->params.model_ff && j->params.reverse_pwm_inhibit) {
        bool neg_disp = (j->target_rad - j->start_rad) < 0.0f;
        lo = neg_disp ? -j->params.pwm_limit : 0.0f;
        hi = neg_disp ? 0.0f : j->params.pwm_limit;
    } else {
        lo = -j->params.pwm_limit;
        hi = j->params.pwm_limit;
    }

    increment = j->params.vel_ki * 0.001f * j->vel_error;
    candidate = clampf_val(j->pi.integral + increment, -j->params.pwm_limit, j->params.pwm_limit);

    /* J1B15 exact shifted-window total PI+FF conditional-integration anti-windup. */
    old_lo = j->pi.config.out_min;
    old_hi = j->pi.config.out_max;
    j->pi.config.out_min = lo - j->u_ff;
    j->pi.config.out_max = hi - j->u_ff;
    held = (j->p_term + candidate > j->pi.config.out_max && increment > 0.0f) ||
           (j->p_term + candidate < j->pi.config.out_min && increment < 0.0f) ||
           (candidate != j->pi.integral + increment);
    ok = pid_update(&j->pi, j->reference, feedback, 0.0f, output);
    j->pi.config.out_min = old_lo;
    j->pi.config.out_max = old_hi;
    if (!ok) return false;

    j->i_term = j->pi.integral;
    j->unsaturated = j->u_ff + j->p_term + j->i_term;
    *output = clampf_val(j->unsaturated, lo, hi);
    j->flags |= R3D_FLAG_PI_VALID | (held ? R3D_FLAG_ANTI_WINDUP : 0U) |
                (fabsf(j->unsaturated) > j->params.pwm_limit ? R3D_FLAG_SATURATED : 0U);
    if (j->params.model_ff && j->params.reverse_pwm_inhibit &&
        ((j->target_rad >= 0.0f && j->unsaturated < 0.0f) ||
         (j->target_rad < 0.0f && j->unsaturated > 0.0f))) {
        j->flags |= R3D_FLAG_DIR_INHIBITED | R3D_FLAG_INHIBITED;
    }
    return isfinite(j->unsaturated) && isfinite(*output) && fabsf(*output) <= j->params.pwm_limit;
}

bool robot3dof_joint_at_target(const robot3dof_joint_t *j)
{
    float raw_rad;
    if (!j || !j->est_valid || !j->filter.initialized) return false;
    raw_rad = j->start_rad + robot3dof_joint_count_to_rad(&j->params, j->accumulated);
    return fabsf(j->target_rad - j->filter.q) <= j->params.position_tolerance &&
           fabsf(j->target_rad - raw_rad) <= j->params.position_tolerance &&
           fabsf(j->filter.w) <= j->params.arrival_velocity;
}

bool robot3dof_joint_step_control(robot3dof_joint_t *j, const robot3dof_io_t *io, uint32_t now_ms,
                                  const j1_scurve_sample_t *desired, uint32_t (*cycles)(void))
{
    uint32_t begin;
    bool moving, ok;
    float output = 0.0f, old_integral;

    if (!j || !io) return false;
    j->outer_cycles = 0U;
    j->pi_cycles = 0U;

    /* Check travel, position count budgets, and per-joint angle limits during active states. */
    if (j->state == R3D_STATE_BASELINE || j->state == R3D_STATE_TRACKING ||
        j->state == R3D_STATE_TERMINAL || j->state == R3D_STATE_HOLDING ||
        j->state == R3D_STATE_SETTLE) {
        if (j->path >= j->params.travel_limit ||
            j->accumulated >= (int64_t)j->params.position_limit ||
            j->accumulated <= -(int64_t)j->params.position_limit) {
            robot3dof_joint_stop(j, io, now_ms,
                                 j->path >= j->params.travel_limit ? R3D_REASON_TRAVEL : R3D_REASON_POSITION,
                                 false);
            return false;
        }
        if (j->est_valid && j->filter.initialized &&
            (j->state == R3D_STATE_TRACKING || j->state == R3D_STATE_TERMINAL || j->state == R3D_STATE_HOLDING)) {
            if (j->filter.q < j->params.min_angle_rad - R3D_J2_BOUND_MARGIN_RAD) {
                robot3dof_joint_stop(j, io, now_ms, R3D_REASON_LOWER_LIMIT, false);
                return false;
            }
            if (j->filter.q > j->params.max_angle_rad + R3D_J2_BOUND_MARGIN_RAD) {
                robot3dof_joint_stop(j, io, now_ms, R3D_REASON_UPPER_LIMIT, false);
                return false;
            }
        }
    }

    if (j->state == R3D_STATE_TRACKING || j->state == R3D_STATE_TERMINAL) {
        if ((uint32_t)(now_ms - j->ready_ms) >= j->timeout_ms) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_TIMEOUT, false);
            return false;
        }
        if (!desired) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_TIMING, false);
            return false;
        }
        j->desired = *desired;
        if (j->params.lift_only && j->desired.omega < -1e-6f) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_TIMING, false);
            return false;
        }
        j->position_error = j->desired.theta - j->filter.q;

        if (j->state == R3D_STATE_TRACKING) {
            if (j->outer_ticks % R3D_OUTER_PERIOD_MS == 0U) {
                begin = cycles ? cycles() : 0U;
                j->outer_request = j->params.pos_kp * j->position_error;
                j->outer_updates++;
                j->outer_cycles = cycles ? (cycles() - begin) : 0U;
                if (j->outer_cycles > j->outer_max_cycles)
                    j->outer_max_cycles = j->outer_cycles;
            }
            j->outer_ticks++;
            j->trajectory_command = j->desired.omega + j->outer_request;
            if (j->zero_displacement) {
                j->outer_limited = 0.0f;
            } else if (j->params.lift_only) {
                /* Non-decreasing reference trajectory ONLY (reference >= 0).
                 * Distinct from actuator torque sign: reverse_pwm_inhibit stays false on J2! */
                j->outer_limited = clampf_val(j->trajectory_command, 0.0f, j->params.velocity_limit);
            } else if (j->params.reverse_pwm_inhibit) {
                j->outer_limited = (j->target_rad - j->start_rad) >= 0.0f
                                       ? clampf_val(j->trajectory_command, 0.0f, j->params.velocity_limit)
                                       : clampf_val(j->trajectory_command, -j->params.velocity_limit, 0.0f);
            } else {
                j->outer_limited = clampf_val(j->trajectory_command,
                                              -j->params.velocity_limit, j->params.velocity_limit);
            }
            if (j->desired.finished) {
                j->state = R3D_STATE_TERMINAL;
                j->entered_ms = now_ms;
            } else {
                j->reference = velocity_ramp(j->reference, j->outer_limited, j->params.accel_limit);
            }
        }

        if (j->state == R3D_STATE_TERMINAL) {
            j->trajectory_command = 0.0f;
            j->outer_limited = 0.0f;
            j->reference = velocity_ramp(j->reference, 0.0f, j->params.accel_limit);
            if (j->reference == 0.0f) {
                if (!j->zero_displacement && j->params.hold_on_complete) {
                    /* Gravity-loaded lift-only joint: enter bounded active HOLDING instead of
                     * dropping torque immediately. Never raise PWM cap above 15%. */
                    if (!j->params.holding_policy_verified || j->params.hold_timeout_ms == 0U ||
                        j->params.hold_timeout_ms > R3D_J2_MAX_HOLD_MS) {
                        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_GRAVITY_LOCK, false);
                        return false;
                    }
                    j->arrival_candidate = robot3dof_joint_at_target(j);
                    j->state = R3D_STATE_HOLDING;
                    j->entered_ms = now_ms;
                    j->outer_ticks = 0U;
                } else {
                    /* Do NOT mechanically disable PWM on gravity-loaded joints unless verified! */
                    if (!j->zero_displacement && !j->params.terminal_pwm_off_allowed) {
                        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_GRAVITY_LOCK, false);
                        return false;
                    }
                    j->arrival_candidate = robot3dof_joint_at_target(j);
                    j->requested = 0.0f;
                    j->driver_status = io->disable_motor(io->context, j->params.joint_id);
                    j->applied = 0.0f;
                    if (j->driver_status != BSP_OK) {
                        robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
                        return false;
                    }
                    if (!j->diag.off_seen) {
                        j->diag.off_seen = true;
                        j->diag.off_ms = now_ms;
                        j->diag.off_count = j->accumulated;
                    }
                    reset_control_state(j);
                    j->state = R3D_STATE_SETTLE;
                    j->entered_ms = now_ms;
                    j->last_motion_ms = now_ms;
                }
            }
        }
    }

    if (j->state == R3D_STATE_HOLDING) {
        /* Bounded active holding at target_rad using same Cascade P-PI (u_ff = 0, PWM <= 15%).
         * Detects gravity sag (HOLD_DROP) and finishes after hold_timeout_ms once mechanical catch is engaged. */
        j->position_error = j->target_rad - j->filter.q;
        if (j->filter.q < j->target_rad - R3D_J2_HOLD_DROP_LIMIT_RAD) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_HOLD_DROP, false);
            return false;
        }
        if ((uint32_t)(now_ms - j->entered_ms) >= j->params.hold_timeout_ms) {
            bool arrived = robot3dof_joint_at_target(j);
            bool hold_expired = (uint32_t)(now_ms - j->entered_ms) >= (j->params.hold_timeout_ms + 200U);
            if (arrived || hold_expired) {
                j->requested = 0.0f;
                j->driver_status = io->disable_motor(io->context, j->params.joint_id);
                j->applied = 0.0f;
                if (j->driver_status != BSP_OK) {
                    robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
                    return false;
                }
                if (!j->diag.off_seen) {
                    j->diag.off_seen = true;
                    j->diag.off_ms = now_ms;
                    j->diag.off_count = j->accumulated;
                }
                reset_control_state(j);
                if (!arrived) {
                    robot3dof_joint_stop(j, io, now_ms, R3D_REASON_POSITION_FINAL, false);
                    return false;
                }
                j->state = R3D_STATE_DONE;
                refresh_status_flags(j);
                return true;
            }
        }
        if (j->outer_ticks % R3D_OUTER_PERIOD_MS == 0U) {
            begin = cycles ? cycles() : 0U;
            j->outer_request = j->params.pos_kp * j->position_error;
            j->outer_updates++;
            j->outer_cycles = cycles ? (cycles() - begin) : 0U;
            if (j->outer_cycles > j->outer_max_cycles) j->outer_max_cycles = j->outer_cycles;
        }
        j->outer_ticks++;
        j->trajectory_command = j->outer_request;
        if (j->params.lift_only) {
            /* Keep velocity reference non-negative during HOLDING too, while PI torque sign
             * remains unrestricted within [-15%, +15%] (reverse_pwm_inhibit == false). */
            j->outer_limited = clampf_val(j->trajectory_command, 0.0f, j->params.velocity_limit);
        } else {
            j->outer_limited = clampf_val(j->trajectory_command,
                                          -j->params.velocity_limit, j->params.velocity_limit);
        }
        j->reference = velocity_ramp(j->reference, j->outer_limited, j->params.accel_limit);
    }

    moving = !j->zero_displacement &&
             (j->state == R3D_STATE_TRACKING || j->state == R3D_STATE_TERMINAL ||
              j->state == R3D_STATE_HOLDING);
    j->ff_active = j->params.model_ff && (j->state == R3D_STATE_TRACKING) && !j->zero_displacement;

    if (moving) {
        if (!j->est_valid || !j->filter.initialized) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_ESTIMATOR, false);
            return false;
        }
        old_integral = j->pi.integral;
        begin = cycles ? cycles() : 0U;
        ok = robot3dof_joint_compute_velocity_control(j, j->filter.w, true, &output);
        j->pi_cycles = cycles ? (cycles() - begin) : 0U;
        if (j->pi_cycles > j->pi_max_cycles) j->pi_max_cycles = j->pi_cycles;
        if (!ok) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_PI, false);
            return false;
        }

        j->requested = output;
        j->driver_status = io->write_pwm(io->context, j->params.joint_id, output, &j->applied);
        if (j->driver_status == BSP_BUSY && j->applied == 0.0f) {
            j->pi.integral = old_integral;
            j->i_term = old_integral;
            j->unsaturated = j->p_term + old_integral + (j->params.model_ff ? j->u_ff : 0.0f);
            j->requested = clampf_val(j->unsaturated, -j->params.pwm_limit, j->params.pwm_limit);
            if (j->params.model_ff && j->params.reverse_pwm_inhibit)
                j->requested = j->target_rad < 0.0f ? fminf(0.0f, j->requested) : fmaxf(0.0f, j->requested);
            j->flags = R3D_FLAG_PI_VALID | R3D_FLAG_ANTI_WINDUP | R3D_FLAG_INHIBITED |
                       (fabsf(j->unsaturated) > j->params.pwm_limit ? R3D_FLAG_SATURATED : 0U);
            if (++j->inhibit_ticks > 2U) {
                robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
                return false;
            }
        } else {
            j->inhibit_ticks = 0U;
            if (j->driver_status != BSP_OK || j->applied != output ||
                fabsf(j->applied) > j->params.pwm_limit) {
                robot3dof_joint_stop(j, io, now_ms, R3D_REASON_DRIVER, false);
                return false;
            }
        }
        if (!j->first_pwm_seen && j->applied != 0.0f) {
            j->first_pwm_seen = true;
            j->first_pwm_ms = now_ms;
        }
        if (!j->first_count_seen && j->delta != 0) {
            j->first_count_seen = true;
            j->first_count_ms = now_ms;
            j->first_count = j->accumulated;
        }
        /* NO_COUNTS 150 ms remains strictly active during TRACKING and TERMINAL.
         * During active HOLDING, stationary encoder is expected; drop/sag is caught by HOLD_DROP + hold_timeout_ms. */
        if (j->state != R3D_STATE_HOLDING &&
            j->applied != 0.0f && (uint32_t)(now_ms - j->last_motion_ms) >= R3D_NO_COUNTS_TIMEOUT_MS) {
            robot3dof_joint_stop(j, io, now_ms, R3D_REASON_NO_COUNTS, false);
            return false;
        }
    } else {
        reset_control_state(j);
        if (j->state == R3D_STATE_SETTLE) {
            if ((uint32_t)(now_ms - j->entered_ms) >= R3D_SETTLE_MIN_MS &&
                (uint32_t)(now_ms - j->last_motion_ms) >= R3D_STILL_MS) {
                if (!robot3dof_joint_at_target(j)) {
                    robot3dof_joint_stop(j, io, now_ms, R3D_REASON_POSITION_FINAL, false);
                    return false;
                }
                j->state = R3D_STATE_DONE;
            } else if ((uint32_t)(now_ms - j->entered_ms) >= R3D_SETTLE_TIMEOUT_MS) {
                robot3dof_joint_stop(j, io, now_ms, R3D_REASON_NOT_STOPPED, false);
                return false;
            }
        }
    }

    if (j->state == R3D_STATE_TRACKING || j->state == R3D_STATE_TERMINAL) {
        if (j->trajectory_command != j->outer_limited) j->flags |= R3D_FLAG_VEL_LIMITED;
        if (j->reference != j->outer_limited) j->flags |= R3D_FLAG_RATE_LIMITED;
    }
    refresh_status_flags(j);
    return true;
}
