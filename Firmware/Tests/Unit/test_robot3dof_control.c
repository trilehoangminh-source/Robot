#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "robot3dof_coordinator.h"

#define TWO_PI 6.2831853071795864769

typedef struct {
    double theta[3];
    double omega[3];
    double K[3];
    double tau[3];
    double deadzone[3];
    double gravity_bias_pwm[3];
    bool has_lower_stop[3];
    uint32_t raw_offset[3];
    uint8_t bits[3];
    int8_t enc_sign[3];
    bool locked_encoder[3];
    bool limit_pin_high[3];
    bool enabled[3];
    unsigned enable_calls[3];
    unsigned write_calls[3];
    unsigned disable_calls[3];
    float last_u[3];
    bool inject_driver_fault[3];
} sim_plant_t;

static void sim_plant_init(sim_plant_t *p)
{
    unsigned i;
    memset(p, 0, sizeof *p);
    for (i = 0; i < 3U; ++i) {
        p->K[i] = R3D_DEFAULT_MODEL_K;
        p->tau[i] = R3D_DEFAULT_MODEL_TAU;
        p->bits[i] = (i == 0U) ? 32U : 16U;
        p->enc_sign[i] = (i == 0U) ? -1 : 1;
        p->limit_pin_high[i] = true;
    }
    /* Start TIM3 and TIM4 near 16-bit wrap boundary to exercise wrap-around during motion! */
    p->raw_offset[0] = 0xFFFFFFF0U;
    p->raw_offset[1] = 65500U;
    p->raw_offset[2] = 20U;
}

static uint32_t sim_raw_for(const sim_plant_t *p, uint8_t j)
{
    double counts_d = p->theta[j] * (double)R3D_DEFAULT_CPR / TWO_PI * (double)p->enc_sign[j];
    int64_t c = (int64_t)llround(counts_d);
    uint64_t mask = (p->bits[j] == 32U) ? 0xFFFFFFFFULL : 0xFFFFULL;
    return (uint32_t)(((uint64_t)p->raw_offset[j] + (uint64_t)c) & mask);
}

static void sim_step_1ms(sim_plant_t *p)
{
    unsigned i;
    const double dt = 0.001;
    for (i = 0; i < 3U; ++i) {
        double u = p->enabled[i] ? (double)p->last_u[i] : 0.0;
        double u_eff = u + p->gravity_bias_pwm[i];
        if (fabs(u_eff) <= p->deadzone[i]) {
            u_eff = 0.0;
        } else {
            u_eff -= (u_eff > 0.0 ? p->deadzone[i] : -p->deadzone[i]);
        }
        if (!p->locked_encoder[i]) {
            double alpha = (p->K[i] * u_eff - p->omega[i]) / p->tau[i];
            p->omega[i] += alpha * dt;
            p->theta[i] += p->omega[i] * dt;
            if (p->has_lower_stop[i] && p->theta[i] < 0.0) {
                p->theta[i] = 0.0;
                if (p->omega[i] < 0.0) p->omega[i] = 0.0;
            }
        }
    }
}

static bsp_status_t io_read_enc(void *ctx, uint8_t j, uint32_t *raw)
{
    sim_plant_t *p = (sim_plant_t *)ctx;
    *raw = sim_raw_for(p, j);
    return BSP_OK;
}

static bsp_status_t io_read_lim(void *ctx, uint8_t j, bool *pin_high)
{
    sim_plant_t *p = (sim_plant_t *)ctx;
    *pin_high = p->limit_pin_high[j];
    return BSP_OK;
}

static bsp_status_t io_enable(void *ctx, uint8_t j)
{
    sim_plant_t *p = (sim_plant_t *)ctx;
    p->enable_calls[j]++;
    if (p->inject_driver_fault[j]) return BSP_IO_ERROR;
    p->enabled[j] = true;
    p->last_u[j] = 0.0f;
    return BSP_OK;
}

static bsp_status_t io_write(void *ctx, uint8_t j, float u, float *applied)
{
    sim_plant_t *p = (sim_plant_t *)ctx;
    p->write_calls[j]++;
    if (p->inject_driver_fault[j]) {
        *applied = 0.0f;
        return BSP_IO_ERROR;
    }
    p->last_u[j] = u;
    *applied = u;
    return BSP_OK;
}

static bsp_status_t io_disable(void *ctx, uint8_t j)
{
    sim_plant_t *p = (sim_plant_t *)ctx;
    p->disable_calls[j]++;
    p->enabled[j] = false;
    p->last_u[j] = 0.0f;
    return BSP_OK;
}

static robot3dof_io_t make_io(sim_plant_t *p)
{
    robot3dof_io_t io = {p, io_read_enc, io_read_lim, io_enable, io_write, io_disable};
    return io;
}

static void make_sim_unlocked_params(robot3dof_joint_params_t out[3], const sim_plant_t *p)
{
    unsigned i;
    for (i = 0; i < 3U; ++i) {
        robot3dof_default_joint_params((uint8_t)i, &out[i]);
        out[i].encoder_sign = p->enc_sign[i];
        out[i].travel_limit = 2000U;
        out[i].position_limit = 2000U;
        /* Explicit sim-only override for J2/J3 closed-loop tests; hardware_validated stays false! */
        out[i].holding_policy_verified = true;
        out[i].terminal_pwm_off_allowed = true;
        out[i].reverse_pwm_inhibit = true;
        out[i].lift_only = false;
        out[i].hold_on_complete = false;
        out[i].min_angle_rad = -1.5f;
        out[i].max_angle_rad = 1.5f;
        out[i].hold_timeout_ms = 0U;
        out[i].hardware_validated = false;
    }
}

static void prime_coordinator(robot3dof_coordinator_t *c, uint32_t *now)
{
    c->ping_verified = true;
    c->heartbeat_valid = true;
    c->heartbeat_ms = *now;
    robot3dof_coordinator_step(c, *now, true, true, NULL);
    (*now)++;
}

/* 1. Encoder-only across all 3 joints + 16-bit/32-bit wrap-around + limit pins */
static void test_encoder_only_and_16bit_wraparound(void)
{
    sim_plant_t plant;
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    uint32_t now = 100U, k;

    sim_plant_init(&plant);
    io = make_io(&plant);
    /* Use true hardware defaults: J2/J3 have sign=0, gravity_loaded=true, locked! */
    robot3dof_coordinator_init(&c, &io, NULL);
    assert(robot3dof_coordinator_lock_mask(&c) == 0x06U); /* J2 & J3 locked */
    prime_coordinator(&c, &now);

    assert(robot3dof_coordinator_start_encoder_only(&c, now, 1000U, 1U));
    plant.limit_pin_high[0] = true;
    plant.limit_pin_high[1] = false;
    plant.limit_pin_high[2] = true;

    for (k = 0; k <= 1000U; ++k) {
        /* Manually rotate all 3 shafts across 32-bit (J1) and 16-bit (J2/J3) wrap boundaries! */
        if (k < 100U) {
            plant.raw_offset[0] += 1U;           /* crosses 0xFFFFFFFF -> 0 */
            plant.raw_offset[1] = (plant.raw_offset[1] + 2U) & 0xFFFFU; /* crosses 65535 -> 0 */
            plant.raw_offset[2] = (plant.raw_offset[2] - 2U) & 0xFFFFU; /* crosses 0 -> 65535 */
        }
        if (k % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        now++;
    }

    assert(c.joints[0].state == R3D_STATE_DONE);
    assert(c.joints[1].state == R3D_STATE_DONE);
    assert(c.joints[2].state == R3D_STATE_DONE);
    assert(c.joints[0].accumulated == 100);
    assert(c.joints[1].accumulated == 200);
    assert(c.joints[2].accumulated == -200);
    assert(c.joints[0].limit_raw_high && !c.joints[1].limit_raw_high && c.joints[2].limit_raw_high);
    assert(plant.enable_calls[0] == 0U && plant.enable_calls[1] == 0U && plant.enable_calls[2] == 0U);
    assert(plant.write_calls[0] == 0U && plant.write_calls[1] == 0U && plant.write_calls[2] == 0U);
    assert(c.trace.count == R3D_TRACE_CAPACITY);
    assert(robot3dof_coordinator_trace_safe(&c));

    /* Verify ambiguous 16-bit half-range jump (32768) triggers encoder fault on J2! */
    sim_plant_init(&plant);
    robot3dof_coordinator_init(&c, &io, NULL);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_start_encoder_only(&c, now, 1000U, 0U));
    plant.raw_offset[1] = (plant.raw_offset[1] + 0x8000U) & 0xFFFFU;
    robot3dof_coordinator_step(&c, now, true, true, NULL);
    assert(c.fault_joint == R3D_J2);
    assert(c.fault_reason == R3D_REASON_ENCODER);
    assert(c.joints[1].state == R3D_STATE_FAULT);
    assert(c.joints[0].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[2].state == R3D_STATE_COORDINATED_STOP);
}

/* 2. Hardware defaults MUST lock J2 and J3 actuation */
static void test_gravity_lock_and_sign_rejection(void)
{
    sim_plant_t plant;
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt_j2[3] = {0.0f, 0.15f, 0.0f};
    const float tgt_j3[3] = {0.0f, 0.0f, 0.3f};
    const float tgt_all[3] = {0.3f, 0.15f, 0.3f};
    uint32_t now = 100U;

    sim_plant_init(&plant);
    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, NULL);
    prime_coordinator(&c, &now);

    /* J2 default sign=0 -> rejected */
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_j2, 8000U, 0U, false));
    assert(c.fault_reason == R3D_REASON_SIGN_UNVERIFIED);

    /* Even if sign is set, J2 gravity_loaded && !holding_policy_verified -> HARD LOCKED */
    c.joints[1].params.encoder_sign = 1;
    c.joints[2].params.encoder_sign = 1;
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_j2, 8000U, 0U, false));
    assert(c.fault_reason == R3D_REASON_GRAVITY_LOCK);
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x04U, tgt_j3, 8000U, 0U, false));
    assert(c.fault_reason == R3D_REASON_GRAVITY_LOCK);
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt_all, 8000U, 0U, true));
    assert(c.fault_reason == R3D_REASON_GRAVITY_LOCK);
    assert(plant.enable_calls[0] == 0U && plant.enable_calls[1] == 0U && plant.enable_calls[2] == 0U);
}

/* 3. Single-joint selection & isolation */
static void test_single_joint_isolation(void)
{
    unsigned selected;
    for (selected = 0; selected < 3U; ++selected) {
        sim_plant_t plant;
        robot3dof_joint_params_t params[3];
        robot3dof_coordinator_t c;
        robot3dof_io_t io;
        float tgt[3] = {0.0f, 0.0f, 0.0f};
        uint32_t now = 100U, t;
        unsigned j;

        sim_plant_init(&plant);
        make_sim_unlocked_params(params, &plant);
        io = make_io(&plant);
        robot3dof_coordinator_init(&c, &io, params);
        prime_coordinator(&c, &now);

        tgt[selected] = (selected == 1U) ? -0.3f : 0.3f;
        assert(robot3dof_coordinator_arm_sync(&c, now, (uint8_t)(1U << selected), tgt, 8000U, 1U, false));

        for (t = 0; t < 4000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
            if (t % 50U == 0U) c.heartbeat_ms = now;
            robot3dof_coordinator_step(&c, now, true, true, NULL);
            sim_step_1ms(&plant);
            now++;
        }

        assert(c.joints[selected].state == R3D_STATE_DONE);
        assert(fabsf(c.joints[selected].filter.q - tgt[selected]) <= 0.01f);
        assert(plant.enable_calls[selected] == 1U);
        assert(plant.write_calls[selected] > 500U);
        for (j = 0; j < 3U; ++j) {
            if (j != selected) {
                assert(plant.enable_calls[j] == 0U);
                assert(plant.write_calls[j] == 0U);
                assert(c.joints[j].state == R3D_STATE_ENCODER_ONLY);
            }
        }
    }
}

/* 4 & 5. Synchronized 3-joint S-curve, mixed directions, zero displacement, independent instances */
static void test_synchronized_3dof_and_mixed_zero(void)
{
    sim_plant_t plant;
    robot3dof_joint_params_t params[3];
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt_all[3] = {0.5f, -0.3f, 0.2f};
    const float tgt_zero[3] = {0.4f, -0.25f, 0.0f};
    uint32_t now = 100U, t;
    unsigned i;

    /* All 3 joints moving synchronously with mixed signs + 16-bit wrap active */
    sim_plant_init(&plant);
    make_sim_unlocked_params(params, &plant);
    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    prime_coordinator(&c, &now);

    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt_all, 8000U, 2U, true));
    for (t = 0; t < 5000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        for (i = 0; i < 3U; ++i) {
            assert(fabsf(c.joints[i].applied) <= 0.15f + 1e-6f);
            assert(fabsf(c.joints[i].i_term) <= 0.15f + 1e-6f);
        }
        sim_step_1ms(&plant);
        now++;
    }
    for (i = 0; i < 3U; ++i) {
        assert(c.joints[i].state == R3D_STATE_DONE);
        assert(fabsf(c.joints[i].filter.q - tgt_all[i]) <= 0.01f);
        assert(c.joints[i].invalid_count == 0U);
        assert(c.joints[i].missed_ticks == 0U);
    }
    assert(c.trace.count > 0U && c.trace.count <= R3D_TRACE_CAPACITY);

    /* Mixed signs + zero displacement on J3: J3 MUST NEVER enable PWM */
    sim_plant_init(&plant);
    make_sim_unlocked_params(params, &plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt_zero, 8000U, 0U, true));
    for (t = 0; t < 5000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.joints[0].state == R3D_STATE_DONE);
    assert(c.joints[1].state == R3D_STATE_DONE);
    assert(c.joints[2].state == R3D_STATE_DONE);
    assert(plant.enable_calls[2] == 0U && plant.write_calls[2] == 0U);
}

/* 6. Coordinated stop on single-joint fault (NO_COUNTS on J2) & global STOP */
static void test_coordinated_stop_and_faults(void)
{
    sim_plant_t plant;
    robot3dof_joint_params_t params[3];
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt[3] = {0.5f, 0.4f, -0.3f};
    uint32_t now = 100U, t;
    unsigned i;

    sim_plant_init(&plant);
    plant.locked_encoder[1] = true; /* J2 encoder stuck -> NO_COUNTS after 150 ms */
    make_sim_unlocked_params(params, &plant);
    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    prime_coordinator(&c, &now);

    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt, 8000U, 1U, true));
    for (t = 0; t < 2000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }

    assert(c.fault_joint == R3D_J2);
    assert(c.fault_reason == R3D_REASON_NO_COUNTS);
    assert(c.joints[1].state == R3D_STATE_FAULT);
    assert(c.joints[1].reason == R3D_REASON_NO_COUNTS);
    assert(c.joints[0].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[0].reason == R3D_REASON_COORDINATED_STOP);
    assert(c.joints[2].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[2].reason == R3D_REASON_COORDINATED_STOP);
    for (i = 0; i < 3U; ++i) {
        assert(!plant.enabled[i]);
        assert(c.joints[i].requested == 0.0f && c.joints[i].applied == 0.0f && c.joints[i].u_ff == 0.0f);
    }

    /* Heartbeat timeout triggers global stop across all 3 joints */
    sim_plant_init(&plant);
    make_sim_unlocked_params(params, &plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt, 8000U, 0U, true));
    for (t = 0; t < 1500U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t < 700U && t % 50U == 0U) c.heartbeat_ms = now; /* stop sending HB after tracking starts */
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.fault_joint == 0xFFU && c.fault_reason == R3D_REASON_HEARTBEAT);
    for (i = 0; i < 3U; ++i) assert(!plant.enabled[i]);
}

/* 7. Model mismatch, stiction, and load/gravity disturbance honesty */
static void test_robustness_mismatch_stiction_load(void)
{
    sim_plant_t plant;
    robot3dof_joint_params_t params[3];
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt[3] = {0.5f, -0.4f, 0.3f};
    uint32_t now, t;
    unsigned i;

    /* Case A: ±20% model mismatch + moderate stiction 0.025 -> still converges within 0.01 rad */
    sim_plant_init(&plant);
    plant.K[0] = R3D_DEFAULT_MODEL_K * 0.8f; plant.tau[0] = R3D_DEFAULT_MODEL_TAU * 1.2f;
    plant.K[1] = R3D_DEFAULT_MODEL_K * 1.2f; plant.tau[1] = R3D_DEFAULT_MODEL_TAU * 0.8f;
    plant.deadzone[2] = 0.025;
    make_sim_unlocked_params(params, &plant);
    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt, 8000U, 0U, true));
    for (t = 0; t < 5000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    for (i = 0; i < 3U; ++i) {
        assert(c.joints[i].state == R3D_STATE_DONE);
        assert(fabsf(c.joints[i].filter.q - tgt[i]) <= 0.01f);
    }

    /* Case B: Heavy stiction 0.10 on J3 -> honest fault (NO_COUNTS or POSITION_FINAL), coordinated stop */
    sim_plant_init(&plant);
    plant.deadzone[2] = 0.10;
    make_sim_unlocked_params(params, &plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x07U, tgt, 8000U, 0U, true));
    for (t = 0; t < 5000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.fault_joint == R3D_J3);
    assert(c.fault_reason == R3D_REASON_NO_COUNTS || c.fault_reason == R3D_REASON_POSITION_FINAL);
    assert(c.joints[0].state == R3D_STATE_COORDINATED_STOP);

    /* Case C: Uncompensated gravity bias (-0.08 PWM equivalent) on J2 + terminal PWM-off ->
     * link drops during settle, triggering honest NOT_STOPPED / POSITION_FINAL fault! */
    sim_plant_init(&plant);
    plant.gravity_bias_pwm[1] = -0.08;
    make_sim_unlocked_params(params, &plant);
    params[1].reverse_pwm_inhibit = false; /* allow opposing torque while tracking */
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt, 8000U, 0U, false));
    for (t = 0; t < 6000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    /* Proves why terminal PWM-off is unsafe on a gravity-loaded joint without holding/brake! */
    assert(c.joints[1].state == R3D_STATE_FAULT);
    assert(c.fault_reason == R3D_REASON_NOT_STOPPED ||
           c.fault_reason == R3D_REASON_POSITION_FINAL ||
           c.fault_reason == R3D_REASON_NO_COUNTS);
}

/* 8. J2 lift-only (q2=0 lower limit, +0.1 rad lift), bounded HOLDING, HOLD_DROP, and polarity pulse */
static void test_j2_lift_only_bounds_holding_and_polarity(void)
{
    sim_plant_t plant;
    robot3dof_joint_params_t params[3];
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt_neg[3] = {0.0f, -0.1f, 0.0f};
    const float tgt_zero[3] = {0.0f, 0.0f, 0.0f};
    const float tgt_high[3] = {0.0f, 0.30f, 0.0f};
    const float tgt_lift[3] = {0.0f, 0.1f, 0.0f};
    uint32_t now, t;
    bool saw_holding = false;

    /* Verify hardware defaults for J2: lift_only, hold_on_complete, [0, 0.25], sign=0, locked! */
    robot3dof_default_joint_params(R3D_J2, &params[1]);
    assert(params[1].lift_only && params[1].hold_on_complete);
    assert(params[1].min_angle_rad == 0.0f && params[1].max_angle_rad == 0.25f);
    assert(params[1].encoder_sign == 0 && params[1].gravity_loaded && !params[1].holding_policy_verified);

    /* Sim-unlocked J2 lift-only with moderate gravity load (-0.05 PWM) resting on q2=0 lower stop -> lift +0.1 rad + HOLD! */
    sim_plant_init(&plant);
    plant.gravity_bias_pwm[1] = -0.05;
    plant.has_lower_stop[1] = true;
    make_sim_unlocked_params(params, &plant);
    params[1].lift_only = true;
    params[1].hold_on_complete = true;
    params[1].terminal_pwm_off_allowed = false;
    params[1].reverse_pwm_inhibit = false;
    params[1].min_angle_rad = 0.0f;
    params[1].max_angle_rad = 0.25f;
    params[1].hold_timeout_ms = 500U;
    params[1].travel_limit = 220U;
    params[1].position_limit = 220U;
    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);

    /* Reject downward, zero, and over-ceiling targets on lift-only J2 */
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_neg, 8000U, 0U, false));
    assert(c.last_reject_detail == R3D_REJECT_DIRECTION_FORBIDDEN);
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_zero, 8000U, 0U, false));
    assert(c.last_reject_detail == R3D_REJECT_DIRECTION_FORBIDDEN);
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_high, 8000U, 0U, false));
    assert(c.last_reject_detail == R3D_REJECT_ANGLE_BOUNDS);

    /* Valid lift +0.1 rad -> TRACKING -> TERMINAL -> HOLDING -> DONE; J1/J3 stay disabled! */
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_lift, 8000U, 2U, false));
    for (t = 0; t < 4000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        if (c.joints[1].state == R3D_STATE_HOLDING) saw_holding = true;
        assert(fabsf(c.joints[1].applied) <= 0.15f + 1e-6f);
        sim_step_1ms(&plant);
        now++;
    }
    assert(saw_holding);
    assert(c.joints[1].state == R3D_STATE_DONE);
    assert(fabsf(c.joints[1].filter.q - 0.1f) <= 0.01f);
    assert(plant.enable_calls[0] == 0U && plant.enable_calls[2] == 0U);
    assert(plant.write_calls[0] == 0U && plant.write_calls[2] == 0U);

    /* Overload gravity (-0.22 PWM > 15% cap) -> honest fault (HOLD_DROP / NO_COUNTS / LOWER_LIMIT) */
    sim_plant_init(&plant);
    plant.gravity_bias_pwm[1] = -0.22;
    plant.has_lower_stop[1] = true;
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x02U, tgt_lift, 8000U, 0U, false));
    for (t = 0; t < 3000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        assert(fabsf(c.joints[1].applied) <= 0.15f + 1e-6f);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.joints[1].state == R3D_STATE_FAULT);
    assert(c.fault_reason == R3D_REASON_LOWER_LIMIT ||
           c.fault_reason == R3D_REASON_NO_COUNTS ||
           c.fault_reason == R3D_REASON_HOLD_DROP);

    /* Controlled open-loop polarity micro-pulse on sim-unlocked J2 */
    sim_plant_init(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_start_polarity_pulse(&c, now, R3D_J2, 0.10f, 120U, 120U));
    for (t = 0; t < 200U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.joints[1].state == R3D_STATE_DONE);
    assert(c.joints[1].accumulated > 0);
    assert(plant.enable_calls[0] == 0U && plant.enable_calls[2] == 0U);
}

/* 9. 3DOF-B3: Synchronized J1 (+0.3 rad) + J2 (+0.1 rad lift-only) + J3 (0 rad disabled),
 * non-negative J2 velocity reference decoupled from torque-sign window, current-position check,
 * J2 HOLDING vs J1 SETTLE->DONE, J2 unresponsive encoder, and single-joint fault -> coordinated stop. */
static void test_j1_j2_sync_lift_only_b3(void)
{
    sim_plant_t plant;
    robot3dof_joint_params_t params[3];
    robot3dof_coordinator_t c;
    robot3dof_io_t io;
    const float tgt_sync[3] = {0.3f, 0.1f, 0.0f};
    const float tgt_lower_than_cur[3] = {0.3f, 0.08f, 0.0f};
    const float tgt_second_lift[3] = {0.5f, 0.20f, 0.0f};
    uint32_t now, t;
    bool j2_saw_holding = false;
    bool j1_saw_settle = false;
    float j2_min_desired_omega = 1e9f;
    float j2_min_reference = 1e9f;

    /* Helper setup: J1 baseline (settle->DONE, reverse_pwm_inhibit=true),
     * J2 lift-only from q2=0 lower stop with counterbalanced gravity (-0.015 PWM),
     * HOLDING, reverse_pwm_inhibit=false (motion direction != actuator torque sign!),
     * J3 stays strictly disabled (not in active_mask). */
    sim_plant_init(&plant);
    plant.gravity_bias_pwm[1] = -0.015;
    plant.has_lower_stop[1] = true;
    make_sim_unlocked_params(params, &plant);
    params[0].reverse_pwm_inhibit = true;
    params[0].hold_on_complete = false;
    params[0].terminal_pwm_off_allowed = true;

    params[1].lift_only = true;
    params[1].hold_on_complete = true;
    params[1].terminal_pwm_off_allowed = false;
    params[1].reverse_pwm_inhibit = false; /* torque window stays [-15%, +15%]! */
    params[1].min_angle_rad = 0.0f;
    params[1].max_angle_rad = 0.25f;
    params[1].hold_timeout_ms = R3D_J2_DEFAULT_HOLD_MS;
    params[1].travel_limit = 500U;
    params[1].position_limit = 500U;

    /* Keep J3 gravity-locked on purpose to verify J3 is never enabled when mask=0x03! */
    robot3dof_default_joint_params(R3D_J3, &params[2]);

    io = make_io(&plant);
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);

    /* Case A: Synchronized J1 +0.3 rad, J2 +0.1 rad lift-only, J3 disabled (mask=0x03) */
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_sync, 8000U, 2U, true));
    assert(c.sync_plan.duration_ms == 1055U); /* J1 (+0.3 rad) dominates, J2 (+0.1 rad) time-scaled */
    assert(fabsf(c.sync_plan.time_scale[0] - 1.0f) < 1e-5f);
    assert(c.sync_plan.time_scale[1] > 0.0f && c.sync_plan.time_scale[1] < 1.0f);
    assert(!c.joints[1].params.reverse_pwm_inhibit);

    for (t = 0; t < 6000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        if (c.joints[0].state == R3D_STATE_SETTLE) j1_saw_settle = true;
        if (c.joints[1].state == R3D_STATE_HOLDING) j2_saw_holding = true;
        if (c.joints[1].state == R3D_STATE_TRACKING ||
            c.joints[1].state == R3D_STATE_TERMINAL ||
            c.joints[1].state == R3D_STATE_HOLDING) {
            if (c.joints[1].desired.omega < j2_min_desired_omega)
                j2_min_desired_omega = c.joints[1].desired.omega;
            if (c.joints[1].reference < j2_min_reference)
                j2_min_reference = c.joints[1].reference;
            assert(c.joints[1].desired.omega >= -1e-6f);
            assert(c.joints[1].reference >= -1e-6f);
        }
        assert(fabsf(c.joints[0].applied) <= 0.15f + 1e-6f);
        assert(fabsf(c.joints[1].applied) <= 0.15f + 1e-6f);
        assert(c.joints[2].applied == 0.0f);
        sim_step_1ms(&plant);
        now++;
    }
    assert(j1_saw_settle);
    assert(j2_saw_holding);
    assert(j2_min_desired_omega >= 0.0f);
    assert(j2_min_reference >= 0.0f);
    assert(c.joints[0].state == R3D_STATE_DONE);
    assert(c.joints[1].state == R3D_STATE_DONE);
    assert(c.joints[2].state == R3D_STATE_ENCODER_ONLY);
    assert(fabsf(c.joints[0].filter.q - 0.3f) <= 0.01f);
    assert(fabsf(c.joints[1].filter.q - 0.1f) <= 0.01f);
    assert(plant.enable_calls[2] == 0U && plant.write_calls[2] == 0U);

    /* Case B: Check target against CURRENT J2 position (~0.10 rad), NOT just target > 0!
     * Target 0.08 rad is > 0, yet lower than current q2 (~0.10) -> MUST be rejected! */
    assert(robot3dof_joint_current_angle_rad(&c.joints[1]) > 0.09f);
    c.mode = R3D_MODE_IDLE;
    c.used = false;
    c.heartbeat_ms = now;
    assert(!robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_lower_than_cur, 8000U, 0U, true));
    assert(c.last_reject_detail == R3D_REJECT_DIRECTION_FORBIDDEN);

    /* Subsequent upward lift from current q2 (~0.10 rad) -> 0.20 rad (J1 0.30 -> 0.50) succeeds! */
    plant.gravity_bias_pwm[1] = 0.0; /* hold rest position cleanly while arming next segment */
    c.heartbeat_ms = now;
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_second_lift, 8000U, 0U, true));
    plant.gravity_bias_pwm[1] = -0.015;
    for (t = 0; t < 6000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        if (c.joints[1].state == R3D_STATE_TRACKING ||
            c.joints[1].state == R3D_STATE_TERMINAL ||
            c.joints[1].state == R3D_STATE_HOLDING) {
            assert(c.joints[1].desired.omega >= -1e-6f);
            assert(c.joints[1].reference >= -1e-6f);
        }
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.joints[0].state == R3D_STATE_DONE && c.joints[1].state == R3D_STATE_DONE);
    assert(fabsf(c.joints[0].filter.q - 0.5f) <= 0.01f);
    assert(fabsf(c.joints[1].filter.q - 0.20f) <= 0.01f);
    assert(plant.enable_calls[2] == 0U && plant.write_calls[2] == 0U);

    /* Case C: Unresponsive J2 encoder (locked_encoder[1]=true) -> J2 NO_COUNTS + coordinated stop on J1 & J3 */
    sim_plant_init(&plant);
    plant.locked_encoder[1] = true;
    plant.has_lower_stop[1] = true;
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_sync, 8000U, 0U, true));
    for (t = 0; t < 2000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.fault_joint == R3D_J2);
    assert(c.fault_reason == R3D_REASON_NO_COUNTS);
    assert(c.joints[1].state == R3D_STATE_FAULT);
    assert(c.joints[0].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[2].state == R3D_STATE_COORDINATED_STOP);
    assert(!plant.enabled[0] && !plant.enabled[1] && !plant.enabled[2]);
    assert(plant.enable_calls[2] == 0U && plant.write_calls[2] == 0U);

    /* Case D: Fault on J1 (unresponsive J1 encoder) during J1+J2 sync -> coordinated stop on J2 & J3 */
    sim_plant_init(&plant);
    plant.locked_encoder[0] = true;
    plant.gravity_bias_pwm[1] = -0.05;
    plant.has_lower_stop[1] = true;
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_sync, 8000U, 0U, true));
    for (t = 0; t < 2000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.fault_joint == R3D_J1);
    assert(c.fault_reason == R3D_REASON_NO_COUNTS);
    assert(c.joints[0].state == R3D_STATE_FAULT);
    assert(c.joints[1].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[2].state == R3D_STATE_COORDINATED_STOP);
    assert(!plant.enabled[0] && !plant.enabled[1] && !plant.enabled[2]);
    assert(plant.enable_calls[2] == 0U && plant.write_calls[2] == 0U);

    /* Case E: Heavy uncompensated static gravity (-0.05 PWM) on slow time-scaled J2 start ->
     * honest NO_COUNTS (150 ms) fault on J2 and immediate coordinated stop on J1 & J3! */
    sim_plant_init(&plant);
    plant.gravity_bias_pwm[1] = -0.05;
    plant.has_lower_stop[1] = true;
    robot3dof_coordinator_init(&c, &io, params);
    now = 100U;
    prime_coordinator(&c, &now);
    assert(robot3dof_coordinator_arm_sync(&c, now, 0x03U, tgt_sync, 8000U, 0U, true));
    for (t = 0; t < 2000U && !robot3dof_coordinator_is_terminal(&c); ++t) {
        if (t % 50U == 0U) c.heartbeat_ms = now;
        robot3dof_coordinator_step(&c, now, true, true, NULL);
        sim_step_1ms(&plant);
        now++;
    }
    assert(c.fault_joint == R3D_J2);
    assert(c.fault_reason == R3D_REASON_NO_COUNTS);
    assert(c.joints[0].state == R3D_STATE_COORDINATED_STOP);
    assert(c.joints[2].state == R3D_STATE_COORDINATED_STOP);
    assert(!plant.enabled[0] && !plant.enabled[1] && !plant.enabled[2]);
}

int main(void)
{
    test_encoder_only_and_16bit_wraparound();
    test_gravity_lock_and_sign_rejection();
    test_single_joint_isolation();
    test_synchronized_3dof_and_mixed_zero();
    test_coordinated_stop_and_faults();
    test_robustness_mismatch_stiction_load();
    test_j2_lift_only_bounds_holding_and_polarity();
    test_j1_j2_sync_lift_only_b3();
    printf("test_robot3dof_control: PASS\n");
    return 0;
}
