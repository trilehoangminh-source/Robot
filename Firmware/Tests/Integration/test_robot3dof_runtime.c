/* Execute actual Robot3DOF bench runtime, command decoder/parser/cache, and real MDD3A
 * against peripheral/scheduler mocks. Verifies encoder-only, J1 S-curve + FF, J2/J3 gravity lock,
 * trace dump, diagnostics, and STOP/PB7/heartbeat safety guards. */
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "FreeRTOS.h"
#include "bsp_timer.h"
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_timebase.h"
#include "bsp_pwm.h"
#include "communication_task.h"
#include "robot3dof_bench_runtime.h"

test_debug_t test_debug;
test_dwt_t test_dwt;
static jmp_buf done;
static communication_task_t comm;
static uint32_t now, token;
static unsigned scenario, pongs, nacks, acks, probe_replies, telemetry_frames, diag_frames, trace_meta_frames, trace_rows, enc_diag_frames;
static uint8_t last_nack_cmd, last_nack_code, last_probe_lock_mask, last_probe_hw_val, last_enc_pin_mask;
static uint8_t last_mode, last_fault_joint, last_fault_reason, last_j_state[3];
static uint8_t last_diag_reject_cmd, last_diag_reject_detail;
static uint16_t last_diag_reject_hb_age;
static int32_t last_j_acc[3];
static uint32_t trace_count;
static uint32_t raw_enc[3];
static unsigned motor_enables[3], motor_writes[3], motor_disables[3];
static float motor_legs[3][2];
static bool pb7_high = true;
static double plant_theta, plant_omega;
static bsp_timer_control_callback_t timer_cb;

static bsp_status_t write_wire(const uint8_t *p, uint16_t n)
{
    frame_t f;
    unsigned i;
    assert(frame_decode(p, n, &f) == FRAME_OK);
    if (f.id == COMM_MSG_PONG) pongs++;
    if (f.id == COMM_MSG_ACK) acks++;
    if (f.id == COMM_MSG_NACK) {
        nacks++;
        last_nack_cmd = f.payload[0];
        last_nack_code = f.payload[1];
    }
    if (f.id == R3D_MSG_PROBE_REPLY) {
        assert(f.length == 36U && memcmp(f.payload, "3DFB1", 5U) == 0);
        token = protocol_u32(f.payload + 5);
        assert(f.payload[9] == 3U);
        last_probe_hw_val = f.payload[10];
        last_probe_lock_mask = f.payload[11];
        probe_replies++;
    }
    if (f.id == R3D_MSG_TELEMETRY) {
        assert(f.length == 124U);
        assert(f.payload[11] == 0U); /* hardware_validated MUST stay 0 */
        last_mode = f.payload[4];
        last_fault_joint = f.payload[6];
        last_fault_reason = f.payload[7];
        for (i = 0; i < 3U; ++i) {
            const uint8_t *jp = f.payload + 16U + 36U * i;
            last_j_acc[i] = (int32_t)protocol_u32(jp + 4);
            last_j_state[i] = jp[10];
        }
        telemetry_frames++;
    }
    if (f.id == R3D_MSG_DIAGNOSTICS) {
        assert(f.length == 128U);
        assert(f.payload[7] == 0U); /* hardware_validated MUST stay 0 */
        last_diag_reject_cmd = f.payload[124];
        last_diag_reject_detail = f.payload[125];
        last_diag_reject_hb_age = protocol_u16(f.payload + 126);
        diag_frames++;
    }
    if (f.id == R3D_MSG_TRACE_META) {
        assert(f.length == 36U);
        trace_count = protocol_u32(f.payload);
        assert(protocol_u32(f.payload + 4) == R3D_TRACE_CAPACITY);
        trace_meta_frames++;
    }
    if (f.id == R3D_MSG_TRACE_SAMPLE) {
        assert(f.length == 70U);
        trace_rows++;
    }
    if (f.id == R3D_MSG_ENCODER_DIAG) {
        assert(f.length == 18U);
        last_enc_pin_mask = f.payload[12];
        enc_diag_frames++;
    }
    return BSP_OK;
}

static bsp_status_t ok_fn(void) { return BSP_OK; }

static void send_frame(const frame_t *f)
{
    uint8_t wire[136];
    size_t n;
    assert(frame_encode(f, wire, sizeof wire, &n) == FRAME_OK);
    assert(communication_feed(&comm, wire, n, now));
    communication_poll(&comm, now, false, false, false);
}

static void send_simple(uint8_t id, uint8_t seq)
{
    frame_t f = {0};
    f.id = id;
    f.seq = seq;
    send_frame(&f);
}

static void send_token_cmd(uint8_t id, uint8_t seq)
{
    frame_t f = {0};
    f.id = id;
    f.seq = seq;
    f.length = 4U;
    protocol_put_u32(f.payload, token);
    send_frame(&f);
}

static void send_encoder_only(uint8_t seq, uint32_t duration_ms, uint8_t window)
{
    frame_t f = {0};
    f.id = R3D_CMD_ENCODER_ONLY;
    f.seq = seq;
    f.length = 9U;
    protocol_put_u32(f.payload, token);
    protocol_put_u32(f.payload + 4, duration_ms);
    f.payload[8] = window;
    send_frame(&f);
}

static void send_single_scurve(uint8_t seq, uint8_t joint_id, int8_t sign, float target)
{
    frame_t f = {0};
    f.id = R3D_CMD_SINGLE_SCURVE;
    f.seq = seq;
    f.length = 62U;
    protocol_put_u32(f.payload + 0, token);
    f.payload[4] = joint_id;
    f.payload[5] = 1U; /* model_ff enabled */
    f.payload[6] = 1U; /* startup trace */
    f.payload[7] = (uint8_t)sign;
    assert(protocol_put_float(f.payload + 8, target));
    assert(protocol_put_float(f.payload + 12, R3D_DEFAULT_CRUISE_VEL));
    assert(protocol_put_float(f.payload + 16, R3D_DEFAULT_PROFILE_ACCEL));
    assert(protocol_put_float(f.payload + 20, R3D_DEFAULT_PROFILE_JERK));
    assert(protocol_put_float(f.payload + 24, R3D_DEFAULT_POS_KP));
    assert(protocol_put_float(f.payload + 28, R3D_DEFAULT_VEL_KP));
    assert(protocol_put_float(f.payload + 32, R3D_DEFAULT_VEL_KI));
    assert(protocol_put_float(f.payload + 36, R3D_DEFAULT_VEL_LIMIT));
    assert(protocol_put_float(f.payload + 40, R3D_DEFAULT_ACCEL_LIMIT));
    assert(protocol_put_float(f.payload + 44, R3D_DEFAULT_PWM_LIMIT));
    assert(protocol_put_float(f.payload + 48, R3D_DEFAULT_POS_TOL));
    assert(protocol_put_float(f.payload + 52, R3D_DEFAULT_ARRIVAL_VEL));
    protocol_put_u16(f.payload + 56, 800U);
    protocol_put_u16(f.payload + 58, 800U);
    protocol_put_u16(f.payload + 60, 8000U);
    send_frame(&f);
}

static void send_multi_sync(uint8_t seq, uint8_t mask)
{
    frame_t f = {0};
    unsigned i;
    f.id = R3D_CMD_MULTI_SYNC;
    f.seq = seq;
    f.length = 80U;
    protocol_put_u32(f.payload + 0, token);
    f.payload[4] = mask;
    f.payload[5] = 1U;
    f.payload[6] = 0U;
    f.payload[7] = (uint8_t)(int8_t)-1;
    f.payload[8] = (uint8_t)(int8_t)1;
    f.payload[9] = (uint8_t)(int8_t)1;
    assert(protocol_put_float(f.payload + 10, 0.3f));
    assert(protocol_put_float(f.payload + 14, 0.2f));
    assert(protocol_put_float(f.payload + 18, -0.2f));
    assert(protocol_put_float(f.payload + 22, R3D_DEFAULT_CRUISE_VEL));
    assert(protocol_put_float(f.payload + 26, R3D_DEFAULT_PROFILE_ACCEL));
    assert(protocol_put_float(f.payload + 30, R3D_DEFAULT_PROFILE_JERK));
    assert(protocol_put_float(f.payload + 34, R3D_DEFAULT_POS_KP));
    assert(protocol_put_float(f.payload + 38, R3D_DEFAULT_VEL_KP));
    assert(protocol_put_float(f.payload + 42, R3D_DEFAULT_VEL_KI));
    assert(protocol_put_float(f.payload + 46, R3D_DEFAULT_VEL_LIMIT));
    assert(protocol_put_float(f.payload + 50, R3D_DEFAULT_ACCEL_LIMIT));
    assert(protocol_put_float(f.payload + 54, R3D_DEFAULT_PWM_LIMIT));
    assert(protocol_put_float(f.payload + 58, R3D_DEFAULT_POS_TOL));
    assert(protocol_put_float(f.payload + 62, R3D_DEFAULT_ARRIVAL_VEL));
    for (i = 0; i < 3U; ++i) {
        protocol_put_u16(f.payload + 66U + 2U * i, 800U);
        protocol_put_u16(f.payload + 72U + 2U * i, 800U);
    }
    protocol_put_u16(f.payload + 78, 8000U);
    send_frame(&f);
}

/* Peripheral & FreeRTOS mocks */
unsigned HAL_GPIO_ReadPin(unsigned port, unsigned pin)
{
    (void)port; (void)pin;
    return pb7_high ? GPIO_PIN_SET : 0U;
}
bsp_status_t bsp_gpio_read_limit_raw(uint8_t joint, bool *pin_high)
{
    if (joint >= 3U || !pin_high) return BSP_INVALID_ARGUMENT;
    *pin_high = (joint != 1U);
    return BSP_OK;
}
uint32_t bsp_timebase_now_ms(void) { return now; }
uint32_t bsp_timebase_elapsed_since_ms(uint32_t start) { return now - start; }
void bsp_uart_get_status(bsp_uart_status_t *s) { memset(s, 0, sizeof *s); s->rx_active = true; }
bsp_status_t bsp_pwm_stop_servo(void) { return BSP_OK; }
bsp_status_t bsp_pwm_start_motor(uint8_t j) { assert(j < 3U); motor_enables[j]++; return BSP_OK; }
bsp_status_t bsp_pwm_stop_motor(uint8_t j) { assert(j < 3U); motor_disables[j]++; motor_legs[j][0] = motor_legs[j][1] = 0.0f; return BSP_OK; }
bsp_status_t bsp_pwm_set_motor_leg(uint8_t j, bsp_pwm_leg_t leg, float d)
{
    assert(j < 3U);
    motor_writes[j]++;
    motor_legs[j][leg == BSP_PWM_LEG_A ? 0 : 1] = d;
    return BSP_OK;
}
bsp_status_t bsp_encoder_start(uint8_t j) { assert(j < 3U); return BSP_OK; }
bsp_status_t bsp_encoder_read_raw(uint8_t j, uint32_t *r)
{
    assert(j < 3U);
    *r = raw_enc[j] & (j == 0U ? 0xFFFFFFFFU : 0xFFFFU);
    return BSP_OK;
}
bsp_status_t bsp_timer_start_control(osThreadId_t t, bsp_timer_control_callback_t cb, void *c)
{
    (void)t; (void)c;
    timer_cb = cb;
    return BSP_OK;
}
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (TaskHandle_t)1; }
void vTaskSuspend(TaskHandle_t t) { (void)t; longjmp(done, 2); }
void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *w) { (void)t; *w = pdFALSE; }

uint32_t ulTaskNotifyTake(BaseType_t clear, uint32_t wait)
{
    (void)clear; (void)wait;
    now++;
    test_dwt.CYCCNT += 168000U;
    if (timer_cb) timer_cb(NULL);
    communication_poll(&comm, now, false, false, false);
    if (scenario == 5U) {
        /* Scenario 5: Reproduces exact real-hardware NACK 0x73 0x04 bug:
         * single heartbeat at 20 ms, then 2500 ms wait for user prompt, then 0x73 without fresh HB! */
        if (now == 20U) send_simple(COMM_CMD_HEARTBEAT, 0U);
    } else if (scenario == 6U) {
        /* Scenario 6: Fixed Host sequence: 2500 ms wait at user prompt with NO HB,
         * then fresh HB at 2520 ms right after user confirmation, then 0x73 at 2540 ms + 50 ms HB. */
        if (now == 2520U || (now > 2540U && now % 50U == 0U))
            send_simple(COMM_CMD_HEARTBEAT, 0U);
    } else if ((now == 5U || now % 50U == 0U) && !(scenario == 4U && now > 800U)) {
        send_simple(COMM_CMD_HEARTBEAT, 0U);
    }

    if (now == 10U) send_simple(COMM_CMD_PING, 0U);
    if (now == 15U) send_simple(R3D_CMD_PROBE, 1U);

    if (scenario == 0U) {
        /* Scenario 0: Encoder-only all 3 joints + 16-bit wrap + diagnostics + trace dump */
        if (now == 20U) send_encoder_only(2U, 1000U, 1U);
        if (now > 25U && now <= 125U) {
            raw_enc[0] += 1U;
            raw_enc[1] = (raw_enc[1] + 2U) & 0xFFFFU;
            raw_enc[2] = (raw_enc[2] - 2U) & 0xFFFFU;
        }
        if (now == 1100U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 3U);
        if (now == 1110U) send_token_cmd(R3D_CMD_TRACE_META, 4U);
        if (now == 1120U) {
            frame_t f = {0};
            f.id = R3D_CMD_TRACE_READ; f.seq = 5U; f.length = 6U;
            protocol_put_u32(f.payload, token); protocol_put_u16(f.payload + 4, 0U);
            send_frame(&f);
        }
        if (now == 1135U) longjmp(done, 1);
    } else if (scenario == 1U) {
        /* Scenario 1: Hardware gravity lock MUST reject J2, J3, and multi-joint containing J2/J3 */
        if (now == 20U) send_single_scurve(2U, R3D_J2, 1, 0.3f);
        if (now == 30U) send_single_scurve(3U, R3D_J3, 1, 0.3f);
        if (now == 40U) send_multi_sync(4U, 0x07U);
        if (now == 50U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 5U);
        if (now == 65U) longjmp(done, 1);
    } else if (scenario == 2U) {
        /* Scenario 2: Single-joint J1 S-curve + FF succeeds while J2/J3 stay strictly disabled */
        if (now == 20U) send_single_scurve(2U, R3D_J1, -1, 0.3f);
        {
            double u = (double)motor_legs[0][0] - (double)motor_legs[0][1];
            double alpha = (R3D_DEFAULT_MODEL_K * u - plant_omega) / R3D_DEFAULT_MODEL_TAU;
            plant_omega += alpha * 0.001;
            plant_theta += plant_omega * 0.001;
            raw_enc[0] = (uint32_t)(int64_t)llround(-plant_theta * 7445.0 / 6.2831853071795864769);
        }
        if (now == 3500U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 3U);
        if (now == 3520U) send_token_cmd(R3D_CMD_TRACE_META, 4U);
        if (now == 3550U) longjmp(done, 1);
    } else if (scenario == 3U) {
        /* Scenario 3: PB7 loss triggers immediate interlock stop on all 3 joints */
        if (now == 20U) send_single_scurve(2U, R3D_J1, -1, 0.3f);
        if (now == 750U) pb7_high = false;
        if (now == 820U) longjmp(done, 1);
    } else if (scenario == 4U) {
        /* Scenario 4: Heartbeat timeout during active motion triggers coordinated stop */
        if (now == 20U) send_single_scurve(2U, R3D_J1, -1, 0.3f);
        {
            double u = (double)motor_legs[0][0] - (double)motor_legs[0][1];
            double alpha = (R3D_DEFAULT_MODEL_K * u - plant_omega) / R3D_DEFAULT_MODEL_TAU;
            plant_omega += alpha * 0.001;
            plant_theta += plant_omega * 0.001;
            raw_enc[0] = (uint32_t)(int64_t)llround(-plant_theta * 7445.0 / 6.2831853071795864769);
        }
        if (now == 1450U) longjmp(done, 1);
    } else if (scenario == 5U) {
        if (now == 2520U) send_encoder_only(2U, 1000U, 1U);
        if (now == 2530U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 3U);
        if (now == 2550U) longjmp(done, 1);
    } else if (scenario == 6U) {
        if (now == 2540U) send_encoder_only(2U, 1000U, 1U);
        if (now > 2550U && now <= 2650U) {
            raw_enc[0] += 1U;
            raw_enc[1] = (raw_enc[1] + 2U) & 0xFFFFU;
            raw_enc[2] = (raw_enc[2] - 2U) & 0xFFFFU;
        }
        if (now == 3600U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 3U);
        if (now == 3620U) longjmp(done, 1);
    } else if (scenario == 7U) {
        /* Scenario 7: Zero-PWM encoder pin diag (0x79->0xB9) + J2 polarity pulse blocked by gravity lock */
        if (now == 20U) send_token_cmd(R3D_CMD_ENCODER_DIAG, 2U);
        if (now == 30U) {
            frame_t f = {0};
            f.id = R3D_CMD_POLARITY_PULSE; f.seq = 3U; f.length = 13U;
            protocol_put_u32(f.payload, token);
            f.payload[4] = R3D_J2;
            assert(protocol_put_float(f.payload + 5, 0.10f));
            protocol_put_u16(f.payload + 9, 120U);
            protocol_put_u16(f.payload + 11, 120U);
            send_frame(&f);
        }
        if (now == 40U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 4U);
        if (now == 55U) longjmp(done, 1);
    } else if (scenario == 8U) {
        /* Scenario 8 (3DOF-B3): Hardware runtime MUST reject synchronized J1+J2 (+0.3, +0.1, 0)
         * and downward J2 (+0.3, -0.1, 0) while J2/J3 gravity lock is active, with zero actuation. */
        if (now == 20U) {
            frame_t f = {0};
            unsigned i;
            f.id = R3D_CMD_MULTI_SYNC; f.seq = 2U; f.length = 80U;
            protocol_put_u32(f.payload + 0, token);
            f.payload[4] = 0x03U; /* J1 + J2, J3 disabled */
            f.payload[5] = 1U; f.payload[6] = 1U;
            f.payload[7] = (uint8_t)(int8_t)-1;
            f.payload[8] = (uint8_t)(int8_t)1;
            f.payload[9] = 0U;
            assert(protocol_put_float(f.payload + 10, 0.3f));
            assert(protocol_put_float(f.payload + 14, -0.1f)); /* downward J2 forbidden */
            assert(protocol_put_float(f.payload + 18, 0.0f));
            assert(protocol_put_float(f.payload + 22, R3D_DEFAULT_CRUISE_VEL));
            assert(protocol_put_float(f.payload + 26, R3D_DEFAULT_PROFILE_ACCEL));
            assert(protocol_put_float(f.payload + 30, R3D_DEFAULT_PROFILE_JERK));
            assert(protocol_put_float(f.payload + 34, R3D_DEFAULT_POS_KP));
            assert(protocol_put_float(f.payload + 38, R3D_DEFAULT_VEL_KP));
            assert(protocol_put_float(f.payload + 42, R3D_DEFAULT_VEL_KI));
            assert(protocol_put_float(f.payload + 46, R3D_DEFAULT_VEL_LIMIT));
            assert(protocol_put_float(f.payload + 50, R3D_DEFAULT_ACCEL_LIMIT));
            assert(protocol_put_float(f.payload + 54, R3D_DEFAULT_PWM_LIMIT));
            assert(protocol_put_float(f.payload + 58, R3D_DEFAULT_POS_TOL));
            assert(protocol_put_float(f.payload + 62, R3D_DEFAULT_ARRIVAL_VEL));
            for (i = 0; i < 3U; ++i) {
                protocol_put_u16(f.payload + 66U + 2U * i, 500U);
                protocol_put_u16(f.payload + 72U + 2U * i, 500U);
            }
            protocol_put_u16(f.payload + 78, 8000U);
            send_frame(&f);
        }
        if (now == 30U) {
            frame_t f = {0};
            unsigned i;
            f.id = R3D_CMD_MULTI_SYNC; f.seq = 3U; f.length = 80U;
            protocol_put_u32(f.payload + 0, token);
            f.payload[4] = 0x03U; /* J1 + J2, J3 disabled */
            f.payload[5] = 1U; f.payload[6] = 1U;
            f.payload[7] = (uint8_t)(int8_t)-1;
            f.payload[8] = (uint8_t)(int8_t)1;
            f.payload[9] = 0U;
            assert(protocol_put_float(f.payload + 10, 0.3f));
            assert(protocol_put_float(f.payload + 14, 0.1f)); /* valid lift-only, still gravity-locked */
            assert(protocol_put_float(f.payload + 18, 0.0f));
            assert(protocol_put_float(f.payload + 22, R3D_DEFAULT_CRUISE_VEL));
            assert(protocol_put_float(f.payload + 26, R3D_DEFAULT_PROFILE_ACCEL));
            assert(protocol_put_float(f.payload + 30, R3D_DEFAULT_PROFILE_JERK));
            assert(protocol_put_float(f.payload + 34, R3D_DEFAULT_POS_KP));
            assert(protocol_put_float(f.payload + 38, R3D_DEFAULT_VEL_KP));
            assert(protocol_put_float(f.payload + 42, R3D_DEFAULT_VEL_KI));
            assert(protocol_put_float(f.payload + 46, R3D_DEFAULT_VEL_LIMIT));
            assert(protocol_put_float(f.payload + 50, R3D_DEFAULT_ACCEL_LIMIT));
            assert(protocol_put_float(f.payload + 54, R3D_DEFAULT_PWM_LIMIT));
            assert(protocol_put_float(f.payload + 58, R3D_DEFAULT_POS_TOL));
            assert(protocol_put_float(f.payload + 62, R3D_DEFAULT_ARRIVAL_VEL));
            for (i = 0; i < 3U; ++i) {
                protocol_put_u16(f.payload + 66U + 2U * i, 500U);
                protocol_put_u16(f.payload + 72U + 2U * i, 500U);
            }
            protocol_put_u16(f.payload + 78, 8000U);
            send_frame(&f);
        }
        if (now == 40U) send_token_cmd(R3D_CMD_GET_DIAGNOSTICS, 4U);
        if (now == 55U) longjmp(done, 1);
    }
    return 1U;
}

int main(int argc, char **argv)
{
    const communication_io_t io = {write_wire, ok_fn, ok_fn};
    assert(argc == 2);
    scenario = (unsigned)atoi(argv[1]);
    raw_enc[0] = 0xFFFFFFF0U;
    raw_enc[1] = 65500U;
    raw_enc[2] = 20U;
    shared_data_initialize();
    assert(communication_initialize(&comm, &io));

    if (setjmp(done) == 0)
        robot3dof_bench_run();

    assert(pongs == 1U && probe_replies == 1U);
    assert(last_probe_hw_val == 0U);
    assert(last_probe_lock_mask == 0x06U); /* J2 & J3 locked on hardware */

    if (scenario == 0U) {
        assert(acks == 1U && nacks == 0U);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
        assert(last_j_state[0] == R3D_STATE_DONE && last_j_state[1] == R3D_STATE_DONE && last_j_state[2] == R3D_STATE_DONE);
        assert(last_j_acc[0] == 100 && last_j_acc[1] == 200 && last_j_acc[2] == -200);
        assert(diag_frames == 1U && trace_meta_frames == 1U && trace_rows == 1U);
        assert(trace_count == R3D_TRACE_CAPACITY);
    } else if (scenario == 1U) {
        assert(nacks == 3U && acks == 0U);
        assert(last_nack_code == NACK_STATE);
        assert(diag_frames == 1U && last_diag_reject_detail == R3D_REJECT_GRAVITY_LOCK);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
    } else if (scenario == 2U) {
        assert(acks == 1U && nacks == 0U);
        assert(motor_enables[0] == 1U && motor_enables[1] == 0U && motor_enables[2] == 0U);
        assert(last_j_state[0] == R3D_STATE_DONE);
        assert(last_j_state[1] == R3D_STATE_ENCODER_ONLY && last_j_state[2] == R3D_STATE_ENCODER_ONLY);
        assert(diag_frames == 1U && trace_meta_frames == 1U);
        assert(fabs(plant_theta - 0.3) <= 0.01);
    } else if (scenario == 3U) {
        assert(last_fault_reason == R3D_REASON_INTERLOCK);
        assert(last_j_state[0] == R3D_STATE_FAULT);
    } else if (scenario == 4U) {
        assert(last_fault_reason == R3D_REASON_HEARTBEAT);
        assert(last_j_state[0] == R3D_STATE_FAULT);
    } else if (scenario == 5U) {
        /* Exact reproduction of NACK 0x73 0x04 caused by stale heartbeat after >500 ms prompt wait! */
        assert(acks == 0U && nacks == 1U);
        assert(last_nack_cmd == R3D_CMD_ENCODER_ONLY && last_nack_code == NACK_STATE);
        assert(diag_frames == 1U);
        assert(last_diag_reject_cmd == R3D_CMD_ENCODER_ONLY);
        assert(last_diag_reject_detail == R3D_REJECT_HEARTBEAT_STALE);
        assert(last_diag_reject_hb_age >= 2499U);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
    } else if (scenario == 6U) {
        /* Fixed sequence: 2500 ms prompt wait + post-confirmation fresh HB -> Encoder-only PASS! */
        assert(acks == 1U && nacks == 0U);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
        assert(last_j_state[0] == R3D_STATE_DONE && last_j_state[1] == R3D_STATE_DONE && last_j_state[2] == R3D_STATE_DONE);
        assert(last_j_acc[0] == 100 && last_j_acc[1] == 200 && last_j_acc[2] == -200);
        assert(diag_frames == 1U && last_diag_reject_detail == R3D_REJECT_NONE);
    } else if (scenario == 7U) {
        assert(enc_diag_frames == 1U && last_enc_pin_mask == 0x3FU);
        assert(nacks == 1U && last_nack_cmd == R3D_CMD_POLARITY_PULSE && last_nack_code == NACK_STATE);
        assert(diag_frames == 1U && last_diag_reject_detail == R3D_REJECT_GRAVITY_LOCK);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
    } else if (scenario == 8U) {
        assert(acks == 0U && nacks == 2U);
        assert(last_nack_cmd == R3D_CMD_MULTI_SYNC && last_nack_code == NACK_STATE);
        assert(diag_frames == 1U && last_diag_reject_detail == R3D_REJECT_GRAVITY_LOCK);
        assert(motor_enables[0] == 0U && motor_enables[1] == 0U && motor_enables[2] == 0U);
        assert(motor_writes[0] == 0U && motor_writes[1] == 0U && motor_writes[2] == 0U);
    }
    printf("test_robot3dof_runtime scenario %u: PASS\n", scenario);
    return 0;
}
