#include "robot3dof_bench_runtime.h"
#include "robot3dof_coordinator.h"
#include <string.h>

#if ROBOT_3DOF_BENCH_ENABLED && (!defined(TASKS_HOST_TEST) || defined(ROBOT_3DOF_RUNTIME_TEST))
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp_timebase.h"
#include "bsp_timer.h"
#include "bsp_uart.h"
#include "bsp_encoder.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "mdd3a.h"
#include "shared_data.h"
#include "protocol.h"

static mdd3a_t drivers[R3D_JOINT_COUNT];
static TaskHandle_t ctrl_handle;
static volatile uint32_t isr_release_cycle;
static robot3dof_coordinator_t coord;

static uint32_t cycle_now(void) { return DWT->CYCCNT; }

static bsp_status_t hw_read_encoder(void *ctx, uint8_t joint, uint32_t *raw)
{
    (void)ctx;
    return bsp_encoder_read_raw(joint, raw);
}

static bsp_status_t hw_read_limit(void *ctx, uint8_t joint, bool *pin_high)
{
    (void)ctx;
    return bsp_gpio_read_limit_raw(joint, pin_high);
}

static bsp_status_t hw_enable_motor(void *ctx, uint8_t joint)
{
    (void)ctx;
    if (joint >= R3D_JOINT_COUNT) return BSP_INVALID_ARGUMENT;
    /* Hardware safety barrier: J2/J3 gravity-loaded joints are HARD-LOCKED in 3DOF-B1! */
    if (joint != R3D_J1) return BSP_NOT_READY;
    return mdd3a_enable(&drivers[joint], joint);
}

static bsp_status_t hw_write_pwm(void *ctx, uint8_t joint, float u, float *applied)
{
    bsp_status_t s;
    (void)ctx;
    if (joint >= R3D_JOINT_COUNT || !applied) return BSP_INVALID_ARGUMENT;
    if (joint != R3D_J1) {
        *applied = 0.0f;
        return BSP_NOT_READY;
    }
    s = mdd3a_write(&drivers[joint], joint, u);
    *applied = drivers[joint].applied;
    return s;
}

static bsp_status_t hw_disable_motor(void *ctx, uint8_t joint)
{
    (void)ctx;
    if (joint >= R3D_JOINT_COUNT) return BSP_INVALID_ARGUMENT;
    return mdd3a_disable(&drivers[joint], joint);
}

static void tim6_release(void *ctx)
{
    BaseType_t wake = pdFALSE;
    (void)ctx;
    isr_release_cycle = DWT->CYCCNT;
    vTaskNotifyGiveFromISR(ctrl_handle, &wake);
    portYIELD_FROM_ISR(wake);
}

static void reply(const command_t *c, uint8_t id, uint8_t status)
{
    frame_t f = {0};
    f.id = id;
    f.seq = c->seq;
    f.length = 2U;
    f.payload[0] = c->id;
    f.payload[1] = status;
    if (c->id == COMM_CMD_STOP)
        shared_stop_response(&f);
    else if (!shared_response_push(&f))
        shared_stop_request();
}

static void send_coherent_telemetry(const robot3dof_coordinator_t *c)
{
    frame_t f = {0};
    uint8_t limit_mask = 0U;
    unsigned i;

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (c->joints[i].limit_raw_high) limit_mask |= (uint8_t)(1U << i);
        if (c->joints[i].limit_read_ok) limit_mask |= (uint8_t)(1U << (i + 4U));
    }

    f.id = R3D_MSG_TELEMETRY;
    f.length = 124U;
    protocol_put_u32(f.payload + 0, c->now_ms);
    f.payload[4] = c->mode;
    f.payload[5] = c->active_mask;
    f.payload[6] = c->fault_joint;
    f.payload[7] = c->fault_reason;
    f.payload[8] = limit_mask;
    f.payload[9] = robot3dof_coordinator_lock_mask(c); /* bit 7 stays 0 = hardware_validated false */
    f.payload[10] = c->dominant_phase;
    f.payload[11] = R3D_HARDWARE_VALIDATED;
    protocol_put_u32(f.payload + 12, c->total_cycles);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        const robot3dof_joint_t *j = &c->joints[i];
        uint8_t *p = f.payload + 16U + 36U * i;
        int64_t acc = j->accumulated;
        if (acc > INT32_MAX) acc = INT32_MAX;
        if (acc < INT32_MIN) acc = INT32_MIN;
        protocol_put_u32(p + 0, j->raw);
        protocol_put_u32(p + 4, (uint32_t)(int32_t)acc);
        protocol_put_u16(p + 8, (uint16_t)(int16_t)j->delta);
        p[10] = j->state;
        p[11] = j->reason;
        (void)protocol_put_float(p + 12, j->filter.initialized ? j->filter.q : 0.0f);
        (void)protocol_put_float(p + 16, j->filter.initialized ? j->filter.w : 0.0f);
        (void)protocol_put_float(p + 20, j->reference);
        (void)protocol_put_float(p + 24, j->applied);
        (void)protocol_put_float(p + 28, j->u_ff);
        protocol_put_u32(p + 32, j->flags);
    }

    if (!shared_response_push(&f))
        shared_stop_request();
}

static void send_diagnostics(const command_t *cmd, robot3dof_coordinator_t *c)
{
    frame_t f = {0};
    unsigned i;
    uint8_t limit_mask = 0U;

    /* Sample stack high-water mark & minimum free heap only on explicit diagnostic query
     * when not inside active motion, avoiding scan latency during 1 kHz control. */
#if !defined(ROBOT_3DOF_RUNTIME_TEST)
    if (robot3dof_coordinator_is_terminal(c) || c->mode == R3D_MODE_IDLE || c->mode == R3D_MODE_ENCODER_ONLY) {
        c->stack_high_water_words = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
        c->min_free_heap_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
    }
#endif

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (c->joints[i].limit_raw_high) limit_mask |= (uint8_t)(1U << i);
        if (c->joints[i].limit_read_ok) limit_mask |= (uint8_t)(1U << (i + 4U));
    }

    f.id = R3D_MSG_DIAGNOSTICS;
    f.seq = cmd->seq;
    f.length = 128U;
    f.payload[0] = c->mode;
    f.payload[1] = c->active_mask;
    f.payload[2] = c->fault_joint;
    f.payload[3] = c->fault_reason;
    f.payload[4] = c->fault_state;
    f.payload[5] = robot3dof_coordinator_lock_mask(c);
    f.payload[6] = limit_mask;
    f.payload[7] = R3D_HARDWARE_VALIDATED;

    protocol_put_u32(f.payload + 8, c->fault_ms);
    protocol_put_u32(f.payload + 12, c->total_max_cycles);
    protocol_put_u32(f.payload + 16, c->shared_max_cycles);
    protocol_put_u32(f.payload + 20, c->max_wake_latency_cycles);
    protocol_put_u32(f.payload + 24, c->max_jitter_cycles);
    protocol_put_u32(f.payload + 28, c->deadline_misses);
    protocol_put_u32(f.payload + 32, c->notification_overruns);
    protocol_put_u32(f.payload + 36, c->missed_ticks);
    protocol_put_u32(f.payload + 40, c->stack_high_water_words);
    protocol_put_u32(f.payload + 44, c->min_free_heap_bytes);
    (void)protocol_put_float(f.payload + 48, c->sync_plan.sync_total_s);
    protocol_put_u32(f.payload + 52, c->sync_plan.duration_ms);
    protocol_put_u32(f.payload + 56, c->sync_start_ms);

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        uint8_t *p = f.payload + 60U + 20U * i;
        const robot3dof_joint_t *j = &c->joints[i];
        protocol_put_u32(p + 0, j->total_max_cycles);
        protocol_put_u32(p + 4, j->est_max_cycles);
        protocol_put_u32(p + 8, j->pi_max_cycles);
        protocol_put_u32(p + 12, j->invalid_count);
        protocol_put_u32(p + 16, j->lifecycle_invalid_count);
    }
    protocol_put_u32(f.payload + 120, c->now_ms);
    f.payload[124] = c->last_reject_cmd;
    f.payload[125] = c->last_reject_detail;
    protocol_put_u16(f.payload + 126,
                     c->last_reject_hb_age_ms >= 65535U ? 65535U : (uint16_t)c->last_reject_hb_age_ms);

    if (!shared_response_push(&f))
        shared_stop_request();
}

static uint8_t hw_read_encoder_pin_mask(void)
{
#if defined(ROBOT_3DOF_RUNTIME_TEST)
    return 0x3FU;
#else
    uint8_t m = 0U;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) == GPIO_PIN_SET) m |= (1U << 0);
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_SET) m |= (1U << 1);
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) m |= (1U << 2);
    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) m |= (1U << 3);
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_12) == GPIO_PIN_SET) m |= (1U << 4);
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_13) == GPIO_PIN_SET) m |= (1U << 5);
    return m;
#endif
}

static void send_encoder_diag(const command_t *cmd, const robot3dof_coordinator_t *c)
{
    frame_t f = {0};
    uint8_t lim_pb7 = 0U;
    unsigned i;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (c->joints[i].limit_raw_high) lim_pb7 |= (uint8_t)(1U << i);
        if (c->joints[i].limit_read_ok) lim_pb7 |= (uint8_t)(1U << (i + 4U));
    }
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) lim_pb7 |= (1U << 3);
    f.id = R3D_MSG_ENCODER_DIAG;
    f.seq = cmd->seq;
    f.length = 18U;
    protocol_put_u32(f.payload + 0, c->joints[0].raw);
    protocol_put_u32(f.payload + 4, c->joints[1].raw);
    protocol_put_u32(f.payload + 8, c->joints[2].raw);
    f.payload[12] = hw_read_encoder_pin_mask();
    f.payload[13] = lim_pb7;
    protocol_put_u32(f.payload + 14, c->now_ms);
    if (!shared_response_push(&f))
        shared_stop_request();
}

static void latch_runtime_reject(robot3dof_coordinator_t *c, uint8_t cmd_id, uint8_t detail, uint32_t now_ms)
{
    c->last_reject_cmd = cmd_id;
    c->last_reject_detail = detail;
    c->last_reject_hb_age_ms = c->heartbeat_valid ? (uint32_t)(now_ms - c->heartbeat_ms) : UINT32_MAX;
}

static bool apply_motion_params(robot3dof_coordinator_t *c, const robot3dof_motion_cmd_t *m)
{
    unsigned i;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if ((m->joint_mask & (1U << i)) == 0U) continue;
        robot3dof_joint_params_t p = c->joints[i].params;
        /* Keep hardware gravity lock & hardware_validated=false immutable on target! */
        p.encoder_sign = m->encoder_sign[i];
        p.cruise_velocity = m->cruise_velocity;
        p.profile_accel = m->profile_accel;
        p.profile_jerk = m->profile_jerk;
        p.pos_kp = m->pos_kp;
        p.vel_kp = m->vel_kp;
        p.vel_ki = m->vel_ki;
        p.velocity_limit = m->velocity_limit;
        p.accel_limit = m->accel_limit;
        p.pwm_limit = m->pwm_limit;
        p.position_tolerance = m->position_tolerance;
        p.arrival_velocity = m->arrival_velocity;
        p.travel_limit = m->travel_limit[i];
        p.position_limit = m->position_limit[i];
        p.model_ff = (m->flags & 1U) != 0U;
        p.hardware_validated = false;
        if (i != R3D_J1) {
            p.gravity_loaded = true;
            p.holding_policy_verified = false;
            p.reverse_pwm_inhibit = false;
            p.terminal_pwm_off_allowed = false;
        }
        if (!robot3dof_joint_params_valid(&p, true)) {
            uint8_t detail = (p.encoder_sign != 1 && p.encoder_sign != -1) ? R3D_REJECT_SIGN_UNVERIFIED :
                             (p.gravity_loaded && !p.holding_policy_verified) ? R3D_REJECT_GRAVITY_LOCK :
                             R3D_REJECT_INVALID_PARAMS;
            latch_runtime_reject(c, R3D_CMD_SINGLE_SCURVE, detail, c->now_ms);
            return false;
        }
        c->joints[i].params = p;
    }
    return true;
}

void robot3dof_bench_run(void)
{
    static shared_snapshot_t snapshot;
    const robot3dof_io_t io = {
        NULL, hw_read_encoder, hw_read_limit, hw_enable_motor, hw_write_pwm, hw_disable_motor
    };
    uint32_t now, last_report = 0U, prev_begin = 0U, token, period;
    bool first_tick = true, probe = false, trace_dumping = false;
    unsigned i;

    memset(drivers, 0, sizeof drivers);
    robot3dof_coordinator_init(&coord, &io, NULL);
    snapshot.startup_blocked = true;
    shared_snapshot_publish(&snapshot);

    /* Ensure ALL 3 motors and servo PWM are strictly disabled before starting encoders. */
    if (bsp_pwm_stop_servo() != BSP_OK) {
        robot3dof_coordinator_stop_all(&coord, 0U, 0xFFU, R3D_REASON_DRIVER);
        vTaskSuspend(NULL);
        return;
    }
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (hw_disable_motor(NULL, (uint8_t)i) != BSP_OK) {
            robot3dof_coordinator_stop_all(&coord, 0U, (uint8_t)i, R3D_REASON_DRIVER);
            vTaskSuspend(NULL);
            return;
        }
    }
    /* Start all 3 quadrature encoders (TIM2 32-bit, TIM3 16-bit, TIM4 16-bit). */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (bsp_encoder_start((uint8_t)i) != BSP_OK) {
            robot3dof_coordinator_stop_all(&coord, 0U, (uint8_t)i, R3D_REASON_ENCODER);
            vTaskSuspend(NULL);
            return;
        }
    }

    ctrl_handle = xTaskGetCurrentTaskHandle();
    if (NVIC_GetPriority(TIM6_DAC_IRQn) != 5U ||
        NVIC_GetPriority(TIM6_DAC_IRQn) < configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY) {
        vTaskSuspend(NULL);
        return;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    period = SystemCoreClock / 1000U;

    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ||
        bsp_timer_start_control((osThreadId_t)ctrl_handle, tim6_release, NULL) != BSP_OK) {
        vTaskSuspend(NULL);
        return;
    }

#if !defined(ROBOT_3DOF_RUNTIME_TEST)
    coord.stack_high_water_words = (uint32_t)uxTaskGetStackHighWaterMark(NULL);
    coord.min_free_heap_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
#endif

    token = bsp_timebase_now_ms() ^ 0x33444F46U; /* "3DOF" */
    snapshot.startup_blocked = false;
    shared_snapshot_publish(&snapshot);

    for (;;) {
        static command_t c;
        static frame_t f;
        uint32_t n = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
        uint32_t begin = DWT->CYCCNT;
        uint32_t hb;
        bsp_uart_status_t uart;
        bool stopped = false;
        memset(&f, 0, sizeof f);

        if (n > 1U) coord.notification_overruns += (n - 1U);
        coord.wake_latency_cycles = begin - isr_release_cycle;
        if (coord.wake_latency_cycles > coord.max_wake_latency_cycles)
            coord.max_wake_latency_cycles = coord.wake_latency_cycles;
        if (!first_tick) {
            uint32_t dt_cyc = begin - prev_begin;
            coord.jitter_cycles = dt_cyc >= period ? (dt_cyc - period) : (period - dt_cyc);
            if (coord.jitter_cycles > coord.max_jitter_cycles)
                coord.max_jitter_cycles = coord.jitter_cycles;
        }
        first_tick = false;
        prev_begin = begin;

        now = bsp_timebase_now_ms();
        bsp_uart_get_status(&uart);

        if (shared_stop_command_take(&c)) {
            robot3dof_coordinator_stop_all(&coord, now, 0xFFU, R3D_REASON_USER_STOP);
            reply(&c, COMM_MSG_ACK, 0U);
            stopped = true;
        }
        if (shared_stop_take()) {
            robot3dof_coordinator_stop_all(&coord, now, 0xFFU, R3D_REASON_LINK);
            stopped = true;
        }
        if (shared_heartbeat_take(&hb)) {
            coord.heartbeat_ms = hb;
            coord.heartbeat_valid = true;
        }
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) != GPIO_PIN_SET) {
            robot3dof_coordinator_stop_all(&coord, now, 0xFFU, R3D_REASON_INTERLOCK);
            stopped = true;
        }

        if (!stopped && shared_command_pop(&c)) {
            if (c.id == COMM_CMD_PING) {
                coord.ping_verified = true;
                f.id = COMM_MSG_PONG;
                f.seq = c.seq;
                if (!shared_response_push(&f)) shared_stop_request();
            } else if (c.id == R3D_CMD_PROBE && coord.ping_verified &&
                       coord.mode == R3D_MODE_IDLE && !coord.used) {
                probe = true;
                f.id = R3D_MSG_PROBE_REPLY;
                f.seq = c.seq;
                f.length = 36U;
                memcpy(f.payload, "3DFB1", 5U);
                protocol_put_u32(f.payload + 5, token);
                f.payload[9] = R3D_JOINT_COUNT;
                f.payload[10] = R3D_HARDWARE_VALIDATED;
                f.payload[11] = robot3dof_coordinator_lock_mask(&coord);
                protocol_put_u32(f.payload + 12, R3D_DEFAULT_CPR);
                protocol_put_u32(f.payload + 16, R3D_TRACE_CAPACITY);
                protocol_put_u32(f.payload + 20, R3D_MAX_TRAJECTORY_TIMEOUT_MS);
                protocol_put_u32(f.payload + 24, R3D_DEFAULT_TRAVEL_COUNTS);
                protocol_put_u32(f.payload + 28, R3D_DEFAULT_POSITION_COUNTS);
                protocol_put_u32(f.payload + 32, 4096U);
                if (!shared_response_push(&f)) shared_stop_request();
            } else if (c.id == R3D_CMD_ENCODER_ONLY || c.id == R3D_CMD_SINGLE_SCURVE || c.id == R3D_CMD_MULTI_SYNC) {
                uint32_t req_token = (c.id == R3D_CMD_ENCODER_ONLY) ? c.r3d_token : c.r3d_motion.token;
                if (!probe) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_NOT_PROBED, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (req_token != token) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_BAD_TOKEN, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (!uart.rx_active || uart.fault || uart.aborting) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_UART_LINK, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (n != 1U) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_TICK_OVERRUN, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (c.id == R3D_CMD_ENCODER_ONLY) {
                    bool ok = robot3dof_coordinator_start_encoder_only(&coord, now,
                                                                       c.r3d_duration_ms,
                                                                       c.r3d_window);
                    reply(&c, ok ? COMM_MSG_ACK : COMM_MSG_NACK, ok ? 0U : NACK_STATE);
                } else {
                    bool ok = apply_motion_params(&coord, &c.r3d_motion);
                    if (!ok) coord.last_reject_cmd = c.id;
                    else ok = robot3dof_coordinator_arm_sync(&coord, now,
                                                             c.r3d_motion.joint_mask,
                                                             c.r3d_motion.target,
                                                             c.r3d_motion.timeout_ms,
                                                             c.r3d_motion.window,
                                                             c.id == R3D_CMD_MULTI_SYNC);
                    reply(&c, ok ? COMM_MSG_ACK : COMM_MSG_NACK, ok ? 0U : NACK_STATE);
                }
            } else if (c.id == R3D_CMD_ENCODER_DIAG && probe && c.r3d_token == token) {
                send_encoder_diag(&c, &coord);
            } else if (c.id == R3D_CMD_POLARITY_PULSE) {
                if (!probe) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_NOT_PROBED, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (c.r3d_polarity.token != token) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_BAD_TOKEN, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (!uart.rx_active || uart.fault || uart.aborting) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_UART_LINK, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else if (n != 1U) {
                    latch_runtime_reject(&coord, c.id, R3D_REJECT_TICK_OVERRUN, now);
                    reply(&c, COMM_MSG_NACK, NACK_STATE);
                } else {
                    bool ok = robot3dof_coordinator_start_polarity_pulse(&coord, now,
                                                                         c.r3d_polarity.joint_id,
                                                                         c.r3d_polarity.pwm_duty,
                                                                         c.r3d_polarity.duration_ms,
                                                                         c.r3d_polarity.max_counts);
                    reply(&c, ok ? COMM_MSG_ACK : COMM_MSG_NACK, ok ? 0U : NACK_STATE);
                }
            } else if (c.id == R3D_CMD_GET_DIAGNOSTICS && probe && c.r3d_token == token) {
                send_diagnostics(&c, &coord);
            } else if ((c.id == R3D_CMD_TRACE_META || c.id == R3D_CMD_TRACE_READ) &&
                       probe && c.r3d_token == token && robot3dof_coordinator_trace_safe(&coord)) {
                coord.trace.frozen = true;
                f.seq = c.seq;
                if (c.id == R3D_CMD_TRACE_META) {
                    trace_dumping = true;
                    f.id = R3D_MSG_TRACE_META;
                    f.length = 36U;
                    protocol_put_u32(f.payload + 0, coord.trace.count);
                    protocol_put_u32(f.payload + 4, R3D_TRACE_CAPACITY);
                    protocol_put_u32(f.payload + 8, coord.trace.truncated);
                    protocol_put_u32(f.payload + 12, coord.trace.window);
                    protocol_put_u32(f.payload + 16, coord.missed_ticks);
                    protocol_put_u32(f.payload + 20, coord.joints[0].invalid_count);
                    protocol_put_u32(f.payload + 24, coord.joints[1].invalid_count);
                    protocol_put_u32(f.payload + 28, coord.joints[2].invalid_count);
                    protocol_put_u32(f.payload + 32, coord.total_max_cycles);
                } else if (c.index < coord.trace.count) {
                    const robot3dof_trace_sample_t *s = &coord.trace.samples[c.index];
                    f.id = R3D_MSG_TRACE_SAMPLE;
                    f.length = 70U;
                    protocol_put_u16(f.payload + 0, c.index);
                    protocol_put_u32(f.payload + 2, s->time_ms);
                    f.payload[6] = s->mode;
                    f.payload[7] = s->state[0];
                    f.payload[8] = s->state[1];
                    f.payload[9] = s->state[2];
                    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                        uint8_t *p = f.payload + 10U + 20U * i;
                        protocol_put_u32(p + 0, (uint32_t)s->count[i]);
                        protocol_put_u16(p + 4, (uint16_t)s->delta[i]);
                        protocol_put_u16(p + 6, s->flags[i]);
                        (void)protocol_put_float(p + 8, s->theta[i]);
                        (void)protocol_put_float(p + 12, s->omega[i]);
                        (void)protocol_put_float(p + 16, s->applied[i]);
                    }
                } else {
                    reply(&c, COMM_MSG_NACK, NACK_PARAMETER);
                    f.id = 0U;
                }
                if (f.id != 0U && !shared_response_push(&f))
                    shared_stop_request();
            } else {
                latch_runtime_reject(&coord, c.id,
                                     (c.id == R3D_CMD_TRACE_META || c.id == R3D_CMD_TRACE_READ)
                                         ? R3D_REJECT_TRACE_UNSAFE
                                         : R3D_REJECT_UNSUPPORTED_STATE,
                                     now);
                reply(&c, COMM_MSG_NACK, NACK_STATE);
            }
        }

        robot3dof_coordinator_step(&coord, now,
                                   uart.rx_active && !uart.fault && !uart.aborting,
                                   n == 1U, cycle_now);

        if ((uint32_t)(DWT->CYCCNT - begin) >= period) {
            coord.deadline_misses++;
            robot3dof_coordinator_stop_all(&coord, now, 0xFFU, R3D_REASON_TIMING);
        }

        if (!trace_dumping && coord.used && uart.rx_active && !uart.fault && !uart.aborting &&
            (uint32_t)(now - last_report) >= R3D_TELEMETRY_PERIOD_MS) {
            send_coherent_telemetry(&coord);
            last_report = now;
        }

        {
            uint32_t ignored;
            (void)shared_application_take(&ignored);
        }
        snapshot.steps++;
        snapshot.published_ms = now;
        shared_snapshot_publish(&snapshot);
    }
}
#endif
