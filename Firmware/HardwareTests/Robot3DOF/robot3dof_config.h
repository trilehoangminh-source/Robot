#ifndef ROBOT3DOF_CONFIG_H
#define ROBOT3DOF_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/* Only the dedicated Robot3DOF_Bench Keil target defines ROBOT_3DOF_BENCH_ENABLED=1.
 * Production (Firmware.uvprojx) and J1_Bench (J1_Bench.uvprojx) keep this 0. */
#ifndef ROBOT_3DOF_BENCH_ENABLED
#define ROBOT_3DOF_BENCH_ENABLED 0
#endif

#define R3D_JOINT_COUNT 3U
#define R3D_J1 0U
#define R3D_J2 1U
#define R3D_J3 2U

/* Hardware validation flag MUST remain false until full hardware verification. */
#define R3D_HARDWARE_VALIDATED 0U

/* J1B15 baseline defaults (tested on loaded J1; UNVALIDATED initial defaults for J2/J3). */
#define R3D_DEFAULT_CPR 7445U
#define R3D_DEFAULT_MODEL_K 6.741397f
#define R3D_DEFAULT_MODEL_TAU 0.07293653f
#define R3D_DEFAULT_KALMAN_SA 0.1f
#define R3D_DEFAULT_KALMAN_R 5.93538762e-8f
#define R3D_DEFAULT_VEL_KP 0.18032f
#define R3D_DEFAULT_VEL_KI 2.47229f
#define R3D_DEFAULT_POS_KP 3.0f
#define R3D_DEFAULT_CRUISE_VEL 0.4f
#define R3D_DEFAULT_PROFILE_ACCEL 1.5f
#define R3D_DEFAULT_PROFILE_JERK 40.0f
#define R3D_DEFAULT_VEL_LIMIT 0.6f
#define R3D_DEFAULT_ACCEL_LIMIT 2.0f
#define R3D_DEFAULT_PWM_LIMIT 0.15f
#define R3D_DEFAULT_POS_TOL 0.01f
#define R3D_DEFAULT_ARRIVAL_VEL 0.05f
#define R3D_INNER_PERIOD_MS 1U
#define R3D_OUTER_PERIOD_MS 10U

/* Safety & timing bounds. Defaults stay conservative (256 counts), never J1's 800/25000. */
#define R3D_DEFAULT_TRAVEL_COUNTS 256U
#define R3D_DEFAULT_POSITION_COUNTS 256U
#define R3D_MAX_STEP_COUNTS 32U
#define R3D_HEARTBEAT_TIMEOUT_MS 500U
#define R3D_NO_COUNTS_TIMEOUT_MS 150U
#define R3D_STILL_MS 150U
#define R3D_BASELINE_WAIT_MS 500U
#define R3D_BASELINE_TIMEOUT_MS 3000U
#define R3D_SETTLE_MIN_MS 1000U
#define R3D_SETTLE_TIMEOUT_MS 3000U
#define R3D_J2_DEFAULT_HOLD_MS 3000U
#define R3D_J2_MAX_HOLD_MS 5000U
#define R3D_J2_LOWER_LIMIT_RAD 0.0f
#define R3D_J2_UPPER_LIMIT_RAD 0.25f
#define R3D_J2_BOUND_MARGIN_RAD 0.02f
#define R3D_J2_HOLD_DROP_LIMIT_RAD 0.03f
#define R3D_J2_POLARITY_MAX_PWM 0.15f
#define R3D_J2_POLARITY_MAX_MS 250U
#define R3D_J2_POLARITY_MAX_COUNTS 200U
#define R3D_MAX_TRAJECTORY_TIMEOUT_MS 10000U
#define R3D_SESSION_HARD_TIMEOUT_MS 30500U
#define R3D_ENCODER_ONLY_MAX_MS 60000U
#define R3D_CONFIG_LIMIT_COUNTS 65535U
#define R3D_TELEMETRY_PERIOD_MS 40U
#define R3D_TRACE_CAPACITY 500U
#define R3D_MAX_WAYPOINTS 16U

/* Bench-only protocol opcodes (disjoint from Production V1.0 and J1_Bench 0x60..0x71). */
enum {
    R3D_CMD_PROBE = 0x72,
    R3D_CMD_ENCODER_ONLY = 0x73,
    R3D_CMD_SINGLE_SCURVE = 0x74,
    R3D_CMD_MULTI_SYNC = 0x75,
    R3D_CMD_GET_DIAGNOSTICS = 0x76,
    R3D_CMD_TRACE_META = 0x77,
    R3D_CMD_TRACE_READ = 0x78,
    R3D_CMD_ENCODER_DIAG = 0x79,
    R3D_CMD_POLARITY_PULSE = 0x7A,
    R3D_MSG_TELEMETRY = 0x94,
    R3D_MSG_PROBE_REPLY = 0xB5,
    R3D_MSG_DIAGNOSTICS = 0xB6,
    R3D_MSG_TRACE_META = 0xB7,
    R3D_MSG_TRACE_SAMPLE = 0xB8,
    R3D_MSG_ENCODER_DIAG = 0xB9
};

enum {
    R3D_MODE_IDLE = 0,
    R3D_MODE_ENCODER_ONLY = 1,
    R3D_MODE_SINGLE_JOINT = 2,
    R3D_MODE_MULTI_SYNC = 3,
    R3D_MODE_POLARITY_PULSE = 4
};

enum {
    R3D_STATE_IDLE = 0,
    R3D_STATE_ENCODER_ONLY = 1,
    R3D_STATE_BASELINE = 2,
    R3D_STATE_TRACKING = 3,
    R3D_STATE_TERMINAL = 4,
    R3D_STATE_SETTLE = 5,
    R3D_STATE_DONE = 6,
    R3D_STATE_ABORTED = 7,
    R3D_STATE_FAULT = 8,
    R3D_STATE_COORDINATED_STOP = 9,
    R3D_STATE_HOLDING = 10,
    R3D_STATE_POLARITY_PULSE = 11
};

enum {
    R3D_REASON_OK = 0,
    R3D_REASON_USER_STOP = 1,
    R3D_REASON_LINK = 2,
    R3D_REASON_HEARTBEAT = 3,
    R3D_REASON_TIMEOUT = 4,
    R3D_REASON_ENCODER = 5,
    R3D_REASON_NO_COUNTS = 6,
    R3D_REASON_TRAVEL = 7,
    R3D_REASON_DRIVER = 8,
    R3D_REASON_TIMING = 9,
    R3D_REASON_INTERLOCK = 10,
    R3D_REASON_POSITION = 11,
    R3D_REASON_NOT_STOPPED = 12,
    R3D_REASON_COUNTER = 13,
    R3D_REASON_ESTIMATOR = 14,
    R3D_REASON_PI = 15,
    R3D_REASON_POSITION_FINAL = 16,
    R3D_REASON_GRAVITY_LOCK = 17,
    R3D_REASON_SIGN_UNVERIFIED = 18,
    R3D_REASON_COORDINATED_STOP = 19,
    R3D_REASON_LIMIT_SWITCH = 20,
    R3D_REASON_LOWER_LIMIT = 21,
    R3D_REASON_UPPER_LIMIT = 22,
    R3D_REASON_HOLD_DROP = 23
};

/* Structured command rejection detail latched for diagnostics (0xB6), while keeping
 * Binary V1.0 NACK frame format [cmd_id, nack_code] unchanged. */
enum {
    R3D_REJECT_NONE = 0,
    R3D_REJECT_NOT_PROBED = 1,
    R3D_REJECT_BAD_TOKEN = 2,
    R3D_REJECT_UART_LINK = 3,
    R3D_REJECT_TICK_OVERRUN = 4,
    R3D_REJECT_MODE_NOT_IDLE = 5,
    R3D_REJECT_ALREADY_USED = 6,
    R3D_REJECT_PING_NOT_VERIFIED = 7,
    R3D_REJECT_BAD_WINDOW = 8,
    R3D_REJECT_NO_HEARTBEAT = 9,
    R3D_REJECT_HEARTBEAT_STALE = 10,
    R3D_REJECT_ENCODER_NOT_SAMPLED = 11,
    R3D_REJECT_DURATION_RANGE = 12,
    R3D_REJECT_GRAVITY_LOCK = 13,
    R3D_REJECT_SIGN_UNVERIFIED = 14,
    R3D_REJECT_INVALID_PARAMS = 15,
    R3D_REJECT_PLAN_INFEASIBLE = 16,
    R3D_REJECT_PREPARE_FAILED = 17,
    R3D_REJECT_TRACE_UNSAFE = 18,
    R3D_REJECT_UNSUPPORTED_STATE = 19,
    R3D_REJECT_DIRECTION_FORBIDDEN = 20,
    R3D_REJECT_ANGLE_BOUNDS = 21
};

/* Per-joint status / control flags (fits in u32 telemetry and low 16 bits in compact trace). */
enum {
    R3D_FLAG_SATURATED = 1U << 0,
    R3D_FLAG_ANTI_WINDUP = 1U << 1,
    R3D_FLAG_INHIBITED = 1U << 2,
    R3D_FLAG_PI_VALID = 1U << 3,
    R3D_FLAG_RATE_LIMITED = 1U << 4,
    R3D_FLAG_VEL_LIMITED = 1U << 5,
    R3D_FLAG_MODEL_FF = 1U << 6,
    R3D_FLAG_DIR_INHIBITED = 1U << 7,
    R3D_FLAG_KF_VALID = 1U << 8,
    R3D_FLAG_KF_INIT = 1U << 9,
    R3D_FLAG_GRAVITY_LOCKED = 1U << 10,
    R3D_FLAG_SIGN_UNVERIFIED = 1U << 11,
    R3D_FLAG_LIMIT_HIGH = 1U << 12,
    R3D_FLAG_ACTIVE_JOINT = 1U << 13,
    R3D_FLAG_FF_ACTIVE = 1U << 14,
    R3D_FLAG_ZERO_DISP = 1U << 15
};

/* Per-joint configurable parameters (allows future per-joint overrides). */
typedef struct {
    uint8_t joint_id;
    uint8_t encoder_bits;       /* 32 for J1 (TIM2), 16 for J2/J3 (TIM3/TIM4) */
    int8_t encoder_sign;        /* +1 or -1 when verified; 0 = UNKNOWN */
    uint32_t cpr;               /* Provisional 7445 */
    float model_k;
    float model_tau;
    float kalman_sa;
    float kalman_r;
    float vel_kp;
    float vel_ki;
    float pos_kp;
    float cruise_velocity;
    float profile_accel;
    float profile_jerk;
    float velocity_limit;
    float accel_limit;
    float pwm_limit;
    float position_tolerance;
    float arrival_velocity;
    uint32_t travel_limit;
    uint32_t position_limit;
    bool model_ff;
    bool gravity_loaded;
    bool holding_policy_verified;
    bool reverse_pwm_inhibit;
    bool terminal_pwm_off_allowed;
    bool lift_only;             /* J2: only target > 0 allowed; no downward/return motion */
    bool hold_on_complete;      /* J2: enter bounded active HOLDING instead of PWM-off */
    float min_angle_rad;        /* Lower software limit (J2: 0.0 rad at mechanical stop) */
    float max_angle_rad;        /* Upper software limit (J2: 0.25 rad initial bench ceiling) */
    uint32_t hold_timeout_ms;   /* Bounded active holding window for operator catch */
    bool calibration_verified;
    bool hardware_validated;
} robot3dof_joint_params_t;

typedef struct {
    uint32_t token;
    uint8_t joint_id;
    float pwm_duty;
    uint16_t duration_ms;
    uint16_t max_counts;
} robot3dof_polarity_cmd_t;

/* Command payload structs decoded by command.c when ROBOT_3DOF_BENCH_ENABLED=1. */
typedef struct {
    uint32_t token;
    uint8_t joint_mask;         /* bit 0=J1, bit 1=J2, bit 2=J3 */
    uint8_t flags;              /* bit 0=model_ff */
    uint8_t window;             /* trace window: 0=none, 1=startup, 2=approach, 3=stop */
    int8_t encoder_sign[R3D_JOINT_COUNT];
    float target[R3D_JOINT_COUNT];
    float cruise_velocity;
    float profile_accel;
    float profile_jerk;
    float pos_kp;
    float vel_kp;
    float vel_ki;
    float velocity_limit;
    float accel_limit;
    float pwm_limit;
    float position_tolerance;
    float arrival_velocity;
    uint32_t travel_limit[R3D_JOINT_COUNT];
    uint32_t position_limit[R3D_JOINT_COUNT];
    uint32_t timeout_ms;
} robot3dof_motion_cmd_t;

static inline void robot3dof_default_joint_params(uint8_t joint_id, robot3dof_joint_params_t *out)
{
    if (!out) return;
    out->joint_id = joint_id;
    out->encoder_bits = (joint_id == R3D_J1) ? 32U : 16U;
    /* Do NOT copy J1's encoder sign (-1) to J2 or J3. */
    out->encoder_sign = (joint_id == R3D_J1) ? -1 : 0;
    out->cpr = R3D_DEFAULT_CPR;
    out->model_k = R3D_DEFAULT_MODEL_K;
    out->model_tau = R3D_DEFAULT_MODEL_TAU;
    out->kalman_sa = R3D_DEFAULT_KALMAN_SA;
    out->kalman_r = R3D_DEFAULT_KALMAN_R;
    out->vel_kp = R3D_DEFAULT_VEL_KP;
    out->vel_ki = R3D_DEFAULT_VEL_KI;
    out->pos_kp = R3D_DEFAULT_POS_KP;
    out->cruise_velocity = R3D_DEFAULT_CRUISE_VEL;
    out->profile_accel = R3D_DEFAULT_PROFILE_ACCEL;
    out->profile_jerk = R3D_DEFAULT_PROFILE_JERK;
    out->velocity_limit = R3D_DEFAULT_VEL_LIMIT;
    out->accel_limit = R3D_DEFAULT_ACCEL_LIMIT;
    out->pwm_limit = R3D_DEFAULT_PWM_LIMIT;
    out->position_tolerance = R3D_DEFAULT_POS_TOL;
    out->arrival_velocity = R3D_DEFAULT_ARRIVAL_VEL;
    out->travel_limit = R3D_DEFAULT_TRAVEL_COUNTS;
    out->position_limit = R3D_DEFAULT_POSITION_COUNTS;
    out->model_ff = true;
    /* J1 is base yaw; J2 (shoulder) and J3 (elbow) are gravity-loaded and LOCKED. */
    out->gravity_loaded = (joint_id != R3D_J1);
    out->holding_policy_verified = (joint_id == R3D_J1);
    /* Do NOT mechanically copy J1's reverse-PWM inhibition or terminal PWM-off to J2/J3. */
    out->reverse_pwm_inhibit = (joint_id == R3D_J1);
    out->terminal_pwm_off_allowed = (joint_id == R3D_J1);
    /* J2 lift-only policy: q2 = 0 rad is lower mechanical limit, + = lift only, bounded hold. */
    out->lift_only = (joint_id == R3D_J2);
    out->hold_on_complete = (joint_id == R3D_J2);
    out->min_angle_rad = (joint_id == R3D_J2) ? R3D_J2_LOWER_LIMIT_RAD : -1.5f;
    out->max_angle_rad = (joint_id == R3D_J2) ? R3D_J2_UPPER_LIMIT_RAD : 1.5f;
    out->hold_timeout_ms = (joint_id == R3D_J2) ? R3D_J2_DEFAULT_HOLD_MS : 0U;
    out->calibration_verified = false;
    out->hardware_validated = false;
}

static inline bool robot3dof_joint_actuation_locked(const robot3dof_joint_params_t *p)
{
    if (!p) return true;
    if (p->encoder_sign != 1 && p->encoder_sign != -1) return true;
    if (p->gravity_loaded && !p->holding_policy_verified) return true;
    return false;
}

#endif
