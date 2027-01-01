#ifndef J1_VELOCITY_H
#define J1_VELOCITY_H
#include "j1_estimator.h"
#include "j1_quintic.h"
#include "j1_scurve.h"
#include "../../Algorithm/pid.h"
enum { J1_V_SATURATED=1, J1_V_ANTI_WINDUP=2, J1_V_INHIBITED=4, J1_V_PI_VALID=8,
       J1_V_MINIMUM=16, J1_V_BRAKING=32, J1_V_RATE_LIMITED=64, J1_V_VELOCITY_LIMITED=128,
       J1_V_MODEL_FF=65536, J1_V_DIRECTION_INHIBITED=131072 };
#define J1_FF_K 6.741397f
#define J1_FF_TAU .07293653f
typedef struct {
 float target,kp,ki,accel,pwm_limit;
 uint32_t hold_ms,travel,position;
 uint8_t window;
} j1_velocity_config_t;
typedef struct {
 float target,kp,velocity_limit,accel,pwm_limit,tolerance,arrival_velocity;
 uint32_t timeout_ms,travel,position;
 uint8_t window;
 float min_velocity,brake_distance;
 uint32_t duration_ms; /* Only the independent trajectory ARM uses this. */
 float cruise_velocity,profile_accel,profile_jerk;
 bool model_ff;
} j1_position_config_t;
typedef struct {
 bool fault_seen,brake_seen,off_seen;
 uint8_t fault_reason,fault_state;
 uint32_t fault_ms,brake_ms,off_ms;
 int64_t fault_count,brake_count,off_count;
 float fault_theta,fault_omega,fault_reference,fault_requested,fault_applied,fault_p,fault_i;
 float brake_threshold,brake_remaining,brake_velocity;
 float fault_ff_velocity,fault_ff_acceleration,fault_ff;
} j1_position_diagnostics_t;
typedef struct {
 bool position_mode,arrival_candidate;
 j1_position_config_t position_config;
 float position_error,outer_request,outer_limited;
 uint32_t outer_ticks,outer_updates,outer_cycles,outer_max_cycles;
 bool minimum_active;
 float braking_threshold;
 j1_position_diagnostics_t diagnostic;
 bool trajectory_mode,trajectory_started;
 j1_quintic_t trajectory;
 bool scurve_mode,first_pwm_seen,first_count_seen;
 j1_scurve_t scurve;
 float nominal_jerk;uint8_t phase;
 bool model_ff,ff_active;
 float ff_velocity,ff_acceleration,u_ff;
 uint32_t first_pwm_ms,first_count_ms;
 int64_t first_count;
 j1_quintic_sample_t desired;
 float trajectory_command;
 uint32_t trajectory_cycles,trajectory_max_cycles;
 bool enabled,baseline_ready;
 j1_velocity_config_t config;
 robot_pid_t pi;
 float reference,error,p_term,i_term,unsaturated;
 uint32_t flags,ready_ms,inhibit_ticks;
 uint32_t pi_cycles,pi_max_cycles,control_cycles,control_max_cycles;
} j1_velocity_t;
bool j1_position_config_valid(const j1_position_config_t *c);
bool j1_position_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c);
void j1_position_outer(j1_velocity_t *v,float theta);
bool j1_position_at_target(const j1_velocity_t *v,const j1_estimator_t *e,const j1_smoke_t *t);
float j1_position_braking_distance(const j1_velocity_t *v,const j1_estimator_t *e);
bool j1_scurve_parameters_valid(const j1_position_config_t *c);
bool j1_scurve_config_valid(const j1_position_config_t *c);
bool j1_scurve_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c);
bool j1_trajectory_config_valid(const j1_position_config_t *c);
bool j1_trajectory_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c);
bool j1_velocity_config_valid(const j1_velocity_config_t *c);
float j1_velocity_ramp(float current,float target,float accel);
/* Portable PI adapter: integral is already a normalized-PWM contribution. */
bool j1_velocity_compute(j1_velocity_t *v,float feedback,bool permitted,float *output);
bool j1_velocity_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_velocity_config_t *c);
void j1_velocity_step(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,bool link,bool tick_ok,uint32_t (*cycles)(void));
#endif
