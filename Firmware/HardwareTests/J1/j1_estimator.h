#ifndef J1_ESTIMATOR_H
#define J1_ESTIMATOR_H
#include "j1_smoke.h"
#include "../../Algorithm/kalman.h"
#define J1_TRACE_CAPACITY 1000U
#define J1_KALMAN_R 5.93538762e-8f
#define J1_COUNT_RAD (-6.2831853071795864769f/7445.0f)
/* Layout on AC6/MSVC: 56 bytes (legacy core + PI + outer-loop fields). Serialized field-by-field, never wire memcpy. */
typedef struct {
 int64_t count;
 uint32_t time_ms;
 float applied,theta,omega;
 int32_t delta;
 uint32_t status;
 float reference,integral,requested;
 uint32_t control_flags;
 float outer_request;
 uint32_t outer_updates;
} j1_trace_sample_t;
typedef struct {
 kalman_t filter;
 bool enabled,valid,seen,quiet_seen,capture_started,frozen,defer_trace,velocity_mode,position_mode,trajectory_mode;
 uint8_t window,previous_state,trace_previous_state;
 uint32_t last_ms,quiet_ms,off_ms,drive_ms,capture_ms;
 uint32_t invalid_count,missed_ticks,cycles,max_cycles;
 uint32_t invalid_cause,lifecycle_invalid_count,trajectory_start_ms,trajectory_duration_ms;
 uint32_t count,truncated;
 float theta_raw,previous_z,omega_raw,innovation;
 float trace_reference,trace_integral,trace_requested;
 uint32_t trace_flags;
 float trace_outer_request,position_error,position_target;
 uint32_t trace_outer_updates;
 j1_trace_sample_t samples[J1_TRACE_CAPACITY];
} j1_estimator_t;
/* window: 0=none, 1=startup, 2=steady/position approach, 3=stop. */
bool j1_estimator_configure(j1_estimator_t *e,float sa,float r,uint8_t window);
bool j1_estimator_step(j1_estimator_t *e,const j1_smoke_t *t,bool tick_ok);
void j1_estimator_capture(j1_estimator_t *e,const j1_smoke_t *t);
uint32_t j1_estimator_status(const j1_estimator_t *e,const j1_smoke_t *t);
bool j1_trace_dump_safe(const j1_estimator_t *e,const j1_smoke_t *t);
#endif
