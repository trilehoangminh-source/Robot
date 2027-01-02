#ifndef J1_SCURVE_H
#define J1_SCURVE_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
 float dt[7],q[8],v[8],a[8];
 float start,target,total_s,jerk,peak_v,peak_a,direction;
 uint32_t duration_ms,start_ms;
 bool configured;
} j1_scurve_t;
typedef struct {float theta,omega,alpha,jerk;uint8_t phase;bool finished;} j1_scurve_sample_t;
bool j1_scurve_initialize(j1_scurve_t *p,float start,float target,float cruise,float accel,float jerk,uint32_t start_ms);
bool j1_scurve_at(const j1_scurve_t *p,float elapsed_s,j1_scurve_sample_t *out);
bool j1_scurve_evaluate(const j1_scurve_t *p,uint32_t now,j1_scurve_sample_t *out);
#endif
