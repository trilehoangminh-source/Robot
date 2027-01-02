#ifndef J1_QUINTIC_H
#define J1_QUINTIC_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {float start,target;uint32_t duration_ms,start_ms;} j1_quintic_t;
typedef struct {float theta,omega,alpha;uint32_t elapsed_ms;bool finished;} j1_quintic_sample_t;
bool j1_quintic_initialize(j1_quintic_t *q,float start,float target,uint32_t duration_ms,uint32_t start_ms);
bool j1_quintic_evaluate(const j1_quintic_t *q,uint32_t now,j1_quintic_sample_t *out);
bool j1_quintic_feasible(float displacement,uint32_t duration_ms,float velocity_limit,float acceleration_limit);
#endif
