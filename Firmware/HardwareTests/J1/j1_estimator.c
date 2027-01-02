#include "j1_estimator.h"
#include <math.h>
#include <string.h>
bool j1_estimator_configure(j1_estimator_t *e,float sa,float r,uint8_t window)
{
 kalman_config_t c={0};
 if(!e || !isfinite(sa) || sa<0 || !isfinite(r) || r<=0 || window>3)return false;
 c.sa=sa;c.r=r;c.p00=r;c.p11=.01f;
 /* Validate using the same portable Algorithm implementation as production. */
 if(!kalman_covariance_valid(c.p00,0,c.p11))return false;
 memset(e,0,sizeof *e);
 if(!kalman_initialize(&e->filter,&c))return false;
 e->enabled=true;e->valid=true;e->window=window;return true;
}
uint32_t j1_estimator_status(const j1_estimator_t *e,const j1_smoke_t *t)
{
 return (e->valid?1U:0U)|(e->filter.initialized?2U:0U)|
        (e->missed_ticks?4U:0U)|((uint32_t)t->state<<8)|((uint32_t)t->reason<<16);
}
static bool invalidate(j1_estimator_t *e)
{
 if(e->valid)e->invalid_count++;
 e->valid=false;return false;
}
bool j1_estimator_step(j1_estimator_t *e,const j1_smoke_t *t,bool tick_ok)
{
 uint32_t dt=e->seen?t->now-e->last_ms:1U;
 bool transition=e->seen && e->previous_state==J1_CAL_BASELINE && t->state==J1_CAL_DRIVE;
 float z=J1_COUNT_RAD*(float)t->accumulated;
 if(!e->enabled)return true;
 if(!e->quiet_seen){e->quiet_seen=true;e->quiet_ms=t->now;e->off_ms=t->now;}
 if(t->delta)e->quiet_ms=t->now;
 if(t->applied!=0)e->off_ms=t->now;
 if(!tick_ok || dt!=1U){
  e->missed_ticks+=dt>1U?dt-1U:1U;e->invalid_cause=1;invalidate(e);
 }
 e->theta_raw=z;e->omega_raw=dt==1U?J1_COUNT_RAD*(float)t->delta/.001f:NAN;
 if(t->state==J1_FAULT && e->valid){e->valid=false;e->invalid_cause=4;e->lifecycle_invalid_count++;}
 if(e->valid){
  if(!e->filter.initialized){
   /* Velocity=0 only after 150 ms of actual unchanged encoder samples. */
   if((uint32_t)(t->now-e->quiet_ms)>=150U && (t->applied==0||transition)){
    if(!kalman_reset(&e->filter,z)){e->invalid_cause=3;invalidate(e);}
   }
  }else{
   /* The existing step bench commits its relative origin at PWM-on.
    * Translate position coordinates; preserve velocity and covariance. */
   if(transition)e->filter.q+=z-(e->previous_z+J1_COUNT_RAD*(float)t->delta);
   e->innovation=z-(e->filter.q+.001f*e->filter.w);
   if(!kalman_update(&e->filter,.001f,z)){e->invalid_cause=3;invalidate(e);}
  }
 }
 if(!e->defer_trace)j1_estimator_capture(e,t);
 e->previous_z=z;e->seen=true;e->last_ms=t->now;e->previous_state=t->state;
 return e->valid;
}
void j1_estimator_capture(j1_estimator_t *e,const j1_smoke_t *t)
{
 bool capture=false;
 if(e->trace_previous_state==J1_CAL_BASELINE&&t->state==J1_CAL_DRIVE)e->drive_ms=t->now;
 if(e->window && !e->frozen){
  if(!e->capture_started){
   capture=e->window==1 || (e->window==2 && ((e->trajectory_mode&&(t->state==J1_TRAJECTORY_TRACKING||t->state==J1_TRAJECTORY_TERMINAL||t->state==J1_TRAJECTORY_SETTLE)&&
              (uint32_t)(t->now-e->trajectory_start_ms)>=(e->trajectory_duration_ms>500U?e->trajectory_duration_ms-500U:0U))||(!e->trajectory_mode&&e->position_mode&&(t->state==J1_POSITION_MOVING||t->state==J1_POSITION_SETTLE||t->state==J1_POSITION_BRAKING||t->state==J1_TRAJECTORY_TRACKING||t->state==J1_TRAJECTORY_TERMINAL||t->state==J1_TRAJECTORY_SETTLE)&&fabsf(e->position_error)<=fmaxf(.05f,.2f*fabsf(e->position_target)))||(t->state==J1_CAL_DRIVE && (uint32_t)(t->now-e->drive_ms)>=1000U)||(t->state==J1_VEL_HOLD && (uint32_t)(t->now-t->entered)>=1000U))) ||
           (e->window==3 && ((e->trace_previous_state==J1_TRAJECTORY_TRACKING&&(t->state==J1_TRAJECTORY_TERMINAL||t->state==J1_TRAJECTORY_SETTLE))||(e->trace_previous_state==J1_CAL_DRIVE && t->state==J1_CAL_SETTLE)||(e->trace_previous_state==J1_VEL_HOLD && t->state==J1_VEL_DECEL)||((e->trace_previous_state==J1_POSITION_MOVING||e->trace_previous_state==J1_POSITION_BASELINE)&&(t->state==J1_POSITION_SETTLE||t->state==J1_POSITION_BRAKING))));
   if(capture){e->capture_started=true;e->capture_ms=t->now;}
  }
  if(e->capture_started){
   if(e->count<J1_TRACE_CAPACITY){
    j1_trace_sample_t *s=&e->samples[e->count++];
    s->count=t->accumulated;s->time_ms=t->now;s->applied=t->applied;
    s->theta=e->filter.initialized?e->filter.q:NAN;s->omega=e->filter.initialized?e->filter.w:NAN;
    s->delta=t->delta;s->status=j1_estimator_status(e,t);
    s->reference=e->trace_reference;s->integral=e->trace_integral;s->requested=e->trace_requested;s->control_flags=e->trace_flags;s->outer_request=e->trace_outer_request;s->outer_updates=e->trace_outer_updates;
   }else{e->truncated++;e->frozen=true;}
  }
 }
 e->trace_previous_state=t->state;
}
bool j1_trace_dump_safe(const j1_estimator_t *e,const j1_smoke_t *t)
{
 return e->enabled && t->reason!=J1_ENCODER && t->reason!=J1_DRIVER && t->reason!=J1_NOT_STOPPED && (t->state==J1_CAL_DONE||t->state==J1_VEL_DONE||t->state==J1_POSITION_DONE||t->state==J1_TRAJECTORY_DONE||t->state==J1_FAULT) && t->requested==0 && t->applied==0 &&
        (uint32_t)(t->now-e->quiet_ms)>=150U && (uint32_t)(t->now-e->off_ms)>=1000U;
}
