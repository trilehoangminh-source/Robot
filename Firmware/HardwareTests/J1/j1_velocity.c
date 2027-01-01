#include "j1_velocity.h"
#include <math.h>
#include <string.h>
static float clamp(float a,float lo,float hi){return a<lo?lo:a>hi?hi:a;}
bool j1_velocity_config_valid(const j1_velocity_config_t *c)
{
 float budget;
 if(!c||!isfinite(c->target)||c->target==0||fabsf(c->target)>.8f||
    !isfinite(c->kp)||c->kp<0||c->kp>.2f||!isfinite(c->ki)||c->ki<0||c->ki>3||
    (c->kp==0&&c->ki==0)||!isfinite(c->accel)||c->accel<.1f||c->accel>2||
    !isfinite(c->pwm_limit)||c->pwm_limit<=0||c->pwm_limit>.15f||
    !c->hold_ms||c->hold_ms>10000U||!c->travel||c->travel>J1_CONFIG_LIMIT_COUNTS||
    !c->position||c->position>J1_CONFIG_LIMIT_COUNTS||c->window>3)return false;
 budget=2*fabsf(c->target)/c->accel*1000+(float)c->hold_ms+6500;
 return budget<(float)J1_TEST_TIMEOUT_MS;
}
float j1_velocity_ramp(float current,float target,float accel)
{
 float step=accel*.001f;
 if(target>current)return fminf(current+step,target);
 return fmaxf(current-step,target);
}
static bool model_ff_compute(j1_velocity_t *v,float feedback,bool permitted,float *output)
{
 float lo=v->position_config.target<0?-v->config.pwm_limit:0;
 float hi=v->position_config.target<0?0:v->config.pwm_limit;
 float increment,candidate,old_lo,old_hi;bool ok,held;
 v->flags=J1_V_MODEL_FF;v->error=v->reference-feedback;v->p_term=v->config.kp*v->error;
 v->ff_velocity=v->ff_active?v->desired.omega/J1_FF_K:0;
 v->ff_acceleration=v->ff_active?J1_FF_TAU*v->desired.alpha/J1_FF_K:0;
 v->u_ff=v->ff_velocity+v->ff_acceleration;
 if(!permitted){
  (void)pid_reset(&v->pi);v->i_term=v->unsaturated=v->ff_velocity=v->ff_acceleration=v->u_ff=0;
  *output=0;v->flags|=J1_V_INHIBITED|J1_V_ANTI_WINDUP;return true;
 }
 if(!isfinite(v->u_ff)||!isfinite(v->p_term))return false;
 increment=v->config.ki*.001f*v->error;
 candidate=clamp(v->pi.integral+increment,-v->config.pwm_limit,v->config.pwm_limit);
 /* Shift only the PID output window. Its existing conditional integration
  * now sees the TOTAL PI+FF actuator range. Integral bounds stay +/-15%.
  * Opposite-direction torque is inhibited, not added as reverse braking. */
 old_lo=v->pi.config.out_min;old_hi=v->pi.config.out_max;
 v->pi.config.out_min=lo-v->u_ff;v->pi.config.out_max=hi-v->u_ff;
 held=(v->p_term+candidate>v->pi.config.out_max&&increment>0)||
      (v->p_term+candidate<v->pi.config.out_min&&increment<0)||candidate!=v->pi.integral+increment;
 ok=pid_update(&v->pi,v->reference,feedback,0,output);
 v->pi.config.out_min=old_lo;v->pi.config.out_max=old_hi;
 if(!ok)return false;
 v->i_term=v->pi.integral;v->unsaturated=v->u_ff+v->p_term+v->i_term;
 *output=clamp(v->unsaturated,lo,hi);
 v->flags|=J1_V_PI_VALID|(held?J1_V_ANTI_WINDUP:0U)|
  (fabsf(v->unsaturated)>v->config.pwm_limit?J1_V_SATURATED:0U);
 if((v->position_config.target>=0&&v->unsaturated<0)||(v->position_config.target<0&&v->unsaturated>0))
  v->flags|=J1_V_DIRECTION_INHIBITED|J1_V_INHIBITED;
 return isfinite(v->unsaturated)&&isfinite(*output)&&fabsf(*output)<=v->config.pwm_limit;
}
bool j1_velocity_compute(j1_velocity_t *v,float feedback,bool permitted,float *output)
{
 float increment,candidate;bool held;
 if(!v||!output||!isfinite(feedback)||!isfinite(v->reference))return false;
 if(v->model_ff)return model_ff_compute(v,feedback,permitted,output);
 v->flags=0;v->error=v->reference-feedback;v->p_term=v->config.kp*v->error;
 if(!permitted){
  (void)pid_reset(&v->pi);v->i_term=0;v->unsaturated=0;*output=0;
  v->flags=J1_V_INHIBITED|J1_V_ANTI_WINDUP;return true;
 }
 increment=v->config.ki*.001f*v->error;
 candidate=clamp(v->pi.integral+increment,-v->config.pwm_limit,v->config.pwm_limit);
 held=(v->p_term+candidate>v->config.pwm_limit&&increment>0)||
      (v->p_term+candidate< -v->config.pwm_limit&&increment<0)||
      candidate!=v->pi.integral+increment;
 /* Kd=0; the PID position input here is the measured angular velocity. */
 if(!pid_update(&v->pi,v->reference,feedback,0,output))return false;
 v->i_term=v->pi.integral;v->unsaturated=v->p_term+v->i_term;
 v->flags=J1_V_PI_VALID|(held?J1_V_ANTI_WINDUP:0U)|
          (fabsf(v->unsaturated)>v->config.pwm_limit?J1_V_SATURATED:0U);
 return isfinite(v->unsaturated)&&isfinite(*output)&&fabsf(*output)<=v->config.pwm_limit;
}
static void reset_control(j1_velocity_t *v)
{
 (void)pid_reset(&v->pi);v->reference=0;v->error=0;v->p_term=0;v->i_term=0;v->unsaturated=0;
 v->ff_active=false;v->ff_velocity=v->ff_acceleration=v->u_ff=0;
 v->flags=J1_V_INHIBITED|J1_V_ANTI_WINDUP;
}
bool j1_velocity_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_velocity_config_t *c)
{
 pid_config_t pc={0};
 if(!v||!e||v->enabled||e->enabled||!j1_velocity_config_valid(c)||t->state!=J1_IDLE||t->used)return false;
 if(!j1_smoke_prepare(t,now))return false;
 memset(v,0,sizeof *v);v->config=*c;
 pc.kp=c->kp;pc.ki=c->ki;pc.dt=.001f;pc.out_min=pc.i_min=-c->pwm_limit;pc.out_max=pc.i_max=c->pwm_limit;
 if(!pid_initialize(&v->pi,&pc)||!j1_estimator_configure(e,.1f,J1_KALMAN_R,c->window)){
  j1_smoke_stop(t,J1_PI);return false;
 }
 v->enabled=true;e->defer_trace=true;e->velocity_mode=true;
 t->travel_limit=c->travel;t->position_limit=c->position;t->calibration=false;t->continuous=false;
 t->requested=t->applied=0;t->state=J1_VEL_BASELINE;
 t->driver_status=t->io.disable(t->io.context);
 if(t->driver_status!=BSP_OK){j1_smoke_stop(t,J1_DRIVER);return false;}
 reset_control(v);return true;
}
static void record_fault(j1_velocity_t *v,const j1_estimator_t *e,const j1_smoke_t *t,uint8_t reason)
{
 j1_position_diagnostics_t *d=&v->diagnostic;
 if(!v->position_mode||d->fault_seen)return;
 d->fault_seen=true;d->fault_reason=reason;d->fault_ms=t->now;d->fault_count=t->accumulated;
 d->fault_state=(t->state==J1_FAULT||t->state==J1_ABORTED)?e->trace_previous_state:t->state;d->fault_theta=e->filter.q;d->fault_omega=e->filter.w;
 d->fault_reference=v->reference;d->fault_requested=t->requested;d->fault_applied=t->applied;
 d->fault_p=v->p_term;d->fault_i=v->i_term;
 d->fault_ff_velocity=v->ff_velocity;d->fault_ff_acceleration=v->ff_acceleration;d->fault_ff=v->u_ff;
}
static void fault(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint8_t reason)
{
 record_fault(v,e,t,reason);j1_smoke_stop(t,reason);reset_control(v);
}
void j1_velocity_step(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,bool link,bool tick_ok,uint32_t (*cycles)(void))
{
 uint32_t begin=0;bool active=v->trajectory_mode?(t->state>=J1_TRAJECTORY_BASELINE&&t->state<J1_TRAJECTORY_DONE):v->position_mode?((t->state>=J1_POSITION_BASELINE&&t->state<J1_POSITION_DONE)||t->state==J1_POSITION_BRAKING):(t->state>=J1_VEL_BASELINE&&t->state<J1_VEL_DONE);
 uint8_t baseline=v->trajectory_mode?J1_TRAJECTORY_BASELINE:v->position_mode?J1_POSITION_BASELINE:J1_VEL_BASELINE,settle=v->trajectory_mode?J1_TRAJECTORY_SETTLE:v->position_mode?J1_POSITION_SETTLE:J1_VEL_SETTLE,done=v->trajectory_mode?J1_TRAJECTORY_DONE:v->position_mode?J1_POSITION_DONE:J1_VEL_DONE;
 bool moving,ok;float output=0,old_integral;
 t->now=now;
 if(t->state==J1_FAULT||t->state==J1_ABORTED)record_fault(v,e,t,t->reason);
 v->minimum_active=false;v->trajectory_cycles=0;v->pi_cycles=0;v->outer_cycles=0;e->cycles=0;
 if((!active&&t->state!=done&&t->state!=J1_ABORTED&&t->state!=J1_FAULT)||
    ((!active||t->state==baseline||t->state==settle)&&(t->requested!=0||t->applied!=0))){
  fault(v,e,t,J1_TIMING);active=false;
 }
 if(active){
  if(!link){fault(v,e,t,J1_LINK);active=false;}
  if(!tick_ok||(e->seen&&(uint32_t)(now-t->last_step)!=1U)){fault(v,e,t,J1_TIMING);active=false;}
  if(!t->heartbeat_valid||(uint32_t)(now-t->heartbeat)>=500U){fault(v,e,t,J1_HEARTBEAT);active=false;}
  if((uint32_t)(now-t->started)>=J1_TEST_TIMEOUT_MS){fault(v,e,t,J1_TIMEOUT);active=false;}
 }
 t->last_step=now;
 if(!j1_smoke_sample(t)){reset_control(v);if(e->valid)e->invalid_count++;e->valid=false;e->invalid_cause=2;e->quiet_ms=now;goto capture;}
 if(t->delta)t->last_motion=now;
 if(active && (t->path>=t->travel_limit || t->accumulated>=(int64_t)t->position_limit || t->accumulated<=-(int64_t)t->position_limit)){
  fault(v,e,t,t->path>=t->travel_limit?J1_TRAVEL:J1_POSITION);active=false;
 }
 if(cycles)begin=cycles();
 ok=j1_estimator_step(e,t,tick_ok);
 e->cycles=cycles?cycles()-begin:0;if(e->cycles>e->max_cycles)e->max_cycles=e->cycles;
 if(!ok){fault(v,e,t,e->missed_ticks?J1_TIMING:J1_ESTIMATOR);goto capture;}
 if(!active){reset_control(v);goto capture;}
 if(v->position_mode)v->position_error=(v->trajectory_mode?v->desired.theta:v->position_config.target)-e->filter.q;
 if(t->state==baseline){
  if(!e->filter.initialized || (uint32_t)(now-t->last_motion)<150U)v->baseline_ready=false;
  else if(!v->baseline_ready){v->baseline_ready=true;v->ready_ms=now;}
  if(v->baseline_ready&&(uint32_t)(now-v->ready_ms)>=500U){
   if(v->position_mode){
    /* Commit the stationary ARM baseline by translating coordinates, never resetting KF velocity/P. */
    e->filter.q-=e->theta_raw;e->theta_raw=e->previous_z=0;t->accumulated=0;t->path=0;
    v->position_error=(v->trajectory_mode?v->desired.theta:v->position_config.target)-e->filter.q;
   }
   if(v->trajectory_mode){
    v->trajectory.start_ms=now;if(v->scurve_mode)v->scurve.start_ms=now;e->trajectory_start_ms=now;v->trajectory_started=true;v->ready_ms=now;
    if(v->position_config.target!=0){
     t->driver_status=t->io.enable(t->io.context);
     if(t->driver_status!=BSP_OK){fault(v,e,t,J1_DRIVER);goto capture;}
    }
    t->state=J1_TRAJECTORY_TRACKING;t->entered=t->last_motion=now;
   }else if(v->position_mode&&v->position_config.target==0){
    v->arrival_candidate=true;t->state=settle;t->entered=t->last_motion=now;
   }else{
    t->driver_status=t->io.enable(t->io.context);
    if(t->driver_status!=BSP_OK){fault(v,e,t,J1_DRIVER);goto capture;}
    t->state=v->position_mode?J1_POSITION_MOVING:J1_VEL_RAMP;t->entered=t->last_motion=now;v->ready_ms=now;
   }
  }else if((uint32_t)(now-t->started)>=3000U){fault(v,e,t,J1_NOT_STOPPED);goto capture;}
 }
 if(t->state==J1_VEL_RAMP){
  v->reference=j1_velocity_ramp(v->reference,v->config.target,v->config.accel);
  if(v->reference==v->config.target){t->state=J1_VEL_HOLD;t->entered=now;}
 }else if(t->state==J1_VEL_HOLD && (uint32_t)(now-t->entered)>=v->config.hold_ms){
  t->state=J1_VEL_DECEL;t->entered=now;
 }
 if(t->state==J1_VEL_DECEL){
  v->reference=j1_velocity_ramp(v->reference,0,v->config.accel);
  if(v->reference==0){
   t->requested=0;t->driver_status=t->io.disable(t->io.context);t->applied=0;
   if(t->driver_status!=BSP_OK){fault(v,e,t,J1_DRIVER);goto capture;}
   reset_control(v);t->state=J1_VEL_SETTLE;t->entered=t->last_motion=now;
  }
 }
 if(v->position_mode&&(t->state==J1_POSITION_MOVING||t->state==J1_POSITION_BRAKING)){
  /* entered changes on braking: use the baseline completion tick ready_ms. */
  if((uint32_t)(now-v->ready_ms)>=v->position_config.timeout_ms){fault(v,e,t,J1_TIMEOUT);goto capture;}
  if(t->state==J1_POSITION_MOVING){
   float direction=v->position_config.target<0?-1.0f:1.0f;
   float remaining=fminf(direction*v->position_error,direction*(v->position_config.target-J1_COUNT_RAD*(float)t->accumulated));
   v->braking_threshold=j1_position_braking_distance(v,e);
   if(remaining<=v->braking_threshold){
    j1_position_diagnostics_t *d=&v->diagnostic;
    d->brake_seen=true;d->brake_ms=now;d->brake_count=t->accumulated;
    d->brake_threshold=v->braking_threshold;d->brake_remaining=remaining;d->brake_velocity=e->filter.w;
    t->state=J1_POSITION_BRAKING;t->entered=now;
   }else{
    if(v->outer_ticks%10U==0){
     uint32_t outer_begin=cycles?cycles():0;
     j1_position_outer(v,e->filter.q);
     v->outer_cycles=cycles?cycles()-outer_begin:0;
     if(v->outer_cycles>v->outer_max_cycles)v->outer_max_cycles=v->outer_cycles;
    }
    v->outer_ticks++;
    v->minimum_active=fabsf(v->outer_request)<v->position_config.min_velocity;
    v->reference=j1_velocity_ramp(v->reference,v->outer_limited,v->config.accel);
   }
  }
  if(t->state==J1_POSITION_BRAKING){
   v->minimum_active=false;v->reference=j1_velocity_ramp(v->reference,0,v->config.accel);
   if(v->reference==0){
    v->arrival_candidate=j1_position_at_target(v,e,t);t->requested=0;t->driver_status=t->io.disable(t->io.context);t->applied=0;
    if(t->driver_status!=BSP_OK){fault(v,e,t,J1_DRIVER);goto capture;}
    reset_control(v);t->state=settle;t->entered=t->last_motion=now;
   }
  }
 }
 if(v->trajectory_mode&&(t->state==J1_TRAJECTORY_TRACKING||t->state==J1_TRAJECTORY_TERMINAL)){
  uint32_t trajectory_begin=cycles?cycles():0;
  if((uint32_t)(now-v->ready_ms)>=v->position_config.timeout_ms){fault(v,e,t,J1_TIMEOUT);goto capture;}
  if(v->scurve_mode){
   j1_scurve_sample_t sample;
   if(!j1_scurve_evaluate(&v->scurve,now,&sample)){fault(v,e,t,J1_TIMING);goto capture;}
   v->desired.theta=sample.theta;v->desired.omega=sample.omega;v->desired.alpha=sample.alpha;v->desired.finished=sample.finished;
   v->desired.elapsed_ms=now-v->scurve.start_ms;v->nominal_jerk=sample.jerk;v->phase=sample.phase;
  }else if(!j1_quintic_evaluate(&v->trajectory,now,&v->desired)){fault(v,e,t,J1_TIMING);goto capture;}
  v->position_error=v->desired.theta-e->filter.q;
  if(t->state==J1_TRAJECTORY_TRACKING){
   if(v->outer_ticks%10U==0){
    uint32_t outer_begin=cycles?cycles():0;
    v->outer_request=v->position_config.kp*v->position_error;v->outer_updates++;
    v->outer_cycles=cycles?cycles()-outer_begin:0;
    if(v->outer_cycles>v->outer_max_cycles)v->outer_max_cycles=v->outer_cycles;
   }
   v->outer_ticks++;
   v->trajectory_command=v->desired.omega+v->outer_request;
   /* Clamp feedback corrections to the original direction; no corrective
    * reverse segment. Saturation is explicit, not a feasibility substitute. */
   v->outer_limited=v->position_config.target>=0?clamp(v->trajectory_command,0,v->config.target):clamp(v->trajectory_command,-v->config.target,0);
   if(v->desired.finished){t->state=J1_TRAJECTORY_TERMINAL;t->entered=now;}
   else v->reference=j1_velocity_ramp(v->reference,v->outer_limited,v->config.accel);
  }
  if(t->state==J1_TRAJECTORY_TERMINAL){
   v->trajectory_command=0;v->outer_limited=0;v->reference=j1_velocity_ramp(v->reference,0,v->config.accel);
   if(v->reference==0){
    v->arrival_candidate=j1_position_at_target(v,e,t);t->requested=0;t->driver_status=t->io.disable(t->io.context);t->applied=0;
    if(t->driver_status!=BSP_OK){fault(v,e,t,J1_DRIVER);goto capture;}
    reset_control(v);t->state=settle;t->entered=t->last_motion=now;
   }
  }
  v->trajectory_cycles=cycles?cycles()-trajectory_begin:0;
  if(v->trajectory_cycles>v->trajectory_max_cycles)v->trajectory_max_cycles=v->trajectory_cycles;
 }
 moving=(t->state>=J1_VEL_RAMP&&t->state<=J1_VEL_DECEL)||t->state==J1_POSITION_MOVING||t->state==J1_POSITION_BRAKING||(v->trajectory_mode&&v->position_config.target!=0&&(t->state==J1_TRAJECTORY_TRACKING||t->state==J1_TRAJECTORY_TERMINAL));
 v->ff_active=v->model_ff&&t->state==J1_TRAJECTORY_TRACKING;
 if(moving){
  if(!e->valid||!e->filter.initialized){fault(v,e,t,J1_ESTIMATOR);goto capture;}
  old_integral=v->pi.integral;if(cycles)begin=cycles();
  ok=j1_velocity_compute(v,e->filter.w,true,&output);
  v->pi_cycles=cycles?cycles()-begin:0;if(v->pi_cycles>v->pi_max_cycles)v->pi_max_cycles=v->pi_cycles;
  if(!ok){fault(v,e,t,J1_PI);goto capture;}
  t->requested=output;t->driver_status=t->io.write(t->io.context,output,&t->applied);
  if(t->driver_status==BSP_BUSY && t->applied==0){
   /* MDD3A's existing zero-output reversal deadtime is not a driver failure.
    * Roll back integration while inhibited, retry at next real control tick. */
   v->pi.integral=old_integral;v->i_term=old_integral;v->unsaturated=v->p_term+old_integral;
    if(v->model_ff)v->unsaturated+=v->u_ff;
   t->requested=clamp(v->unsaturated,-v->config.pwm_limit,v->config.pwm_limit);
    if(v->model_ff)t->requested=v->position_config.target<0?fminf(0,t->requested):fmaxf(0,t->requested);
   v->flags=J1_V_PI_VALID|J1_V_ANTI_WINDUP|J1_V_INHIBITED|
            (fabsf(v->unsaturated)>v->config.pwm_limit?J1_V_SATURATED:0U);
   if(++v->inhibit_ticks>2U){fault(v,e,t,J1_DRIVER);goto capture;}
  }else{
   v->inhibit_ticks=0;
   if(t->driver_status!=BSP_OK||t->applied!=output||fabsf(t->applied)>v->config.pwm_limit){fault(v,e,t,J1_DRIVER);goto capture;}
  }
  if(v->scurve_mode&&!v->first_pwm_seen&&t->applied!=0){v->first_pwm_seen=true;v->first_pwm_ms=now;}
  if(t->applied!=0 && (uint32_t)(now-t->last_motion)>=150U){fault(v,e,t,J1_NO_COUNTS);goto capture;}
 }else{
  reset_control(v);
  if(t->state==settle){
   if((uint32_t)(now-t->entered)>=1000U && (uint32_t)(now-t->last_motion)>=150U){
    if(v->position_mode&&!j1_position_at_target(v,e,t))fault(v,e,t,J1_POSITION_FINAL);else t->state=done;
   }
   else if((uint32_t)(now-t->entered)>=3000U)fault(v,e,t,J1_NOT_STOPPED);
  }
 }
capture:
 if(v->scurve_mode&&v->trajectory_started){
  if(!v->first_pwm_seen&&t->applied!=0){v->first_pwm_seen=true;v->first_pwm_ms=now;}
  if(!v->first_count_seen&&t->delta!=0){v->first_count_seen=true;v->first_count_ms=now;v->first_count=t->accumulated;}
 }
 if(t->state==J1_FAULT||t->state==J1_ABORTED)record_fault(v,e,t,t->reason);
 if(v->position_mode){
  j1_position_diagnostics_t *d=&v->diagnostic;
  if(d->fault_seen&&d->fault_ms==now)d->fault_count=t->accumulated;
  if((t->state==settle||t->state==done||t->state==J1_FAULT||t->state==J1_ABORTED)&&!d->off_seen){
   d->off_seen=true;d->off_ms=now;d->off_count=t->accumulated;
  }
  if(v->minimum_active&&t->state==J1_POSITION_MOVING)v->flags|=J1_V_MINIMUM;
  if(t->state==J1_POSITION_BRAKING)v->flags|=J1_V_BRAKING;
 }
 if(v->trajectory_mode&&(t->state==J1_TRAJECTORY_TRACKING||t->state==J1_TRAJECTORY_TERMINAL)){
  if(v->trajectory_command!=v->outer_limited)v->flags|=J1_V_VELOCITY_LIMITED;
  if(v->reference!=v->outer_limited)v->flags|=J1_V_RATE_LIMITED;
 }
 if(v->scurve_mode)v->flags|=((uint32_t)v->phase<<8)|(2U<<12);
 if(v->model_ff)v->flags|=J1_V_MODEL_FF;
 if(!(v->flags&J1_V_PI_VALID)&&e->filter.initialized)v->error=-e->filter.w;
 e->trace_outer_request=v->outer_request;e->trace_outer_updates=v->outer_updates;e->position_error=v->position_error;
 e->trace_reference=v->reference;e->trace_integral=v->i_term;e->trace_requested=t->requested;e->trace_flags=v->flags;
 j1_estimator_capture(e,t);
}
