#include "j1_velocity.h"
#include <math.h>
bool j1_position_config_valid(const j1_position_config_t *c)
{
 return c&&isfinite(c->target)&&fabsf(c->target)<=1&&isfinite(c->kp)&&c->kp>=.1f&&c->kp<=4&&
 isfinite(c->velocity_limit)&&c->velocity_limit>=.2f&&c->velocity_limit<=.6f&&
 isfinite(c->min_velocity)&&c->min_velocity>=.2f&&c->min_velocity<=c->velocity_limit&&
 isfinite(c->brake_distance)&&c->brake_distance>=.012f&&c->brake_distance<=.1f&&
 (c->target==0||fabsf(c->target)>c->brake_distance+fabsf(J1_COUNT_RAD))&&
 isfinite(c->accel)&&c->accel>=.1f&&c->accel<=2&&isfinite(c->pwm_limit)&&c->pwm_limit>0&&c->pwm_limit<=.15f&&
 isfinite(c->tolerance)&&c->tolerance>=.001f&&c->tolerance<=.01f&&
 isfinite(c->arrival_velocity)&&c->arrival_velocity>0&&c->arrival_velocity<=.05f&&
 c->timeout_ms>0&&c->timeout_ms<=10000U&&c->travel>0&&c->travel<=J1_CONFIG_LIMIT_COUNTS&&
 c->position>0&&c->position<=J1_CONFIG_LIMIT_COUNTS&&c->window<=3&&
 fabsf(c->target)<(float)c->position*fabsf(J1_COUNT_RAD)&&fabsf(c->target)<(float)c->travel*fabsf(J1_COUNT_RAD);
}
bool j1_position_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c)
{
 j1_velocity_config_t inner={0};
 if(!j1_position_config_valid(c))return false;
 inner.target=c->velocity_limit;inner.kp=.18032f;inner.ki=2.47229f;inner.accel=c->accel;inner.pwm_limit=c->pwm_limit;
 inner.hold_ms=2000;inner.travel=c->travel;inner.position=c->position;inner.window=c->window;
 if(!j1_velocity_arm(v,e,t,now,&inner))return false;
 v->position_mode=true;v->position_config=*c;t->state=J1_POSITION_BASELINE;
 e->position_mode=true;e->position_target=c->target;return true;
}
void j1_position_outer(j1_velocity_t *v,float theta)
{
 v->position_error=v->position_config.target-theta;
 v->outer_request=v->position_config.kp*v->position_error;
 /* Direction is latched by the signed target. Crossing it causes braking,
  * never a corrective reversal. Floor the command, never the measurement. */
 v->minimum_active=fabsf(v->outer_request)<v->position_config.min_velocity;
 v->outer_limited=(v->position_config.target<0?-1.0f:1.0f)*
  fminf(v->position_config.velocity_limit,fmaxf(v->position_config.min_velocity,fabsf(v->outer_request)));
 v->outer_updates++;
}
float j1_position_braking_distance(const j1_velocity_t *v,const j1_estimator_t *e)
{
 /* Experimental envelope, NOT a physical stopping-distance guarantee.
  * Anchor at 0.2 rad/s; add reference ramp distance, nominal closed-loop
  * lag (60 ms) and a 1 ms scheduling allowance only above that anchor.
  * Use speed magnitude even if feedback briefly has the wrong sign. */
 float s=fmaxf(fabsf(v->reference),fabsf(e->filter.w));
 return v->position_config.brake_distance+
  fmaxf(0,s*s/(2*v->position_config.accel)-.01f)+.061f*fmaxf(0,s-.2f);
}
bool j1_position_at_target(const j1_velocity_t *v,const j1_estimator_t *e,const j1_smoke_t *t)
{
 return e->valid&&e->filter.initialized&&fabsf(v->position_config.target-e->filter.q)<=v->position_config.tolerance&&
 fabsf(v->position_config.target-J1_COUNT_RAD*(float)t->accumulated)<=v->position_config.tolerance&&
 fabsf(e->filter.w)<=v->position_config.arrival_velocity;
}

/* Independent trajectory config: no J1B12 floor/braking-distance validation. */
bool j1_trajectory_config_valid(const j1_position_config_t *c)
{
 return c&&isfinite(c->target)&&fabsf(c->target)<=1&&isfinite(c->kp)&&c->kp>=.1f&&c->kp<=4&&
 isfinite(c->velocity_limit)&&c->velocity_limit>0&&c->velocity_limit<=.6f&&
 isfinite(c->accel)&&c->accel>=.1f&&c->accel<=2&&isfinite(c->pwm_limit)&&c->pwm_limit>0&&c->pwm_limit<=.15f&&
 isfinite(c->tolerance)&&c->tolerance>=.001f&&c->tolerance<=.01f&&isfinite(c->arrival_velocity)&&c->arrival_velocity>0&&c->arrival_velocity<=.05f&&
 c->timeout_ms<=10000U&&c->timeout_ms>=c->duration_ms+(uint32_t)ceilf(1000*c->velocity_limit/c->accel)&&
 c->travel>0&&c->travel<=J1_CONFIG_LIMIT_COUNTS&&c->position>0&&c->position<=J1_CONFIG_LIMIT_COUNTS&&c->window<=3&&
 fabsf(c->target)<(float)c->position*fabsf(J1_COUNT_RAD)&&fabsf(c->target)<(float)c->travel*fabsf(J1_COUNT_RAD)&&
 j1_quintic_feasible(c->target,c->duration_ms,c->velocity_limit,c->accel);
}
bool j1_trajectory_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c)
{
 j1_velocity_config_t inner={0};
 if(!j1_trajectory_config_valid(c))return false;
 inner.target=c->velocity_limit;inner.kp=.18032f;inner.ki=2.47229f;inner.accel=c->accel;inner.pwm_limit=c->pwm_limit;
 inner.hold_ms=2000;inner.travel=c->travel;inner.position=c->position;inner.window=c->window;
 if(!j1_velocity_arm(v,e,t,now,&inner))return false;
 v->position_mode=v->trajectory_mode=true;v->position_config=*c;t->state=J1_TRAJECTORY_BASELINE;
 e->position_mode=e->trajectory_mode=true;e->position_target=c->target;e->trajectory_duration_ms=c->duration_ms;
 return j1_quintic_initialize(&v->trajectory,0,c->target,c->duration_ms,now);
}

bool j1_scurve_parameters_valid(const j1_position_config_t *c)
{
 if(!c||!isfinite(c->target)||fabsf(c->target)>1||!isfinite(c->kp)||c->kp<.1f||c->kp>4||
 !isfinite(c->velocity_limit)||c->velocity_limit<=0||c->velocity_limit>.6f||!isfinite(c->accel)||c->accel<.1f||c->accel>2||
 !isfinite(c->pwm_limit)||c->pwm_limit<=0||c->pwm_limit>.15f||!isfinite(c->tolerance)||c->tolerance<.001f||c->tolerance>.01f||
 !isfinite(c->arrival_velocity)||c->arrival_velocity<=0||c->arrival_velocity>.05f||
 !c->travel||c->travel>J1_CONFIG_LIMIT_COUNTS||!c->position||c->position>J1_CONFIG_LIMIT_COUNTS||c->window>3||
 fabsf(c->target)>=(float)c->travel*fabsf(J1_COUNT_RAD)||fabsf(c->target)>=(float)c->position*fabsf(J1_COUNT_RAD)||
 !isfinite(c->cruise_velocity)||c->cruise_velocity<=0||c->cruise_velocity>c->velocity_limit||!isfinite(c->profile_accel)||c->profile_accel<=0||c->profile_accel>c->accel||
 (c->model_ff&&c->kp!=3)||!isfinite(c->profile_jerk)||c->profile_jerk<=0||c->profile_jerk>1000||!c->timeout_ms||c->timeout_ms>10000U)return false;
 return true;
}
static bool scurve_config_plan(const j1_position_config_t *c,j1_scurve_t *p)
{
 if(!j1_scurve_parameters_valid(c)||!j1_scurve_initialize(p,0,c->target,c->cruise_velocity,c->profile_accel,c->profile_jerk,0))return false;
 return c->timeout_ms>=p->duration_ms+(uint32_t)ceilf(1000*c->velocity_limit/c->accel);
}
bool j1_scurve_config_valid(const j1_position_config_t *c)
{j1_scurve_t p;return scurve_config_plan(c,&p);}
bool j1_scurve_arm(j1_velocity_t *v,j1_estimator_t *e,j1_smoke_t *t,uint32_t now,const j1_position_config_t *c)
{
 j1_velocity_config_t inner={0};j1_scurve_t plan;
 if(!scurve_config_plan(c,&plan))return false;plan.start_ms=now;
 inner.target=c->velocity_limit;inner.kp=.18032f;inner.ki=2.47229f;inner.accel=c->accel;inner.pwm_limit=c->pwm_limit;
 inner.hold_ms=2000;inner.travel=c->travel;inner.position=c->position;inner.window=c->window;
 if(!j1_velocity_arm(v,e,t,now,&inner))return false;
 v->position_mode=v->trajectory_mode=v->scurve_mode=true;v->model_ff=c->model_ff;v->position_config=*c;v->position_config.duration_ms=plan.duration_ms;
 v->scurve=plan;v->trajectory.start_ms=now;v->trajectory.duration_ms=plan.duration_ms;
 t->state=J1_TRAJECTORY_BASELINE;e->position_mode=e->trajectory_mode=true;e->position_target=c->target;e->trajectory_duration_ms=plan.duration_ms;return true;
}
