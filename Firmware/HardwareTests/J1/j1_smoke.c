#include "j1_smoke.h"
#include "bsp_encoder.h"
#include <string.h>
#include <math.h>

static bool active(const j1_smoke_t *t)
{
 return t->state >= J1_FORWARD && t->state <= J1_STOP_2;
}
void j1_smoke_initialize(j1_smoke_t *t, const j1_io_t *io)
{
 memset(t, 0, sizeof *t);
 t->io = *io;
 t->target_cycles = J1_DEFAULT_CYCLES;
 t->forward_ms=t->reverse_ms=J1_DRIVE_MS;t->stop_ms=J1_STOP_MS;
 t->travel_limit=J1_MAX_PATH_COUNTS;t->position_limit=J1_DEFAULT_POSITION_COUNTS;
 /* Init never enables PWM; reset cannot start a test. */
}
void j1_smoke_stop(j1_smoke_t *t, uint8_t reason)
{
 bool preserve=((t->state>=J1_COMPLETE && t->state<=J1_FAULT)||t->state==J1_VEL_DONE||t->state==J1_POSITION_DONE||t->state==J1_TRAJECTORY_DONE) &&
               t->requested==0 && t->applied==0;
 if(t->calibration && reason==J1_USER_STOP && t->state!=J1_FAULT) {
  t->requested=t->applied=0;t->driver_status=t->io.disable(t->io.context);
  if(t->driver_status!=BSP_OK){t->state=J1_FAULT;t->reason=J1_DRIVER;return;}
  if(t->state==J1_CAL_DRIVE){t->state=J1_CAL_SETTLE;t->entered=t->last_motion=t->now;}
  return;
 }
 t->requested = 0;
 t->driver_status = t->io.disable(t->io.context);
 t->applied = 0;
 if(!preserve) {
  t->reason = reason;
  t->state = reason == J1_USER_STOP ? J1_ABORTED : J1_FAULT;
 }
 t->used = true;
 if (t->driver_status != BSP_OK) { t->reason = J1_DRIVER; t->state = J1_FAULT; }
}
bool j1_smoke_configure(j1_smoke_t *t,uint8_t cycles,uint32_t travel,uint32_t position,uint32_t forward_ms,uint32_t reverse_ms)
{
 if(t->state!=J1_IDLE || t->used || !cycles || cycles>J1_MAX_CYCLES ||
    !travel || travel>J1_CONFIG_LIMIT_COUNTS || !position || position>J1_CONFIG_LIMIT_COUNTS ||
    !forward_ms || !reverse_ms || forward_ms>J1_TEST_TIMEOUT_MS || reverse_ms>J1_TEST_TIMEOUT_MS ||
    cycles*(forward_ms+reverse_ms+2U*J1_STOP_MS)>=J1_TEST_TIMEOUT_MS)return false;
 t->target_cycles=cycles;t->travel_limit=travel;t->position_limit=position;
 t->forward_ms=forward_ms;t->reverse_ms=reverse_ms;return true;
}
bool j1_smoke_prepare(j1_smoke_t *t,uint32_t now)
{
 uint32_t raw;
 if (t->state != J1_IDLE || t->used || !t->sampled || !t->ping_verified ||
     t->target_cycles == 0U || t->target_cycles > J1_MAX_CYCLES ||
     !t->travel_limit || t->travel_limit>J1_CONFIG_LIMIT_COUNTS ||
     !t->position_limit || t->position_limit>J1_CONFIG_LIMIT_COUNTS ||
     !t->heartbeat_valid || (uint32_t)(now-t->heartbeat) >= 500U) return false;
 t->used = true;
 /* Capture a fresh START baseline before any motor enable. */
 if(t->io.read(t->io.context,&raw)!=BSP_OK){j1_smoke_stop(t,J1_ENCODER);return false;}
 t->raw=raw;t->delta=0;t->direction=0;
 t->started=t->entered=t->last_motion=t->last_step=now;
 t->accumulated=0;t->path=t->leg_path=0;t->cycle=0;t->tracking=true;
 return true;
}
bool j1_smoke_start(j1_smoke_t *t,uint32_t now)
{
 if(!j1_smoke_prepare(t,now))return false;
 t->driver_status = t->io.enable(t->io.context);
 if (t->driver_status != BSP_OK) { j1_smoke_stop(t, J1_DRIVER); return false; }
 t->state = J1_FORWARD;
 return true;
}
bool j1_smoke_measure(j1_smoke_t *t,uint32_t now)
{
 if(!j1_smoke_prepare(t,now))return false;
 /* Passive only: never call enable/write, and require disable to succeed. */
 t->driver_status=t->io.disable(t->io.context);t->requested=t->applied=0;
 if(t->driver_status!=BSP_OK){j1_smoke_stop(t,J1_DRIVER);return false;}
 t->state=J1_MEASURING;return true;
}
bool j1_cal_arm(j1_smoke_t *t,uint32_t now,float pwm,uint32_t travel,uint32_t position)
{
 if(!isfinite(pwm)||pwm==0||fabsf(pwm)>0.15f||!travel||travel>J1_CONFIG_LIMIT_COUNTS||
    !position||position>J1_CONFIG_LIMIT_COUNTS)return false;
 if(!j1_smoke_prepare(t,now))return false;
 t->calibration=true;t->cal_pwm=pwm;t->travel_limit=travel;t->position_limit=position;
 t->state=J1_CAL_BASELINE;t->requested=t->applied=0;
 if(t->io.disable(t->io.context)!=BSP_OK){j1_smoke_stop(t,J1_DRIVER);return false;}
 return true;
}
bool j1_cal_move(j1_smoke_t *t,uint32_t now,uint32_t duration,bool jog)
{
 if(!t->calibration || (jog?t->state!=J1_CAL_STABLE:t->state!=J1_CAL_READY) ||
    !duration || duration>(jog?200U:J1_CAL_RUN_MAX_MS) || (jog&&t->cal_jogs>=20U) ||
    (uint32_t)(now-t->last_motion)<J1_STILL_MS || !t->heartbeat_valid ||
    (uint32_t)(now-t->heartbeat)>=500U || (uint32_t)(now-t->started)>=J1_CAL_SESSION_MS)return false;
 if(t->io.enable(t->io.context)!=BSP_OK){j1_smoke_stop(t,J1_DRIVER);return false;}
 if(jog)t->cal_jogs++;
 t->cal_duration=duration;t->entered=t->last_motion=now;t->state=J1_CAL_DRIVE;return true;
}
static void cal_step(j1_smoke_t *t,uint32_t now,uint32_t magnitude)
{
 if(magnitude){
  t->last_motion=now;
  if(t->state==J1_CAL_READY){j1_smoke_stop(t,J1_ENCODER);return;}
  if(t->state==J1_CAL_STABLE){t->state=J1_CAL_SETTLE;t->entered=now;}
 }
 if(t->path>=t->travel_limit || t->accumulated>=(int64_t)t->position_limit ||
    t->accumulated<=-(int64_t)t->position_limit){j1_smoke_stop(t,J1_TRAVEL);return;}
 if(t->state==J1_CAL_BASELINE && (uint32_t)(now-t->entered)>=(t->step_response?500U:150U) && (uint32_t)(now-t->last_motion)>=150U) {
  t->accumulated=0;t->path=0;t->state=J1_CAL_READY;
  if(t->step_response && !j1_cal_move(t,now,t->step_duration,false)){j1_smoke_stop(t,J1_TIMING);return;}
 }
 if(t->state==J1_CAL_DRIVE) {
  if((uint32_t)(now-t->last_motion)>=150U){j1_smoke_stop(t,J1_NO_COUNTS);return;}
  if((uint32_t)(now-t->entered)>=t->cal_duration)j1_smoke_stop(t,J1_USER_STOP);
 }
 if(t->state==J1_CAL_SETTLE || t->state==J1_CAL_BASELINE) {
  if(t->state==J1_CAL_SETTLE && (uint32_t)(now-t->entered)>=(t->step_response?1000U:500U) &&
     (uint32_t)(now-t->last_motion)>=150U)t->state=t->step_response?J1_CAL_DONE:J1_CAL_STABLE;
  else if((uint32_t)(now-t->entered)>=3000U){j1_smoke_stop(t,J1_NOT_STOPPED);return;}
 }
 t->requested=t->state==J1_CAL_DRIVE?t->cal_pwm:0;
 if(t->state==J1_CAL_DRIVE){
  t->driver_status=t->io.write(t->io.context,t->requested,&t->applied);
  if(t->driver_status!=BSP_OK || t->applied!=t->requested)j1_smoke_stop(t,J1_DRIVER);
 }
}
bool j1_smoke_sample(j1_smoke_t *t)
{
 uint32_t raw,magnitude;int32_t delta=0;
 if (t->io.read(t->io.context,&raw)!=BSP_OK ||
     (t->sampled && bsp_encoder_delta(t->raw,raw,32,&delta)!=BSP_OK)) {
  j1_smoke_stop(t,J1_ENCODER); return false;
 }
 t->raw=raw; t->delta=delta; t->direction=delta>0?1:(delta<0?-1:0); t->sampled=true;
 /* Bound delta before negation/accumulation; handles INT32_MIN safely. */
 if ((active(t)||t->calibration||t->state==J1_MEASURING||(t->state>=J1_VEL_BASELINE&&t->state<=J1_TRAJECTORY_DONE)) && (delta>(int32_t)J1_MAX_STEP_COUNTS || delta<-(int32_t)J1_MAX_STEP_COUNTS)) {
  j1_smoke_stop(t,J1_ENCODER); return false;
 }
 magnitude=(uint32_t)(delta<0?-(int64_t)delta:delta);
 if(t->tracking) {
  if ((delta>0 && t->accumulated>INT64_MAX-delta) ||
      (delta<0 && t->accumulated<INT64_MIN-delta) || t->path>UINT64_MAX-magnitude) {
   t->tracking=false;j1_smoke_stop(t,J1_COUNTER);return false;
  }
  t->accumulated+=delta;
  /* Include coasting after STOP/fault/completion in measured travel. */
  t->path+=magnitude;
 }
 return true;
}
void j1_smoke_step(j1_smoke_t *t, uint32_t now, bool link, bool timing_ok)
{
 uint32_t magnitude, elapsed;
 t->now = now;
 if(t->state>J1_CAL_DONE || (!active(t) && t->state!=J1_CAL_DRIVE && (t->requested!=0 || t->applied!=0))) {
  j1_smoke_stop(t,J1_TIMING);return;
 }
 if (active(t) || (t->calibration && t->state>=J1_CAL_BASELINE && t->state<J1_CAL_DONE) || t->state==J1_MEASURING) {
  if (!link) { j1_smoke_stop(t,J1_LINK); return; }
  if (!timing_ok || (uint32_t)(now-t->last_step)>2U) { j1_smoke_stop(t,J1_TIMING); return; }
  if (!t->heartbeat_valid || (uint32_t)(now-t->heartbeat)>=500U) { j1_smoke_stop(t,J1_HEARTBEAT); return; }
  /* Wall-clock budget independent of phase transitions and cycle counters. */
  if (!t->calibration && !t->continuous && (uint32_t)(now-t->started)>=(t->state==J1_MEASURING?J1_MEASURE_TIMEOUT_MS:J1_TEST_TIMEOUT_MS)) { j1_smoke_stop(t,J1_TIMEOUT); return; }
 }
 if(t->calibration && t->state>=J1_CAL_BASELINE && t->state<J1_CAL_DONE && (uint32_t)(now-t->started)>=J1_CAL_SESSION_MS){j1_smoke_stop(t,J1_TIMEOUT);return;}
 t->last_step=now;
 if(!j1_smoke_sample(t))return;
 magnitude=(uint32_t)(t->delta<0?-(int64_t)t->delta:t->delta);
 if(t->calibration && t->state>=J1_CAL_BASELINE && t->state<J1_CAL_DONE){cal_step(t,now,magnitude);return;}
 if (!active(t)) return;
 if(magnitude) t->last_motion=now;
 if (t->state==J1_FORWARD || t->state==J1_REVERSE) t->leg_path+=magnitude;
 if (!t->continuous && t->path>=t->travel_limit) { j1_smoke_stop(t,J1_TRAVEL); return; }
 if (!t->continuous && (t->accumulated>=(int64_t)t->position_limit || t->accumulated<=-(int64_t)t->position_limit)) {
  j1_smoke_stop(t,J1_POSITION);return;
 }
 elapsed=now-t->entered;
 if ((t->state==J1_FORWARD || t->state==J1_REVERSE) && (uint32_t)(now-t->last_motion)>=150U) {
  j1_smoke_stop(t,J1_NO_COUNTS); return;
 }
 if ((t->state==J1_FORWARD || t->state==J1_REVERSE) && elapsed>=(t->state==J1_FORWARD?t->forward_ms:t->reverse_ms)) {
  t->state++; t->entered=t->last_motion=now;
 } else if ((t->state==J1_STOP_1 || t->state==J1_STOP_2) && elapsed>=t->stop_ms &&
            (uint32_t)(now-t->last_motion)<J1_STILL_MS) {
  j1_smoke_stop(t,J1_NOT_STOPPED);return;
 } else if (t->state==J1_STOP_1 && elapsed>=t->stop_ms) {
  t->state=J1_REVERSE; t->entered=t->last_motion=now; t->leg_path=0;
 } else if (t->state==J1_STOP_2 && elapsed>=t->stop_ms) {
  if(t->cycle==UINT64_MAX){j1_smoke_stop(t,J1_COUNTER);return;}
  t->cycle++;
  if (t->continuous || t->cycle<t->target_cycles) { t->state=J1_FORWARD; t->entered=t->last_motion=now; t->leg_path=0; }
  else {
   t->requested=0; t->driver_status=t->io.disable(t->io.context); t->applied=0;
   t->state=J1_COMPLETE;
   if(t->driver_status!=BSP_OK) j1_smoke_stop(t,J1_DRIVER);
   return;
  }
 }
 t->requested=t->state==J1_FORWARD?0.15f:(t->state==J1_REVERSE?-0.15f:0.0f);
 t->driver_status=t->io.write(t->io.context,t->requested,&t->applied);
 if(t->driver_status!=BSP_OK || t->applied!=t->requested || t->applied>0.15f || t->applied< -0.15f)
  j1_smoke_stop(t,J1_DRIVER);
}
