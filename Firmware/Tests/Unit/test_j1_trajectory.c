#include "j1_velocity.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static j1_smoke_t t;static j1_estimator_t e;static j1_velocity_t v;
static uint32_t raw;static float pwm;static unsigned enables;
static bsp_status_t read_raw(void *ctx,uint32_t *r){(void)ctx;*r=raw;return BSP_OK;}
static bsp_status_t enable(void *ctx){(void)ctx;enables++;return BSP_OK;}
static bsp_status_t disable(void *ctx){(void)ctx;pwm=0;return BSP_OK;}
static bsp_status_t write_pwm(void *ctx,float u,float *applied){(void)ctx;pwm=*applied=u;return BSP_OK;}
static const j1_position_config_t cfg={.5f,3,.6f,2,.15f,.01f,.05f,10000,25000,25000,1,0,0,2000,0,0,0};
static void setup(float target,uint32_t duration)
{
 j1_position_config_t c=cfg;const j1_io_t io={NULL,read_raw,enable,write_pwm,disable};c.target=target;c.duration_ms=duration;
 raw=0;pwm=0;enables=0;memset(&e,0,sizeof e);memset(&v,0,sizeof v);
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;
 assert(j1_trajectory_arm(&v,&e,&t,0,&c));j1_velocity_step(&v,&e,&t,0,true,true,NULL);
}
static void tick(uint32_t now){t.heartbeat=now;j1_velocity_step(&v,&e,&t,now,true,true,NULL);}
static unsigned model(double gain,double tau,float target,uint32_t duration,double stiction)
{
 double w=0,theta=0;uint32_t now,prev_updates=0,last_update=0;float previous=0;
 setup(target,duration);
 for(now=1;now<=12000;now++){
  double drive=fabs((double)pwm)<stiction?0:pwm;
  w+=(gain*drive-w)*(1-exp(-.001/tau));theta+=w*.001;
  raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);tick(now);
  assert(fabsf(pwm)<=.15f&&!(v.flags&J1_V_MINIMUM)&&!(v.flags&J1_V_BRAKING));
  if(t.state==J1_TRAJECTORY_TRACKING||t.state==J1_TRAJECTORY_TERMINAL){
   assert(fabsf(v.reference-previous)<=.002001f);assert(v.reference*target>=0);
  }
  if(v.outer_updates!=prev_updates){if(prev_updates)assert(now-last_update==10);last_update=now;prev_updates=v.outer_updates;}
  previous=v.reference;
  if(t.state==J1_FAULT||t.state==J1_TRAJECTORY_DONE)break;
 }
 assert(now<=12000&&pwm==0);assert(enables==(target==0?0U:1U));
 if(t.state==J1_TRAJECTORY_DONE)assert(j1_position_at_target(&v,&e,&t));
 else assert(t.reason==J1_NO_COUNTS||t.reason==J1_POSITION_FINAL);
 printf("SYNTHETIC Quintic K=%.8f tau=%.8f target=%+.3f duration=%u stiction=%.4f state=%u reason=%u end_ms=%u count=%lld raw=%.8f\n",gain,tau,target,duration,stiction,t.state,t.reason,now,(long long)t.accumulated,J1_COUNT_RAD*(float)t.accumulated);
 {unsigned reason=t.reason;uint32_t fault_ms=v.diagnostic.fault_ms;tick(now+1);assert(pwm==0&&t.reason==reason&&v.diagnostic.fault_ms==fault_ms);}
 assert(!j1_trajectory_arm(&v,&e,&t,now+2,&cfg));return t.reason;
}
static void guards(void)
{
 const uint8_t states[]={J1_TRAJECTORY_BASELINE,J1_TRAJECTORY_TRACKING,J1_TRAJECTORY_TERMINAL,J1_TRAJECTORY_SETTLE};unsigned phase,k;
 /* State fixtures exercise guard reachability independently of plant success. */
 for(phase=0;phase<4;phase++)for(k=0;k<10;k++){
  setup(.5f,2000);t.state=states[phase];t.now=t.last_step=100;e.seen=true;e.last_ms=100;
  e.filter.initialized=e.valid=true;e.filter.q=e.filter.w=0;v.trajectory.start_ms=100;v.trajectory_started=true;v.ready_ms=100;
  if(k==0)j1_smoke_stop(&t,J1_USER_STOP);
  if(k==1)t.heartbeat=101-500U;else t.heartbeat=101;
  if(k==2)j1_smoke_stop(&t,J1_INTERLOCK);
  if(k==3)raw=100;
  if(k==4)e.filter.p00=NAN;
  if(k==5){t.travel_limit=1;raw=1;}
  if(k==6){t.position_limit=1;raw=1;}
  if(k==7){t.accumulated=INT64_MAX;raw=1;}
  j1_velocity_step(&v,&e,&t,101,k!=8,k!=9,NULL);
  assert((t.state==J1_FAULT||t.state==J1_ABORTED)&&pwm==0&&v.diagnostic.fault_seen);
  {unsigned reason=t.reason;tick(102);assert(reason==t.reason&&pwm==0);}
 }
}
int main(void)
{
 j1_position_config_t bad=cfg;uint32_t i;
 bad.duration_ms=1000;assert(!j1_trajectory_config_valid(&bad));bad=cfg;bad.duration_ms=0;assert(!j1_trajectory_config_valid(&bad));
 bad=cfg;bad.target=NAN;assert(!j1_trajectory_config_valid(&bad));bad=cfg;bad.target=1.1f;assert(!j1_trajectory_config_valid(&bad));
 bad=cfg;bad.travel=256;assert(!j1_trajectory_config_valid(&bad));bad=cfg;bad.timeout_ms=2000;assert(!j1_trajectory_config_valid(&bad));
 (void)model(6.741397,.07293653,.5f,2000,0);(void)model(6.777220148,.075084654,.5f,2000,0);
 (void)model(6.705574444,.070788410,-.5f,2000,0);assert(model(6.741397,.07293653,0,2000,0)==J1_OK);
 assert(model(6.741397,.07293653,.5f,2000,.025)==J1_NO_COUNTS);
 assert(model(6.741397,.07293653,-.5f,2000,.025)==J1_NO_COUNTS);
 (void)model(6.741397,.07293653,.5f,1600,0);(void)model(6.741397,.07293653,-.5f,1600,0);
 guards();
 /* Feasible nominal reference can still saturate combined feedback command. */
 setup(.5f,2000);t.state=J1_TRAJECTORY_TRACKING;t.last_step=999;e.last_ms=999;e.seen=true;
 e.filter.initialized=e.valid=true;e.filter.q=e.filter.w=0;v.ready_ms=0;v.trajectory.start_ms=0;t.last_motion=1000;
 tick(1000);assert(v.trajectory_command>.6f&&v.outer_limited==.6f&&v.reference<=.002001f);
 assert((v.flags&J1_V_VELOCITY_LIMITED)&&(v.flags&J1_V_RATE_LIMITED));
 /* Terminal low speed remains subject to the exact same 150 ms guard. */
 setup(.5f,2000);t.state=J1_TRAJECTORY_TRACKING;t.last_step=1999;e.last_ms=1999;e.seen=true;
 e.filter.initialized=e.valid=true;e.filter.q=.49f;e.filter.w=0;v.ready_ms=0;v.trajectory.start_ms=0;
 v.reference=.02f;t.last_motion=1850;tick(2000);
 assert(t.state==J1_FAULT&&t.reason==J1_NO_COUNTS&&pwm==0&&v.diagnostic.fault_state==J1_TRAJECTORY_TERMINAL);
 tick(2001);assert(e.invalid_count==0&&e.lifecycle_invalid_count==1&&e.invalid_cause==4);
 /* Force terminal fixtures to verify finite stop, final drift, and no retry. */
 setup(.5f,2000);for(i=1;i<=650;i++)tick(i);
 t.state=J1_TRAJECTORY_TERMINAL;v.reference=.1f;t.last_motion=650;
 for(i=651;i<710&&t.state==J1_TRAJECTORY_TERMINAL;i++)tick(i);
 assert(t.state==J1_TRAJECTORY_SETTLE&&pwm==0);for(;i<=1800;i++)tick(i);
 assert(t.state==J1_FAULT&&t.reason==J1_POSITION_FINAL&&pwm==0);
 puts("J1 trajectory: PASS (quantized models/stiction diagnostics, safety per phase, terminal error, no restart)");return 0;
}
