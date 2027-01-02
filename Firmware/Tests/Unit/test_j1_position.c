#include "j1_velocity.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static j1_smoke_t t;static j1_estimator_t e;static j1_velocity_t v;
static uint32_t raw;static float pwm;static unsigned enables;
static bsp_status_t read_raw(void *p,uint32_t *r){(void)p;*r=raw;return BSP_OK;}
static bsp_status_t enable(void *p){(void)p;enables++;return BSP_OK;}
static bsp_status_t disable(void *p){(void)p;pwm=0;return BSP_OK;}
static bsp_status_t write_pwm(void *p,float u,float *applied){(void)p;if(pwm*u<0){pwm=*applied=0;return BSP_BUSY;}pwm=*applied=u;return BSP_OK;}
static const j1_position_config_t cfg={.5f,2,.6f,2,.15f,.01f,.05f,10000,25000,25000,2,.2f,.012f,0,0,0,0};
static void setup(float target)
{
 const j1_io_t io={NULL,read_raw,enable,write_pwm,disable};j1_position_config_t c=cfg;c.target=target;
 memset(&v,0,sizeof v);memset(&e,0,sizeof e);raw=0;pwm=0;enables=0;
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.heartbeat_valid=t.ping_verified=true;
 assert(j1_position_arm(&v,&e,&t,0,&c));j1_velocity_step(&v,&e,&t,0,true,true,NULL);
}
static void tick(uint32_t now){t.heartbeat=now;j1_velocity_step(&v,&e,&t,now,true,true,NULL);}
static void plant(double gain,double tau,float target)
{
 double w=0,theta=0;uint32_t i,previous_updates=0,last_outer=0;bool done=false,braked=false;float previous_reference=0;
 setup(target);
 for(i=1;i<=12000;i++){
  w+=(gain*pwm-w)*(1-exp(-.001/tau));theta+=w*.001;raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);
  tick(i);
  assert(t.state!=J1_FAULT);assert(fabsf(pwm)<=.15f);
  if(t.state==J1_POSITION_MOVING||t.state==J1_POSITION_BRAKING){
   assert(fabsf(v.reference-previous_reference)<=.002001f);
   assert(target*v.reference>=0);
  }
  previous_reference=v.reference;
  if(braked)assert(t.state!=J1_POSITION_MOVING);
  if(t.state==J1_POSITION_BRAKING){braked=true;assert(!v.minimum_active&&!(v.flags&J1_V_MINIMUM));}
  if(v.outer_updates!=previous_updates){if(previous_updates)assert(i-last_outer==10);last_outer=i;previous_updates=v.outer_updates;}
  if(t.state==J1_POSITION_DONE){done=true;break;}
 }
 assert(done&&pwm==0&&v.pi.integral==0&&j1_position_at_target(&v,&e,&t));
 assert(enables==(target==0?0U:1U));assert(e.count==1000||target==0);
 printf("SYNTHETIC position K=%.8f tau=%.8f target=%+.3f raw_final=%.8f estimated_final=%.8f done_ms=%u outer_updates=%u\n",gain,tau,target,J1_COUNT_RAD*(float)t.accumulated,e.filter.q,i,v.outer_updates);
 assert(!j1_position_arm(&v,&e,&t,i,&cfg));
}
static void guards_in_each_phase(void)
{
 const uint8_t phases[]={J1_POSITION_BASELINE,J1_POSITION_MOVING,J1_POSITION_BRAKING,J1_POSITION_SETTLE};
 unsigned phase,kind;uint32_t now;double w,theta;
 for(phase=0;phase<4;phase++)for(kind=0;kind<10;kind++){
  setup(.5f);w=theta=0;
  for(now=1;now<5000;now++){
   w+=(6.741397*pwm-w)*(1-exp(-.001/.07293653));theta+=w*.001;
   raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);tick(now);
   if(t.state==phases[phase])break;
  }
  assert(now<5000);now++;t.heartbeat=now;
  if(kind==0)j1_smoke_stop(&t,J1_USER_STOP);
  if(kind==1)t.heartbeat=now-500;
  if(kind==2)j1_smoke_stop(&t,J1_INTERLOCK); /* Runtime PB7 invokes this exact path. */
  if(kind==3)raw+=100;
  if(kind==4){e.filter.initialized=true;e.filter.p00=NAN;}
  if(kind==5)t.travel_limit=1;
  if(kind==6)t.position_limit=1;
  if(kind==7){t.accumulated=INT64_MAX;raw++;}
  /* For baseline raw limits need real travel, without a fabricated encoder jump. */
  if((kind==5||kind==6)&&t.accumulated==0){raw--;}
  j1_velocity_step(&v,&e,&t,now,kind!=8,kind!=9,NULL);
  assert(pwm==0&&(t.state==J1_FAULT||t.state==J1_ABORTED));
  assert(v.diagnostic.fault_seen);
  {uint8_t reason=t.reason;int64_t first=v.diagnostic.fault_count;tick(++now);
   assert(t.reason==reason&&v.diagnostic.fault_count==first&&pwm==0);
   assert(!j1_position_arm(&v,&e,&t,now,&cfg));}
 }
}
int main(void)
{
 unsigned i;uint32_t arrival=0;j1_position_config_t bad=cfg;
 bad.target=1.1f;assert(!j1_position_config_valid(&bad));bad=cfg;bad.kp=NAN;assert(!j1_position_config_valid(&bad));
 bad=cfg;bad.target=.012f;assert(!j1_position_config_valid(&bad));bad.target=.02f;assert(j1_position_config_valid(&bad));
 bad=cfg;bad.min_velocity=.15f;assert(!j1_position_config_valid(&bad));bad=cfg;bad.velocity_limit=.8f;assert(!j1_position_config_valid(&bad));
 setup(.5f);e.valid=true;e.filter.initialized=true;e.filter.q=.5f;e.filter.w=0;t.accumulated=0;
 assert(!j1_position_at_target(&v,&e,&t));t.accumulated=-592;assert(j1_position_at_target(&v,&e,&t));
 e.filter.w=.1f;assert(!j1_position_at_target(&v,&e,&t));e.filter.w=0;e.filter.q=.4f;assert(!j1_position_at_target(&v,&e,&t));
 setup(.5f);j1_position_outer(&v,0);assert(v.outer_request==1&&v.outer_limited==.6f);
 j1_position_outer(&v,1);assert(v.outer_request==-1&&v.outer_limited==.6f);
 j1_position_outer(&v,.49f);assert(v.minimum_active&&v.outer_limited==.2f);
 setup(-.5f);j1_position_outer(&v,-.49f);assert(v.minimum_active&&v.outer_limited==-.2f);
 setup(.5f);e.filter.w=0;v.reference=.2f;assert(fabsf(j1_position_braking_distance(&v,&e)-.012f)<1e-6f);
 v.reference=.6f;assert(j1_position_braking_distance(&v,&e)>.11f);
 e.filter.w=.7f;assert(j1_position_braking_distance(&v,&e)>.15f);
 v.reference=.2f;e.filter.w=.2f;v.position_config.accel=.1f;assert(j1_position_braking_distance(&v,&e)>.2f);
 plant(6.741397,.07293653,.5f);plant(6.777220148,.075084654,.5f);plant(6.705574444,.070788410,-.5f);plant(6.741397,.07293653,0);plant(6.741397,.07293653,.02f);plant(6.741397,.07293653,-.02f);
 guards_in_each_phase();
 /* Braking latches at high speed; every following tick reduces reference.
  * No minimum velocity, no reversal, no restart if the target was crossed. */
 setup(.5f);for(i=1;i<=650;i++)tick(i);
 v.reference=.6f;raw=(uint32_t)-500;e.filter.q=.422f;e.filter.w=.6f;t.raw=raw;t.accumulated=-500;
 tick(651);assert(t.state==J1_POSITION_BRAKING&&v.reference<.6f&&v.reference>.2f);
 assert(v.diagnostic.brake_seen&&v.diagnostic.brake_threshold>.11f&&!v.minimum_active);
 {float previous=v.reference;
  for(i=652;i<=955&&t.state==J1_POSITION_BRAKING;i++){
   if(i%20==0)raw--;tick(i);assert(v.reference>=0&&v.reference<=previous+.000001f);previous=v.reference;
   assert(!(v.flags&J1_V_MINIMUM));
  }
  assert(t.state==J1_POSITION_SETTLE&&pwm==0);}
 setup(.5f);for(i=1;i<=650;i++)tick(i);t.state=J1_POSITION_BRAKING;v.reference=.6f;t.last_motion=500;
 tick(651);assert(t.reason==J1_NO_COUNTS&&pwm==0);
 tick(652);assert(e.invalid_count==0&&e.lifecycle_invalid_count==1&&e.invalid_cause==4);
 /* A candidate is not success: external drift while disabled must fail final raw+KF check. */
 setup(0);
 for(i=1;i<=650;i++)tick(i);assert(t.state==J1_POSITION_SETTLE);arrival=t.entered;
 raw=100; /* bounded increments avoid inventing an encoder jump fault */
 raw=0;for(i=651;i<=670;i++){raw++;tick(i);}
 for(i=671;i<=arrival+1000;i++)tick(i);
 assert(t.state==J1_FAULT&&t.reason==J1_POSITION_FINAL&&pwm==0&&enables==0);
 setup(.5f);for(i=1;i<1000&&t.state!=J1_FAULT;i++)tick(i);assert(t.reason==J1_NO_COUNTS&&pwm==0);
 setup(.5f);t.state=J1_POSITION_MOVING;t.entered=0;t.last_step=9999;e.last_ms=9999;e.seen=true;tick(10000);assert(t.reason==J1_TIMEOUT&&pwm==0);
 setup(.5f);for(i=1;i<=650;i++)tick(i);j1_smoke_stop(&t,J1_USER_STOP);tick(651);assert(t.state==J1_ABORTED&&pwm==0&&v.pi.integral==0);
 setup(0);for(i=1;i<=650;i++)tick(i);
 for(i=651;i<=3650;i++){if(i%100==0)raw++;tick(i);}
 assert(t.state==J1_FAULT&&t.reason==J1_NOT_STOPPED&&pwm==0);
 setup(.5f);for(i=1;i<=650;i++)tick(i);t.state=J1_POSITION_BRAKING;v.reference=.2f;
 v.position_config.timeout_ms=1;tick(651);assert(t.reason==J1_TIMEOUT&&pwm==0);
 puts("J1 position: PASS (targets +/0/-, 10ms outer, clamps, limiter reuse, arrival/final drift, stall, timeout, STOP, rearm)");return 0;
}
