#include "j1_velocity.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
typedef struct{uint32_t raw;float pwm;bool enabled,read_fail,force_busy;unsigned enables;} plant_t;
static j1_smoke_t t;
static j1_estimator_t e;
static j1_velocity_t v;
static plant_t m;
static const j1_velocity_config_t defaults={.6f,.09016f,1.23614f,2,.15f,2000,25000,25000,1};
static bsp_status_t read_raw(void *p,uint32_t *raw){plant_t *a=p;*raw=a->raw;return a->read_fail?BSP_IO_ERROR:BSP_OK;}
static bsp_status_t enable(void *p){plant_t *a=p;a->enabled=true;a->enables++;return BSP_OK;}
static bsp_status_t disable(void *p){plant_t *a=p;a->enabled=false;a->pwm=0;return BSP_OK;}
static bsp_status_t write_pwm(void *p,float u,float *applied){plant_t *a=p;assert(a->enabled);assert(fabsf(u)<=.15f);
 if(a->force_busy||a->pwm*u<0){a->pwm=*applied=0;return BSP_BUSY;}
 a->pwm=*applied=u;return BSP_OK;}
static void setup(float target)
{
 j1_io_t io={&m,read_raw,enable,write_pwm,disable};j1_velocity_config_t c=defaults;
 memset(&m,0,sizeof m);memset(&e,0,sizeof e);memset(&v,0,sizeof v);
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;c.target=target;
 assert(j1_velocity_arm(&v,&e,&t,0,&c));j1_velocity_step(&v,&e,&t,0,true,true,NULL);
}
static void tick(uint32_t ms){t.heartbeat=ms;j1_velocity_step(&v,&e,&t,ms,true,true,NULL);}
static void integration(double gain,double tau,float target)
{
 uint32_t i;double w=0,theta=0,sum=0,err2=0;unsigned n=0;bool done=false;
 setup(target);
 for(i=1;i<=7000;i++){
  w+=(gain*m.pwm-w)*(1-exp(-.001/tau));theta+=w*.001;
  m.raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);
  tick(i);assert(t.state!=J1_FAULT&&t.state!=J1_ABORTED);
  assert(fabsf(t.applied)<=.15f);
  if(i<650)assert(!m.enabled);
  if(t.state==J1_VEL_HOLD&&(uint32_t)(i-t.entered)>=1000U){sum+=w;err2+=(w-target)*(w-target);n++;}
  if(t.state==J1_VEL_DONE){done=true;break;}
 }
 assert(done&&n>900&&m.pwm==0&&v.reference==0&&v.pi.integral==0);
 assert(fabs(sum/n-target)<.02&&sqrt(err2/n)<.03);
 assert(e.filter.initialized&&e.valid&&e.count==1000&&e.truncated==1);
 printf("SYNTHETIC velocity K=%.9f tau=%.9f target=%+.3f: steady truth mean=%.8f error RMSE=%.8f n=%u done_ms=%u\n",gain,tau,target,sum/n,sqrt(err2/n),n,i);
 assert(!j1_velocity_arm(&v,&e,&t,i,&defaults));
}
int main(void)
{
 j1_velocity_config_t c=defaults;float out,ref=0,previous;unsigned i;
 assert(j1_velocity_config_valid(&c));c.kp=-1;assert(!j1_velocity_config_valid(&c));
 c=defaults;c.ki=NAN;assert(!j1_velocity_config_valid(&c));c=defaults;c.target=.81f;assert(!j1_velocity_config_valid(&c));
 c=defaults;c.pwm_limit=.151f;assert(!j1_velocity_config_valid(&c));
 setup(.6f);assert(j1_velocity_compute(&v,0,true,&out)&&out==0);
 v.reference=.2f;assert(j1_velocity_compute(&v,0,true,&out));
 assert(fabsf(v.pi.integral-1.23614f*.001f*.2f)<1e-8f);
 assert(fabsf(out-(.09016f*.2f+v.pi.integral))<1e-7f);
 (void)pid_reset(&v.pi);v.reference=100;
 for(i=0;i<100;i++)assert(j1_velocity_compute(&v,0,true,&out)&&out==.15f&&v.pi.integral==0&&(v.flags&J1_V_ANTI_WINDUP));
 v.reference=-100;assert(j1_velocity_compute(&v,0,true,&out)&&out==-.15f&&v.pi.integral==0);
 v.reference=.2f;assert(j1_velocity_compute(&v,0,true,&out)&&v.pi.integral>0&&out<.15f);
 assert(j1_velocity_compute(&v,0,false,&out)&&out==0&&v.pi.integral==0&&(v.flags&J1_V_INHIBITED));
 assert(!j1_velocity_compute(&v,NAN,true,&out));
 for(i=0;i<300;i++){previous=ref;ref=j1_velocity_ramp(ref,.6f,2);assert(ref-previous<=.002001f);}
 assert(fabsf(ref-.6f)<.00001f);
 for(i=0;i<301;i++)ref=j1_velocity_ramp(ref,0,2);assert(ref==0);
 integration(6.741397,.07293653,.6f);
 integration(6.777220148485019,.07508465352367345,.6f);
 integration(6.705574443879929,.07078840973150101,-.6f);
 /* The real 150 ms raw encoder stall guard is not relaxed for low PWM. */
 setup(.6f);for(i=1;i<=900&&t.state!=J1_FAULT;i++)tick(i);
 assert(t.state==J1_FAULT&&t.reason==J1_NO_COUNTS&&m.pwm==0);
 setup(.6f);for(i=1;i<=650;i++)tick(i);
 v.pi.integral=.01f;previous=v.pi.integral;m.force_busy=true;m.raw--;
 tick(651);assert(v.pi.integral==previous&&t.applied==0&&(v.flags&J1_V_INHIBITED));
 tick(652);tick(653);assert(t.reason==J1_DRIVER&&t.state==J1_FAULT&&v.pi.integral==0);
 setup(.6f);for(i=1;i<=700;i++){if(m.enabled&&i%50==0)m.raw--;tick(i);}
 j1_smoke_stop(&t,J1_USER_STOP);assert(m.pwm==0);tick(701);
 assert(t.state==J1_ABORTED&&v.pi.integral==0&&v.reference==0&&m.enables==1);
 for(i=702;i<=1000;i++)tick(i);assert(m.enables==1&&m.pwm==0);
 setup(-.6f);for(i=1;i<=650;i++)tick(i);
 e.filter.w=NAN;tick(651);assert(t.reason==J1_ESTIMATOR&&m.pwm==0);
 setup(.6f);tick(2);assert(t.reason==J1_TIMING&&m.pwm==0);
 setup(.6f);t.heartbeat=0;j1_velocity_step(&v,&e,&t,500,true,true,NULL);assert(t.state==J1_FAULT&&m.pwm==0);
 setup(.6f);m.read_fail=true;tick(1);assert(t.reason==J1_ENCODER&&m.pwm==0);
 setup(.6f);t.travel_limit=1;m.raw--;tick(1);assert(t.reason==J1_TRAVEL&&m.pwm==0);
 setup(.6f);t.position_limit=1;m.raw--;tick(1);assert(t.reason==J1_POSITION&&m.pwm==0);
 setup(.6f);t.state=254;tick(1);assert(t.reason==J1_TIMING&&m.pwm==0);
 setup(.6f);t.state=J1_VEL_HOLD;t.last_step=30499;e.last_ms=30499;e.seen=true;
 tick(30500);assert(t.reason==J1_TIMEOUT&&m.pwm==0);
 setup(.6f);
 {uint32_t offset=UINT32_MAX-300U;
  t.now+=offset;t.started+=offset;t.entered+=offset;t.last_step+=offset;t.last_motion+=offset;
  e.last_ms+=offset;e.quiet_ms+=offset;e.off_ms+=offset;
  for(i=1;i<=650;i++)tick(offset+i);
  assert(t.state==J1_VEL_RAMP&&m.enabled);
  j1_smoke_stop(&t,J1_USER_STOP);assert(m.pwm==0);
 }
 puts("J1 velocity: PASS (PI Ts, +/- saturation/AW, inhibition, ramps, identified models, stall, STOP, estimator/timing/raw faults, reset/rearm)");
 return 0;
}
