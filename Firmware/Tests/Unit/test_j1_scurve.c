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
static bsp_status_t write_pwm(void *p,float u,float *applied){(void)p;pwm=*applied=u;return BSP_OK;}
static const j1_position_config_t cfg={.5f,3,.6f,2,.15f,.01f,.05f,10000,25000,25000,1,0,0,0,.4f,2,40};
static void setup(float target)
{
 j1_position_config_t c=cfg;const j1_io_t io={NULL,read_raw,enable,write_pwm,disable};c.target=target;
 raw=0;pwm=0;enables=0;memset(&e,0,sizeof e);memset(&v,0,sizeof v);
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;
 assert(j1_scurve_arm(&v,&e,&t,0,&c));j1_velocity_step(&v,&e,&t,0,true,true,NULL);
}
static void tick(uint32_t now){t.heartbeat=now;j1_velocity_step(&v,&e,&t,now,true,true,NULL);}
static void generator(float target,float speed)
{
 j1_scurve_t p;j1_scurve_sample_t s,left={0},right={0};unsigned i;float time=0,previous=0;
 assert(j1_scurve_initialize(&p,0,target,speed,2,40,UINT32_MAX-100));
 for(i=0;i<=p.duration_ms+1;i++){
  assert(j1_scurve_evaluate(&p,p.start_ms+i,&s));
  assert(fabsf(s.omega)<=speed+.00001f&&fabsf(s.alpha)<=2.00001f&&fabsf(s.jerk)<=40.00001f);
  assert(target*(s.theta-previous)>=-.000001f);previous=s.theta;
  if(i>=p.duration_ms)assert(s.theta==target&&s.omega==0&&s.alpha==0&&s.jerk==0&&s.finished);
 }
 for(i=0;i<6;i++){
  time+=p.dt[i];if(time<=0||time>=p.total_s)continue;
  assert(j1_scurve_at(&p,fmaxf(0,time-.000001f),&left)&&j1_scurve_at(&p,time+.000001f,&right));
  assert(fabsf(left.theta-right.theta)<.000004f&&fabsf(left.omega-right.omega)<.00001f&&fabsf(left.alpha-right.alpha)<.00015f);
 }
}
static void model(double gain,double tau,float target,double deadzone)
{
 double w=0,theta=0;unsigned now;float previous=0;
 setup(target);
 for(now=1;now<=12000;now++){
  double drive=fabs((double)pwm)<deadzone?0:pwm;
  w+=(gain*drive-w)*(1-exp(-.001/tau));theta+=w*.001;raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);tick(now);
  assert(fabsf(pwm)<=.15f&&!(v.flags&(J1_V_MINIMUM|J1_V_BRAKING)));
  if(t.state==J1_TRAJECTORY_TRACKING||t.state==J1_TRAJECTORY_TERMINAL)assert(fabsf(v.reference-previous)<=.002001f&&target*v.reference>=0);
  previous=v.reference;if(t.state==J1_FAULT||t.state==J1_TRAJECTORY_DONE)break;
 }
 assert(now<=12000&&pwm==0&&enables==(target==0?0U:1U));
 if(deadzone>=.1)assert(t.reason==J1_NO_COUNTS);
 if(t.state==J1_TRAJECTORY_DONE)assert(j1_position_at_target(&v,&e,&t));else assert(t.reason==J1_NO_COUNTS||t.reason==J1_POSITION_FINAL);
 printf("SYNTHETIC S-curve K=%.8f tau=%.8f target=%+.3f deadzone=%.4f state=%u reason=%u time=%u count=%lld first_pwm=%u first_count=%u count_seen=%u\n",gain,tau,target,deadzone,t.state,t.reason,now,(long long)t.accumulated,v.first_pwm_ms,v.first_count_ms,v.first_count_seen);
 {unsigned reason=t.reason;tick(now+1);assert(t.reason==reason&&pwm==0);}
 assert(!j1_scurve_arm(&v,&e,&t,now+2,&cfg));
}
static void phase_guards(void)
{
 unsigned phase,k;uint32_t now;const unsigned stamps[]={25,100,225,500,1275,1350,1475};
 for(phase=0;phase<10;phase++)for(k=0;k<10;k++){
  setup(.5f);now=1000+(phase<7?stamps[phase]:1);t.state=phase<7?J1_TRAJECTORY_TRACKING:phase==7?J1_TRAJECTORY_BASELINE:phase==8?J1_TRAJECTORY_TERMINAL:J1_TRAJECTORY_SETTLE;v.scurve.start_ms=v.trajectory.start_ms=1000;v.ready_ms=1000;
  v.trajectory_started=true;t.last_step=e.last_ms=now-1;e.seen=true;e.filter.initialized=e.valid=true;t.last_motion=now;
  t.heartbeat=now;if(k==0)j1_smoke_stop(&t,J1_USER_STOP);if(k==1)t.heartbeat=now-500;
  if(k==2)j1_smoke_stop(&t,J1_INTERLOCK);if(k==3)raw=100;if(k==4)e.filter.p00=NAN;
  if(k==5){t.travel_limit=1;raw=1;}if(k==6){t.position_limit=1;raw=1;}if(k==7){t.accumulated=INT64_MAX;raw=1;}
  j1_velocity_step(&v,&e,&t,now,k!=8,k!=9,NULL);
  assert((t.state==J1_FAULT||t.state==J1_ABORTED)&&pwm==0&&v.diagnostic.fault_seen);
  {unsigned reason=t.reason;tick(now+1);assert(t.reason==reason&&pwm==0);}
 }
}
int main(void)
{
 j1_scurve_t p;j1_scurve_sample_t s;unsigned i,rows=0;FILE *f;char header[256];
 double target,V,A,J,stamp,q,w,a,j;const float expected[]={.05f,.15f,.05f,1,.05f,.15f,.05f};
 assert(j1_scurve_initialize(&p,0,.5f,.4f,2,40,0));assert(p.duration_ms==1500&&fabsf(p.total_s-1.5f)<.000001f);
 for(i=0;i<7;i++)assert(fabsf(p.dt[i]-expected[i])<.000001f);
 assert(j1_scurve_evaluate(&p,150,&s)&&fabsf(s.omega-.25f)<.000001f);
 generator(.5f,.4f);generator(-.5f,.4f);generator(.05f,.4f);generator(.001f,.4f);generator(.02f,.05f);generator(0,.4f);
 assert(!j1_scurve_initialize(&p,0,1,0,2,40,0));assert(!j1_scurve_initialize(&p,0,NAN,.4f,2,40,0));assert(!j1_scurve_initialize(&p,0,.5f,.4f,2,INFINITY,0));
 assert(fopen_s(&f,"../Fixtures/j1_scurve_golden.csv","r")==0&&f);assert(fgets(header,sizeof header,f));
 while(fscanf_s(f,"%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%lf",&target,&V,&A,&J,&stamp,&q,&w,&a,&j)==9){
  assert(j1_scurve_initialize(&p,0,(float)target,(float)V,(float)A,(float)J,0));assert(j1_scurve_at(&p,stamp>=(double)p.total_s-.000001?p.total_s:(float)stamp,&s));
  assert(fabs(s.theta-q)<.000003&&fabs(s.omega-w)<.000003&&fabs(s.alpha-a)<.00003);
  /* Jerk jumps at boundaries; golden rows use phase interiors/endpoints. */
  assert(fabs(s.jerk-j)<.000001);rows++;
 }
 fclose(f);assert(rows>=30);
 model(6.741397,.07293653,.5f,0);model(6.777220148,.075084654,.5f,0);model(6.705574444,.070788410,-.5f,0);
 model(6.741397,.07293653,.5f,.025);model(6.741397,.07293653,-.5f,.025);model(6.741397,.07293653,0,0);model(6.741397,.07293653,.5f,.1);phase_guards();
 puts("J1 S-curve: PASS (7/reduced phases, golden parity, continuity/limits/wrap, models, 100 phase/state guard cases, no restart)");return 0;
}
