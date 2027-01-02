/* Synthetic only: identical profile/plant/initial state for PI and PI+FF.
 * No hardware communication. Reverse PWM guard is part of FF policy. */
#include "j1_velocity.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static j1_smoke_t t;static j1_estimator_t e;static j1_velocity_t v;
static uint32_t raw;static float pwm;static unsigned enables;static bool busy;
static bsp_status_t read_raw(void *p,uint32_t *r){(void)p;*r=raw;return BSP_OK;}
static bsp_status_t enable(void *p){(void)p;enables++;return BSP_OK;}
static bsp_status_t disable(void *p){(void)p;pwm=0;return BSP_OK;}
static bsp_status_t write_pwm(void *p,float u,float *applied){(void)p;if(busy){pwm=*applied=0;return BSP_BUSY;}pwm=*applied=u;return BSP_OK;}
static const j1_position_config_t cfg={.5f,3,.6f,2,.15f,.01f,.05f,10000,800,800,2,0,0,0,.4f,1.5f,40,true};
static void setup(float target,bool ff)
{
 j1_position_config_t c=cfg;const j1_io_t io={NULL,read_raw,enable,write_pwm,disable};c.target=target;c.model_ff=ff;
 raw=0;pwm=0;enables=0;busy=false;memset(&e,0,sizeof e);memset(&v,0,sizeof v);
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;
 assert(j1_scurve_arm(&v,&e,&t,0,&c));j1_velocity_step(&v,&e,&t,0,true,true,NULL);
}
static void tick(uint32_t now){t.heartbeat=now;j1_velocity_step(&v,&e,&t,now,true,true,NULL);}
static void aw_tests(void)
{
 unsigned i;float out,old;
 setup(.5f,true);v.ff_active=true;v.reference=.6f;v.desired.omega=.4f;v.desired.alpha=1.5f;
 for(i=0;i<1000;i++)assert(j1_velocity_compute(&v,-1,true,&out));
 assert(out==.15f&&v.pi.integral==0&&(v.flags&J1_V_ANTI_WINDUP)&&(v.flags&J1_V_SATURATED));
 assert(fabsf(v.u_ff-(.4f+J1_FF_TAU*1.5f)/J1_FF_K)<.000001f);
 assert(v.pi.config.out_min==-.15f&&v.pi.config.out_max==.15f);
 /* PI alone is below 15%, but adding FF exceeds it: integration must hold. */
 (void)pid_reset(&v.pi);v.reference=.5f;
 assert(j1_velocity_compute(&v,0,true,&out));
 assert(v.p_term<.15f&&v.unsaturated>.15f&&out==.15f&&v.pi.integral==0&&(v.flags&J1_V_ANTI_WINDUP));
 v.pi.integral=.15f;v.reference=0;v.desired.alpha=0;old=v.pi.integral;
 assert(j1_velocity_compute(&v,.1f,true,&out));assert(fabsf(v.pi.integral-(old-2.47229f*.1f*.001f))<.000001f);
 setup(-.5f,true);v.ff_active=true;v.reference=-.6f;v.desired.omega=-.4f;v.desired.alpha=-1.5f;
 assert(j1_velocity_compute(&v,1,true,&out)&&out==-.15f&&v.pi.integral==0);
 setup(.5f,true);v.ff_active=true;v.reference=0;v.desired.omega=.01f;v.desired.alpha=-1.5f;
 assert(j1_velocity_compute(&v,0,true,&out));assert(v.u_ff<0&&out==0&&(v.flags&J1_V_DIRECTION_INHIBITED));
 assert(j1_velocity_compute(&v,0,false,&out));assert(out==0&&v.u_ff==0&&v.ff_velocity==0&&v.ff_acceleration==0&&v.pi.integral==0);
 /* Hardware inhibition overrides both terms and rolls back the PI integral. */
 setup(.5f,true);for(i=1;i<=650;i++)tick(i);busy=true;old=v.pi.integral;tick(651);
 assert(pwm==0&&t.applied==0&&v.pi.integral==old&&(v.flags&J1_V_INHIBITED));
 j1_smoke_stop(&t,J1_USER_STOP);tick(652);assert(v.u_ff==0&&pwm==0);
}
static void guards(void)
{
 const unsigned times[7]={25,100,285,500,1275,1400,1530};unsigned phase,k;uint32_t now;
 /* Seven nominal phases plus baseline/terminal/settle, 10 guard causes. */
 for(phase=0;phase<10;phase++)for(k=0;k<10;k++){
  setup(.5f,true);now=1000+(phase<7?times[phase]:1);t.state=phase<7?J1_TRAJECTORY_TRACKING:phase==7?J1_TRAJECTORY_BASELINE:phase==8?J1_TRAJECTORY_TERMINAL:J1_TRAJECTORY_SETTLE;
  v.scurve.start_ms=v.trajectory.start_ms=1000;v.ready_ms=1000;if(phase<7){j1_scurve_sample_t sample;assert(j1_scurve_evaluate(&v.scurve,now,&sample)&&sample.phase==phase+1);v.phase=sample.phase;}
  v.trajectory_started=true;t.last_step=e.last_ms=now-1;
  e.seen=true;e.filter.initialized=e.valid=true;t.last_motion=t.heartbeat=now;
  v.ff_velocity=.05f;v.ff_acceleration=.01f;v.u_ff=.06f;
  if(k==0)j1_smoke_stop(&t,J1_USER_STOP);if(k==1)t.heartbeat=now-500;if(k==2)j1_smoke_stop(&t,J1_INTERLOCK);
  if(k==3)raw=100;if(k==4)e.filter.p00=NAN;if(k==5){t.travel_limit=1;raw=1;}if(k==6){t.position_limit=1;raw=1;}
  if(k==7){t.accumulated=INT64_MAX;raw=1;}
  j1_velocity_step(&v,&e,&t,now,k!=8,k!=9,NULL);
  assert((t.state==J1_FAULT||t.state==J1_ABORTED)&&pwm==0&&v.u_ff==0&&v.ff_velocity==0&&v.ff_acceleration==0&&v.pi.integral==0);
  {unsigned reason=t.reason;tick(now+1);assert(t.reason==reason&&pwm==0&&v.u_ff==0);}
 }
}
static void comparison(FILE *f,unsigned case_id,double gain,double tau,float target,double deadzone,bool ff)
{
 double w=0,theta=0,position_sq=0,velocity_sq=0,nominal_sq=0,peak=0;unsigned now,n=0,dir_gate=0,negative=0;
 unsigned terminal=0,state=0,reason=0;int64_t endpoint=0;float previous=0,max_pwm=0;
 setup(target,ff);
 for(now=1;now<=12000;now++){
  double drive=fabs((double)pwm)<deadzone?0:pwm;
  w+=(gain*drive-w)*(1-exp(-.001/tau));theta+=w*.001;raw=(uint32_t)(int64_t)llround(-theta*7445/6.283185307179586);tick(now);
  assert(fabsf(pwm)<=.15f&&fabsf(v.pi.integral)<=.150001f&&!(v.flags&(J1_V_MINIMUM|J1_V_BRAKING)));
  if(ff)assert(target*pwm>=0);
  if(t.state==J1_TRAJECTORY_TRACKING){
   double pe=v.desired.theta-e.filter.q,ve=v.reference-e.filter.w,ne=v.desired.omega-e.filter.w;
   position_sq+=pe*pe;velocity_sq+=ve*ve;nominal_sq+=ne*ne;n++;
   assert(fabsf(v.reference-previous)<=.002001f);if(v.flags&J1_V_DIRECTION_INHIBITED)dir_gate++;if(pwm*target<0)negative++;
  }
  previous=v.reference;if(fabsf(pwm)>max_pwm)max_pwm=fabsf(pwm);
  if((target>=0?theta-target:target-theta)>peak)peak=target>=0?theta-target:target-theta;
  if(!terminal&&(t.state==J1_FAULT||t.state==J1_TRAJECTORY_DONE)){
   terminal=now;state=t.state;reason=t.reason;endpoint=t.accumulated;
   assert(pwm==0&&v.u_ff==0&&v.pi.integral==0);
  }
  if(terminal&&now>=terminal+1000)break;
 }
 assert(terminal&&now<=12000&&pwm==0&&t.reason==reason&&enables==(target==0?0U:1U));
 assert(reason==J1_OK||reason==J1_POSITION_FINAL||reason==J1_NO_COUNTS);
 assert(!j1_scurve_arm(&v,&e,&t,now+1,&cfg));
 fprintf(f,"%u,%u,%.8f,%.8f,%.3f,%.4f,%u,%u,%u,%lld,%lld,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%u,%u,%u,%u,%.6f,%u,%s\n",case_id,ff,gain,tau,target,deadzone,state,reason,terminal,(long long)endpoint,(long long)t.accumulated,target-J1_COUNT_RAD*(double)endpoint,target-J1_COUNT_RAD*(double)t.accumulated,n?sqrt(position_sq/n):0,n?sqrt(velocity_sq/n):0,n?sqrt(nominal_sq/n):0,peak,v.first_pwm_ms,v.first_count_ms,dir_gate,negative,max_pwm,n,terminal>=v.ready_ms+v.position_config.duration_ms?"full_tracking_window":"partial_startup");
 printf("SYNTHETIC J1B15 case=%u FF=%u target=%+.1f state=%u reason=%u count=%lld error=%.8f pos_RMSE=%.6f reverse_gates=%u\n",case_id,ff,target,state,reason,(long long)endpoint,target-J1_COUNT_RAD*(double)endpoint,n?sqrt(position_sq/n):0,dir_gate);
}
int main(void)
{
 unsigned model,dir,ff;FILE *f;const double gains[]={6.741397,6.777220148,6.705574444,6.741397*.8,6.741397*1.2,6.741397,6.741397};
 const double taus[]={.07293653,.075084654,.070788410,.07293653*1.2,.07293653*.8,.07293653,.07293653};
 aw_tests();guards();
 setup(0,true);for(model=1;model<=2000;model++)tick(model);
 assert(enables==0&&pwm==0&&v.u_ff==0&&t.state==J1_TRAJECTORY_DONE);
 setup(.5f,true);t.state=J1_TRAJECTORY_TERMINAL;t.last_step=e.last_ms=2699;e.seen=true;e.filter.initialized=e.valid=true;
 v.ready_ms=1000;v.scurve.start_ms=v.trajectory.start_ms=1000;v.reference=.02f;t.last_motion=2550;tick(2700);
 assert(t.reason==J1_NO_COUNTS&&pwm==0&&v.u_ff==0&&v.diagnostic.fault_ff==0);
 assert(fopen_s(&f,"build/j1b15_synthetic_comparison.csv","w")==0&&f);
 fputs("case,ff,gain,tau,target,deadzone,state,reason,terminal_ms,endpoint_count,observed_count,endpoint_error,observed_error,position_rmse,velocity_rmse_vs_ref,velocity_rmse_vs_nominal,overshoot,first_pwm_ms,first_count_ms,direction_gated_ticks,reverse_pwm_ticks,max_pwm,tracking_samples,metrics_scope\n",f);
 for(model=0;model<7;model++)for(dir=0;dir<2;dir++)for(ff=0;ff<2;ff++)comparison(f,model,gains[model],taus[model],dir?-.5f:.5f,model==5?.025:model==6?.1:0,ff!=0);
 fclose(f);puts("J1 model FF: PASS (total-output AW, clamps/inhibition/reset, 100 safety cases, 28 paired synthetic runs)");return 0;
}
