#include "j1_estimator.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static j1_estimator_t e;
static void feed(j1_smoke_t *t,uint32_t now,int32_t delta)
{
 t->now=now;t->delta=delta;t->accumulated+=delta;
 assert(j1_estimator_step(&e,t,true));
}
int main(void)
{
 j1_smoke_t t={0};uint32_t i;float prev=0;double theta=0,w=0,ek=0,er=0;unsigned n=0;
 kalman_t saved;float k0,k1,prior;
 assert(sizeof(j1_trace_sample_t)==56);
 assert(!j1_estimator_configure(&e,NAN,J1_KALMAN_R,0));
 assert(!j1_estimator_configure(&e,.1f,0,0));
 assert(!j1_estimator_configure(&e,-1,J1_KALMAN_R,0));
 assert(j1_estimator_configure(&e,.1f,J1_KALMAN_R,1));
 t.state=J1_CAL_BASELINE;
 for(i=0;i<=500;i++)feed(&t,UINT32_MAX-200U+i,0);
 assert(e.filter.initialized && e.filter.q==0 && e.filter.w==0);
 prior=e.filter.p00+2*.001f*e.filter.p01+.000001f*e.filter.p11+.1f*.001f*.001f*.001f/3;
 k0=prior/(prior+J1_KALMAN_R);k1=(e.filter.p01+.001f*e.filter.p11+.1f*.001f*.001f/2)/(prior+J1_KALMAN_R);
 assert(fabsf(k0-.24912671f)<.0001f && fabsf(k1-35.5679458f)<.001f);
 printf("Default gain Ltheta=%.8f Lomega=%.8f; Q00=%.10g Q01=%.10g Q11=%.10g\n",k0,k1,.1*.001*.001*.001/3,.1*.001*.001/2,.1*.001);
 /* Quantized nominal motor, both directions, acceleration, coast and stationary.
  * All truth/error metrics below are synthetic only. */
 t.state=J1_CAL_DRIVE;t.applied=.15f;
 for(i=501;i<200501;i++){
  unsigned phase=(i-501)%10000U;
  double u=phase<2000?.15:phase<4000?0:phase<6000?-.15:0;
  int64_t count;
  w+=(6.741397*u-w)*(1-exp(-.001/.07293653));theta+=w*.001;
  count=(int64_t)llround(-theta*7445/6.283185307179586);
  t.delta=(int32_t)(count-t.accumulated);t.accumulated=count;t.applied=(float)u;t.now=UINT32_MAX-200U+i;
  assert(j1_estimator_step(&e,&t,true));
  assert(kalman_covariance_valid(e.filter.p00,e.filter.p01,e.filter.p11));
  if(i>1000){double a=e.filter.w-w,b=(J1_COUNT_RAD*(float)count-prev)/.001-w;ek+=a*a;er+=b*b;n++;}
  prev=J1_COUNT_RAD*(float)count;
 }
 printf("SYNTHETIC J1 200000 ticks: velocity RMSE Kalman=%.8f raw1ms=%.8f rad/s n=%u\n",sqrt(ek/n),sqrt(er/n),n);
 assert(ek<er);assert(e.count==1000 && e.frozen && e.truncated==1);
 /* Missed tick cannot masquerade as a nominal 1 ms sample. */
 saved=e.filter;t.now+=2;assert(!j1_estimator_step(&e,&t,true));
 assert(e.missed_ticks==1&&e.invalid_count==1&&memcmp(&saved,&e.filter,sizeof saved)==0);
 assert(j1_estimator_configure(&e,.03f,J1_KALMAN_R,3));
 memset(&t,0,sizeof t);t.state=J1_CAL_BASELINE;
 for(i=0;i<=200;i++)feed(&t,i,0);
 t.state=J1_CAL_DRIVE;t.applied=.15f;feed(&t,201,-1);
 t.state=J1_CAL_SETTLE;t.applied=0;feed(&t,202,-1);
 assert(e.capture_started&&e.count==1&&e.filter.w>0); /* no forced zero at PWM-off */
 for(i=203;i<=1203;i++)feed(&t,i,0);
 t.state=J1_CAL_DONE;assert(j1_trace_dump_safe(&e,&t));
 saved=e.filter;t.now++;assert(!j1_estimator_step(&e,&t,false));assert(memcmp(&saved,&e.filter,sizeof saved)==0);
 /* Numerical failure is sticky, no hidden filter reset. */
 assert(j1_estimator_configure(&e,.1f,J1_KALMAN_R,0));
 memset(&t,0,sizeof t);t.state=J1_CAL_BASELINE;
 for(i=0;i<=200;i++)feed(&t,i,0);
 e.filter.q=NAN;t.now++;assert(!j1_estimator_step(&e,&t,true));assert(!e.valid);
 {
  const float tuning[]={.03f,.1f,.3f,1.0f};unsigned j;
  for(j=0;j<4;j++){
   kalman_config_t config={tuning[j],J1_KALMAN_R,J1_KALMAN_R,0,.01f,0};kalman_t k;
   assert(kalman_initialize(&k,&config)&&kalman_reset(&k,0));saved=k;
   assert(!kalman_update(&k,.001f,NAN)&&memcmp(&saved,&k,sizeof k)==0);
   assert(!kalman_predict(&k,NAN)&&!kalman_predict(&k,0)&&!kalman_predict(&k,-.001f));
   for(i=0;i<10000;i++)assert(kalman_update(&k,.001f,0));
   assert(k.q==0&&k.w==0&&kalman_covariance_valid(k.p00,k.p01,k.p11));
  }
 }
 puts("J1 estimator: PASS (stationary, gains, quantized nominal plant +/-/coast, covariance, wrap, missed ticks, trace, numerical fault)");
 return 0;
}
