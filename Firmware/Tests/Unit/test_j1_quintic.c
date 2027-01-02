#include "j1_quintic.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
int main(void)
{
 j1_quintic_t q;j1_quintic_sample_t s;unsigned i;float previous=-1;
 FILE *f;char header[256];double start,target,theta,omega,alpha;unsigned duration,elapsed,rows=0;
 assert(!j1_quintic_initialize(&q,NAN,1,2000,0));assert(!j1_quintic_initialize(&q,0,INFINITY,2000,0));
 assert(!j1_quintic_initialize(&q,0,1,0,0));assert(!j1_quintic_initialize(&q,0,1,10001,0));
 assert(j1_quintic_feasible(.5f,2000,.6f,2));assert(!j1_quintic_feasible(.5f,1000,.6f,2));
 assert(!j1_quintic_feasible(.5f,2000,.6f,.5f));assert(!j1_quintic_feasible(NAN,2000,.6f,2));
 assert(j1_quintic_initialize(&q,0,.5f,2000,UINT32_MAX-100));
 for(i=0;i<=2100;i++){
  assert(j1_quintic_evaluate(&q,q.start_ms+i,&s));assert(s.theta>=previous-.000001f);previous=s.theta;
  assert(s.omega>=0&&s.omega<=.468751f&&fabsf(s.alpha)<=.721689f);
  if(!i)assert(s.theta==0&&s.omega==0&&s.alpha==0&&!s.finished);
  if(i>=2000)assert(s.theta==.5f&&s.omega==0&&s.alpha==0&&s.finished);
 }
 assert(j1_quintic_initialize(&q,.3f,.3f,2000,0));assert(j1_quintic_evaluate(&q,1000,&s));assert(s.theta==.3f&&s.omega==0&&s.alpha==0);
 assert(j1_quintic_initialize(&q,0,-.5f,2000,0));previous=0;
 for(i=0;i<=2000;i++){assert(j1_quintic_evaluate(&q,i,&s));assert(s.theta<=previous+.000001f&&s.omega<=0);previous=s.theta;}
 assert(j1_quintic_initialize(&q,0,1,10000,0));assert(j1_quintic_evaluate(&q,2113,&s));
 assert(fabsf(s.alpha-.057735027f)<.000001f);assert(j1_quintic_evaluate(&q,5000,&s));assert(fabsf(s.omega-.1875f)<.000001f);
 assert(fopen_s(&f,"../Fixtures/j1_quintic_golden.csv","r")==0);assert(f);assert(fgets(header,sizeof header,f));
 while(fscanf_s(f,"%lf,%lf,%u,%u,%lf,%lf,%lf",&start,&target,&duration,&elapsed,&theta,&omega,&alpha)==7){
  assert(j1_quintic_initialize(&q,(float)start,(float)target,duration,UINT32_MAX-100));
  assert(j1_quintic_evaluate(&q,q.start_ms+elapsed,&s));
  assert(fabs((double)s.theta-theta)<.000002&&fabs((double)s.omega-omega)<.000002&&fabs((double)s.alpha-alpha)<.000003);rows++;
 }
 fclose(f);assert(rows>=30);
 puts("J1 Quintic: PASS (Host golden vectors, endpoints, zero, wrap, extrema, monotonicity, feasibility)");return 0;
}
