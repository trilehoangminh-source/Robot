#include "j1_scurve.h"
#include <math.h>
#include <string.h>
static const int signs[7]={1,0,-1,0,-1,0,1};
bool j1_scurve_initialize(j1_scurve_t *p,float start,float target,float cruise,float accel,float jerk,uint32_t start_ms)
{
 j1_scurve_t n={0};double D,V,A,J,tj,th,tc,ta,peak,q=0,v=0,a=0,total=0;unsigned i;
 if(!p||!isfinite(start)||!isfinite(target)||!isfinite(target-start)||!isfinite(cruise)||cruise<=0||!isfinite(accel)||accel<=0||!isfinite(jerk)||jerk<=0||jerk>1000)return false;
 D=fabs((double)target-start);V=cruise;A=accel;J=jerk;
 n.start=start;n.target=target;n.start_ms=start_ms;n.jerk=jerk;n.direction=target<start?-1.0f:1.0f;n.configured=true;
 if(D==0){*p=n;return true;}
 if(V<A*A/J){tj=sqrt(V/J);th=0;}else{tj=A/J;th=V/A-tj;}
 ta=2*tj+th;peak=V;tc=D/V-ta;
 if(tc<0){
  tc=0;
  if(D<2*A*A*A/(J*J)){tj=cbrt(D/(2*J));th=0;peak=J*tj*tj;}
  else{tj=A/J;peak=2*A*D/(sqrt(A*A*tj*tj+4*A*D)+A*tj);th=peak/A-tj;}
 }
 /* Only roundoff-size negative hold times are normalized, never a negative
  * physical duration. Endpoint displacement is independently checked below. */
 if(th<0&&th> -1e-12)th=0;
 if(!isfinite(tj)||!isfinite(th)||!isfinite(tc)||tj<=0||th<0||tc<0)return false;
 n.dt[0]=n.dt[2]=n.dt[4]=n.dt[6]=(float)tj;n.dt[1]=n.dt[5]=(float)th;n.dt[3]=(float)tc;
 for(i=0;i<7;i++){
  double dt=n.dt[i],j=signs[i]*J;
  n.q[i]=(float)q;n.v[i]=(float)v;n.a[i]=(float)a;
  q+=v*dt+.5*a*dt*dt+j*dt*dt*dt/6;v+=a*dt+.5*j*dt*dt;a+=j*dt;total+=dt;
 }
 if(!isfinite(q)||!isfinite(total)||total<=0||total>10||fabs(q-D)>fmax(1e-8,D*2e-6)||fabs(v)>1e-5||fabs(a)>1e-5||peak>V*(1+1e-6))return false;
 n.q[7]=(float)D;n.v[7]=n.a[7]=0;n.total_s=(float)total;n.peak_v=(float)peak;n.peak_a=(float)(J*tj);
 n.duration_ms=(uint32_t)ceil((double)n.total_s*1000-1e-5);if(!n.duration_ms)n.duration_ms=1;
 *p=n;return true;
}
bool j1_scurve_at(const j1_scurve_t *p,float elapsed_s,j1_scurve_sample_t *out)
{
 unsigned i;float offset=0,tau,j;
 if(!p||!p->configured||!out||!isfinite(elapsed_s)||elapsed_s<0||!isfinite(p->start)||!isfinite(p->target)||!isfinite(p->total_s)||p->total_s<0)return false;
 if(p->start==p->target||elapsed_s>=p->total_s){out->theta=p->target;out->omega=out->alpha=out->jerk=0;out->phase=8;out->finished=true;return true;}
 for(i=0;i<7;i++){
  if(!isfinite(p->dt[i])||p->dt[i]<0)return false;
  if(elapsed_s<offset+p->dt[i])break;offset+=p->dt[i];
 }
 if(i==7){out->theta=p->target;out->omega=out->alpha=out->jerk=0;out->phase=8;out->finished=true;return true;}
 tau=elapsed_s-offset;j=(float)signs[i]*p->jerk;
 out->theta=p->start+p->direction*(p->q[i]+p->v[i]*tau+.5f*p->a[i]*tau*tau+j*tau*tau*tau/6);
 out->omega=p->direction*(p->v[i]+p->a[i]*tau+.5f*j*tau*tau);out->alpha=p->direction*(p->a[i]+j*tau);
 out->jerk=p->direction*j;out->phase=(uint8_t)(i+1);out->finished=false;
 return isfinite(out->theta)&&isfinite(out->omega)&&isfinite(out->alpha)&&isfinite(out->jerk);
}
bool j1_scurve_evaluate(const j1_scurve_t *p,uint32_t now,j1_scurve_sample_t *out)
{
 if(!p)return false;
 if((uint32_t)(now-p->start_ms)>=p->duration_ms)return j1_scurve_at(p,p->total_s,out);
 return j1_scurve_at(p,(float)(uint32_t)(now-p->start_ms)*.001f,out);
}
