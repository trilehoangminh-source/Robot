#include "j1_quintic.h"
#include <math.h>
#include <stddef.h>
bool j1_quintic_initialize(j1_quintic_t *q,float start,float target,uint32_t duration_ms,uint32_t start_ms)
{
 if(!q||!isfinite(start)||!isfinite(target)||!isfinite(target-start)||!duration_ms||duration_ms>10000U)return false;
 q->start=start;q->target=target;q->duration_ms=duration_ms;q->start_ms=start_ms;return true;
}
bool j1_quintic_evaluate(const j1_quintic_t *q,uint32_t now,j1_quintic_sample_t *out)
{
 float u,T,d,s,sd,sdd;uint32_t elapsed;
 if(!q||!out||!q->duration_ms||q->duration_ms>10000U||!isfinite(q->start)||!isfinite(q->target)||!isfinite(q->target-q->start))return false;
 elapsed=now-q->start_ms;
 /* Unsigned subtraction handles uint32 wrap. Caller supplies monotonic MCU
  * timestamps; a backwards clock is a timing fault in the control engine. */
 out->elapsed_ms=elapsed<q->duration_ms?elapsed:q->duration_ms;out->finished=elapsed>=q->duration_ms;
 if(!elapsed||out->finished||q->start==q->target){
  out->theta=out->finished?q->target:q->start;out->omega=out->alpha=0;return true;
 }
 T=(float)q->duration_ms*.001f;u=(float)elapsed/(float)q->duration_ms;d=q->target-q->start;
 /* Host time_scaling_arrays(): factored polynomial reduces cancellation. */
 s=u*u*u*(10+u*(-15+6*u));sd=30*u*u*(1-u)*(1-u)/T;
 sdd=60*u*(1-u)*(1-2*u)/(T*T);
 out->theta=q->start+d*s;out->omega=d*sd;out->alpha=d*sdd;
 return isfinite(out->theta)&&isfinite(out->omega)&&isfinite(out->alpha);
}
bool j1_quintic_feasible(float d,uint32_t duration_ms,float vl,float al)
{
 double T=(double)duration_ms*.001;
 return isfinite(d)&&duration_ms>0&&duration_ms<=10000U&&isfinite(vl)&&vl>0&&isfinite(al)&&al>0&&
  1.875*fabs((double)d)/T<=(double)vl&&5.773502692*fabs((double)d)/(T*T)<=(double)al;
}
