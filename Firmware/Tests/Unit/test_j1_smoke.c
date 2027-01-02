#include "j1_smoke.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef struct { uint32_t raw;float pwm;unsigned enables,disables,writes;bool read_fail,write_fail,enable_fail,disable_fail; } mock_t;
static bsp_status_t read_count(void *p,uint32_t *out)
{ mock_t *m=p;*out=m->raw;return m->read_fail?BSP_IO_ERROR:BSP_OK; }
static bsp_status_t enable(void *p)
{ mock_t *m=p;m->enables++;return m->enable_fail?BSP_IO_ERROR:BSP_OK; }
static bsp_status_t write_pwm(void *p,float u,float *out)
{ mock_t *m=p;m->writes++;assert(u<=0.15f&&u>= -0.15f);m->pwm=*out=u;return m->write_fail?BSP_IO_ERROR:BSP_OK; }
static bsp_status_t disable(void *p)
{ mock_t *m=p;m->disables++;m->pwm=0;return m->disable_fail?BSP_IO_ERROR:BSP_OK; }
static void setup_cycles(j1_smoke_t *t,mock_t *m,uint32_t now,uint8_t cycles)
{
 j1_io_t io={m,read_count,enable,write_pwm,disable};memset(m,0,sizeof *m);
 j1_smoke_initialize(t,&io);assert(m->enables==0&&m->writes==0);
 assert(t->target_cycles==J1_DEFAULT_CYCLES);t->target_cycles=cycles;
 j1_smoke_step(t,now,true,true);t->ping_verified=true;t->heartbeat_valid=true;t->heartbeat=now;
 assert(j1_smoke_start(t,now));j1_smoke_step(t,now,true,true);
}
static void setup(j1_smoke_t *t,mock_t *m,uint32_t now)
{ setup_cycles(t,m,now,J1_DEFAULT_CYCLES); }
static void tick(j1_smoke_t *t,mock_t *m,uint32_t now,bool motion)
{
 if(motion && now%100U==0U) {if(m->pwm>0)m->raw++;if(m->pwm<0)m->raw--;}
 t->heartbeat=now;j1_smoke_step(t,now,true,true);
}
static void timeline(uint32_t start,uint8_t cycles)
{
 j1_smoke_t t;mock_t m;uint32_t i;
 setup_cycles(&t,&m,start,cycles);
 for(i=1;i<=3000U*cycles;i++) {
  unsigned phase=i%3000U;uint8_t expected;
  tick(&t,&m,start+i,true);
  expected=phase<1000?J1_FORWARD:phase<1500?J1_STOP_1:phase<2500?J1_REVERSE:J1_STOP_2;
  if(i==3000U*cycles)expected=J1_COMPLETE;
  assert(t.state==expected);assert(t.cycle==i/3000U);
  if(expected==J1_STOP_1||expected==J1_STOP_2||expected==J1_COMPLETE)assert(m.pwm==0);
 }
 assert(m.enables==1&&m.disables==1&&t.reason==J1_OK);
 assert(!j1_smoke_start(&t,start+3000U*cycles+1U));
 j1_smoke_stop(&t,J1_USER_STOP);assert(t.state==J1_COMPLETE);
 for(i=3000U*cycles+1U;i<3000U*cycles+1000U;i++)tick(&t,&m,start+i,true);
 assert(m.enables==1&&m.pwm==0);
}
static void limits_and_measurement(void)
{
 j1_smoke_t t;mock_t m={0};uint32_t i;unsigned enabled;
 j1_io_t io={&m,read_count,enable,write_pwm,disable};
 j1_smoke_initialize(&t,&io);
 assert(t.travel_limit==256&&t.position_limit==256);
 assert(!j1_smoke_configure(&t,10,0,256,1000,1000));
 assert(!j1_smoke_configure(&t,10,256,0,1000,1000));
 assert(!j1_smoke_configure(&t,10,J1_CONFIG_LIMIT_COUNTS+1U,256,1000,1000));
 assert(!j1_smoke_configure(&t,10,256,J1_CONFIG_LIMIT_COUNTS+1U,1000,1000));
 assert(j1_smoke_configure(&t,10,10000,1000,1000,1000));
 j1_smoke_step(&t,0,true,true);m.raw=1234;
 t.ping_verified=t.heartbeat_valid=true;t.heartbeat=0;
 assert(j1_smoke_start(&t,0));assert(t.raw==1234&&t.accumulated==0&&t.path==0);
 assert(!j1_smoke_configure(&t,1,256,256,1000,1000));
 /* Negative FORWARD feedback is preserved. A return to the origin does
  * not refund the cumulative budget. */
 m.raw-=10;tick(&t,&m,1,false);assert(t.accumulated== -10&&t.path==10);
 m.raw+=10;tick(&t,&m,2,false);assert(t.accumulated==0&&t.path==20);
 j1_smoke_stop(&t,J1_USER_STOP);m.raw+=5;tick(&t,&m,3,false);
 assert(t.accumulated==5&&t.path==25&&t.reason==J1_USER_STOP);
 for(i=0;i<2;i++) {
  setup(&t,&m,0);t.travel_limit=1000;t.position_limit=10;
  m.raw=i?10U:UINT32_MAX-9U;tick(&t,&m,1,false);
  assert(t.reason==J1_POSITION&&t.path==10&&m.pwm==0);
 }
 /* Known synthetic 1 count/ms exceeds the old 256 budget yet completes
  * all ten unchanged phases with explicitly configured test-only limits. */
 setup(&t,&m,0);t.travel_limit=25000;t.position_limit=2000;
 for(i=1;i<=30000;i++) {
  if(m.pwm>0)m.raw--;else if(m.pwm<0)m.raw++;
  tick(&t,&m,i,false);
 }
 assert(t.state==J1_COMPLETE&&t.cycle==10&&t.path==20000&&t.accumulated==0);
 /* Passive output-shaft measurement never enables or writes PWM.
  * It measures hand motion beyond motor-test limits, without actuation. */
 memset(&m,0,sizeof m);j1_smoke_initialize(&t,&io);
 j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;
 assert(j1_smoke_measure(&t,0));enabled=m.enables;
 for(i=1;i<=4096;i++){m.raw++;tick(&t,&m,i,false);}
 assert(t.state==J1_MEASURING&&t.accumulated==4096&&t.path==4096);
 assert(enabled==0&&m.enables==0&&m.writes==0&&m.pwm==0);
 t.last_step=J1_MEASURE_TIMEOUT_MS-1U;t.heartbeat=J1_MEASURE_TIMEOUT_MS;
 j1_smoke_step(&t,J1_MEASURE_TIMEOUT_MS,true,true);
 assert(t.reason==J1_TIMEOUT&&m.enables==0&&m.writes==0);
}
static void calibration(void)
{
 j1_smoke_t t;mock_t m={0};uint32_t i;
 j1_io_t io={&m,read_count,enable,write_pwm,disable};
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);
 t.ping_verified=t.heartbeat_valid=true;
 assert(!j1_cal_arm(&t,0,.16f,10000,10000));
 assert(j1_cal_arm(&t,0,-.15f,10000,10000));
 assert(!j1_cal_move(&t,0,1000,false));
 for(i=1;i<=150;i++)tick(&t,&m,i,false);
 assert(t.state==J1_CAL_READY&&m.enables==0);
 assert(!j1_cal_move(&t,150,60001,false));
 assert(j1_cal_move(&t,150,60000,false));
 for(i=151;i<=250;i++){m.raw--;tick(&t,&m,i,false);}
 j1_smoke_stop(&t,J1_USER_STOP);assert(t.state==J1_CAL_SETTLE&&m.pwm==0);
 for(i=251;i<=260;i++){m.raw--;tick(&t,&m,i,false);}
 for(i=261;i<=750;i++)tick(&t,&m,i,false);
 assert(t.state==J1_CAL_STABLE&&t.accumulated== -110);
 assert(!j1_cal_move(&t,750,201,true));
 assert(j1_cal_move(&t,750,50,true));
 for(i=751;i<=800;i++){m.raw--;tick(&t,&m,i,false);}
 assert(t.state==J1_CAL_SETTLE&&m.pwm==0);
 for(i=801;i<=1300;i++)tick(&t,&m,i,false);
 assert(t.state==J1_CAL_STABLE&&t.accumulated== -160);
 t.cal_jogs=20;assert(!j1_cal_move(&t,1300,50,true));
 t.last_step=1799;t.heartbeat=1300;j1_smoke_step(&t,1800,true,true);
 assert(t.state==J1_FAULT&&t.reason==J1_HEARTBEAT);
 assert(!j1_cal_move(&t,1800,50,true));
 memset(&m,0,sizeof m);j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);
 t.ping_verified=t.heartbeat_valid=true;assert(j1_cal_arm(&t,0,.15f,10000,10000));
 t.last_step=J1_CAL_SESSION_MS-2U;t.heartbeat=J1_CAL_SESSION_MS-1U;
 j1_smoke_step(&t,J1_CAL_SESSION_MS-1U,true,true);assert(t.state!=J1_FAULT);
 t.heartbeat=J1_CAL_SESSION_MS;j1_smoke_step(&t,J1_CAL_SESSION_MS,true,true);
 assert(t.state==J1_FAULT&&t.reason==J1_TIMEOUT);
}
static void step_response(void)
{
 j1_smoke_t t;mock_t m={0};uint32_t i;
 j1_io_t io={&m,read_count,enable,write_pwm,disable};
 j1_smoke_initialize(&t,&io);j1_smoke_step(&t,0,true,true);t.ping_verified=t.heartbeat_valid=true;
 assert(j1_cal_arm(&t,0,.15f,25000,25000));t.step_response=true;t.step_duration=2000;
 for(i=1;i<500;i++)tick(&t,&m,i,false);
 assert(t.state==J1_CAL_BASELINE&&m.enables==0);
 tick(&t,&m,500,false);assert(t.state==J1_CAL_DRIVE&&m.pwm==.15f);
 for(i=501;i<=2500;i++){if(m.pwm>0)m.raw++;tick(&t,&m,i,false);}
 assert(t.state==J1_CAL_SETTLE&&m.pwm==0);
 for(i=2501;i<=2600;i++){m.raw++;tick(&t,&m,i,false);}
 for(i=2601;i<3500;i++)tick(&t,&m,i,false);
 assert(t.state==J1_CAL_SETTLE);
 tick(&t,&m,3500,false);assert(t.state==J1_CAL_DONE&&t.accumulated==2100);
}
int main(void)
{
 j1_smoke_t t;mock_t m;uint32_t i;unsigned state;
 for(state=1;state<=J1_MAX_CYCLES;state++)timeline(0,(uint8_t)state);
 timeline(UINT32_MAX-1500U,J1_MAX_CYCLES);
 limits_and_measurement();calibration();step_response();
 for(state=J1_FORWARD;state<=J1_STOP_2;state++) {
  setup(&t,&m,0);t.continuous=true;t.state=(uint8_t)state;
  j1_smoke_stop(&t,J1_USER_STOP);assert(t.state==J1_ABORTED&&m.pwm==0);
 }
 setup(&t,&m,0);t.continuous=true;t.last_step=499;
 j1_smoke_step(&t,500,true,true);assert(t.reason==J1_HEARTBEAT);
 setup(&t,&m,0);t.continuous=true;m.read_fail=true;
 tick(&t,&m,1,false);assert(t.reason==J1_ENCODER);
 setup(&t,&m,0);t.continuous=true;
 for(i=1;i<=150;i++)tick(&t,&m,i,false);
 assert(t.reason==J1_NO_COUNTS);

 setup(&t,&m,0);t.continuous=true;
 for(i=1;i<=60000;i++) {if(m.pwm>0)m.raw++;else if(m.pwm<0)m.raw--;tick(&t,&m,i,false);}
 assert(t.cycle==20&&t.path==40000&&t.state==J1_FORWARD);
 t.path=UINT64_MAX;m.raw++;tick(&t,&m,60001,false);
 assert(t.reason==J1_COUNTER&&m.pwm==0);
 setup(&t,&m,0);t.continuous=true;t.accumulated=INT64_MAX;m.raw++;
 tick(&t,&m,1,false);assert(t.reason==J1_COUNTER);
 setup(&t,&m,0);t.continuous=true;t.cycle=UINT64_MAX;t.state=J1_STOP_2;
 for(i=1;i<=500;i++)tick(&t,&m,i,false);
 assert(t.reason==J1_COUNTER);

 /* Different drive times retain exact stop windows and reject an unsafe budget. */
 setup_cycles(&t,&m,0,1);t.forward_ms=600;t.reverse_ms=900;
 for(i=1;i<=2500;i++) {tick(&t,&m,i,true);
  if(i==600)assert(t.state==J1_STOP_1&&m.pwm==0);
  if(i==1100)assert(t.state==J1_REVERSE&&m.pwm<0);
  if(i==2000)assert(t.state==J1_STOP_2&&m.pwm==0);
 }
 assert(t.state==J1_COMPLETE);
 for(state=J1_STOP_1;state<=J1_STOP_2;state+=2) {
  setup(&t,&m,0);t.state=(uint8_t)state;t.entered=0;t.last_motion=0;
  for(i=1;i<500;i++){if(i==400)m.raw++;tick(&t,&m,i,false);}
  tick(&t,&m,500,false);assert(t.state==J1_FAULT&&t.reason==J1_NOT_STOPPED&&m.pwm==0);
 }
 setup(&t,&m,0);t.state=J1_IDLE;t.used=false;
 assert(!j1_smoke_configure(&t,10,256,256,1000,1050));
 assert(!j1_smoke_configure(&t,1,256,256,0,1000));
 /* Reject out-of-range cycle counts without enabling. */
 setup(&t,&m,0);t.state=J1_IDLE;t.used=false;t.target_cycles=0;
 assert(!j1_smoke_start(&t,0));t.target_cycles=J1_MAX_CYCLES+1;
 assert(!j1_smoke_start(&t,0));
 /* STOP in every state, including idle and terminal states. */
 for(state=J1_IDLE;state<=J1_FAULT;state++) {
  setup(&t,&m,0);t.state=(uint8_t)state;j1_smoke_stop(&t,J1_USER_STOP);
  assert(m.pwm==0&&m.disables==1&&!j1_smoke_start(&t,1));
  if(state<J1_COMPLETE)assert(t.state==J1_ABORTED);
 }
 setup(&t,&m,0);t.ping_verified=false;t.state=J1_IDLE;t.used=false;assert(!j1_smoke_start(&t,0));
 t.ping_verified=true;t.heartbeat_valid=false;assert(!j1_smoke_start(&t,0));
 t.heartbeat_valid=true;assert(!j1_smoke_start(&t,500));
 setup(&t,&m,0);j1_smoke_step(&t,1,false,true);assert(t.reason==J1_LINK&&m.pwm==0);
 setup(&t,&m,0);j1_smoke_step(&t,1,true,false);assert(t.reason==J1_TIMING&&m.pwm==0);
 setup(&t,&m,0);j1_smoke_step(&t,3,true,true);assert(t.reason==J1_TIMING);
 setup(&t,&m,0);t.last_step=499;j1_smoke_step(&t,500,true,true);assert(t.reason==J1_HEARTBEAT);
 setup(&t,&m,0);t.last_step=J1_TEST_TIMEOUT_MS-1U;t.heartbeat=J1_TEST_TIMEOUT_MS;
 j1_smoke_step(&t,J1_TEST_TIMEOUT_MS,true,true);assert(t.reason==J1_TIMEOUT);
 /* Phase bookkeeping cannot extend the wall-clock ceiling, even at zero PWM. */
 setup(&t,&m,0);t.state=J1_STOP_1;
 for(i=1;i<=J1_TEST_TIMEOUT_MS;i++){t.entered=i;tick(&t,&m,i,false);}
 assert(t.reason==J1_TIMEOUT&&m.pwm==0&&t.cycle==0);
 /* Coast counts during either stop phase consume the same run-wide budget. */
 for(state=J1_STOP_1;state<=J1_STOP_2;state+=2) {
  setup(&t,&m,0);t.state=(uint8_t)state;t.path=254;
  m.raw=1;tick(&t,&m,1,false);assert(t.path==255&&t.reason==J1_OK);
  m.raw=2;tick(&t,&m,2,false);assert(t.reason==J1_TRAVEL&&m.pwm==0);
 }
 setup(&t,&m,0);m.read_fail=true;j1_smoke_step(&t,1,true,true);assert(t.reason==J1_ENCODER);
 setup(&t,&m,0);m.raw=0x80000000U;j1_smoke_step(&t,1,true,true);assert(t.reason==J1_ENCODER);
 setup(&t,&m,0);m.raw=33;j1_smoke_step(&t,1,true,true);assert(t.reason==J1_ENCODER);
 setup(&t,&m,0);m.write_fail=true;j1_smoke_step(&t,1,true,true);assert(t.reason==J1_DRIVER);
 setup(&t,&m,0);t.state=99;j1_smoke_step(&t,1,true,true);assert(t.state==J1_FAULT&&m.pwm==0);
 setup(&t,&m,0);j1_smoke_stop(&t,J1_USER_STOP);t.state=J1_IDLE;t.used=false;m.enable_fail=true;
 assert(!j1_smoke_start(&t,1)&&t.reason==J1_DRIVER&&m.pwm==0);
 setup(&t,&m,0);m.disable_fail=true;j1_smoke_stop(&t,J1_USER_STOP);assert(t.reason==J1_DRIVER);
 setup(&t,&m,0);for(i=1;i<=150;i++)tick(&t,&m,i,false);
 assert(t.reason==J1_NO_COUNTS&&m.pwm==0);
 /* One early pulse cannot hide a later stall. */
 setup(&t,&m,0);m.raw=1;tick(&t,&m,1,false);
 for(i=2;i<=151;i++)tick(&t,&m,i,false);
 assert(t.reason==J1_NO_COUNTS);
 setup(&t,&m,0);for(i=1;i<=8;i++){m.raw+=32;tick(&t,&m,i,false);}
 assert(t.reason==J1_TRAVEL&&m.pwm==0);
 setup(&t,&m,0);t.raw=m.raw=UINT32_MAX;m.raw=0;tick(&t,&m,1,false);assert(t.delta==1);
 m.raw=UINT32_MAX;tick(&t,&m,2,false);assert(t.delta== -1);
 puts("j1_smoke: PASS (timing, wrap, STOP all states, no auto-start/restart, heartbeat/link, timeout, encoder, path, driver)");
 return 0;
}
