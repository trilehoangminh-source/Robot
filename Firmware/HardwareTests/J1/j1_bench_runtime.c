#include "j1_smoke.h"
#include "j1_estimator.h"
#include "j1_velocity.h"
#include <string.h>
#if J1_BENCH_ENABLED && (!defined(TASKS_HOST_TEST) || defined(J1_BENCH_RUNTIME_TEST))
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp_timebase.h"
#include "bsp_timer.h"
#include "bsp_uart.h"
#include "bsp_encoder.h"
#include "motor.h"
#include "shared_data.h"

/* Deliberately bypass calibrated motor/angle APIs ONLY in this bench target.
 * Raw electrical A/B polarity is reported, never saved as motor_sign. */
static mdd3a_t driver;
static TaskHandle_t handle;
static j1_estimator_t estimator;
static j1_velocity_t velocity;
static uint32_t cycle_now(void){return DWT->CYCCNT;}
/* ARM preparation and state stepping share exactly one hardware sample per tick. */
static bool raw_cached;
static uint32_t raw_value;
static bsp_status_t raw_status;
static bsp_status_t read_raw(void *ctx,uint32_t *raw)
{ (void)ctx;if(!raw_cached){raw_status=bsp_encoder_read_raw(0,&raw_value);raw_cached=true;}*raw=raw_value;return raw_status; }
static bsp_status_t enable(void *ctx) { (void)ctx;return mdd3a_enable(&driver,0); }
static bsp_status_t write_pwm(void *ctx,float u,float *applied)
{ bsp_status_t s;(void)ctx;s=mdd3a_write(&driver,0,u);*applied=driver.applied;return s; }
static bsp_status_t disable(void *ctx) { (void)ctx;return mdd3a_disable(&driver,0); }
static void release(void *ctx)
{ BaseType_t wake=pdFALSE;(void)ctx;vTaskNotifyGiveFromISR(handle,&wake);portYIELD_FROM_ISR(wake); }
static void reply(const command_t *c,uint8_t id,uint8_t status)
{ frame_t f={0};f.id=id;f.seq=c->seq;f.length=2;f.payload[0]=c->id;f.payload[1]=status;
 if(c->id==COMM_CMD_STOP)shared_stop_response(&f);else if(!shared_response_push(&f))shared_stop_request(); }
static void report(const j1_smoke_t *t)
{
 frame_t f={0};uint64_t count=(uint64_t)t->accumulated;unsigned i;
 f.id=0x92;f.length=68;
 protocol_put_u32(f.payload,t->now);protocol_put_u32(f.payload+4,t->raw);
 protocol_put_u32(f.payload+8,(uint32_t)t->delta);
 for(i=0;i<8;i++)f.payload[12+i]=(uint8_t)(count>>(8U*i));
 (void)protocol_put_float(f.payload+20,t->requested);(void)protocol_put_float(f.payload+24,t->applied);
 f.payload[28]=t->state;f.payload[29]=t->reason;f.payload[30]=(uint8_t)t->cycle;f.payload[31]=(uint8_t)t->driver_status;
 protocol_put_u32(f.payload+32,(uint32_t)t->path);
 protocol_put_u32(f.payload+36,t->travel_limit);protocol_put_u32(f.payload+40,t->position_limit);
 for(i=0;i<8;i++){f.payload[44+i]=(uint8_t)(t->cycle>>(8U*i));f.payload[52+i]=(uint8_t)(t->path>>(8U*i));}
 protocol_put_u32(f.payload+60,t->stop_ms);protocol_put_u32(f.payload+64,t->continuous?1U:0U);
 if(estimator.enabled){
  f.length=112;
  (void)protocol_put_float(f.payload+68,estimator.theta_raw);
  (void)protocol_put_float(f.payload+72,estimator.omega_raw);
  (void)protocol_put_float(f.payload+76,estimator.filter.initialized?estimator.filter.q:0);
  (void)protocol_put_float(f.payload+80,estimator.filter.initialized?estimator.filter.w:0);
  protocol_put_u32(f.payload+84,j1_estimator_status(&estimator,t));
  protocol_put_u32(f.payload+88,estimator.missed_ticks);
  protocol_put_u32(f.payload+92,estimator.invalid_count);
  protocol_put_u32(f.payload+96,estimator.cycles);
  protocol_put_u32(f.payload+100,estimator.max_cycles);
  (void)protocol_put_float(f.payload+104,estimator.innovation);
  protocol_put_u32(f.payload+108,estimator.truncated);
 }
 /* Bounded response queue; failure stops the test, never blocks Control. */
 if(!shared_response_push(&f))shared_stop_request();
 if(velocity.enabled){
  memset(&f,0,sizeof f);f.id=0x93;f.length=48;
  protocol_put_u32(f.payload,t->now);
  (void)protocol_put_float(f.payload+4,velocity.position_mode?velocity.outer_limited:velocity.config.target);(void)protocol_put_float(f.payload+8,velocity.reference);
  (void)protocol_put_float(f.payload+12,velocity.error);(void)protocol_put_float(f.payload+16,velocity.p_term);
  (void)protocol_put_float(f.payload+20,velocity.i_term);(void)protocol_put_float(f.payload+24,velocity.unsaturated);
  protocol_put_u32(f.payload+28,velocity.flags);protocol_put_u32(f.payload+32,velocity.pi_cycles);
  protocol_put_u32(f.payload+36,velocity.pi_max_cycles);protocol_put_u32(f.payload+40,velocity.control_cycles);protocol_put_u32(f.payload+44,velocity.control_max_cycles);
  if(velocity.position_mode){
   f.length=80;
   (void)protocol_put_float(f.payload+48,velocity.trajectory_mode?velocity.desired.theta:velocity.position_config.target);(void)protocol_put_float(f.payload+52,velocity.position_error);
   (void)protocol_put_float(f.payload+56,velocity.outer_request);(void)protocol_put_float(f.payload+60,velocity.outer_limited);
   protocol_put_u32(f.payload+64,velocity.outer_updates);protocol_put_u32(f.payload+68,velocity.arrival_candidate?1U:0U);
   protocol_put_u32(f.payload+72,velocity.outer_cycles);protocol_put_u32(f.payload+76,velocity.outer_max_cycles);
   if(velocity.trajectory_mode){
    f.length=104;(void)protocol_put_float(f.payload+80,velocity.desired.omega);(void)protocol_put_float(f.payload+84,velocity.desired.alpha);
    (void)protocol_put_float(f.payload+88,velocity.trajectory_command);protocol_put_u32(f.payload+92,velocity.trajectory_started?(uint32_t)(t->now-velocity.trajectory.start_ms):0);
    protocol_put_u32(f.payload+96,velocity.trajectory_cycles);protocol_put_u32(f.payload+100,velocity.trajectory_max_cycles);
    if(velocity.scurve_mode){f.length=116;(void)protocol_put_float(f.payload+104,velocity.nominal_jerk);protocol_put_u32(f.payload+108,velocity.phase);protocol_put_u32(f.payload+112,2);
     if(velocity.model_ff){f.length=128;(void)protocol_put_float(f.payload+116,velocity.ff_velocity);(void)protocol_put_float(f.payload+120,velocity.ff_acceleration);(void)protocol_put_float(f.payload+124,velocity.u_ff);}
    }
   }
  }
  if(!shared_response_push(&f))shared_stop_request();
 }
}
void j1_bench_run(void)
{
 static j1_smoke_t test;static shared_snapshot_t snapshot;
 const j1_io_t io={NULL,read_raw,enable,write_pwm,disable};
 uint32_t now,last_report=0,token;bool probe=false,trace_dumping=false;
 j1_smoke_initialize(&test,&io);
 snapshot.startup_blocked=true;shared_snapshot_publish(&snapshot);
 /* Stop APIs do not start other channels or configure calibration. */
 if(motor_disable(1)!=BSP_OK || motor_disable(2)!=BSP_OK ||
    bsp_pwm_stop_servo()!=BSP_OK || disable(NULL)!=BSP_OK || bsp_encoder_start(0)!=BSP_OK)
  { j1_smoke_stop(&test,J1_DRIVER);vTaskSuspend(NULL);return; }
 handle=xTaskGetCurrentTaskHandle();
 if(NVIC_GetPriority(TIM6_DAC_IRQn)!=5U ||
    NVIC_GetPriority(TIM6_DAC_IRQn)<configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY)
  {vTaskSuspend(NULL);return;}
 CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
 if(!(DWT->CTRL&DWT_CTRL_CYCCNTENA_Msk) || bsp_timer_start_control((osThreadId_t)handle,release,NULL)!=BSP_OK)
  {vTaskSuspend(NULL);return;}
 token=bsp_timebase_now_ms()^0x4A314254U;
 snapshot.startup_blocked=false;shared_snapshot_publish(&snapshot);
 for(;;) {
  uint32_t n=ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(2)),begin=DWT->CYCCNT,hb;
  command_t c;frame_t f={0};bsp_uart_status_t uart;bool stopped=false;
  raw_cached=false;now=bsp_timebase_now_ms();bsp_uart_get_status(&uart);
  if(shared_stop_command_take(&c)) {j1_smoke_stop(&test,J1_USER_STOP);reply(&c,COMM_MSG_ACK,0);stopped=true;}
  if(shared_stop_take()) {j1_smoke_stop(&test,J1_LINK);stopped=true;}
  if(shared_heartbeat_take(&hb)){test.heartbeat=hb;test.heartbeat_valid=true;}
  /* Read the actual pad before accepting START and on every Control tick.
   * PB7 remains the existing bench output; loss of HIGH latches a stop. */
  if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)!=GPIO_PIN_SET) {
   j1_smoke_stop(&test,J1_INTERLOCK);stopped=true;
  }
  /* One command per millisecond; STOP preempts and clears queued START. */
  if(!stopped && shared_command_pop(&c)) {
   if(c.id==COMM_CMD_PING) {
    test.ping_verified=true;f.id=COMM_MSG_PONG;f.seq=c.seq;
    if(!shared_response_push(&f))shared_stop_request();
   } else if(c.id==0x60 && test.ping_verified && test.state==J1_IDLE && !test.used) {
    probe=true;f.id=0xB0;f.seq=c.seq;f.length=31;
    memcpy(f.payload,"J1B15",5);protocol_put_u32(f.payload+5,token);
    f.payload[9]=J1_MAX_CYCLES;f.payload[10]=J1_DEFAULT_CYCLES;
    protocol_put_u32(f.payload+11,J1_TEST_TIMEOUT_MS);
    protocol_put_u32(f.payload+15,J1_CONFIG_LIMIT_COUNTS);
    protocol_put_u32(f.payload+19,J1_MAX_PATH_COUNTS);
    protocol_put_u32(f.payload+23,J1_DEFAULT_POSITION_COUNTS);
    protocol_put_u32(f.payload+27,J1_MEASURE_TIMEOUT_MS);
    if(!shared_response_push(&f))shared_stop_request();
   } else if(c.id==0x6D && probe && c.time_ms==token && velocity.position_mode &&
             (test.state==J1_POSITION_DONE||test.state==J1_TRAJECTORY_DONE||test.state==J1_FAULT||test.state==J1_ABORTED) && test.requested==0 && test.applied==0){
    const j1_position_diagnostics_t *d=&velocity.diagnostic;unsigned i,j;
    const int64_t counts[4]={d->fault_count,d->brake_count,d->off_count,test.accumulated};
    const float values[11]={d->fault_theta,d->fault_omega,d->fault_reference,d->fault_requested,d->fault_applied,d->fault_p,d->fault_i,
                           d->brake_threshold,d->brake_remaining,d->brake_velocity,velocity.braking_threshold};
    f.id=0xB3;f.seq=c.seq;f.length=108;
    protocol_put_u32(f.payload,(d->brake_seen?1U:0U)|(d->off_seen?2U:0U)|(d->fault_seen?4U:0U)|(velocity.trajectory_started?8U:0U));
    f.payload[4]=d->fault_reason;f.payload[5]=d->fault_state;f.payload[6]=(uint8_t)estimator.invalid_cause;f.payload[7]=0;
    protocol_put_u32(f.payload+8,d->fault_ms);protocol_put_u32(f.payload+12,d->brake_ms);protocol_put_u32(f.payload+16,d->off_ms);
    for(i=0;i<4;i++)for(j=0;j<8;j++)f.payload[20+8*i+j]=(uint8_t)((uint64_t)counts[i]>>(8*j));
    for(i=0;i<11;i++)(void)protocol_put_float(f.payload+52+4*i,values[i]);
    protocol_put_u32(f.payload+96,estimator.invalid_count);protocol_put_u32(f.payload+100,estimator.lifecycle_invalid_count);protocol_put_u32(f.payload+104,test.now);
    if(velocity.trajectory_mode){f.length=116;protocol_put_u32(f.payload+108,velocity.trajectory.start_ms);protocol_put_u32(f.payload+112,velocity.trajectory.duration_ms);
     if(velocity.model_ff){f.length=128;(void)protocol_put_float(f.payload+116,d->fault_ff_velocity);(void)protocol_put_float(f.payload+120,d->fault_ff_acceleration);(void)protocol_put_float(f.payload+124,d->fault_ff);}
    }
    if(!shared_response_push(&f))shared_stop_request();
   } else if(c.id==0x70 && probe && c.time_ms==token && velocity.scurve_mode &&
             (test.state==J1_TRAJECTORY_DONE||test.state==J1_FAULT||test.state==J1_ABORTED)&&test.applied==0&&test.requested==0){
    unsigned i;f.id=0xB4;f.seq=c.seq;f.length=64;
    for(i=0;i<7;i++)(void)protocol_put_float(f.payload+4*i,velocity.scurve.dt[i]);
    (void)protocol_put_float(f.payload+28,velocity.scurve.total_s);(void)protocol_put_float(f.payload+32,velocity.scurve.jerk);
    (void)protocol_put_float(f.payload+36,velocity.scurve.peak_a);(void)protocol_put_float(f.payload+40,velocity.scurve.peak_v);
    protocol_put_u32(f.payload+44,(velocity.first_pwm_seen?1U:0U)|(velocity.first_count_seen?2U:0U));
    protocol_put_u32(f.payload+48,velocity.first_pwm_ms);protocol_put_u32(f.payload+52,velocity.first_count_ms);
    for(i=0;i<8;i++)f.payload[56+i]=(uint8_t)((uint64_t)velocity.first_count>>(8*i));
    if(!shared_response_push(&f))shared_stop_request();
   } else if((c.id==0x6F||c.id==0x71) && probe && c.time_ms==token && uart.rx_active && !uart.fault && !uart.aborting && n==1U){
    bool accepted=j1_scurve_arm(&velocity,&estimator,&test,now,&c.j1_position);reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_STATE);
   } else if(c.id==0x6E && probe && c.time_ms==token && uart.rx_active && !uart.fault && !uart.aborting && n==1U){
    bool accepted=j1_trajectory_arm(&velocity,&estimator,&test,now,&c.j1_position);
    reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_STATE);
   } else if(c.id==0x6C && probe && c.time_ms==token && uart.rx_active && !uart.fault && !uart.aborting && n==1U) {
    bool accepted=j1_position_arm(&velocity,&estimator,&test,now,&c.j1_position);
    reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_STATE);
   } else if(c.id==0x6B && probe && c.time_ms==token && uart.rx_active && !uart.fault && !uart.aborting && n==1U) {
    bool accepted=j1_velocity_arm(&velocity,&estimator,&test,now,&c.j1_velocity);
    reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_STATE);
   } else if(c.id==0x68 && probe && c.time_ms==token && test.state==J1_IDLE && !test.used && !estimator.enabled) {
    bool accepted=j1_estimator_configure(&estimator,c.q[0],c.q[1],c.gripper);
    reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_PARAMETER);
   } else if((c.id==0x69||c.id==0x6A) && probe && c.time_ms==token && raw_status==BSP_OK && j1_trace_dump_safe(&estimator,&test)) {
    unsigned i;estimator.frozen=true;f.seq=c.seq;
    if(c.id==0x6A){
     trace_dumping=true; /* All trace modes pause online reports after safe acceptance. */
     f.id=0xB2;f.length=36;
     protocol_put_u32(f.payload,estimator.count);protocol_put_u32(f.payload+4,J1_TRACE_CAPACITY);
     protocol_put_u32(f.payload+8,estimator.truncated);protocol_put_u32(f.payload+12,estimator.window);
     protocol_put_u32(f.payload+16,estimator.missed_ticks);protocol_put_u32(f.payload+20,estimator.invalid_count);
     protocol_put_u32(f.payload+24,estimator.max_cycles);
     (void)protocol_put_float(f.payload+28,estimator.filter.config.sa);(void)protocol_put_float(f.payload+32,estimator.filter.config.r);
    }else if(c.index<estimator.count){
     const j1_trace_sample_t *s=&estimator.samples[c.index];uint64_t count=(uint64_t)s->count;
     f.id=0xB1;f.length=34;protocol_put_u16(f.payload,c.index);
     protocol_put_u32(f.payload+2,s->time_ms);
     for(i=0;i<8;i++)f.payload[6+i]=(uint8_t)(count>>(8U*i));
     (void)protocol_put_float(f.payload+14,s->applied);
     /* Invalid/uninitialized estimates are flagged in status; encode zero placeholders. */
     (void)protocol_put_float(f.payload+18,s->status&2U?s->theta:0);
     (void)protocol_put_float(f.payload+22,s->status&2U?s->omega:0);
     protocol_put_u32(f.payload+26,(uint32_t)s->delta);protocol_put_u32(f.payload+30,s->status);
     if(velocity.enabled){f.length=50;
      (void)protocol_put_float(f.payload+34,s->reference);(void)protocol_put_float(f.payload+38,s->integral);
      (void)protocol_put_float(f.payload+42,s->requested);protocol_put_u32(f.payload+46,s->control_flags);
      if(velocity.position_mode){f.length=58;(void)protocol_put_float(f.payload+50,s->outer_request);protocol_put_u32(f.payload+54,s->outer_updates);}
     }
    }else{reply(&c,COMM_MSG_NACK,NACK_PARAMETER);f.id=0;}
    if(f.id && !shared_response_push(&f))shared_stop_request();
   } else if(c.id>=0x63 && c.id<=0x67 && probe && c.time_ms==token && uart.rx_active && !uart.fault && !uart.aborting && n==1U) {
    bool accepted=false;
    if((c.id==0x63&&!estimator.enabled)||c.id==0x67)accepted=j1_cal_arm(&test,now,c.q[0],c.j1_travel_limit,c.j1_position_limit);
    if(c.id==0x67&&accepted){test.step_response=true;test.step_duration=c.j1_forward_ms;}
    if(c.id==0x64||c.id==0x65)accepted=j1_cal_move(&test,now,c.j1_forward_ms,c.id==0x65);
    if(c.id==0x66 && test.state==J1_CAL_STABLE && (uint32_t)(now-test.last_motion)>=150U){test.state=J1_CAL_DONE;accepted=true;}
    reply(&c,accepted?COMM_MSG_ACK:COMM_MSG_NACK,accepted?0:NACK_STATE);
   } else if((c.id==0x61||c.id==0x62) && probe && c.time_ms==token &&
             uart.rx_active && !uart.fault && !uart.aborting && n==1U &&
             test.state==J1_IDLE && !test.used && !estimator.enabled) {
    bool accepted;
    if(c.id==0x62)accepted=j1_smoke_measure(&test,now);
    else {test.stop_ms=c.j1_stop_ms;test.continuous=c.j1_continuous!=0;
    accepted=j1_smoke_configure(&test,c.gripper,c.j1_travel_limit,c.j1_position_limit,c.j1_forward_ms,c.j1_reverse_ms);
    if(test.continuous){test.forward_ms=c.j1_forward_ms;test.reverse_ms=c.j1_reverse_ms;accepted=true;}
    if(accepted)accepted=j1_smoke_start(&test,now); }
    if(accepted)reply(&c,COMM_MSG_ACK,0);
    else reply(&c,COMM_MSG_NACK,NACK_STATE);
   }
   else reply(&c,COMM_MSG_NACK,NACK_STATE);
  }
  if(!velocity.enabled && estimator.enabled && test.step_response && estimator.seen && (uint32_t)(now-estimator.last_ms)!=1U)
   j1_smoke_stop(&test,J1_TIMING);
  if(velocity.enabled){
   j1_velocity_step(&velocity,&estimator,&test,now,uart.rx_active&&!uart.fault&&!uart.aborting,n==1U,cycle_now);
   velocity.control_cycles=DWT->CYCCNT-begin;
   if(velocity.control_cycles>velocity.control_max_cycles)velocity.control_max_cycles=velocity.control_cycles;
  }else j1_smoke_step(&test,now,uart.rx_active&&!uart.fault&&!uart.aborting,n==1U);
  if(estimator.enabled && test.step_response){
   uint32_t est_begin=DWT->CYCCNT;
   if(raw_status!=BSP_OK)estimator.quiet_ms=now;
   if(!j1_estimator_step(&estimator,&test,n==1U)){
    j1_smoke_stop(&test,estimator.missed_ticks?J1_TIMING:J1_ESTIMATOR);
   }
   estimator.cycles=DWT->CYCCNT-est_begin;
   if(estimator.cycles>estimator.max_cycles)estimator.max_cycles=estimator.cycles;
  }
  if((uint32_t)(DWT->CYCCNT-begin)>=SystemCoreClock/1000U)j1_smoke_stop(&test,J1_TIMING);
  /* No unsolicited idle stream: a disconnected board or a user taking time
   * at the confirmation prompt must not fill the TX queue before START. */
  if(!trace_dumping && test.used && uart.rx_active && !uart.fault && !uart.aborting &&
     (uint32_t)(now-last_report)>=(velocity.trajectory_mode?25U:20U)){report(&test);last_report=now;}
  {uint32_t ignored;(void)shared_application_take(&ignored);}
  snapshot.steps++;snapshot.published_ms=now;shared_snapshot_publish(&snapshot);
 }
}
#endif
