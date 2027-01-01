/* Execute actual bench loop, command decoder/parser/cache and real MDD3A
 * against peripheral/scheduler mocks. This is not a concurrency/timing proof. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "main.h"
#include "FreeRTOS.h"
#include "bsp_timer.h"
#include "bsp_encoder.h"
#include "bsp_timebase.h"
#include "bsp_pwm.h"
#include "communication_task.h"
#include "j1_smoke.h"
test_debug_t test_debug;
test_dwt_t test_dwt;
static jmp_buf done;
static communication_task_t comm;
static uint32_t now,raw,token;
static unsigned scenario,enables,telemetry,stop_ack,nacks,pongs;
static float legs[2];
static unsigned trace_meta,trace_rows,velocity_frames,diagnostic_frames;
static uint32_t dump_ms;static unsigned scurve_meta;
static uint32_t trace_first_ms,trace_last_ms;
static double plant_w,plant_theta;
static uint32_t last_hw_read=UINT32_MAX;
static uint8_t last_state,last_reason,last_cycle;
static uint32_t last_path;
static bsp_status_t write_wire(const uint8_t *p,uint16_t n)
{
 frame_t f;assert(frame_decode(p,n,&f)==FRAME_OK);
 if(f.id==0xB0){assert(f.length==31&&!memcmp(f.payload,"J1B15",5));token=protocol_u32(f.payload+5);}
 if(f.id==0x92){if(trace_meta)assert(protocol_u32(f.payload)<=dump_ms);telemetry++;last_state=f.payload[28];last_reason=f.payload[29];last_cycle=f.payload[30];last_path=protocol_u32(f.payload+32);assert(f.length==(scenario>=27?112:68));}
 if(f.id==0xB2){dump_ms=now;trace_meta++;assert(f.length==36&&protocol_u32(f.payload)<=1000&&protocol_u32(f.payload+4)==1000);}
 if(f.id==0xB1){uint16_t index=protocol_u16(f.payload);trace_rows++;assert(f.length==(scenario>=52?58:scenario>=37?50:34));
  if((scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)){uint32_t flags=protocol_u32(f.payload+46);assert(((flags>>12)&15U)==2&&((flags>>8)&15U)<=8);if(scenario>=72)assert(flags&65536U);}
  if(index==0)trace_first_ms=protocol_u32(f.payload+2);else {assert(index==999);trace_last_ms=protocol_u32(f.payload+2);}}
 if(f.id==0xB3){diagnostic_frames++;assert(f.length==(scenario>=72?128:scenario>=63?116:108)&&(protocol_u32(f.payload)&2U));}
 if(f.id==0xB4){scurve_meta++;assert(f.length==64);if(scenario==67)assert(protocol_u32(f.payload+44)==0);if(scenario==69)assert(protocol_u32(f.payload+44)==1);if(scenario==68)assert(protocol_u32(f.payload+44)==3);}
 if(f.id==0x93){velocity_frames++;assert(f.length==(scenario>=72?128:scenario>=67?116:scenario>=63?104:scenario>=52?80:48));}

 if(f.id==COMM_MSG_PONG)pongs++;
 if(f.id==COMM_MSG_NACK)nacks++;
 if(f.id==COMM_MSG_ACK&&f.payload[0]==COMM_CMD_STOP)stop_ack++;
 return BSP_OK;
}
static bsp_status_t ok(void){return BSP_OK;}
static void send(uint8_t id,uint8_t seq,bool start)
{
 frame_t f={0};uint8_t wire[136];size_t n;
 f.id=id;f.seq=seq;if(start){f.length=26;protocol_put_u32(f.payload,token);f.payload[4]=scenario==9?0:scenario==10?11:scenario==11?2:10;protocol_put_u32(f.payload+5,scenario==16?0:scenario==15||scenario==17||scenario==23?25000:256);
 protocol_put_u32(f.payload+9,scenario==15?2000:scenario==17?100:scenario==23?0:256);protocol_put_u32(f.payload+13,1000);protocol_put_u32(f.payload+17,1000);protocol_put_u32(f.payload+21,500);f.payload[25]=scenario==24?1:0; }
 if(id==0x6F||id==0x71){f.length=57;protocol_put_u32(f.payload,token);
 assert(protocol_put_float(f.payload+4,scenario==67?0:scenario==73?-.5f:.5f));assert(protocol_put_float(f.payload+8,scenario==75?2.0f:3.0f));assert(protocol_put_float(f.payload+12,.6f));assert(protocol_put_float(f.payload+16,2));assert(protocol_put_float(f.payload+20,.15f));assert(protocol_put_float(f.payload+24,.01f));assert(protocol_put_float(f.payload+28,.05f));
 protocol_put_u32(f.payload+32,10000);protocol_put_u32(f.payload+36,scenario>=72?800:25000);protocol_put_u32(f.payload+40,scenario>=72?800:25000);f.payload[44]=scenario==67?3:1;
 assert(protocol_put_float(f.payload+45,scenario==71?.001f:.4f));assert(protocol_put_float(f.payload+49,scenario>=72?1.5f:2.0f));assert(protocol_put_float(f.payload+53,scenario==70?0.0f:40.0f));}
 if(id==0x6E){f.length=49;protocol_put_u32(f.payload,token);
 assert(protocol_put_float(f.payload+4,scenario==63?0:.5f));assert(protocol_put_float(f.payload+8,3));assert(protocol_put_float(f.payload+12,.6f));assert(protocol_put_float(f.payload+16,2));assert(protocol_put_float(f.payload+20,.15f));assert(protocol_put_float(f.payload+24,.01f));assert(protocol_put_float(f.payload+28,.05f));
 protocol_put_u32(f.payload+32,scenario==66?1000:2000);protocol_put_u32(f.payload+36,10000);protocol_put_u32(f.payload+40,25000);protocol_put_u32(f.payload+44,25000);f.payload[48]=scenario==63?3:1;}
 if(id==0x6C){f.length=53;protocol_put_u32(f.payload,token);
 assert(protocol_put_float(f.payload+4,scenario==53?-.5f:scenario==54||scenario==59?0:.5f));assert(protocol_put_float(f.payload+8,2));assert(protocol_put_float(f.payload+12,.6f));assert(protocol_put_float(f.payload+16,2));assert(protocol_put_float(f.payload+20,.15f));assert(protocol_put_float(f.payload+24,.01f));assert(protocol_put_float(f.payload+28,.05f));
 protocol_put_u32(f.payload+32,scenario==58?500:10000);protocol_put_u32(f.payload+36,25000);protocol_put_u32(f.payload+40,25000);f.payload[44]=scenario==53?2:scenario==54?3:1;assert(protocol_put_float(f.payload+45,.2f));assert(protocol_put_float(f.payload+49,.012f));}
 if(id==0x6B){f.length=37;protocol_put_u32(f.payload,token);
 assert(protocol_put_float(f.payload+4,scenario==38?-.6f:.6f));assert(protocol_put_float(f.payload+8,scenario==48?-.1f:.09016f));
 assert(protocol_put_float(f.payload+12,1.23614f));assert(protocol_put_float(f.payload+16,2));assert(protocol_put_float(f.payload+20,.15f));
 protocol_put_u32(f.payload+24,2000);protocol_put_u32(f.payload+28,scenario==46?10:25000);protocol_put_u32(f.payload+32,scenario==47?10:25000);f.payload[36]=scenario==38?3:scenario==39?2:1;}
 if(id==0x68){f.length=13;protocol_put_u32(f.payload,token);assert(protocol_put_float(f.payload+4,.1f));assert(protocol_put_float(f.payload+8,5.93538762e-8f));f.payload[12]=scenario==28?2:scenario==29?3:1;}
 if(id==0x69){f.length=6;protocol_put_u32(f.payload,token);protocol_put_u16(f.payload+4,scenario>=37&&seq==5?999:0);}
 if(id==0x6A||id==0x6D||id==0x70){f.length=4;protocol_put_u32(f.payload,token);}
 if(id==0x67){f.length=20;protocol_put_u32(f.payload,token);assert(protocol_put_float(f.payload+4,scenario==28?-.15f:.15f));protocol_put_u32(f.payload+8,25000);protocol_put_u32(f.payload+12,25000);protocol_put_u32(f.payload+16,2000);}
 if(id==0x63){f.length=16;protocol_put_u32(f.payload,token);assert(protocol_put_float(f.payload+4,.15f));protocol_put_u32(f.payload+8,25000);protocol_put_u32(f.payload+12,25000);}
 if(id==0x64||id==0x65){f.length=8;protocol_put_u32(f.payload,token);protocol_put_u32(f.payload+4,id==0x65?100U:1000U);}
 if(id==0x66){f.length=4;protocol_put_u32(f.payload,token);}
 if(id==0x62){f.length=4;protocol_put_u32(f.payload,token);}
 assert(frame_encode(&f,wire,sizeof wire,&n)==FRAME_OK);
 assert(communication_feed(&comm,wire,n,now));
}
TaskHandle_t xTaskGetCurrentTaskHandle(void){return &comm;}
void vTaskNotifyGiveFromISR(TaskHandle_t t,BaseType_t *w){(void)t;*w=pdFALSE;}
void vTaskSuspend(TaskHandle_t t){(void)t;assert(!"Unexpected startup block");}
uint32_t ulTaskNotifyTake(BaseType_t clear,uint32_t ticks)
{
 uint32_t limit=scenario>=37?7000U:scenario>=26?5000U:scenario==24?65000U:scenario==0||scenario==15?31000U:scenario==22?61000U:scenario==11?7000U:scenario>=12?3500U:800U;
 (void)clear;(void)ticks;
 communication_poll(&comm,now,false,false,false);
 now++;
 if((scenario==32||scenario==43||scenario==60)&&now==1000)now++;
 if(now%100U==0U && scenario!=5 && scenario!=15 && scenario!=17 && scenario<27) { if(legs[0]>0)raw++;if(legs[1]>0)raw--; }
 if(scenario>=27&&scenario<=36){
  if(now%100U==0U&&scenario!=34){if(legs[0]>0)raw--;if(legs[1]>0)raw++;}
 }
 if(scenario>=37){
  if(scenario!=45&&scenario!=57&&scenario!=65&&scenario!=69&&scenario!=74){plant_w+=(6.741397*(legs[0]-legs[1])-plant_w)*(1-exp(-.001/.07293653));plant_theta+=plant_w*.001;}
  if(scenario==50&&now>=3300&&now%100U==0U)plant_theta+=.01;
  if(scenario==59&&now>=1000&&now<1400&&now%100U==0U)plant_theta+=.01;
  raw=(uint32_t)(int64_t)llround(-plant_theta*7445/6.283185307179586);
 }
 if(scenario==15||scenario==17||scenario==24) {if(legs[0]>0)raw--;if(legs[1]>0)raw++;}
 if(scenario>=18&&scenario<=22&&now>14&&now<1000)raw++;
 if(now==10)send(COMM_CMD_PING,0,false);
 if(now==12)send(0x60,1,false);
 if(now==14 && scenario>=52&&scenario<=62)send(0x6C,2,false);
 if(now==14 && scenario>=72)send(0x71,2,false);
 if(now==14 && scenario>=67&&scenario<=71)send(0x6F,2,false);
 if(now==14 && scenario>=63&&scenario<=66)send(0x6E,2,false);
 if(now==14 && scenario>=37&&scenario<=51)send(0x6B,2,false);
 if(now==14 && scenario>=27 && scenario<=36)send(0x68,2,false);
 if(now==16 && scenario>=27 && scenario<=36)send(0x67,3,false);
 if(now==1000 && scenario==55)send(COMM_CMD_STOP,33,false);
 if(now==1200 && scenario==62)send(0x6C,3,false);
 if(now==1000 && scenario==40)send(COMM_CMD_STOP,33,false);
 if(now==1500 && scenario==40)send(0x6B,3,false);
 if(now==1200 && scenario==49)send(0x6B,3,false);
 if(now==1000 && scenario==51)send(0x6A,3,false);
 if(now==5000 && ((scenario>=37&&scenario<=39)||(scenario>=52&&scenario<=54)||(scenario>=63&&scenario<=65)||(scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)))send(0x6A,3,false);
 if(now==5100 && ((scenario>=37&&scenario<=39)||(scenario>=52&&scenario<=54)||(scenario>=63&&scenario<=65)||(scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)))send(0x69,4,false);
 if(now==5200 && ((scenario>=37&&scenario<=39)||(scenario>=52&&scenario<=54)||(scenario>=63&&scenario<=65)||(scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)))send(0x69,5,false);
 if(now==5400 && ((scenario>=52&&scenario<=54)||(scenario>=63&&scenario<=65)||(scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)))send(0x6D,6,false);
 if(now==5500 && ((scenario>=67&&scenario<=69)||(scenario>=72&&scenario<=74)))send(0x70,7,false);
 if(now==1000 && scenario==76)send(COMM_CMD_STOP,33,false);
 if(now==1000 && scenario==30)send(COMM_CMD_STOP,33,false);
 if(now==1000 && scenario==35)send(0x6A,4,false); /* reject dump during motion */
 if(now==1100 && scenario==35)send(0x68,5,false); /* tuning while running rejected */
 if(now==4000 && (scenario==27||scenario==28||scenario==29))send(0x6A,4,false);
 if(now==4100 && (scenario==27||scenario==28||scenario==29))send(0x69,5,false);
 if(now==14 && scenario==26)send(0x67,2,false);
 if(now==14 && scenario==25)send(0x63,2,false);
 if(now==200 && scenario==25)send(0x64,3,false);
 if(now==400 && scenario==25)send(COMM_CMD_STOP,33,false);
 if(now==1100 && scenario==25)send(0x65,4,false);
 if(now==1800 && scenario==25)send(0x66,5,false);
 if(now==14 && scenario!=1 && scenario!=25 && scenario<26)send(scenario>=18&&scenario<=22?0x62:0x61,2,true);
 if(now==15 && scenario==6)send(0x61,2,true); /* same bytes: no replay */
 if(now%100U==0U && !((scenario==4||scenario==19)&&now>=200U) && !((scenario==31||scenario==41)&&now>=800U))send(COMM_CMD_HEARTBEAT,0,false);
 if(now==13)send(COMM_CMD_HEARTBEAT,0,false);
 if(now==30 && scenario==2)send(COMM_CMD_STOP,33,false);
 if(now==200 && scenario==6)send(0x61,2,true); /* cached response cannot re-enable */
 if(now==30 && scenario==6)send(COMM_CMD_STOP,33,false);
 if(now==64000&&scenario==24)send(COMM_CMD_STOP,33,false);
 if(now==1000&&scenario==18)send(COMM_CMD_STOP,33,false);
 if(now>=limit)longjmp(done,1);
 return 1;
}
unsigned HAL_GPIO_ReadPin(unsigned port,unsigned pin)
{assert(port==GPIOB&&pin==GPIO_PIN_7);return (scenario==8&&now>=13)||(scenario==7&&now>=30)||
 (scenario==12&&now>=1100)||(scenario==13&&now>=1600)||
 (scenario==14&&now>=2600)||(scenario==20&&now>=300)||((scenario==36||scenario==42||scenario==56)&&now>=1000)?0U:GPIO_PIN_SET;}
bsp_status_t bsp_timer_start_control(osThreadId_t t,bsp_timer_control_callback_t cb,void *ctx)
{assert(t&&cb);(void)ctx;return BSP_OK;}
uint32_t bsp_timebase_now_ms(void){return now;}
uint32_t bsp_timebase_elapsed_since_ms(uint32_t then){return now-then;}
void bsp_uart_get_status(bsp_uart_status_t *s)
{memset(s,0,sizeof *s);s->rx_active=true;if(scenario==3&&now>=30&&now<60)s->fault=true;}
bsp_status_t bsp_encoder_start(uint8_t j){assert(j==0);return BSP_OK;}
bsp_status_t bsp_encoder_read_raw(uint8_t j,uint32_t *out){assert(j==0);assert(last_hw_read!=now);last_hw_read=now;*out=raw;return ((scenario==21&&now>=100)||((scenario==33||scenario==44||scenario==61)&&now>=1000))?BSP_IO_ERROR:BSP_OK;}
bsp_status_t bsp_pwm_start_motor(uint8_t j){assert(j==0);enables++;return BSP_OK;}
bsp_status_t bsp_pwm_stop_motor(uint8_t j){assert(j<3);if(j==0)legs[0]=legs[1]=0;return BSP_OK;}
bsp_status_t bsp_pwm_set_motor_leg(uint8_t j,bsp_pwm_leg_t leg,float u)
{assert(j==0&&u>=0&&u<=0.15f);legs[leg]=u;assert(!(legs[0]>0&&legs[1]>0));return BSP_OK;}
bsp_status_t bsp_pwm_stop_servo(void){return BSP_OK;}
int main(int argc,char **argv)
{
 communication_io_t io={write_wire,ok,ok};
 assert(argc==2);scenario=(unsigned)atoi(argv[1]);
 shared_data_initialize();assert(communication_initialize(&comm,&io));
 if(setjmp(done)==0)j1_bench_run();
 assert(legs[0]==0&&legs[1]==0&&pongs==1);
 assert((scenario==1||scenario==9||scenario==10||scenario==16||scenario==23||scenario==48||scenario==66||scenario==70||scenario==71||scenario==75||scenario==75)?telemetry==0:telemetry>0);
 assert(enables==(scenario==25?2U:((scenario==1||scenario==8||scenario==9||scenario==10||scenario==16||scenario==48||scenario==54||scenario==59||scenario==63||scenario==66||scenario==67||scenario==70||scenario==71||scenario==75||(scenario>=18&&scenario<=23))?0U:1U)));
 if(scenario==0||scenario==11||scenario==15)assert(last_state==J1_COMPLETE&&last_reason==J1_OK&&last_cycle==(scenario==11?2:10));
 if(scenario==1)assert(last_state==J1_IDLE);
 if(scenario==2||scenario==6)assert(last_state==J1_ABORTED&&stop_ack==1);
 /* Link returns at 60 ms: reconnect reports fault without re-enabling. */
 if(scenario==3)assert(last_state==J1_FAULT&&last_reason==J1_LINK);
 if(scenario==4)assert(last_state==J1_FAULT&&last_reason==J1_HEARTBEAT);
 if(scenario==7||scenario==8||(scenario>=12&&scenario<=14)||scenario==20)assert(last_state==J1_FAULT&&last_reason==J1_INTERLOCK);
 if(scenario==9||scenario==10)assert(last_state==J1_IDLE&&nacks==1);
 if(scenario==15)assert(last_path==20000);
 if(scenario==16||scenario==23)assert(last_state==J1_IDLE&&nacks==1);
 if(scenario==17)assert(last_state==J1_FAULT&&last_reason==J1_POSITION);
 if(scenario==18)assert(last_state==J1_ABORTED&&last_reason==J1_USER_STOP&&stop_ack==1&&last_path>256);
 if(scenario==19)assert(last_state==J1_FAULT&&last_reason==J1_HEARTBEAT);
 if(scenario==21)assert(last_state==J1_FAULT&&last_reason==J1_ENCODER);
 if(scenario==63)assert(last_state==J1_TRAJECTORY_DONE&&last_reason==J1_OK&&diagnostic_frames==1&&trace_meta==1&&trace_rows==2&&enables==0);
 if(scenario==64){printf("TRAJECTORY runtime final state=%u reason=%u diag=%u meta=%u rows=%u nacks=%u\n",last_state,last_reason,diagnostic_frames,trace_meta,trace_rows,nacks);fflush(stdout);}
 if(scenario==64)assert(last_state==J1_TRAJECTORY_DONE&&last_reason==J1_OK&&diagnostic_frames==1&&trace_meta==1&&trace_rows==2);
 if(scenario==72||scenario==73)assert(last_state==J1_TRAJECTORY_DONE&&scurve_meta==1&&diagnostic_frames==1);
 if(scenario==74)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS&&scurve_meta==1);
 if(scenario==75)assert(last_state==J1_IDLE&&nacks==1&&enables==0);
 if(scenario==76)assert(last_state==J1_ABORTED&&stop_ack==1);
 if(scenario==67)assert(last_state==J1_TRAJECTORY_DONE&&enables==0&&scurve_meta==1);
 if(scenario==68)assert(last_state==J1_FAULT&&last_reason==J1_POSITION_FINAL&&scurve_meta==1);
 if(scenario==69)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS&&scurve_meta==1);
 if(scenario==71)assert(last_state==J1_IDLE&&nacks==1&&enables==0);
 if(scenario==70)assert(last_state==J1_IDLE&&nacks==1&&enables==0);
 if(scenario==65)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS&&diagnostic_frames==1&&trace_meta==1&&trace_rows==2);
 if(scenario==66)assert(last_state==J1_IDLE&&nacks==1&&enables==0);
 if(scenario>=52&&scenario<=54)assert(diagnostic_frames==1&&last_state==J1_POSITION_DONE&&last_reason==J1_OK&&nacks==0&&trace_meta==1&&trace_rows==2&&trace_last_ms-trace_first_ms==999U);
 if(scenario==55)assert(last_state==J1_ABORTED&&last_reason==J1_USER_STOP&&stop_ack==1);
 if(scenario==56)assert(last_reason==J1_INTERLOCK);
 if(scenario==57)assert(last_reason==J1_NO_COUNTS);
 if(scenario==58)assert(last_reason==J1_TIMEOUT);
 if(scenario==59)assert(last_reason==J1_POSITION_FINAL&&enables==0);
 if(scenario==60)assert(last_reason==J1_TIMING);
 if(scenario==61)assert(last_reason==J1_ENCODER);
 if(scenario==62)assert(last_state==J1_POSITION_DONE&&nacks==1);
 if(scenario>=37&&scenario<=39)assert(last_state==J1_VEL_DONE&&last_reason==J1_OK&&nacks==0&&trace_meta==1&&trace_rows==2&&trace_last_ms-trace_first_ms==999U&&velocity_frames>0);
 if(scenario==40)assert(last_state==J1_ABORTED&&last_reason==J1_USER_STOP&&stop_ack==1&&nacks==1);
 if(scenario==41)assert(last_state==J1_FAULT&&last_reason==J1_HEARTBEAT);
 if(scenario==42)assert(last_state==J1_FAULT&&last_reason==J1_INTERLOCK);
 if(scenario==43)assert(last_state==J1_FAULT&&last_reason==J1_TIMING);
 if(scenario==44)assert(last_state==J1_FAULT&&last_reason==J1_ENCODER);
 if(scenario==45)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS);
 if(scenario==46)assert(last_state==J1_FAULT&&last_reason==J1_TRAVEL);
 if(scenario==47)assert(last_state==J1_FAULT&&last_reason==J1_POSITION);
 if(scenario==48)assert(nacks==1&&enables==0);
 if(scenario==49||scenario==51)assert(last_state==J1_VEL_DONE&&last_reason==J1_OK&&nacks==1);
 if(scenario==50)assert(last_state==J1_FAULT&&last_reason==J1_NOT_STOPPED);
 if(scenario>=27&&scenario<=29)assert(last_state==J1_CAL_DONE&&nacks==0&&trace_meta==1&&trace_rows==1);
 if(scenario==30)assert(last_state==J1_CAL_DONE&&stop_ack==1);
 if(scenario==31)assert(last_state==J1_FAULT&&last_reason==J1_HEARTBEAT);
 if(scenario==32)assert(last_state==J1_FAULT&&last_reason==J1_TIMING);
 if(scenario==33)assert(last_state==J1_FAULT&&last_reason==J1_ENCODER);
 if(scenario==34)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS);
 if(scenario==35)assert(last_state==J1_CAL_DONE&&nacks==2);
 if(scenario==36)assert(last_state==J1_FAULT&&last_reason==J1_INTERLOCK);
 if(scenario==26)assert(last_state==J1_CAL_DONE&&last_reason==J1_OK&&nacks==0);
 if(scenario==25)assert(last_state==J1_CAL_DONE&&last_reason==J1_OK&&stop_ack==1&&nacks==0);
 if(scenario==24)assert(last_state==J1_ABORTED&&last_cycle>10&&last_path>256&&stop_ack==1);
 if(scenario==22)assert(last_state==J1_FAULT&&last_reason==J1_TIMEOUT);
 if(scenario==5)assert(last_state==J1_FAULT&&last_reason==J1_NO_COUNTS);
 printf("j1_runtime scenario %u: PASS; J1 enables=%u, no J2/J3/servo activation\n",scenario,enables);
 return 0;
}
