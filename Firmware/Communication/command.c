#include "../HardwareTests/J1/j1_smoke.h"
#include "command.h"
uint8_t command_decode(const frame_t *f,command_t *out){command_t c={0};unsigned i,offset=0;uint8_t len=0;if(!f||!out)return NACK_PARAMETER;c.id=f->id;c.seq=f->seq;switch(f->id){
#if J1_BENCH_ENABLED
case 0x71:len=57;break;case 0x70:len=4;break;case 0x6F:len=57;break;case 0x6E:len=49;break;case 0x6D:len=4;break;case 0x6C:len=53;break;case 0x6B:len=37;break;case 0x68:len=13;break;case 0x69:len=6;break;case 0x6A:len=4;break;case 0x67:len=20;break;case 0x63:len=16;break;case 0x64:case 0x65:len=8;break;case 0x66:len=4;break;case 0x60:break;case 0x61:len=26;break;case 0x62:len=4;break;
#endif
#if defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED
case R3D_CMD_PROBE:break;case R3D_CMD_ENCODER_ONLY:len=9;break;case R3D_CMD_SINGLE_SCURVE:len=62;break;case R3D_CMD_MULTI_SYNC:len=80;break;case R3D_CMD_GET_DIAGNOSTICS:case R3D_CMD_TRACE_META:case R3D_CMD_ENCODER_DIAG:len=4;break;case R3D_CMD_TRACE_READ:len=6;break;case R3D_CMD_POLARITY_PULSE:len=13;break;
#endif
case COMM_CMD_PING:case COMM_CMD_GET_INFO:case COMM_CMD_GET_STATE:case COMM_CMD_ENABLE:case COMM_CMD_DISABLE:case COMM_CMD_HOME:case COMM_CMD_TRAJECTORY_CLEAR:case COMM_CMD_STOP:case COMM_CMD_RESET_FAULT:case COMM_CMD_HEARTBEAT:break;case COMM_CMD_SET_JOINT:len=12;break;case COMM_CMD_TRAJECTORY_BEGIN:len=4;break;case COMM_CMD_TRAJECTORY_POINT:len=20;offset=8;break;case COMM_CMD_TRAJECTORY_START:len=2;break;case COMM_CMD_GRIPPER:len=1;break;default:return NACK_UNSUPPORTED;}if(f->length!=len)return NACK_LENGTH;if(f->id==COMM_CMD_GRIPPER){if(f->payload[0]>1)return NACK_PARAMETER;c.gripper=f->payload[0];}if(f->id==COMM_CMD_SET_JOINT||f->id==COMM_CMD_TRAJECTORY_POINT)for(i=0;i<3;i++)if(!protocol_float(f->payload+offset+4*i,&c.q[i]))return NACK_PARAMETER;if(f->id==COMM_CMD_TRAJECTORY_BEGIN||f->id==COMM_CMD_TRAJECTORY_POINT||f->id==COMM_CMD_TRAJECTORY_START)c.trajectory_id=protocol_u16(f->payload);if(f->id==COMM_CMD_TRAJECTORY_BEGIN){c.point_count=protocol_u16(f->payload+2);if(!c.point_count||c.point_count>COMM_TRAJECTORY_CAPACITY_POINTS)return NACK_PARAMETER;}if(f->id==COMM_CMD_TRAJECTORY_POINT){c.index=protocol_u16(f->payload+2);c.time_ms=protocol_u32(f->payload+4);if(c.index>=COMM_TRAJECTORY_CAPACITY_POINTS||(c.index==0&&c.time_ms!=0))return NACK_PARAMETER;}
#if J1_BENCH_ENABLED
if(f->id==0x6C||f->id==0x6E||f->id==0x6F||f->id==0x71){j1_position_config_t *p=&c.j1_position;c.time_ms=protocol_u32(f->payload);
 if(!protocol_float(f->payload+4,&p->target)||!protocol_float(f->payload+8,&p->kp)||!protocol_float(f->payload+12,&p->velocity_limit)||!protocol_float(f->payload+16,&p->accel)||!protocol_float(f->payload+20,&p->pwm_limit)||!protocol_float(f->payload+24,&p->tolerance)||!protocol_float(f->payload+28,&p->arrival_velocity))return NACK_PARAMETER;
 if(f->id==0x6C||f->id==0x6F||f->id==0x71){
 p->timeout_ms=protocol_u32(f->payload+32);p->travel=protocol_u32(f->payload+36);p->position=protocol_u32(f->payload+40);p->window=f->payload[44];
 if(f->id==0x6F||f->id==0x71){p->model_ff=f->id==0x71;
 if(!protocol_float(f->payload+45,&p->cruise_velocity)||!protocol_float(f->payload+49,&p->profile_accel)||!protocol_float(f->payload+53,&p->profile_jerk)||!j1_scurve_parameters_valid(p))return NACK_PARAMETER;
 }else{
 if(!protocol_float(f->payload+45,&p->min_velocity)||!protocol_float(f->payload+49,&p->brake_distance))return NACK_PARAMETER;
 if(!j1_position_config_valid(p))return NACK_PARAMETER;
 }
 }else{
 p->duration_ms=protocol_u32(f->payload+32);p->timeout_ms=protocol_u32(f->payload+36);p->travel=protocol_u32(f->payload+40);p->position=protocol_u32(f->payload+44);p->window=f->payload[48];
 if(!j1_trajectory_config_valid(p))return NACK_PARAMETER;
 }}
if(f->id==0x6B){j1_velocity_config_t *v=&c.j1_velocity;c.time_ms=protocol_u32(f->payload);
 if(!protocol_float(f->payload+4,&v->target)||!protocol_float(f->payload+8,&v->kp)||!protocol_float(f->payload+12,&v->ki)||!protocol_float(f->payload+16,&v->accel)||!protocol_float(f->payload+20,&v->pwm_limit))return NACK_PARAMETER;
 v->hold_ms=protocol_u32(f->payload+24);v->travel=protocol_u32(f->payload+28);v->position=protocol_u32(f->payload+32);v->window=f->payload[36];
 if(!j1_velocity_config_valid(v))return NACK_PARAMETER;}
if(f->id>=0x68&&f->id<=0x6A){c.time_ms=protocol_u32(f->payload);
 if(f->id==0x68){if(!protocol_float(f->payload+4,&c.q[0])||!protocol_float(f->payload+8,&c.q[1])||c.q[0]<0||c.q[1]<=0||f->payload[12]>3)return NACK_PARAMETER;c.gripper=f->payload[12];}
 if(f->id==0x69)c.index=protocol_u16(f->payload+4);}
/* Bench-only START: token u32 + cycles u8 + two independent u32 limits. */
if(f->id==0x61){c.time_ms=protocol_u32(f->payload);c.gripper=f->payload[4];
 c.j1_travel_limit=protocol_u32(f->payload+5);c.j1_position_limit=protocol_u32(f->payload+9);
 c.j1_forward_ms=protocol_u32(f->payload+13);c.j1_reverse_ms=protocol_u32(f->payload+17);
 c.j1_stop_ms=protocol_u32(f->payload+21);c.j1_continuous=f->payload[25];
 if(c.j1_continuous>1||c.j1_stop_ms<500||c.j1_stop_ms>60000)return NACK_PARAMETER;
 if(!c.gripper||c.gripper>J1_MAX_CYCLES||!c.j1_travel_limit||c.j1_travel_limit>J1_CONFIG_LIMIT_COUNTS||
    !c.j1_position_limit||c.j1_position_limit>J1_CONFIG_LIMIT_COUNTS ||
    !c.j1_forward_ms||!c.j1_reverse_ms||c.j1_forward_ms>J1_TEST_TIMEOUT_MS||c.j1_reverse_ms>J1_TEST_TIMEOUT_MS||
    (!c.j1_continuous && c.gripper*(c.j1_forward_ms+c.j1_reverse_ms+2U*c.j1_stop_ms)>=J1_TEST_TIMEOUT_MS))return NACK_PARAMETER;}
if(f->id>=0x63&&f->id<=0x67){c.time_ms=protocol_u32(f->payload);
 if(f->id==0x63||f->id==0x67){if(!protocol_float(f->payload+4,&c.q[0])||c.q[0]==0||c.q[0]>.15f||c.q[0]<-.15f)return NACK_PARAMETER;
 c.j1_travel_limit=protocol_u32(f->payload+8);c.j1_position_limit=protocol_u32(f->payload+12);
 if(!c.j1_travel_limit||c.j1_travel_limit>J1_CONFIG_LIMIT_COUNTS||!c.j1_position_limit||c.j1_position_limit>J1_CONFIG_LIMIT_COUNTS)return NACK_PARAMETER;}
 if(f->id==0x67){c.j1_forward_ms=protocol_u32(f->payload+16);if(!c.j1_forward_ms||c.j1_forward_ms>J1_CAL_RUN_MAX_MS)return NACK_PARAMETER;}
 if(f->id==0x64||f->id==0x65){c.j1_forward_ms=protocol_u32(f->payload+4);if(!c.j1_forward_ms||c.j1_forward_ms>(f->id==0x65?200U:J1_CAL_RUN_MAX_MS))return NACK_PARAMETER;}}
if(f->id==0x62||f->id==0x6D||f->id==0x70)c.time_ms=protocol_u32(f->payload);
#endif
#if defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED
if(f->id==R3D_CMD_ENCODER_ONLY){
 c.r3d_token=protocol_u32(f->payload);c.r3d_duration_ms=protocol_u32(f->payload+4);c.r3d_window=f->payload[8];
 if(c.r3d_duration_ms<1000U||c.r3d_duration_ms>R3D_ENCODER_ONLY_MAX_MS||c.r3d_window>3U)return NACK_PARAMETER;
}
if(f->id==R3D_CMD_GET_DIAGNOSTICS||f->id==R3D_CMD_TRACE_META||f->id==R3D_CMD_TRACE_READ||f->id==R3D_CMD_ENCODER_DIAG){
 c.r3d_token=protocol_u32(f->payload);
 if(f->id==R3D_CMD_TRACE_READ)c.index=protocol_u16(f->payload+4);
}
if(f->id==R3D_CMD_POLARITY_PULSE){
 robot3dof_polarity_cmd_t *pl=&c.r3d_polarity;
 pl->token=protocol_u32(f->payload);pl->joint_id=f->payload[4];
 if(pl->joint_id>=R3D_JOINT_COUNT||!protocol_float(f->payload+5,&pl->pwm_duty)||
    pl->pwm_duty==0.0f||pl->pwm_duty>R3D_J2_POLARITY_MAX_PWM||pl->pwm_duty<-R3D_J2_POLARITY_MAX_PWM)
  return NACK_PARAMETER;
 pl->duration_ms=protocol_u16(f->payload+9);pl->max_counts=protocol_u16(f->payload+11);
 if(pl->duration_ms<20U||pl->duration_ms>R3D_J2_POLARITY_MAX_MS||
    pl->max_counts<10U||pl->max_counts>R3D_J2_POLARITY_MAX_COUNTS)return NACK_PARAMETER;
}
if(f->id==R3D_CMD_SINGLE_SCURVE){
 robot3dof_motion_cmd_t *m=&c.r3d_motion;uint8_t jid=f->payload[4];
 if(jid>=R3D_JOINT_COUNT||f->payload[6]>3U)return NACK_PARAMETER;
 m->token=protocol_u32(f->payload);m->joint_mask=(uint8_t)(1U<<jid);m->flags=f->payload[5];m->window=f->payload[6];
 m->encoder_sign[jid]=(int8_t)f->payload[7];
 if(!protocol_float(f->payload+8,&m->target[jid])||!protocol_float(f->payload+12,&m->cruise_velocity)||
    !protocol_float(f->payload+16,&m->profile_accel)||!protocol_float(f->payload+20,&m->profile_jerk)||
    !protocol_float(f->payload+24,&m->pos_kp)||!protocol_float(f->payload+28,&m->vel_kp)||
    !protocol_float(f->payload+32,&m->vel_ki)||!protocol_float(f->payload+36,&m->velocity_limit)||
    !protocol_float(f->payload+40,&m->accel_limit)||!protocol_float(f->payload+44,&m->pwm_limit)||
    !protocol_float(f->payload+48,&m->position_tolerance)||!protocol_float(f->payload+52,&m->arrival_velocity))
  return NACK_PARAMETER;
 m->travel_limit[jid]=protocol_u16(f->payload+56);m->position_limit[jid]=protocol_u16(f->payload+58);
 m->timeout_ms=protocol_u16(f->payload+60);
 if(!m->travel_limit[jid]||!m->position_limit[jid]||!m->timeout_ms||m->timeout_ms>R3D_MAX_TRAJECTORY_TIMEOUT_MS)return NACK_PARAMETER;
}
if(f->id==R3D_CMD_MULTI_SYNC){
 robot3dof_motion_cmd_t *m=&c.r3d_motion;
 m->token=protocol_u32(f->payload);m->joint_mask=f->payload[4];m->flags=f->payload[5];m->window=f->payload[6];
 if(!m->joint_mask||(m->joint_mask&~0x07U)!=0U||m->window>3U)return NACK_PARAMETER;
 for(i=0;i<R3D_JOINT_COUNT;i++){
  m->encoder_sign[i]=(int8_t)f->payload[7+i];
  if(!protocol_float(f->payload+10+4*i,&m->target[i]))return NACK_PARAMETER;
 }
 if(!protocol_float(f->payload+22,&m->cruise_velocity)||!protocol_float(f->payload+26,&m->profile_accel)||
    !protocol_float(f->payload+30,&m->profile_jerk)||!protocol_float(f->payload+34,&m->pos_kp)||
    !protocol_float(f->payload+38,&m->vel_kp)||!protocol_float(f->payload+42,&m->vel_ki)||
    !protocol_float(f->payload+46,&m->velocity_limit)||!protocol_float(f->payload+50,&m->accel_limit)||
    !protocol_float(f->payload+54,&m->pwm_limit)||!protocol_float(f->payload+58,&m->position_tolerance)||
    !protocol_float(f->payload+62,&m->arrival_velocity))return NACK_PARAMETER;
 for(i=0;i<R3D_JOINT_COUNT;i++){
  m->travel_limit[i]=protocol_u16(f->payload+66+2*i);m->position_limit[i]=protocol_u16(f->payload+72+2*i);
  if((m->joint_mask&(1U<<i))&&(!m->travel_limit[i]||!m->position_limit[i]))return NACK_PARAMETER;
 }
 m->timeout_ms=protocol_u16(f->payload+78);
 if(!m->timeout_ms||m->timeout_ms>R3D_MAX_TRAJECTORY_TIMEOUT_MS)return NACK_PARAMETER;
}
#endif
*out=c;return 0;}
