#ifndef ROBOT_COMMAND_H
#define ROBOT_COMMAND_H
#include "frame.h"
#if J1_BENCH_ENABLED
#include "../HardwareTests/J1/j1_velocity.h"
#endif
#if defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED
#include "../HardwareTests/Robot3DOF/robot3dof_config.h"
#endif
typedef struct {uint8_t id,seq,gripper;uint16_t trajectory_id,index,point_count;uint32_t time_ms;float q[3];
#if J1_BENCH_ENABLED
 j1_velocity_config_t j1_velocity;
 j1_position_config_t j1_position;
 uint32_t j1_travel_limit,j1_position_limit,j1_forward_ms,j1_reverse_ms,j1_stop_ms,j1_continuous;
#endif
#if defined(ROBOT_3DOF_BENCH_ENABLED) && ROBOT_3DOF_BENCH_ENABLED
 uint32_t r3d_token,r3d_duration_ms;
 uint8_t r3d_window;
 robot3dof_motion_cmd_t r3d_motion;
 robot3dof_polarity_cmd_t r3d_polarity;
#endif
} command_t;
/* Returns 0 for structurally valid command; execution permission belongs to Application. */
uint8_t command_decode(const frame_t *frame,command_t *out);
#endif
