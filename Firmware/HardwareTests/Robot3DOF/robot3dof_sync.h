#ifndef ROBOT3DOF_SYNC_H
#define ROBOT3DOF_SYNC_H

#include <stdbool.h>
#include <stdint.h>
#include "robot3dof_config.h"
#include "../J1/j1_scurve.h"

typedef struct {
    j1_scurve_t joint[R3D_JOINT_COUNT];
    float min_duration_s[R3D_JOINT_COUNT];
    float time_scale[R3D_JOINT_COUNT];
    float sync_total_s;
    uint32_t start_ms;
    uint32_t duration_ms;
    uint8_t active_mask;
    bool configured;
} robot3dof_sync_plan_t;

typedef struct {
    j1_scurve_sample_t joint[R3D_JOINT_COUNT];
    bool all_finished;
    uint8_t dominant_phase;
} robot3dof_sync_sample_t;

/* Plan a synchronized 3-joint 7-phase S-curve using uniform time-scaling of j1_scurve_t.
 * Each joint with non-zero displacement starts at t=0 and reaches target at t=sync_total_s
 * while preserving exact endpoints, C2 continuity, and nominal V/A/J bounds. */
bool robot3dof_sync_plan(robot3dof_sync_plan_t *plan,
                         const float start[R3D_JOINT_COUNT],
                         const float target[R3D_JOINT_COUNT],
                         const float cruise[R3D_JOINT_COUNT],
                         const float accel[R3D_JOINT_COUNT],
                         const float jerk[R3D_JOINT_COUNT],
                         uint32_t start_ms);

void robot3dof_sync_set_start_ms(robot3dof_sync_plan_t *plan, uint32_t start_ms);

bool robot3dof_sync_at(const robot3dof_sync_plan_t *plan,
                       float elapsed_s,
                       robot3dof_sync_sample_t *out);

bool robot3dof_sync_evaluate(const robot3dof_sync_plan_t *plan,
                             uint32_t now_ms,
                             robot3dof_sync_sample_t *out);

/* Multi-waypoint continuous pass-through trajectory (does NOT force stop at interior waypoints).
 * For 2 waypoints, delegates directly to the exact 7-phase synchronized S-curve.
 * For 3..R3D_MAX_WAYPOINTS, uses synchronized C2 quintic Hermite segments with continuous
 * non-zero interior velocities on monotonic segments, and zero endpoints. */
typedef struct {
    uint8_t count;
    bool is_single_scurve;
    robot3dof_sync_plan_t single;
    float q[R3D_MAX_WAYPOINTS][R3D_JOINT_COUNT];
    float v[R3D_MAX_WAYPOINTS][R3D_JOINT_COUNT];
    float a[R3D_MAX_WAYPOINTS][R3D_JOINT_COUNT];
    float seg_dt[R3D_MAX_WAYPOINTS - 1U];
    float total_s;
    uint32_t start_ms;
    uint32_t duration_ms;
    bool configured;
} robot3dof_waypoint_traj_t;

bool robot3dof_waypoint_plan(robot3dof_waypoint_traj_t *traj,
                             uint8_t waypoint_count,
                             const float waypoints[][R3D_JOINT_COUNT],
                             const float cruise[R3D_JOINT_COUNT],
                             const float accel[R3D_JOINT_COUNT],
                             const float jerk[R3D_JOINT_COUNT],
                             uint32_t start_ms);

bool robot3dof_waypoint_at(const robot3dof_waypoint_traj_t *traj,
                           float elapsed_s,
                           robot3dof_sync_sample_t *out);

bool robot3dof_waypoint_evaluate(const robot3dof_waypoint_traj_t *traj,
                                 uint32_t now_ms,
                                 robot3dof_sync_sample_t *out);

#endif
