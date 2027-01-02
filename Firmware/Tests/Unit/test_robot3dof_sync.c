#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "robot3dof_sync.h"

static void test_sync_equal_and_unequal(void)
{
    robot3dof_sync_plan_t plan;
    robot3dof_sync_sample_t s0, s1, prev, cur;
    const float start[3] = {0.0f, 0.0f, 0.0f};
    const float target[3] = {0.5f, -0.3f, 0.15f};
    const float cruise[3] = {0.4f, 0.4f, 0.4f};
    const float accel[3] = {1.5f, 1.5f, 1.5f};
    const float jerk[3] = {40.0f, 40.0f, 40.0f};
    unsigned t, i;
    float max_v[3] = {0}, max_a[3] = {0}, max_j[3] = {0};

    assert(robot3dof_sync_plan(&plan, start, target, cruise, accel, jerk, 1000U));
    assert(plan.configured);
    assert(plan.active_mask == 0x07U);
    /* Dominant joint is J1 (0.5 rad -> ~1.554167 s, 1555 ms). */
    assert(plan.duration_ms == 1555U);
    assert(fabsf(plan.time_scale[0] - 1.0f) < 1e-5f);
    assert(plan.time_scale[1] > 0.0f && plan.time_scale[1] < 1.0f);
    assert(plan.time_scale[2] > 0.0f && plan.time_scale[2] < plan.time_scale[1]);

    /* Verify exact start and finish synchronization. */
    assert(robot3dof_sync_at(&plan, 0.0f, &s0));
    assert(robot3dof_sync_at(&plan, plan.sync_total_s, &s1));
    assert(s1.all_finished);
    for (i = 0; i < 3U; ++i) {
        assert(fabsf(s0.joint[i].theta - start[i]) < 1e-6f);
        assert(fabsf(s0.joint[i].omega) < 1e-6f);
        assert(fabsf(s0.joint[i].alpha) < 1e-6f);
        assert(fabsf(s1.joint[i].theta - target[i]) < 1e-5f);
        assert(fabsf(s1.joint[i].omega) < 1e-5f);
        assert(fabsf(s1.joint[i].alpha) < 1e-5f);
        assert(s1.joint[i].finished);
    }

    /* Check C2 continuity, monotonicity, and nominal V/A/J bounds across every 1 ms step. */
    prev = s0;
    for (t = 1U; t <= plan.duration_ms; ++t) {
        assert(robot3dof_sync_evaluate(&plan, 1000U + t, &cur));
        for (i = 0; i < 3U; ++i) {
            float dq = cur.joint[i].theta - prev.joint[i].theta;
            float dv = cur.joint[i].omega - prev.joint[i].omega;
            float da = cur.joint[i].alpha - prev.joint[i].alpha;
            if (target[i] > 0.0f) assert(dq >= -1e-6f);
            else assert(dq <= 1e-6f);
            assert(fabsf(dv) <= accel[i] * 0.001f + 2e-4f);
            assert(fabsf(da) <= jerk[i] * 0.001f + 2e-3f);
            if (fabsf(cur.joint[i].omega) > max_v[i]) max_v[i] = fabsf(cur.joint[i].omega);
            if (fabsf(cur.joint[i].alpha) > max_a[i]) max_a[i] = fabsf(cur.joint[i].alpha);
            if (fabsf(cur.joint[i].jerk) > max_j[i]) max_j[i] = fabsf(cur.joint[i].jerk);
        }
        prev = cur;
    }
    assert(prev.all_finished);
    for (i = 0; i < 3U; ++i) {
        assert(max_v[i] <= cruise[i] + 1e-4f);
        assert(max_a[i] <= accel[i] + 1e-4f);
        assert(max_j[i] <= jerk[i] + 1e-3f);
    }
}

static void test_zero_displacement_and_mixed_signs(void)
{
    robot3dof_sync_plan_t plan;
    robot3dof_sync_sample_t smp;
    const float start[3] = {0.1f, -0.2f, 0.3f};
    const float target_zero[3] = {0.1f, -0.2f, 0.3f};
    const float target_mix[3] = {0.1f, -0.6f, 0.0f}; /* J1 zero, J2 neg, J3 neg */
    const float cruise[3] = {0.4f, 0.4f, 0.4f};
    const float accel[3] = {1.5f, 1.5f, 1.5f};
    const float jerk[3] = {40.0f, 40.0f, 40.0f};

    /* All-zero displacement */
    assert(robot3dof_sync_plan(&plan, start, target_zero, cruise, accel, jerk, 500U));
    assert(plan.active_mask == 0U);
    assert(plan.duration_ms == 0U);
    assert(robot3dof_sync_evaluate(&plan, 500U, &smp));
    assert(smp.all_finished);
    assert(fabsf(smp.joint[0].theta - 0.1f) < 1e-6f);
    assert(fabsf(smp.joint[1].theta - (-0.2f)) < 1e-6f);
    assert(fabsf(smp.joint[2].theta - 0.3f) < 1e-6f);

    /* Mixed with J1 stationary */
    assert(robot3dof_sync_plan(&plan, start, target_mix, cruise, accel, jerk, 500U));
    assert(plan.active_mask == 0x06U);
    assert(robot3dof_sync_at(&plan, plan.sync_total_s * 0.5f, &smp));
    assert(smp.joint[0].finished);
    assert(fabsf(smp.joint[0].theta - 0.1f) < 1e-6f);
    assert(fabsf(smp.joint[0].omega) == 0.0f);
    assert(!smp.joint[1].finished && smp.joint[1].omega < 0.0f);
    assert(!smp.joint[2].finished && smp.joint[2].omega < 0.0f);
    assert(robot3dof_sync_at(&plan, plan.sync_total_s, &smp));
    assert(smp.all_finished);
    assert(fabsf(smp.joint[1].theta - (-0.6f)) < 1e-5f);
    assert(fabsf(smp.joint[2].theta - 0.0f) < 1e-5f);
}

static void test_short_move_and_infeasible_rejection(void)
{
    robot3dof_sync_plan_t plan;
    robot3dof_sync_sample_t smp;
    const float start[3] = {0.0f, 0.0f, 0.0f};
    const float target_short[3] = {0.02f, -0.05f, 0.01f};
    const float cruise[3] = {0.4f, 0.4f, 0.4f};
    const float accel[3] = {1.5f, 1.5f, 1.5f};
    const float jerk[3] = {40.0f, 40.0f, 40.0f};
    const float bad_jerk[3] = {40.0f, 0.0f, 40.0f};
    const float nan_target[3] = {0.2f, NAN, 0.1f};

    assert(robot3dof_sync_plan(&plan, start, target_short, cruise, accel, jerk, 0U));
    assert(plan.duration_ms > 0U);
    assert(robot3dof_sync_at(&plan, plan.sync_total_s, &smp));
    assert(smp.all_finished);
    assert(fabsf(smp.joint[0].theta - 0.02f) < 1e-5f);
    assert(fabsf(smp.joint[1].theta - (-0.05f)) < 1e-5f);
    assert(fabsf(smp.joint[2].theta - 0.01f) < 1e-5f);

    assert(!robot3dof_sync_plan(&plan, start, target_short, cruise, accel, bad_jerk, 0U));
    assert(!robot3dof_sync_plan(&plan, start, nan_target, cruise, accel, jerk, 0U));
}

static void test_multi_waypoint_no_interior_stop(void)
{
    robot3dof_waypoint_traj_t traj;
    robot3dof_sync_sample_t smp, prev;
    const float waypoints[4][3] = {
        {0.0f,  0.0f,  0.0f},
        {0.2f, -0.15f, 0.1f},
        {0.45f, -0.35f, 0.1f}, /* J1 & J2 monotonic; J3 holds */
        {0.6f, -0.25f, 0.2f}   /* J1 monotonic; J2 reverses; J3 resumes */
    };
    const float cruise[3] = {0.4f, 0.4f, 0.4f};
    const float accel[3] = {1.5f, 1.5f, 1.5f};
    const float jerk[3] = {40.0f, 40.0f, 40.0f};
    unsigned t, i;

    assert(robot3dof_waypoint_plan(&traj, 4U, waypoints, cruise, accel, jerk, 200U));
    assert(!traj.is_single_scurve);
    assert(traj.duration_ms > 0U);

    /* Interior waypoint 1: J1 and J2 are monotonic -> MUST NOT stop (velocity != 0)! */
    assert(robot3dof_waypoint_at(&traj, traj.seg_dt[0], &smp));
    assert(fabsf(smp.joint[0].theta - 0.2f) < 1e-4f);
    assert(smp.joint[0].omega > 0.05f);
    assert(fabsf(smp.joint[1].theta - (-0.15f)) < 1e-4f);
    assert(smp.joint[1].omega < -0.05f);

    /* Interior waypoint 2: J1 monotonic (omega > 0), J2 reverses (omega == 0). */
    assert(robot3dof_waypoint_at(&traj, traj.seg_dt[0] + traj.seg_dt[1], &smp));
    assert(fabsf(smp.joint[0].theta - 0.45f) < 1e-4f);
    assert(smp.joint[0].omega > 0.05f);
    assert(fabsf(smp.joint[1].theta - (-0.35f)) < 1e-4f);
    assert(fabsf(smp.joint[1].omega) < 1e-5f);

    /* Continuous across all 1 ms samples and exact at end. */
    assert(robot3dof_waypoint_evaluate(&traj, 200U, &prev));
    for (t = 1U; t <= traj.duration_ms; ++t) {
        assert(robot3dof_waypoint_evaluate(&traj, 200U + t, &smp));
        for (i = 0; i < 3U; ++i) {
            assert(fabsf(smp.joint[i].omega) <= cruise[i] * 1.01f);
            assert(fabsf(smp.joint[i].alpha) <= accel[i] * 1.02f);
            assert(fabsf(smp.joint[i].omega - prev.joint[i].omega) <= accel[i] * 0.002f + 1e-3f);
        }
        prev = smp;
    }
    assert(prev.all_finished);
    assert(fabsf(prev.joint[0].theta - 0.6f) < 1e-4f);
    assert(fabsf(prev.joint[1].theta - (-0.25f)) < 1e-4f);
    assert(fabsf(prev.joint[2].theta - 0.2f) < 1e-4f);
    assert(fabsf(prev.joint[0].omega) < 1e-5f);
}

int main(void)
{
    test_sync_equal_and_unequal();
    test_zero_displacement_and_mixed_signs();
    test_short_move_and_infeasible_rejection();
    test_multi_waypoint_no_interior_stop();
    printf("test_robot3dof_sync: PASS\n");
    return 0;
}
