#include "robot3dof_sync.h"
#include <math.h>
#include <string.h>

static float clampf_val(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

bool robot3dof_sync_plan(robot3dof_sync_plan_t *plan,
                         const float start[R3D_JOINT_COUNT],
                         const float target[R3D_JOINT_COUNT],
                         const float cruise[R3D_JOINT_COUNT],
                         const float accel[R3D_JOINT_COUNT],
                         const float jerk[R3D_JOINT_COUNT],
                         uint32_t start_ms)
{
    j1_scurve_t tmp;
    unsigned i;
    double max_t = 0.0;

    if (!plan || !start || !target || !cruise || !accel || !jerk)
        return false;

    memset(plan, 0, sizeof *plan);

    /* Step 1: compute minimum feasible 7-phase S-curve duration for each joint directly in *plan. */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!j1_scurve_initialize(&plan->joint[i], start[i], target[i],
                                  cruise[i], accel[i], jerk[i], start_ms)) {
            memset(plan, 0, sizeof *plan);
            return false;
        }
        plan->min_duration_s[i] = plan->joint[i].total_s;
        if (target[i] != start[i]) {
            plan->active_mask |= (uint8_t)(1U << i);
            if ((double)plan->joint[i].total_s > max_t)
                max_t = (double)plan->joint[i].total_s;
        }
    }

    /* All zero displacements: valid stationary synchronized plan. */
    if (plan->active_mask == 0U) {
        for (i = 0; i < R3D_JOINT_COUNT; ++i) plan->time_scale[i] = 1.0f;
        plan->sync_total_s = 0.0f;
        plan->duration_ms = 0U;
        plan->start_ms = start_ms;
        plan->configured = true;
        return true;
    }

    if (!isfinite(max_t) || max_t <= 0.0 || max_t > 10.0) {
        memset(plan, 0, sizeof *plan);
        return false;
    }

    /* Step 2: uniform time-scaling (V', A', J') = (lam*V, lam^2*A, lam^3*J). */
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (target[i] == start[i]) {
            plan->time_scale[i] = 1.0f;
            continue;
        }
        double lam = (double)plan->min_duration_s[i] / max_t;
        if (!isfinite(lam) || lam <= 0.0 || lam > 1.0 + 1e-6) {
            memset(plan, 0, sizeof *plan);
            return false;
        }
        if (lam >= 1.0 - 1e-7) {
            plan->time_scale[i] = 1.0f;
        } else {
            double v_s = lam * (double)cruise[i];
            double a_s = lam * lam * (double)accel[i];
            double j_s = lam * lam * lam * (double)jerk[i];
            if (!(v_s > 0.0 && a_s > 0.0 && j_s > 0.0) ||
                !j1_scurve_initialize(&tmp, start[i], target[i],
                                      (float)v_s, (float)a_s, (float)j_s, start_ms) ||
                fabs((double)tmp.total_s - max_t) > fmax(2e-4, max_t * 2e-4) ||
                tmp.peak_v > cruise[i] * (1.0f + 1e-5f) ||
                tmp.peak_a > accel[i] * (1.0f + 1e-5f) ||
                tmp.jerk > jerk[i] * (1.0f + 1e-5f)) {
                memset(plan, 0, sizeof *plan);
                return false;
            }
            plan->joint[i] = tmp;
            plan->time_scale[i] = (float)lam;
        }
    }

    plan->sync_total_s = (float)max_t;
    plan->duration_ms = (uint32_t)ceil(max_t * 1000.0 - 1e-5);
    if (plan->duration_ms == 0U) plan->duration_ms = 1U;
    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (target[i] != start[i])
            plan->joint[i].duration_ms = plan->duration_ms;
    }
    plan->start_ms = start_ms;
    plan->configured = true;
    return true;
}

void robot3dof_sync_set_start_ms(robot3dof_sync_plan_t *plan, uint32_t start_ms)
{
    unsigned i;
    if (!plan) return;
    plan->start_ms = start_ms;
    for (i = 0; i < R3D_JOINT_COUNT; ++i)
        plan->joint[i].start_ms = start_ms;
}

bool robot3dof_sync_at(const robot3dof_sync_plan_t *plan,
                       float elapsed_s,
                       robot3dof_sync_sample_t *out)
{
    unsigned i;
    bool all_fin = true;
    uint8_t dom_phase = 8U;

    if (!plan || !plan->configured || !out || !isfinite(elapsed_s) || elapsed_s < 0.0f)
        return false;

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!j1_scurve_at(&plan->joint[i], elapsed_s, &out->joint[i]))
            return false;
        if (!out->joint[i].finished) {
            all_fin = false;
            if (dom_phase == 8U || out->joint[i].phase < dom_phase)
                dom_phase = out->joint[i].phase;
        }
    }
    out->all_finished = all_fin;
    out->dominant_phase = dom_phase;
    return true;
}

bool robot3dof_sync_evaluate(const robot3dof_sync_plan_t *plan,
                             uint32_t now_ms,
                             robot3dof_sync_sample_t *out)
{
    uint32_t elapsed_ms;
    if (!plan || !plan->configured || !out)
        return false;
    elapsed_ms = (uint32_t)(now_ms - plan->start_ms);
    if (elapsed_ms >= plan->duration_ms)
        return robot3dof_sync_at(plan, plan->sync_total_s, out);
    return robot3dof_sync_at(plan, (float)elapsed_ms * 0.001f, out);
}

/* Helper: evaluate C2 quintic Hermite segment between (q0,v0,a0) and (q1,v1,a1) over duration T. */
static void quintic_hermite_eval(float q0, float v0, float a0,
                                 float q1, float v1, float a1,
                                 float T, float tau,
                                 j1_scurve_sample_t *out)
{
    double T2 = (double)T * (double)T;
    double T3 = T2 * (double)T;
    double T4 = T3 * (double)T;
    double T5 = T4 * (double)T;
    double c0 = q0;
    double c1 = v0;
    double c2 = 0.5 * a0;
    double dq = (double)q1 - (double)q0;
    double c3 = (20.0 * dq - (8.0 * v1 + 12.0 * v0) * T - (3.0 * a0 - a1) * T2) / (2.0 * T3);
    double c4 = (30.0 * (-dq) + (14.0 * v1 + 16.0 * v0) * T + (3.0 * a0 - 2.0 * a1) * T2) / (2.0 * T4);
    double c5 = (12.0 * dq - 6.0 * (v1 + v0) * T - (a0 - a1) * T2) / (2.0 * T5);
    double t = tau;
    double t2 = t * t;
    double t3 = t2 * t;
    double t4 = t3 * t;
    double t5 = t4 * t;

    out->theta = (float)(c0 + c1 * t + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5);
    out->omega = (float)(c1 + 2.0 * c2 * t + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4);
    out->alpha = (float)(2.0 * c2 + 6.0 * c3 * t + 12.0 * c4 * t2 + 20.0 * c5 * t3);
    out->jerk  = (float)(6.0 * c3 + 24.0 * c4 * t + 60.0 * c5 * t2);
    out->phase = 4U;
    out->finished = false;
}

bool robot3dof_waypoint_plan(robot3dof_waypoint_traj_t *traj,
                             uint8_t waypoint_count,
                             const float waypoints[][R3D_JOINT_COUNT],
                             const float cruise[R3D_JOINT_COUNT],
                             const float accel[R3D_JOINT_COUNT],
                             const float jerk[R3D_JOINT_COUNT],
                             uint32_t start_ms)
{
    robot3dof_waypoint_traj_t n;
    unsigned k, i;

    if (!traj || !waypoints || !cruise || !accel || !jerk ||
        waypoint_count < 2U || waypoint_count > R3D_MAX_WAYPOINTS)
        return false;

    for (i = 0; i < R3D_JOINT_COUNT; ++i) {
        if (!isfinite(cruise[i]) || cruise[i] <= 0.0f ||
            !isfinite(accel[i]) || accel[i] <= 0.0f ||
            !isfinite(jerk[i]) || jerk[i] <= 0.0f || jerk[i] > 1000.0f)
            return false;
    }
    for (k = 0; k < waypoint_count; ++k) {
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            if (!isfinite(waypoints[k][i])) return false;
        }
    }

    memset(&n, 0, sizeof n);
    n.count = waypoint_count;
    n.start_ms = start_ms;

    if (waypoint_count == 2U) {
        if (!robot3dof_sync_plan(&n.single, waypoints[0], waypoints[1],
                                 cruise, accel, jerk, start_ms))
            return false;
        n.is_single_scurve = true;
        n.total_s = n.single.sync_total_s;
        n.duration_ms = n.single.duration_ms;
        n.configured = true;
        *traj = n;
        return true;
    }

    for (k = 0; k < waypoint_count; ++k)
        for (i = 0; i < R3D_JOINT_COUNT; ++i)
            n.q[k][i] = waypoints[k][i];

    /* Initial synchronized segment durations based on conservative 1.875*D/V and sqrt(5.78*D/A). */
    for (k = 0; k < (unsigned)waypoint_count - 1U; ++k) {
        double dt_min = 0.0;
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            double d = fabs((double)n.q[k + 1U][i] - (double)n.q[k][i]);
            if (d > 0.0) {
                double tv = 1.9 * d / (double)cruise[i];
                double ta = sqrt(6.0 * d / (double)accel[i]);
                double tj = cbrt(60.0 * d / (double)jerk[i]);
                double t_req = tv > ta ? tv : ta;
                if (tj > t_req) t_req = tj;
                if (t_req > dt_min) dt_min = t_req;
            }
        }
        if (dt_min <= 0.0) return false;
        n.seg_dt[k] = (float)dt_min;
    }

    /* Assign continuous non-zero interior velocities on monotonic segments so joints
     * do NOT stop at interior waypoints; zero only at endpoints or direction reversals. */
    for (k = 1U; k + 1U < waypoint_count; ++k) {
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            float d0 = n.q[k][i] - n.q[k - 1U][i];
            float d1 = n.q[k + 1U][i] - n.q[k][i];
            if ((d0 > 0.0f && d1 > 0.0f) || (d0 < 0.0f && d1 < 0.0f)) {
                float s0 = d0 / n.seg_dt[k - 1U];
                float s1 = d1 / n.seg_dt[k];
                float v_mid = 0.5f * (s0 + s1);
                n.v[k][i] = clampf_val(v_mid, -0.8f * cruise[i], 0.8f * cruise[i]);
            } else {
                n.v[k][i] = 0.0f;
            }
            n.a[k][i] = 0.0f;
        }
    }

    /* Verify and if needed scale segment durations so peak |v|, |a|, |j| respect limits. */
    n.total_s = 0.0f;
    for (k = 0; k < (unsigned)waypoint_count - 1U; ++k) {
        unsigned iter;
        bool ok = false;
        for (iter = 0; iter < 8U; ++iter) {
            bool feasible = true;
            unsigned s;
            for (s = 0; s <= 20U && feasible; ++s) {
                float tau = n.seg_dt[k] * ((float)s / 20.0f);
                for (i = 0; i < R3D_JOINT_COUNT; ++i) {
                    j1_scurve_sample_t smp;
                    quintic_hermite_eval(n.q[k][i], n.v[k][i], n.a[k][i],
                                         n.q[k + 1U][i], n.v[k + 1U][i], n.a[k + 1U][i],
                                         n.seg_dt[k], tau, &smp);
                    if (!isfinite(smp.theta) || !isfinite(smp.omega) ||
                        !isfinite(smp.alpha) || !isfinite(smp.jerk) ||
                        fabsf(smp.omega) > cruise[i] * 1.001f ||
                        fabsf(smp.alpha) > accel[i] * 1.001f ||
                        fabsf(smp.jerk) > jerk[i] * 1.05f) {
                        feasible = false;
                        break;
                    }
                }
            }
            if (feasible) { ok = true; break; }
            n.seg_dt[k] *= 1.25f;
        }
        if (!ok) return false;
        n.total_s += n.seg_dt[k];
    }

    if (!isfinite(n.total_s) || n.total_s <= 0.0f || n.total_s > 20.0f)
        return false;
    n.duration_ms = (uint32_t)ceil((double)n.total_s * 1000.0 - 1e-5);
    if (n.duration_ms == 0U) n.duration_ms = 1U;
    n.configured = true;
    *traj = n;
    return true;
}

bool robot3dof_waypoint_at(const robot3dof_waypoint_traj_t *traj,
                           float elapsed_s,
                           robot3dof_sync_sample_t *out)
{
    unsigned k, i;
    float offset = 0.0f;

    if (!traj || !traj->configured || !out || !isfinite(elapsed_s) || elapsed_s < 0.0f)
        return false;

    if (traj->is_single_scurve)
        return robot3dof_sync_at(&traj->single, elapsed_s, out);

    if (elapsed_s >= traj->total_s) {
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            out->joint[i].theta = traj->q[traj->count - 1U][i];
            out->joint[i].omega = 0.0f;
            out->joint[i].alpha = 0.0f;
            out->joint[i].jerk = 0.0f;
            out->joint[i].phase = 8U;
            out->joint[i].finished = true;
        }
        out->all_finished = true;
        out->dominant_phase = 8U;
        return true;
    }

    for (k = 0; k < (unsigned)traj->count - 1U; ++k) {
        if (elapsed_s < offset + traj->seg_dt[k] || k + 2U == traj->count)
            break;
        offset += traj->seg_dt[k];
    }
    {
        float tau = elapsed_s - offset;
        if (tau < 0.0f) tau = 0.0f;
        if (tau > traj->seg_dt[k]) tau = traj->seg_dt[k];
        for (i = 0; i < R3D_JOINT_COUNT; ++i) {
            quintic_hermite_eval(traj->q[k][i], traj->v[k][i], traj->a[k][i],
                                 traj->q[k + 1U][i], traj->v[k + 1U][i], traj->a[k + 1U][i],
                                 traj->seg_dt[k], tau, &out->joint[i]);
            if (!isfinite(out->joint[i].theta) || !isfinite(out->joint[i].omega) ||
                !isfinite(out->joint[i].alpha) || !isfinite(out->joint[i].jerk))
                return false;
        }
    }
    out->all_finished = false;
    out->dominant_phase = (uint8_t)(k + 1U);
    return true;
}

bool robot3dof_waypoint_evaluate(const robot3dof_waypoint_traj_t *traj,
                                 uint32_t now_ms,
                                 robot3dof_sync_sample_t *out)
{
    uint32_t elapsed_ms;
    if (!traj || !traj->configured || !out)
        return false;
    elapsed_ms = (uint32_t)(now_ms - traj->start_ms);
    if (elapsed_ms >= traj->duration_ms)
        return robot3dof_waypoint_at(traj, traj->total_s, out);
    return robot3dof_waypoint_at(traj, (float)elapsed_ms * 0.001f, out);
}
