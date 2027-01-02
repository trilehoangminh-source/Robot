#ifndef ROBOT3DOF_BENCH_RUNTIME_H
#define ROBOT3DOF_BENCH_RUNTIME_H

#include "robot3dof_config.h"

#if ROBOT_3DOF_BENCH_ENABLED && (!defined(TASKS_HOST_TEST) || defined(ROBOT_3DOF_RUNTIME_TEST))
void robot3dof_bench_run(void);
#endif

#endif
