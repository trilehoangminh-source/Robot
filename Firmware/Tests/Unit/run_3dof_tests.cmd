@echo off
setlocal EnableDelayedExpansion
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if not "%errorlevel%"=="0" exit /b 1
cd /d "%~dp0"
if not exist build mkdir build

cl /nologo /W4 /WX /std:c11 /TC /I ../../HardwareTests/Robot3DOF /I ../../HardwareTests/J1 ../../HardwareTests/J1/j1_scurve.c ../../HardwareTests/Robot3DOF/robot3dof_sync.c test_robot3dof_sync.c /Fe:build/test_robot3dof_sync.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_robot3dof_sync.exe
if not "%errorlevel%"=="0" exit /b 1

cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/Robot3DOF /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_scurve.c ../../HardwareTests/Robot3DOF/robot3dof_sync.c ../../HardwareTests/Robot3DOF/robot3dof_joint.c ../../HardwareTests/Robot3DOF/robot3dof_coordinator.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_robot3dof_control.c /Fe:build/test_robot3dof_control.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_robot3dof_control.exe
if not "%errorlevel%"=="0" exit /b 1

cl /nologo /W4 /WX /std:c11 /TC /DTASKS_HOST_TEST /DBSP_HOST_TEST /DROBOT_3DOF_BENCH_ENABLED=1 /DROBOT_3DOF_RUNTIME_TEST /I ../Integration/j1_stub /I ../Integration/uart_stub /I ../../HardwareTests/Robot3DOF /I ../../HardwareTests/J1 /I ../../BSP /I ../../Device /I ../../Tasks /I ../../Application /I ../../Controller /I ../../Algorithm /I ../../Platform /I ../../Communication /I ../../Config ../../HardwareTests/J1/j1_scurve.c ../../HardwareTests/Robot3DOF/robot3dof_sync.c ../../HardwareTests/Robot3DOF/robot3dof_joint.c ../../HardwareTests/Robot3DOF/robot3dof_coordinator.c ../../HardwareTests/Robot3DOF/robot3dof_bench_runtime.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c ../../Device/mdd3a.c ../../Tasks/shared_data.c ../../Tasks/communication_task.c ../../Communication/protocol.c ../../Communication/crc.c ../../Communication/frame.c ../../Communication/parser.c ../../Communication/command.c ../../Communication/telemetry.c ../Integration/test_robot3dof_runtime.c /Fe:build/test_robot3dof_runtime.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
for %%s in (0 1 2 3 4 5 6 7 8) do (
 build\test_robot3dof_runtime.exe %%s
 if not "!errorlevel!"=="0" exit /b 1
)

exit /b 0
