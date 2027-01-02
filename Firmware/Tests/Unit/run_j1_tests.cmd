@echo off
setlocal EnableDelayedExpansion
call "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvars64.bat" >nul
if not "%errorlevel%"=="0" exit /b 1
cd /d "%~dp0"
if not exist build mkdir build
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../BSP/bsp_encoder.c test_j1_smoke.c /Fe:build/test_j1_smoke.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_smoke.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DTASKS_HOST_TEST /DBSP_HOST_TEST /DJ1_BENCH_ENABLED=1 /DJ1_BENCH_RUNTIME_TEST /I ../Integration/j1_stub /I ../Integration/uart_stub /I ../../HardwareTests/J1 /I ../../BSP /I ../../Device /I ../../Tasks /I ../../Application /I ../../Controller /I ../../Algorithm /I ../../Platform /I ../../Communication /I ../../Config ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_bench_runtime.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c ../../Device/mdd3a.c ../../Device/motor.c ../../Tasks/shared_data.c ../../Tasks/communication_task.c ../../Communication/protocol.c ../../Communication/crc.c ../../Communication/frame.c ../../Communication/parser.c ../../Communication/command.c ../../Communication/telemetry.c ../Integration/test_j1_runtime.c /Fe:build/test_j1_runtime.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
for %%s in (0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39 40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 61 62 63 64 65 66 67 68 69 70 71 72 73 74 75 76) do (
 build\test_j1_runtime.exe %%s
 if not "!errorlevel!"=="0" exit /b 1
)
cl /nologo /W4 /WX /std:c11 /TC /I ../../HardwareTests/J1 /I ../../Algorithm ../../HardwareTests/J1/j1_estimator.c ../../Algorithm/kalman.c test_j1_estimator.c /Fe:build/test_j1_estimator.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_estimator.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_j1_velocity.c /Fe:build/test_j1_velocity.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_velocity.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_j1_position.c /Fe:build/test_j1_position.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_position.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /I ../../BSP test_uart_memory.c /Fe:build/test_uart_memory.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_uart_memory.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /I ../../HardwareTests/J1 ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c test_j1_quintic.c /Fe:build/test_j1_quintic.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_quintic.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_j1_trajectory.c /Fe:build/test_j1_trajectory.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_trajectory.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_j1_scurve.c /Fe:build/test_j1_scurve.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_scurve.exe
if not "%errorlevel%"=="0" exit /b 1
cl /nologo /W4 /WX /std:c11 /TC /DBSP_HOST_TEST /I ../../HardwareTests/J1 /I ../../Algorithm /I ../../BSP ../../HardwareTests/J1/j1_smoke.c ../../HardwareTests/J1/j1_estimator.c ../../HardwareTests/J1/j1_velocity.c ../../HardwareTests/J1/j1_position.c ../../HardwareTests/J1/j1_quintic.c ../../HardwareTests/J1/j1_scurve.c ../../Algorithm/kalman.c ../../Algorithm/pid.c ../../BSP/bsp_encoder.c test_j1_feedforward.c /Fe:build/test_j1_feedforward.exe /Fo:build/
if not "%errorlevel%"=="0" exit /b 1
build\test_j1_feedforward.exe
if not "%errorlevel%"=="0" exit /b 1
exit /b 0
