@echo off
rem ===========================================================================
rem  DASE7503 - one click, whole run.
rem
rem  Put the robot on the START pad, then double-click this file.
rem
rem    1. ping the Pi
rem    2. make sure the dashboard is running on 8790 and open it
rem    3. restart the solver (so the pad becomes its seed), print the readings
rem    4. start the game manager + supervisor
rem    5. stream the mission log into this window (Ctrl+C stops WATCHING only,
rem       the robot keeps running; use stop_all.cmd to actually stop it)
rem
rem  run_all.cmd check     do 1-3 only, nothing drives
rem ===========================================================================
setlocal
title DASE7503 - run

set KEY=C:\Workplace\.ai-ssh\rsi-bd-11_ed25519
set HOST=rsi-bd-11@192.168.43.51
set SSHO=ssh -i %KEY% -o IdentitiesOnly=yes -o StrictHostKeyChecking=no -o ConnectTimeout=8
set TOOLS=C:\Workplace\HKU_sem1\DASE7503\_sim\p0500\pi_stack\tools
set MODE=%1

echo.
echo == 1. is the Pi there? ==
ping -n 2 -w 900 192.168.43.51 >nul
if errorlevel 1 (
    echo    NO.  192.168.43.51 does not answer -- power / wifi first.
    goto done
)
echo    yes

echo.
echo == 2. dashboard ==
powershell -NoProfile -Command "if(Get-NetTCPConnection -LocalPort 8790 -State Listen -ErrorAction SilentlyContinue){exit 0}else{exit 1}"
if errorlevel 1 (
    start "" /min python live_stream.py --real 192.168.43.51:8097 --origin 2.72,1.00,3.1416 --port 8790
    echo    started live_stream from %TOOLS%
    timeout /t 4 >nul
) else (
    echo    already running on 8790
)
start "" http://127.0.0.1:8790/

echo.
echo == 3. solver + readings ==
%SSHO% %HOST% "bash ~/7503_GroupProject/pi_stack/go_pad.sh"
if errorlevel 1 (
    echo    the remote step failed -- is the sensor stack up?  on the Pi: sensors_only.sh
    goto done
)

if /i "%MODE%"=="check" (
    echo.
    echo    check only.  nothing started.
    goto done
)

echo.
echo    starting in 5 s -- the robot will move.  Ctrl+C now to abort.
timeout /t 5

echo.
echo == 4. mission ==
%SSHO% %HOST% "bash ~/7503_GroupProject/pi_stack/launch_run.sh"

echo.
echo == 5. live log -- Ctrl+C stops watching, the robot keeps going ==
%SSHO% -t %HOST% "tail -n 120 -f /tmp/tb_gm.log"

:done
echo.
pause
