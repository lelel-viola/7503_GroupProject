@echo off
rem ===========================================================================
rem  DASE7503 - watch the live logs from the robot.
rem
rem    double-click            the game manager log      (/tmp/tb_gm.log)
rem    log.cmd sup             the supervisor log       (/tmp/tb_sup.log)
rem    log.cmd lidar           the solver log           (/tmp/lidar_pose_daemon.log)
rem    log.cmd watch           pose/state trace         (/tmp/tb_watch.log)
rem    log.cmd all             all four, interleaved
rem
rem  Ctrl+C stops watching.  Nothing here can start or stop the robot.
rem ===========================================================================
setlocal
title DASE7503 - logs

set KEY=C:\Workplace\.ai-ssh\rsi-bd-11_ed25519
set HOST=rsi-bd-11@192.168.43.51
set SSHO=ssh -i %KEY% -o IdentitiesOnly=yes -o StrictHostKeyChecking=no -o ConnectTimeout=8

set WHICH=%1
if "%WHICH%"=="" set WHICH=gm

if /i "%WHICH%"=="gm"    set CMD=tail -n 200 -F /tmp/tb_gm.log
if /i "%WHICH%"=="sup"   set CMD=tail -n 100 -F /tmp/tb_sup.log
if /i "%WHICH%"=="lidar" set CMD=tail -n 60 -F /tmp/lidar_pose_daemon.log
if /i "%WHICH%"=="watch" set CMD=tail -n 200 -F /tmp/tb_watch.log
if /i "%WHICH%"=="all"   set CMD=tail -n 80 -F /tmp/tb_gm.log /tmp/tb_sup.log /tmp/tb_watch.log

%SSHO% -t %HOST% "%CMD%"
pause
