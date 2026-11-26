@echo off
rem ===========================================================================
rem  DASE7503 - stop everything that can move the robot, then say what is left.
rem  Double-click, or:  stop_all.cmd
rem ===========================================================================
setlocal
title DASE7503 - stop

set KEY=C:\Workplace\.ai-ssh\rsi-bd-11_ed25519
set HOST=rsi-bd-11@192.168.43.51
set SSHO=ssh -i %KEY% -o IdentitiesOnly=yes -o StrictHostKeyChecking=no -o ConnectTimeout=8

echo.
echo == stopping manager, supervisor, zeroing the wheels ==
%SSHO% %HOST% "bash ~/7503_GroupProject/pi_stack/stop_mission.sh"

echo.
echo == what still runs ==
%SSHO% %HOST% "pgrep -af 'game_manager|mission_supervisor' | cut -c1-70 ; echo '(nothing above = nothing that drives)'"
echo.
pause
