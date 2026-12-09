@echo off
set "SIM=C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu\coppeliaSim.exe"
if exist "%SIM%" (
  start "" /D "C:\Program Files\CoppeliaRobotics\CoppeliaSimEdu" "%SIM%" "%~dp0simulacao\BioDump_clinica.ttt"
) else (
  echo Abra o CoppeliaSim e use File - Open scene em simulacao\BioDump_clinica.ttt
  pause
)
