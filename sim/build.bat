@echo off
rem One-click build and run for the PC simulation
cd /d "%~dp0"
echo Compiling...
g++ -std=c++17 -O2 -Wall -Wextra -o sim.exe main_sim.cpp pid.cpp position_control.cpp mission.cpp drone_model.cpp flow_model.cpp
if errorlevel 1 (
    echo Compile FAILED
    pause
    exit /b 1
)
echo Running...
sim.exe output.csv
pause
