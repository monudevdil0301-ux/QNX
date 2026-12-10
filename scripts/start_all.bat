@echo off
title NeuroSurg-RT // Master Launcher
echo ====================================================================
echo      NeuroSurg-RT : QNX SDP 8.0 Real-Time Surgical Suite            
echo ====================================================================
echo [1/4] Starting HIL Binary Fieldbus Responder (UDP 1394/1337/30200/5020)...
start "NeuroSurg-RT HIL Fieldbus" /min py scripts\hil_fieldbus_responder.py

echo [2/4] Starting Hard Real-Time 1 kHz C Engine (Port 9876)...
start "NeuroSurg-RT 1kHz Engine" src\neurosurg_rt.exe

echo [3/4] Starting Web Cockpit ^& Live Bridge (Port 8080)...
start "NeuroSurg-RT Bridge Server" py dashboard\server.py

timeout /t 2 /nobreak > nul

echo [4/4] Opening 3D Endoscopic Surgical Suite in Browser...
start http://localhost:8080

echo.
echo ====================================================================
echo  System is LIVE!
echo  - 3D Cockpit: http://localhost:8080
echo  - 1 kHz IPC Socket: 127.0.0.1:9876
echo.
echo  Press any key in this window to STOP all services.
echo ====================================================================
pause > nul

echo Stopping NeuroSurg-RT services...
taskkill /f /im neurosurg_rt.exe > nul 2>&1
taskkill /f /im py.exe > nul 2>&1
echo Done.
