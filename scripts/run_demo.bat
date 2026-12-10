@echo off
echo ==========================================================
echo  Starting NeuroSurg-RT (QNX 8.0 Real-Time Surgical Cobot)
echo ==========================================================

echo [Info] Starting NeuroSurg-RT Web Telemetry Cockpit on port 8080...
start py dashboard\server.py

echo [Info] Launching Web Cockpit in default browser...
start http://localhost:8080

echo [Info] NeuroSurg-RT is ready.
pause
