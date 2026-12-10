#!/bin/bash
# Master Launcher for Linux / QNX SDP 8.0
echo "===================================================================="
echo "     NeuroSurg-RT : QNX SDP 8.0 Real-Time Surgical Suite            "
echo "===================================================================="

# Compile if binary not found
if [ ! -f "src/neurosurg_rt" ]; then
    echo "[Info] Compiling C engine..."
    make -C src
fi

echo "[1/3] Starting 1 kHz Hard RT Engine..."
./src/neurosurg_rt &
C_PID=$!

echo "[2/3] Starting Web Telemetry Cockpit on port 8080..."
python3 dashboard/server.py &
PY_PID=$!

sleep 2

echo "[3/3] Opening browser at http://localhost:8080..."
if command -v xdg-open &> /dev/null; then
    xdg-open http://localhost:8080
fi

echo "System LIVE. Press Ctrl+C to terminate."
trap "kill $C_PID $PY_PID 2>/dev/null; exit 0" SIGINT SIGTERM
wait
