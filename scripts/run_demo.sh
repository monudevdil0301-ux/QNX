#!/bin/bash
# One-command quickstart script for NeuroSurg-RT
echo "=========================================================="
echo " Starting NeuroSurg-RT (QNX 8.0 Real-Time Surgical Cobot)"
echo "=========================================================="

# Check if compiling under QNX qcc or gcc
if command -v qcc &> /dev/null; then
    echo "[Info] QNX SDP 8.0 compiler detected (qcc). Building native target..."
    make -C src
else
    echo "[Info] Host POSIX compiler (gcc/clang). Building portable target..."
    make -C src
fi

echo "[Info] Starting NeuroSurg-RT Web Telemetry Cockpit..."
python3 dashboard/server.py &
SERVER_PID=$!

echo "[Info] Launching Real-Time Control Loop..."
./src/neurosurg_rt

kill $SERVER_PID
