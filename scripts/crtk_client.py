#!/usr/bin/env python3
"""
CRTK Python Client API for NeuroSurg-RT
Compatible with jhu-dvrk/dvrk_python and uw-biorobotics/raven2_CRTK_Python_controller.
Communicates directly with the real-time C engine over TCP port 9876 or /dev/safe_actuator.
"""

import socket
import json
import time
import sys

DEFAULT_HOST = '127.0.0.1'
DEFAULT_PORT = 9876

class SurgicalArmCRTK:
    def __init__(self, host=DEFAULT_HOST, port=DEFAULT_PORT):
        self.host = host
        self.port = port
        self.sock = None
        self.connect()

    def connect(self):
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.connect((self.host, self.port))
            print(f"[CRTK Client] Connected to NeuroSurg-RT real-time engine at {self.host}:{self.port}")
        except Exception as e:
            print(f"[CRTK Client] Connection error: {e}")
            self.sock = None

    def _send_query(self, query):
        if not self.sock:
            return None
        try:
            self.sock.sendall((query + '\n').encode('utf-8'))
            data = self.sock.recv(1024).decode('utf-8')
            return json.loads(data)
        except Exception as e:
            print(f"[CRTK Client] Query failed: {e}")
            return None

    def measured_cp(self):
        """Get Cartesian Position and RCM Incision Error"""
        return self._send_query("get_measured_cp")

    def measured_js(self):
        """Get 7-DOF Joint Angles and Torques"""
        return self._send_query("get_measured_js")

    def servo_cp(self, x, y, z):
        """Stream Cartesian setpoint (subject to Raven-II 15mm step-clipping)"""
        return self._send_query(f"servo_cp x={x:.2f} y={y:.2f} z={z:.2f}")

    def state_command(self, val):
        """Send CRTK state command ('enable', 'pause', 'home', 'clear_fault')"""
        return self._send_query(f"state_command val={val}")

    def enable(self):
        return self.state_command("enable")

    def pause(self):
        return self.state_command("pause")

    def home(self):
        return self.state_command("home")

    def clear_fault(self):
        return self.state_command("clear_fault")

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None

def run_test():
    arm = SurgicalArmCRTK()
    if not arm.sock:
        print("Please ensure neurosurg_rt engine is running!")
        return

    print("\n--- 1. Testing CRTK State Verification ---")
    arm.enable()
    time.sleep(0.5)

    print("\n--- 2. Reading Cartesian Kinematics & RCM Error ---")
    cp = arm.measured_cp()
    print(f"Cartesian Pose: {cp}")

    print("\n--- 3. Reading 7-DOF Joint State Space ---")
    js = arm.measured_js()
    print(f"Joint Positions (rad/m): {js.get('q')}")
    print(f"Joint Torques (N*m): {js.get('tau')}")

    print("\n--- 4. Testing Raven-II Step-Clipping Safety Filter ---")
    print("Sending safe 2mm Cartesian displacement...")
    res1 = arm.servo_cp(cp['x'] + 2.0, cp['y'] + 1.0, cp['z'])
    print(f"Response: {res1}")

    print("Sending excessive 25mm jump (should trigger 15mm step-clipping)...")
    res2 = arm.servo_cp(cp['x'] + 25.0, cp['y'], cp['z'])
    print(f"Response (Clipped): {res2}")

    arm.close()

if __name__ == '__main__':
    run_test()
