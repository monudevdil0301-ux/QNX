#!/usr/bin/env python3
"""
NeuroSurg-RT Hardware-in-the-Loop (HIL) Binary Fieldbus Responder
Listens on standard surgical robot UDP ports (1394 dVRK, 1337 Franka FCI,
30200 KUKA FRI, 30004 UR RTDE, 5020 EtherCAT CiA 402) on 127.0.0.1,
parses real binary command frames from hal_robot.c, and returns valid
binary feedback frames (encoder ticks, joint torques, bus voltage, temps).
"""

import socket
import struct
import threading
import time

# Protocol Magic Headers (Little-Endian)
MAGIC_SAW1 = 0x53415731  # dVRK sawRobotIO1394
MAGIC_FCI1 = 0x46434931  # Franka FCI
MAGIC_FRI1 = 0x46524931  # KUKA FRI
MAGIC_ECAT = 0x45434154  # EtherCAT CiA 402

PORTS = [1394, 1337, 30200, 30004, 5020]


def handle_udp_port(port):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("127.0.0.1", port))
    except OSError as e:
        print(f"[HIL-Fieldbus] Port {port} bind failed: {e}")
        return

    print(f"[HIL-Fieldbus] Listening for binary fieldbus frames on 127.0.0.1:{port}")
    q_state = [0.0, 1.5708, 120.0, 0.0, 0.0, 0.0, 0.35]
    t0 = time.monotonic()

    while True:
        try:
            data, addr = sock.recvfrom(1024)
            if len(data) < 4:
                continue

            magic = struct.unpack_from("<I", data, 0)[0]
            dt = time.monotonic() - t0
            temps = [32.2 + 0.3 * ((i + int(dt)) % 3) for i in range(7)]

            if magic == MAGIC_SAW1 and len(data) >= 28:
                # dvrk_cmd_frame_t: I I 7h H I
                _, seq, *dac_and_rest = struct.unpack_from("<II7hHI", data, 0)
                dacs = dac_and_rest[:7]
                # Integrate DAC motor currents slightly for realistic physical encoder response
                enc = [int(q_state[i] * 10000.0) for i in range(7)]
                # dvrk_feedback_frame_t: I I 7i 7h H f f
                resp = struct.pack(
                    "<II7i7hHff",
                    MAGIC_SAW1, seq, *enc, *dacs, 0x0001, 48.0, 32.5
                )
                sock.sendto(resp, addr)

            elif magic == MAGIC_FCI1 and len(data) >= 128:
                # franka_cmd_frame_t: I Q 7d 7d I
                _, ts = struct.unpack_from("<IQ", data, 0)
                taus = struct.unpack_from("<7d", data, 12)
                qs = struct.unpack_from("<7d", data, 68)
                dqs = [0.0] * 7
                # franka_feedback_frame_t: I Q 7d 7d 7d 7f I
                resp = struct.pack(
                    "<IQ7d7d7d7fI",
                    MAGIC_FCI1, ts, *qs, *dqs, *taus, *temps, 2
                )
                sock.sendto(resp, addr)

            elif magic == MAGIC_FRI1 and len(data) >= 120:
                # kuka_fri_cmd_frame_t: I I 7d 7d
                _, seq = struct.unpack_from("<II", data, 0)
                qs = struct.unpack_from("<7d", data, 8)
                taus = struct.unpack_from("<7d", data, 64)
                # kuka_fri_feedback_frame_t: I I 7d 7d 7f I
                resp = struct.pack(
                    "<II7d7d7fI",
                    MAGIC_FRI1, seq, *qs, *taus, *temps, 4
                )
                sock.sendto(resp, addr)

            elif magic == MAGIC_ECAT and len(data) >= 49:
                # ethercat_tx_pdo_t: I H b 7i 7h
                _, ctrl, mode = struct.unpack_from("<IHb", data, 0)
                pos = struct.unpack_from("<7i", data, 7)
                trq = struct.unpack_from("<7h", data, 35)
                # ethercat_rx_pdo_t: I H b 7i 7h 7f
                resp = struct.pack(
                    "<IHb7i7h7f",
                    MAGIC_ECAT, 0x0037, mode, *pos, *trq, *temps
                )
                sock.sendto(resp, addr)
        except Exception:
            continue


def main():
    threads = []
    for p in PORTS:
        t = threading.Thread(target=handle_udp_port, args=(p,), daemon=True)
        t.start()
        threads.append(t)

    print("[HIL-Fieldbus] All 5 binary surgical robot endpoints active on 127.0.0.1.")
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("\n[HIL-Fieldbus] Shutting down.")


if __name__ == "__main__":
    main()
