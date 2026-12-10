import socket, json, time, subprocess

p = subprocess.Popen([r"C:\Users\Lakhe\.gemini\antigravity\scratch\neurosurg-qnx\src\neurosurg_rt.exe"])
time.sleep(0.5)

try:
    s = socket.socket()
    s.connect(('127.0.0.1', 9876))
    s.sendall(b"get_full_telemetry\n")
    d1 = json.loads(s.recv(4096).decode('utf-8'))
    print("Missed deadlines:", d1.get('missed_deadlines'))
    print("Jitter:", d1.get('jitter_us'))
    s.close()
finally:
    p.kill()
