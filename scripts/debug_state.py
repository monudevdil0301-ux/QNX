import socket, json, time, subprocess

p = subprocess.Popen([r"C:\Users\Lakhe\.gemini\antigravity\scratch\neurosurg-qnx\src\neurosurg_rt.exe"])
time.sleep(0.5)

try:
    s = socket.socket()
    s.connect(('127.0.0.1', 9876))
    s.sendall(b"get_full_telemetry\n")
    d1 = json.loads(s.recv(4096).decode('utf-8'))
    print("Initial State:", d1['crtk_state'])
    print("Initial Event:", d1['event'])
    
    s.sendall(b"state_command val=enable\n")
    res = json.loads(s.recv(1024).decode('utf-8'))
    print("Enable Response:", res)
    
    time.sleep(0.3)
    s.sendall(b"get_full_telemetry\n")
    d2 = json.loads(s.recv(4096).decode('utf-8'))
    print("After Enable State:", d2['crtk_state'])
    print("After Enable Event:", d2['event'])
    s.close()
finally:
    p.kill()
