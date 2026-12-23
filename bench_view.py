import re, sys, threading, time, serial

ini = open("firmware/platformio.ini").read()
m = re.search(r"monitor_speed\s*=\s*(\d+)", ini)
baud = int(m.group(1)) if m else 115200
port = sys.argv[1] if len(sys.argv) > 1 else "COM5"

ser = serial.Serial(port, baud, timeout=0.1)
print(f"Connected to {port} @ {baud} (CSV hidden). Commands: m4, z, m1 3.5, m1 0, h, q")

def reader():
    last_bench = 0.0
    while True:
        try:
            line = ser.readline().decode("utf-8", errors="ignore").strip()
        except Exception:
            break
        if not line.startswith("#"):
            continue
        if line.startswith("# BENCH"):
            now = time.time()
            if now - last_bench < 0.5:
                continue
            last_bench = now
        print(line, flush=True)

threading.Thread(target=reader, daemon=True).start()
try:
    while True:
        cmd = input()
        if cmd.strip().lower() == "q":
            break
        ser.write((cmd + "\n").encode())
except KeyboardInterrupt:
    pass
finally:
    ser.close()
