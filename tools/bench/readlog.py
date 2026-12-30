import serial, sys, time
port, secs, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
t0 = time.time()


def open_port():
    while time.time() - t0 < secs:
        try:
            return serial.Serial(port, 115200, timeout=0.2)
        except Exception:
            time.sleep(0.5)
    return None


s = open_port()
if s is None:
    sys.exit("no port")
with open(out, "wb") as f:
    while time.time() - t0 < secs:
        try:
            f.write(s.read(4096))
            f.flush()
        except Exception as e:
            f.write(f"\n[readlog: {e!r}, reopening]\n".encode())
            try:
                s.close()
            except Exception:
                pass
            s = open_port()
            if s is None:
                break
