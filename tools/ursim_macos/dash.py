"""Send dashboard-server commands (PolyScope 5, port 29999). Usage: dash.py <host[:port]> <cmd> [<cmd> ...]; 'wait:<mode>' polls robotmode."""
import socket, sys, time
host, cmds = sys.argv[1], sys.argv[2:]
host, _, port = host.partition(":")
port = int(port or 29999)
t0 = time.time(); s = None
while time.time() - t0 < 180:
    try:
        s = socket.create_connection((host, port), timeout=5); s.settimeout(10)
        if s.recv(1024): break
        s.close(); s = None
    except OSError:
        s = None
    time.sleep(2)
if s is None: sys.exit("dashboard server did not answer")
print(f"dashboard up after {time.time()-t0:.0f} s")
def ask(c):
    s.sendall((c + "\n").encode()); return s.recv(1024).decode(errors="replace").strip()
for c in cmds:
    if c.startswith("wait:"):
        want, t1 = c[5:], time.time()
        while time.time() - t1 < 60:
            m = ask("robotmode")
            if want in m: break
            time.sleep(1)
        print(f"  {m} (after {time.time()-t1:.0f} s)")
    else:
        print(f"  {c!r} -> {ask(c)}")
