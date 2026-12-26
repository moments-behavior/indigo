"""Plain TCP forwarding, both ways, for several ports in one process.
Usage: tcp_forward.py <listen_host>:<listen_port>=<upstream_host>:<upstream_port> [...]
start_offline_robots_macos.sh uses it to give each simulated robot its own loopback address: Colima forwards
container ports to 127.0.0.1 only, so a robot's standard ports on 127.0.0.2 or .3 are forwarded to its shifted
ports on 127.0.0.1."""
import socket, sys, threading


def pump(src, dst):
    try:
        while True:
            d = src.recv(65536)
            if not d:
                break
            dst.sendall(d)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass


def serve(lh, lp, uh, up):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((lh, lp))
    srv.listen(16)
    print(f"forward {lh}:{lp} -> {uh}:{up}", flush=True)
    while True:
        c, _ = srv.accept()
        try:
            u = socket.create_connection((uh, up), timeout=5)
        except OSError:
            c.close()
            continue
        u.settimeout(None)
        for s in (c, u):
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        threading.Thread(target=pump, args=(c, u), daemon=True).start()
        threading.Thread(target=pump, args=(u, c), daemon=True).start()


threads = []
for arg in sys.argv[1:]:
    l, u = arg.split("=")
    lh, lp = l.rsplit(":", 1)
    uh, up = u.rsplit(":", 1)
    t = threading.Thread(target=serve, args=(lh, int(lp), uh, int(up)), daemon=True)
    t.start()
    threads.append(t)
for t in threads:
    t.join()
