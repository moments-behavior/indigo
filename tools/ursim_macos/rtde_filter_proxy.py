"""RTDE pass-through that drops unsolicited text messages (package type 'M', 77) from the controller.
The PolyScope X simulator sends one right after protocol negotiation ("SafetySetup has not been confirmed
yet..."); ur_rtde 1.6.6 reads it in place of the version reply and loses step. Usage:
  python rtde_filter_proxy.py <listen_host> <listen_port> <upstream_host> <upstream_port>"""
import socket, struct, sys, threading
LH, LP, UH, UP = sys.argv[1], int(sys.argv[2]), sys.argv[3], int(sys.argv[4])
def pump_raw(src, dst):
    try:
        while True:
            d = src.recv(65536)
            if not d: break
            dst.sendall(d)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try: s.shutdown(socket.SHUT_RDWR)
            except OSError: pass
def read_exact(s, n):
    b = b""
    while len(b) < n:
        d = s.recv(n - len(b))
        if not d: return None
        b += d
    return b
def pump_filtered(src, dst):
    try:
        while True:
            hdr = read_exact(src, 3)
            if hdr is None: break
            n, typ = struct.unpack(">HB", hdr)
            body = read_exact(src, n - 3) if n > 3 else b""
            if body is None: break
            if typ == 77:
                print("dropped text message:", body[1:1 + body[0]].decode(errors="replace") if body else "", flush=True)
                continue
            dst.sendall(hdr + body)
    except OSError:
        pass
    finally:
        for s in (src, dst):
            try: s.shutdown(socket.SHUT_RDWR)
            except OSError: pass
srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); srv.bind((LH, LP)); srv.listen(8)
print(f"RTDE filter {LH}:{LP} -> {UH}:{UP}", flush=True)
while True:
    c, _ = srv.accept()
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    u = socket.create_connection((UH, UP)); u.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    threading.Thread(target=pump_raw, args=(c, u), daemon=True).start()
    threading.Thread(target=pump_filtered, args=(u, c), daemon=True).start()
