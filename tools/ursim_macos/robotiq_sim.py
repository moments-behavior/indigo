"""A stand-in for the Robotiq URCap's socket server (port 63352 on a UR controller), for the simulated controllers,
which have no gripper. It answers the URCap's lines of text as a 2F-140 would whose fingers meet nothing.

    python3 robotiq_sim.py [host] [port]        # default 127.0.0.1 63352

    SET <name> <value> [<name> <value> ...]  ->  ack        ACT, GTO, POS, SPE, FOR (others are taken and ignored)
    GET <name>                               ->  <name> <value>     ACT, GTO, STA, POS, PRE, OBJ, FLT, SPE, FOR, SIM

Positions run from 0 (open) to 255 (closed). The fingers go toward the position asked for at the gripper's speed: a
full stroke in 0.56 s at SPE 255 and 4.7 s at SPE 0 (140 mm at 250 and at 30 mm/s, its datasheet). OBJ is 0 while they
move and 3 once they are there; it is never 1 or 2, because nothing here stands in for an object. Activating takes
half a second. Written from the protocol as ur_rtde's robotiq_gripper example speaks it; not compared with a URCap.
"""
import socketserver, sys, threading, time

HOST = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 63352


class Gripper:
    def __init__(self):
        self.lock = threading.Lock()
        self.v = {"ACT": 0, "GTO": 0, "PRE": 0, "SPE": 255, "FOR": 10, "FLT": 0, "SIM": 1}   # SIM: so a client can tell this is not a gripper
        self.pos, self.active_at, self.last = 0.0, None, time.monotonic()

    def advance(self):                       # called with the lock held
        now = time.monotonic()
        dt, self.last = now - self.last, now
        if self.v["ACT"] != 1 or self.v["GTO"] != 1 or self.status() != 3:
            return
        stroke = 0.56 + (4.7 - 0.56) * (1 - self.v["SPE"] / 255)     # seconds for 0 to 255
        step, to_go = 255 * dt / stroke, self.v["PRE"] - self.pos
        self.pos = self.v["PRE"] if abs(to_go) <= step else self.pos + step * (1 if to_go > 0 else -1)

    def status(self):
        if self.v["ACT"] != 1:
            return 0
        return 3 if time.monotonic() - self.active_at >= 0.5 else 1

    def set(self, pairs):
        with self.lock:
            self.advance()
            for name, value in pairs:
                if name == "ACT":
                    if value == 1 and self.v["ACT"] != 1:
                        self.active_at = time.monotonic()
                    self.v["ACT"] = value
                elif name == "POS":
                    self.v["PRE"] = max(0, min(255, value))
                elif name in self.v:
                    self.v[name] = value

    def get(self, name):
        with self.lock:
            self.advance()
            if name == "POS":
                return round(self.pos)
            if name == "STA":
                return self.status()
            if name == "OBJ":
                return 3 if abs(self.pos - self.v["PRE"]) < 0.5 or self.v["GTO"] != 1 else 0
            return self.v.get(name)


gripper = Gripper()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        for raw in self.rfile:
            words = raw.decode(errors="replace").split()
            if len(words) >= 3 and words[0] == "SET" and len(words) % 2 == 1:
                try:
                    gripper.set([(words[i], int(words[i + 1])) for i in range(1, len(words), 2)])
                    self.wfile.write(b"ack\n")
                except ValueError:
                    self.wfile.write(b"?\n")
            elif len(words) == 2 and words[0] == "GET" and gripper.get(words[1]) is not None:
                self.wfile.write(f"{words[1]} {gripper.get(words[1])}\n".encode())
            else:
                self.wfile.write(b"?\n")


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


with Server((HOST, PORT), Handler) as server:
    print(f"a stand-in Robotiq gripper answers on {HOST}:{PORT}", flush=True)
    server.serve_forever()
