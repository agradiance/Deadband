"""
Fake robot for trying the dashboard without the real robot.

It runs a TCP server on your laptop that sends the same lines as the deadband
firmware (17 tests, coarse then fine sweeps, flip message, ...), using a simple
made-up motor model. The numbers are NOT real data - never use them in a report.

    python fake_robot.py                 (port 8080, 20x faster than real time)
    python main.py --robot 127.0.0.1 --robot-port 8080

Options: --port 8080  --speed 20  (speed 1 = real time)
"""

import argparse
import random
import socket
import time

CONFIGS = {1: (+1, 0), 2: (-1, 0), 3: (0, +1), 4: (0, -1),
           5: (+1, +1), 6: (-1, -1), 7: (+1, -1), 8: (-1, +1)}
NAMES = {1: "left fwd", 2: "left rev", 3: "right fwd", 4: "right rev",
         5: "both fwd", 6: "both rev", 7: "spin L fwd R rev", 8: "spin L rev R fwd"}
CASES = {0: "upside down (wheels free)", 1: "on the ground"}
TESTS = [(0, 1, 0), (0, 2, 0), (0, 3, 0), (0, 4, 0), (0, 5, 0), (0, 6, 0), (0, 7, 0), (0, 8, 0), (0, 1, 0),
         (1, 1, 0), (1, 2, 0), (1, 3, 0), (1, 4, 0), (1, 5, 6), (1, 7, 0), (1, 8, 0), (1, 1, 0)]
COARSE = (0, 50, 5, 100, 5)     # min, max, step, limit, trials
FINE_TRIALS = 10
SAMPLES, DT = 100, 10
MOVE_COUNTS = 3


def threshold(case, wheel, direction):
    base = (17.5 if wheel == 0 else 21.0) + (1.5 if direction < 0 else 0.0)
    return base + (9.0 if case == 1 else 0.0)


class Fake:
    def __init__(self, conn, speed):
        self.conn, self.speed = conn, speed
        self.counts = [23149, 8812]

    def send(self, line):
        self.conn.sendall((line + "\n").encode())

    def wait(self, ms):
        time.sleep(ms / 1000.0 / self.speed)

    def trial(self, ti, case, cfg, stage, pwm, trial):
        lm, rm = CONFIGS[cfg]
        cmds = (lm * pwm, rm * pwm)
        moving = []
        for w in (0, 1):
            m = cmds[w] != 0 and abs(cmds[w]) >= threshold(case, w, cmds[w]) + random.uniform(-1.5, 1.5)
            moving.append(m)
        mid = [0, 0]
        for s in range(1, SAMPLES + 1):
            for w in (0, 1):
                if moving[w]:
                    v = max(13.2 * abs(cmds[w]) - 78 - (30 if case == 1 else 0), 12) * (1 if cmds[w] > 0 else -1)
                    ramp = min(1.0, s / 8)
                    self.counts[w] += round(v * ramp * DT / 1000 + random.uniform(-0.4, 0.4))
            if s == SAMPLES // 2:
                mid = list(self.counts)
            self.send(f"deadband,{ti + 1},{case},{cfg},{stage},{pwm},{trial},{s},{s * DT},"
                      f"{cmds[0]},{cmds[1]},{self.counts[0]},{self.counts[1]}")
            self.wait(DT)
        late = [abs(self.counts[w] - mid[w]) for w in (0, 1)]
        self.wait(1300)
        return [cmds[w] != 0 and late[w] >= MOVE_COUNTS for w in (0, 1)]

    def run(self):
        self.send("# deadband experiment: tests=17 T_start=3000 T_rest=1000 T_still=300 "
                  "T_run=1000 dt=10 move_counts=3   (FAKE ROBOT)")
        self.send("# coarse 0..50 step 5 (extend to 100) x5 trials; fine step 1 x10 trials")
        self.send("tag,test,case,config,stage,pwm,trial,sample,t_ms,left_cmd,right_cmd,left_count,right_count")
        for ti, (case, a, b) in enumerate(TESTS):
            if ti == 0:
                self.send(f"# test 1/17, case {case} ({CASES[case]}), config {a} ({NAMES[a]})")
            else:
                if TESTS[ti - 1][0] != case:
                    self.send(f"# FLIP THE ROBOT: next tests are {CASES[case]}")
                label = f"config {a} ({NAMES[a]})" if not b else \
                    f"configs {a}+{b} ({NAMES[a]} / {NAMES[b]}, interleaved)"
                self.send(f"# next: test {ti + 1}/17, case {case} ({CASES[case]}), {label}. Press button.")
                self.wait(2500)
            self.wait(3000)
            self.send(f"# start: test {ti + 1}/17")
            cfgs = [a] + ([b] if b else [])
            lo = {}; hi = {}
            pwm = COARSE[0]
            while True:
                moves = {}
                for t in range(1, COARSE[4] + 1):
                    for c in cfgs:
                        m = self.trial(ti, case, c, 0, pwm, t)
                        for w in (0, 1):
                            if CONFIGS[c][w]:
                                moves[(c, w)] = moves.get((c, w), 0) + m[w]
                for k, n in moves.items():
                    if k not in hi:
                        if n == 0:
                            lo[k] = pwm
                        if n == COARSE[4]:
                            hi[k] = pwm
                done = all(k in hi for k in moves)
                if (pwm >= COARSE[1] and done) or pwm >= COARSE[3]:
                    break
                pwm += COARSE[2]
            for (c, w), h in sorted(hi.items()):
                self.send(f"# test {ti + 1} config {c} {'left' if w == 0 else 'right'} wheel: "
                          f"coarse still at {lo.get((c, w), 0)}, all moving from {h}")
            if hi:
                flo, fhi = min(lo.get(k, 0) for k in hi), max(hi.values())
                self.send(f"# test {ti + 1} fine sweep: PWM {flo}..{fhi}")
                for p in range(flo, fhi + 1):
                    for t in range(1, FINE_TRIALS + 1):
                        for c in cfgs:
                            self.trial(ti, case, c, 1, p, t)
            self.send(f"# end: test {ti + 1}/17")
        self.send("# deadband experiment complete")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--speed", type=float, default=20.0)
    args = ap.parse_args()
    srv = socket.create_server(("127.0.0.1", args.port))
    print(f"Fake robot listening on 127.0.0.1:{args.port} (speed x{args.speed}). Ctrl+C to stop.")
    while True:
        conn, _ = srv.accept()
        print("Dashboard connected; sending fake experiment...")
        try:
            Fake(conn, args.speed).run()
            print("Fake experiment complete. Waiting for a new connection.")
            while True:
                time.sleep(1)
                conn.sendall(b"")
        except OSError:
            print("Dashboard disconnected.")
        finally:
            conn.close()


if __name__ == "__main__":
    main()
