"""2 mass spring with energy damping :)

m1 x1'' = -k1 x1 + k2 (x2 - x1) - m1 b (E - Ed) x1'
m2 x2'' =        - k2 (x2 - x1) - m2 b (E - Ed) x2'
E = 1/2 m1 x1'^2 + 1/2 m2 x2'^2 + 1/2 k1 x1^2 + 1/2 k2 (x2 - x1)^2

 x1, x2 are measured from each one's rest spot

python3 demos/double_mass_spring_damper/msd2_energy.py --sim
"""

import math
import multiprocessing as mp
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from common.drone import G, open_drone
from common.keys import Keys
from common.safety import Fence
from common.util import Rate

URI_M1 = "radio://0/50/2M/E7E7E7E7E1"
URI_M2 = "radio://0/50/2M/E7E7E7E7E2"

M1, M2 = 1.0, 1.0        # kg
K1, K2 = 3.0, 3.0        # N/m
B = 10.0                 # energy gain
X1_0, X2_0 = -0.6, 0.6   # rest spots, m
AMPLITUDE = 0.4          # M1 start, m from its rest spot
# M2 start, m from its rest spot. leave one uncommented
M2_START = 0.65          # together
# M2_START = -0.25       # against
# M2_START = 0.0         # reaction

HEIGHT = 0.7             # m, both drones
MAX_TILT = 12.0          # deg
Y_KP, Y_KD = 4.0, 2.5    # y hold
YAW_KP = 2.0             # yaw hold
MIN_GAP = 0.4            # m, land if M1 and M2 get closer than this
FENCE = Fence(x=(-1.5, 1.5), y=(-1.5, 1.5), z=(0.2, 1.4))   # m
RATE = 50                # Hz


def live_graph(q):
    # live x1 and x2 vs time, last 10 s
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    ts, x1s, x2s = [], [], []
    fig, graph = plt.subplots()
    line1, = graph.plot([], [], label="M1")
    line2, = graph.plot([], [], label="M2")
    graph.axhline(X1_0, color="gray", ls=":")
    graph.axhline(X2_0, color="gray", ls=":")
    graph.set_ylim(FENCE.lo[0], FENCE.hi[0])
    graph.set_xlabel("time (s)")
    graph.set_ylabel("x (m)")
    graph.legend(loc="upper left")

    def update(_):
        while not q.empty():
            t, x1, x2 = q.get()
            ts.append(t)
            x1s.append(x1)
            x2s.append(x2)
        if ts:
            line1.set_data(ts[-500:], x1s[-500:])
            line2.set_data(ts[-500:], x2s[-500:])
            graph.set_xlim(ts[-1] - 10, ts[-1])

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    plt.show()


def main():
    sim = "--sim" in sys.argv
    e_d = 0.5 * K1 * AMPLITUDE ** 2 + 0.5 * K2 * (M2_START - AMPLITUDE) ** 2   # let go from rest, so E = Ed
    print(f"Ed = {e_d:.3f} J")

    q = mp.Queue()
    graph = mp.Process(target=live_graph, args=(q,))
    graph.start()

    with open_drone(URI_M1, sim=sim) as m1, open_drone(URI_M2, sim=sim) as m2, \
            Keys(m1) as keys1, Keys(m2) as keys2:
        m1.takeoff(HEIGHT)
        m2.takeoff(HEIGHT)
        m1.go_to(X1_0 + AMPLITUDE, 0.0, HEIGHT, 0.0, 3.0)
        m2.go_to(X2_0 + M2_START, 0.0, HEIGHT, 0.0, 3.0)
        print("let go. q land, esc kill")

        rate = Rate(RATE)
        n = 0
        t0 = time.monotonic()
        while not (keys1.stop or keys2.stop):
            s1, s2 = m1.state, m2.state
            if max(m1.state_age(), m2.state_age()) > 0.25:
                print("lost position")
                break
            if not (FENCE.contains(s1.pos, slack=0.05) and FENCE.contains(s2.pos, slack=0.05)):
                print("left fence")
                break
            if s2.x - s1.x < MIN_GAP:
                print("M1 and M2 too close")
                break

            x1, v1 = s1.x - X1_0, s1.vx
            x2, v2 = s2.x - X2_0, s2.vx
            stretch = x2 - x1
            e = 0.5 * M1 * v1 ** 2 + 0.5 * M2 * v2 ** 2 + 0.5 * K1 * x1 ** 2 + 0.5 * K2 * stretch ** 2

            a1 = (-K1 * x1 + K2 * stretch) / M1 - B * (e - e_d) * v1   # springs + energy damper
            a2 = -K2 * stretch / M2 - B * (e - e_d) * v2

            for drone, s, ax in ((m1, s1, a1), (m2, s2, a2)):
                ay = -Y_KP * s.y - Y_KD * s.vy                                 # hold y = 0
                pitch = max(-MAX_TILT, min(MAX_TILT, math.degrees(ax / G)))   # small angle, a = g theta
                roll = max(-MAX_TILT, min(MAX_TILT, math.degrees(ay / G)))
                drone.attitude_setpoint(-1 * roll, -1 * pitch, -YAW_KP * s.yaw, HEIGHT)

            q.put((time.monotonic() - t0, s1.x, s2.x))

            n += 1
            if n % RATE == 0:
                print(f"x1 {x1:+.2f}  x2 {x2:+.2f}  E {e:.3f}/{e_d:.3f}")
            rate.sleep()

        if not (keys1.kill or keys2.kill):
            # land both at once, otherwise one sits with no setpoints while the other lands
            print("landing")
            landing = [threading.Thread(target=d.land) for d in (m1, m2)]
            for t in landing:
                t.start()
            for t in landing:
                t.join()

    graph.join() 


if __name__ == "__main__":
    main()
