"""msd with energy damping, holds a set amplitude. q land, esc kill

x'' = -wn^2 x - b (E - Ed) x',  E = 1/2 m x'^2 + 1/2 k x^2

python3 demos/single_mass_spring_damper/msd_energy.py --sim
"""

import math
import multiprocessing as mp
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from common.drone import G, open_drone
from common.keys import Keys
from common.safety import Fence
from common.util import Rate

URI = "radio://0/50/2M/E7E7E7E7E1"

M = 1.0                  # kg
K = 3.0                  # N/m
B = 10.0                 # energy gain (? iono if thats the right word)
X0 = 0.0                 # initial position, m
AMPLITUDE = 0.5          # target, m
E_D = 0.5 * K * AMPLITUDE ** 2   # desired energy level, J

HEIGHT = 0.7             # m
MAX_TILT = 12.0          # deg
Y_KP, Y_KD = 4.0, 2.5    # y hold
YAW_KP = 2.0             # yaw hold
FENCE = Fence(x=(-1.5, 1.5), y=(-1.5, 1.5), z=(0.2, 1.4))   # m


def tilt(accel):
    # small angle, a = g theta
    return max(-MAX_TILT, min(MAX_TILT, math.degrees(accel / G)))


def live_graph(q):
    # live x vs time, last 10 s
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    ts, xs = [], []
    fig, graph = plt.subplots()
    line, = graph.plot([], [])
    graph.axhline(X0 + AMPLITUDE, color="gray", ls=":")
    graph.axhline(X0 - AMPLITUDE, color="gray", ls=":")
    graph.set_ylim(FENCE.lo[0], FENCE.hi[0])
    graph.set_xlabel("time (s)")
    graph.set_ylabel("x (m)")

    def update(_):
        while not q.empty():
            t, x = q.get()
            ts.append(t)
            xs.append(x)
        if ts:
            line.set_data(ts[-500:], xs[-500:])
            graph.set_xlim(ts[-1] - 10, ts[-1])

    anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    plt.show()


def main():
    sim = "--sim" in sys.argv
    q = mp.Queue()
    graph = mp.Process(target=live_graph, args=(q,))
    graph.start()

    with open_drone(URI, sim=sim) as drone, Keys(drone) as keys:
        drone.takeoff(HEIGHT)
        drone.go_to(X0 + AMPLITUDE, 0.0, HEIGHT, 0.0, 3.0)   # start at amplitude, E = Ed
        print("let go. q land, esc kill")

        rate = Rate(50)
        t0 = time.monotonic()
        while not keys.stop:
            s = drone.state
            if drone.state_age() > 0.25 or not FENCE.contains(s.pos, slack=0.05):
                print("lost position or left fence")
                break

            x = s.x - X0
            e = 0.5 * M * s.vx ** 2 + 0.5 * K * x ** 2
            ax = -K / M * x - B * (e - E_D) * s.vx      # spring + energy damper
            ay = -Y_KP * s.y - Y_KD * s.vy              # hold y = 0

            pitch, roll = tilt(ax), tilt(ay)
            drone.attitude_setpoint(-1 * roll, -1 * pitch, -YAW_KP * s.yaw, HEIGHT)

            q.put((time.monotonic() - t0, s.x))
            rate.sleep()

        if not keys.kill:
            print("landing")

    graph.join()   # graph stays up after landing, close it to exit


if __name__ == "__main__":
    main()
