import sys
import numpy as np
from otsm.trajectory.bspline import load_trajectory
from otsm.objectives.f3_jerk import jerk_cost, jerk_peak

s = load_trajectory(sys.argv[1])

print("Integral of jerk^2      =", jerk_cost(s), "rad^2/s^5")
print("peak jerk               =", jerk_peak(s), "rad/s^3")

dt = s["t"][1] - s["t"][0]
print(
    "check: rectangle sum    =",
    float((s["qddd"] ** 2).sum() * dt),
    "(close to f3)",
)
