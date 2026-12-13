import sys
from otsm.trajectory.bspline import load_trajectory
from otsm.objectives.f1_time import time_cost

s = load_trajectory(sys.argv[1])  # exported trajectory (.json)
dts = s["meta"]["dts"]  # segment durations = the decision variables

print("segment durations:", dts)
print("Time =", time_cost(dts), "s")
print("check: last time stamp in the file =", s["t"][-1], "s")
