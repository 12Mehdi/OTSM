# OTSM parameters: effect and explanation

The settings of the pipeline live in `src/otsm/config.py`. This document
explains, for each one, what it does, how it changes the **computation time**
(how long the pipeline runs) and the **results** (the paths and the Pareto
front), and how it should be chosen. The last part lists what else affects the
results but is not in `config.py`: robot data, run options and choices fixed
in the code.

How to change a value:

- permanently: edit `src/otsm/config.py`;
- for one run: the GUI (`python3 src/otsm/gui.py`), or the command-line options
  of the scripts (see `--help`).

Every result file records the values that were used.

---

## Categories

Each parameter belongs to one of four categories. The category says **how** the
value should be chosen.

| Mark | Category | How to choose it |
|---|---|---|
| **[SAFETY]** | Accuracy and safety | Decides whether a result that is reported as feasible really keeps the limits and avoids collisions. **Choose it first, from the requirements or a convergence study, then keep it fixed.** Never make it coarser just to save time: a coarser value can make results *look* better because violations are missed. |
| **[MODEL]** | Problem definition | Decides what "best" means (energy model, trajectory shape, preferences). Choose it to match the real system or the goal of the study, not for speed. |
| **[SEARCH]** | Search performance | Changes how quickly and how well the planner and optimizer find solutions, not what a good solution is. **These are the values to tune** for speed and quality. |
| **[REPORT]** | Reporting only | Has no effect on the computation or on the Pareto front. |

Effect on computation time: **High** / **Medium** / **Low** / **None**.

---

## Summary

| Parameter | Default | Category | Time | Effect on the results |
|---|---|---|---|---|
| `SAMPLE_DT` | 0.002 s | **[SAFETY]** | High | Accuracy of energy, jerk and limit checks; resolution of the collision check |
| `COLLISION_STEP` | 0.01 rad | **[SAFETY]** | High | Resolution of the collision check (planner and optimizer) |
| `COLLISION_MARGIN` | 0.01 m | **[SAFETY]** | Low–Medium | Safety gap to all obstacles; feasible region of paths and timings |
| `SELF_COLLISION` | True | **[SAFETY]** | Medium | Whether the robot may hit itself |
| `ENERGY_MODEL` | "efficiency" | [MODEL] | None–Low | Constant efficiency, or the drive model with friction, rotor inertia and copper losses |
| `ENERGY_MODELS` | efficiency, drive | [REPORT] | None | Only the list of allowed choices |
| `MOTOR_EFFICIENCY` | 0.85 | [MODEL] | None | "efficiency" model only: scales all energy values; front and picks unchanged |
| `ENERGY_KIND` | "bus" | [MODEL] | None | How braking energy is counted; changes the energy front |
| `ENERGY_KINDS` | bus, positive, abs | [REPORT] | None | Only the list of allowed choices |
| `GEAR_RATIO` | None | [MODEL] (†) | None | "drive" model: motor speed / joint speed |
| `TORQUE_CONSTANT` | None | [MODEL] (†) | None | "drive" model: motor current from the torque |
| `WINDING_RESISTANCE` | None | [MODEL] (†) | None | "drive" model: copper losses |
| `ROTOR_INERTIA` | None | [MODEL] (†) | None | "drive" model: extra torque to accelerate the motors |
| `FRICTION_VISCOUS` | None | [MODEL] (†) | None | "drive" model: speed-proportional friction |
| `FRICTION_COULOMB` | None | [MODEL] (†) | None | "drive" model: constant friction |
| `SPLINE_DEGREE` | 5 | [MODEL] | Low | Trajectory shape and smoothness; 5 = rest at both ends |
| `START_DT` | 1.0 s | [SEARCH] | Low | First guess for the start timing |
| `START_ITERATIONS` | 100 | [SEARCH] | Low | Quality of the start timing |
| `START_STEP` | 0.5 | [SEARCH] | None | Convergence of the start timing |
| `START_RUNAWAY_FACTOR` | 3.0 | [SEARCH] | Low | Early stop of the start timing |
| `START_SAFETY_FACTOR` | 1.001 | [SEARCH] (*) | None | Margin of the start timing against rounding |
| `START_MIN_SCALE` | 0.2 | [SEARCH] | None | Range of the start timing search |
| `START_MAX_SCALE` | 5.0 | [SEARCH] | None | Range of the start timing search |
| `POP_SIZE` | 60 | [SEARCH] | High | Diversity and convergence of the front |
| `N_GEN` | 100 | [SEARCH] | High | Convergence of the front |
| `SEED` | 1 | [REPORT] (**) | None | Which random run you get (repeatability) |
| `STOP_RULE` | "generations" | [SEARCH] | High | "converged" stops when the front stops improving, often long before `N_GEN` |
| `STOP_RULES` | generations, converged | [REPORT] | None | Only the list of allowed choices |
| `STOP_TOL` | 0.005 | [SEARCH] | High | "converged" only: smaller → runs longer, front closer to fully converged |
| `STOP_PERIOD` | 30 | [SEARCH] | High | "converged" only: longer → runs longer, less likely to stop on a temporary plateau |
| `LOW` | 0.5 | [SEARCH] | Medium | Lower bound of the search: limits the fast end of the front |
| `HIGH` | 3.0 | [SEARCH] | Medium | Upper bound of the search: limits the low-energy/low-jerk end |
| `SBX_PROB` | 0.9 | [SEARCH] | None | Crossover rate |
| `SBX_ETA` | 15.0 | [SEARCH] | None | How close children are to their parents |
| `SBX_PROB_VAR` | 0.5 | [SEARCH] | None | Share of variables crossed |
| `SBX_PROB_EXCH` | 1.0 | [SEARCH] | None | Exchange of crossed values |
| `SBX_PROB_BIN` | 0.5 | [SEARCH] | None | Binomial vs. exponential exchange |
| `PM_PROB` | 0.9 | [SEARCH] | None | Mutation rate per individual |
| `PM_ETA` | 20.0 | [SEARCH] | None | Size of mutations |
| `PM_PROB_VAR` | None | [SEARCH] | None | Mutation rate per variable |
| `ELIMINATE_DUPLICATES` | True | [SEARCH] | Low | Avoids evaluating identical candidates twice |
| `COMPROMISE_WEIGHTS` | 1, 1, 1 | [REPORT] | None | Which front point is called "compromise" |
| `BOUND_TOLERANCE` | 0.01 | [REPORT] | None | Report of solutions at `LOW`/`HIGH` |
| `PLANNER` | RRTConnect | [SEARCH] | High | Speed of planning; length and shape of the paths |
| `PLANNER_RANGE` | 0 (OMPL: ≈ 3 rad) | [SEARCH] | Medium–High | Step length of RRT-type planners: speed of planning, number of waypoints |
| `N_PATHS` | 10 | [SEARCH] | High | How many path alternatives the optimizer gets |
| `PLAN_TIME` | 10.0 s | [SEARCH] | Medium–High | Time limit per planning try |
| `ATTEMPTS` | 1 | [SEARCH] | Medium–High | Tries combined into one shorter path |
| `MIN_PATH_DIFF` | 0.05 rad | [SEARCH] | Low–Medium | How different the paths must be |
| `TRIES_PER_PATH` | 3 | [SEARCH] | Worst case only | When planning gives up |
| `MAX_FAILED_ROUNDS` | 5 | [SEARCH] | Worst case only | When planning gives up early |
| `COMBINE_NEAR` | 3 | [SEARCH] | Low | How well the tries are combined |
| `RESAMPLE_POINTS` | 50 | [REPORT] | None | Precision of the duplicate test |
| `SIMPLIFY_ROUNDS` | 3 | [SEARCH] | Low | Shorter paths, fewer waypoints |

(*) `START_SAFETY_FACTOR` is a small safety margin of the start timing, but it
is not safety-critical: the optimizer checks every candidate against the full
limits again.

(†) With the "drive" model, friction and rotor inertia are also part of the
torque that is checked against the torque limits, so these values also
decide which timings count as feasible.

(**) `SEED` does not change the method, but the results of one seed are one
random sample: compare settings over several seeds.

---

## Where the computation time goes

| Step | Rough cost | Typical share |
|---|---|---|
| Planning | (`N_PATHS` × `ATTEMPTS` tries, each ≤ `PLAN_TIME`) ÷ parallel tries, plus combining and simplification | Medium; can be large in tight scenes |
| B-splines (start timing) | `START_ITERATIONS` × one sampling of the trajectory, per path | Small (about 1 s in the tests) |
| Optimization | `POP_SIZE` × `N_GEN` evaluations per path, × cost of one evaluation, × `N_PATHS` ÷ CPU cores | Large; usually the biggest share |

**Cost of one evaluation.** The candidate timing is turned into a B-spline and
sampled every `SAMPLE_DT` seconds. At every sample the joint torques are
computed (rigid-body model, RNEA) for the energy and the torque limits, and the
jerk is integrated. Then the samples are checked for collisions, one pose each
time a joint has moved by `COLLISION_STEP`. So the cost grows with:

- the motion time of the candidate ÷ `SAMPLE_DT` (number of samples);
- the joint-space length of the motion ÷ `COLLISION_STEP` (number of collision
  checks), times the number of collision pairs (obstacles, and the robot's own
  links if `SELF_COLLISION`).

In the tests, the collision check was the most expensive part of an
evaluation: the same optimization ran many times faster without it. So
`COLLISION_STEP`, `SELF_COLLISION` and the scene usually matter more for the
time than `SAMPLE_DT`.

Not in `config.py`, but also important: the number of CPU cores (paths and
planning tries run in parallel), the scene (more and closer obstacles), the
distance between start and goal, and the "plots" option of the GUI.

---

## Safety and accuracy parameters [SAFETY]

These three plus `SELF_COLLISION` decide whether a "feasible" result can be
trusted. Fix them **before** tuning anything else, in this order:
`COLLISION_MARGIN` → `COLLISION_STEP` → `SAMPLE_DT`.

### `COLLISION_MARGIN` [SAFETY]

- **Default:** 0.01 m. **Used by:** planner and optimizer (same value).
- **What it does:** A pose counts as a collision if the robot comes closer than
  this to an obstacle, to the workcell, or (with `SELF_COLLISION`) to itself.
- **Effect on time:** Low–Medium. The distance computations themselves barely
  change. A larger margin makes tight scenes harder: the planner needs more
  tries, and some paths cannot be planned at all.
- **Effect on results:** A larger margin gives safer but longer paths and
  slower motions, and removes solutions close to obstacles. A smaller margin
  opens more and faster solutions, but they leave less room for errors.
- **How to choose:** This is **not** a value to converge or tune: a smaller
  margin always looks "better". Choose it from what the model does not know:
  how precisely the obstacles are placed in the real cell, how simplified the
  collision meshes are (gripper, payload), and how far the real robot can
  deviate from the planned path at speed. Write the reason down and keep it
  fixed.

### `COLLISION_STEP` [SAFETY]

- **Default:** 0.01 rad. **Used by:** planner (motion checks) and optimizer
  (collision constraint).
- **What it does:** Poses are only checked at discrete points. A new pose is
  checked each time some joint has moved by at least this angle since the last
  checked pose.
- **Effect on time:** High. The number of checks grows with 1 / `COLLISION_STEP`.
- **Effect on results:** If it is too coarse, a collision *between* two checked
  poses can be missed, and an infeasible motion is reported as feasible.
- **How to choose:** From the margin. A joint turning by Δq moves a point at
  distance r from its axis by about r·Δq. With roughly 1 m from the shoulder to
  the gripper tip, 0.01 rad moves the tip by about 1 cm, about the margin. As
  long as the robot cannot move further than the margin between two checks,
  every checked pose keeps the margin and the poses in between cannot reach the
  obstacle. Rule of thumb: **`COLLISION_STEP` ≈ `COLLISION_MARGIN` ÷ longest lever
  arm**. (Several joints moving at once add up, so this is an estimate.) Then
  confirm it with a convergence study (see below). A smaller margin needs a
  finer step.

### `SAMPLE_DT` [SAFETY]

- **Default:** 0.002 s. **Used by:** start timing, optimizer (all objectives,
  limits and the collision check), trajectory export.
- **What it does:** The time step at which every trajectory is sampled.
  Objectives are integrated over the samples, limits are checked at the
  samples, and the collision check only uses sampled poses.
- **Effect on time:** High. The cost of every evaluation grows with
  1 / `SAMPLE_DT`.
- **Effect on results:** If it is too coarse:
  - energy and jerk become less accurate (integration error);
  - peaks of velocity, acceleration or torque between samples are missed, so a
    limit can be broken without being noticed;
  - the collision check gets coarser (see the coupling below).
- **Coupling with `COLLISION_STEP` (important):** The collision checker can only
  check poses that were sampled. If a joint moves more than `COLLISION_STEP`
  between two samples, the true gap between checks is larger than the step,
  without any warning. Keep
  **`SAMPLE_DT` ≤ `COLLISION_STEP` ÷ max joint speed**. With the joint speed
  limits of about 3.15–3.2 rad/s and a step of 0.01 rad this is
  **≈ 0.003 s**. The default 0.002 s is inside this limit (at most 0.0064 rad
  per sample).
- **How to choose:** By a convergence study, within that limit.
- **Not affected:** the motion time f1 is the sum of the segment durations and
  does not depend on sampling.

### `SELF_COLLISION` [SAFETY]

- **Default:** True. **Used by:** planner and optimizer.
- **What it does:** Also checks the robot against itself (the link pairs
  allowed in the SRDF).
- **Effect on time:** Medium. It adds the robot's link pairs to every check,
  which can be more pairs than the obstacles.
- **Effect on results:** Without it, motions in which the arm or gripper hits
  the robot itself are accepted.
- **How to choose:** Keep it on. Turn it off only for tests, or if it has been
  shown that self-collision is impossible for the poses used.

### Convergence study for `COLLISION_STEP` and `SAMPLE_DT`

There is no need to run the optimizer again for this. Re-evaluate a fixed set
of candidates instead:

1. Take one path batch and a few hundred timings: the start timings plus the
   front solutions of one normal run.
2. Evaluate them at a very fine reference setting (e.g. `SAMPLE_DT` = 0.0005 s,
   `COLLISION_STEP` = 0.001 rad).
3. Evaluate them again at coarser and coarser settings. Compare against the
   reference:
   - the relative change of energy and jerk;
   - the peak limit values;
   - most important: **how many candidates switch between feasible and
     infeasible**.
4. Choose the coarsest setting with no switches and energy and jerk errors
   below a chosen threshold (e.g. 0.5 %).
5. Confirm with one full optimization at the chosen setting and one at the
   reference setting: the fronts should match within the seed-to-seed spread.

The optimizer's randomness plays no part in steps 1–4, and they take minutes.

The joint limits themselves (`joint_limits.yaml`, URDF) and the robot model
(masses, payload) are also safety-relevant, but they are robot data, not
settings in `config.py`.

---

## Problem definition [MODEL]

### `ENERGY_MODEL` (choices in `ENERGY_MODELS`)

- **Default:** "efficiency".
- **What it does:** Chooses how the electrical energy (objective f2) is
  computed. Both models use the full rigid-body dynamics of the URDF (masses,
  centres of mass, inertias, via inverse dynamics):
  - `efficiency`: mechanical power τ·q̇ per joint, divided by one constant
    efficiency (`MOTOR_EFFICIENCY`). Needs no drive data.
  - `drive`: adds a model of each drive (motor and gearbox), with the data in
    the next section:
    - joint torque τ = τ_rigid-body + F_c·sign(q̇) + F_v·q̇ + u_G²·J_m·q̈
      (friction and rotor inertia);
    - motor current i = τ ÷ (u_G·k_t);
    - electrical power per joint P = τ·q̇ + R·i² (mechanical + copper loss).

    `MOTOR_EFFICIENCY` is not used; the losses are modelled instead.
- **Effect on time:** None for `efficiency`; a few extra array operations per
  evaluation for `drive` (negligible compared with the inverse dynamics).
- **Effect on results:** The `drive` model changes the energy values and which
  motions are energy-efficient: friction makes fast motions cost more, copper
  losses make high torques (fast accelerations, holding against gravity) cost
  more. With the `drive` model the torque limits also include friction and
  rotor inertia, so the feasible region can shrink.
- **How to choose:** Use `drive` as soon as the drive data are known (see
  below); until then `efficiency` is the only option. A useful study: the
  same run with both models, to show how much the drives change the result.
- **Check:** `src/otsm/checks/check_f2_energy.py` verifies that the `drive`
  model without losses equals the `efficiency` model with efficiency 1, and
  that losses never lower the energy.

### Drive data: `GEAR_RATIO`, `TORQUE_CONSTANT`, `WINDING_RESISTANCE`, `ROTOR_INERTIA`, `FRICTION_VISCOUS`, `FRICTION_COULOMB`

Used only with `ENERGY_MODEL` = "drive". Each is one value per joint
(j1, …, j6). The default `None` means "not known yet": the `drive` model then
refuses to run, so no result is ever computed with invented values.

| Parameter | Unit | Symbol | Side | Meaning |
|---|---|---|---|---|
| `GEAR_RATIO` | – | u_G | – | Motor speed ÷ joint speed (> 0) |
| `TORQUE_CONSTANT` | N·m/A | k_t | motor | Motor torque per ampere (> 0) |
| `WINDING_RESISTANCE` | Ω | R | motor | Resistance in the copper loss R·i², in the same convention as k_t (e.g. both per phase, or both for the equivalent DC motor) |
| `ROTOR_INERTIA` | kg·m² | J_m | motor | Rotor (+ gearbox input) inertia; seen at the joint as u_G²·J_m |
| `FRICTION_VISCOUS` | N·m·s/rad | F_v | joint | Friction proportional to the joint speed, gearbox included |
| `FRICTION_COULOMB` | N·m | F_c | joint | Constant friction torque, gearbox included |

- **Where the values come from:** They are **not** in the URDF (its friction
  and damping entries are 0, and it has no gear or motor data). Sources:
  - the manufacturer (drive data sheets: gear ratio, k_t, R, J_m); and/or
  - identification experiments on the robot: friction from constant-speed
    motions at several speeds (torque or current against speed), and
    k_t/R from current measurements.
- **Note:** Energy depends on R and k_t only through R ÷ (u_G·k_t)², the
  copper loss per squared joint torque. If only that combined value is known
  (e.g. from identification), any consistent split gives the same result.
- **Effect on time:** None.

### `MOTOR_EFFICIENCY`

- **Default:** 0.85 (0.83 … 0.92 is typical). **Only for**
  `ENERGY_MODEL` = "efficiency".
- **What it does:** Electrical energy = mechanical energy ÷ efficiency. One
  constant for all joints and operating points (an assumption).
- **Effect on time:** None. It is one division.
- **Effect on results:** All energy values are scaled by the same factor, so
  **the Pareto front (which solutions are optimal) and the picks do not
  change**, only the energy numbers. It matters when energies are compared
  with measurements or other robots.

### `ENERGY_KIND` (choices in `ENERGY_KINDS`)

- **Default:** "bus".
- **What it does:** How braking (negative) power is counted:
  - `bus`: max(Σ joint powers, 0). The joints share one DC bus, so a braking
    joint feeds the others, and only the net power drawn costs energy.
  - `positive`: Σ max(joint power, 0). No sharing; braking energy is lost
    (brake resistor) but costs nothing.
  - `abs`: Σ |joint power|. Braking also costs energy.
- **Effect on time:** None. The torques are computed anyway.
- **Effect on results:** Changes which motions are energy-efficient, and so the
  shape of the front and the lowest-energy solution. Choose the kind that
  matches the real drive electronics, or compare all three as a study. Used
  by both energy models.

### `SPLINE_DEGREE`

- **Default:** 5.
- **What it does:** The degree of the B-spline through the waypoints. Degree 5
  gives zero velocity and acceleration at both ends (the robot starts and stops
  at rest), and a continuous jerk.
- **Effect on time:** Low. Building and sampling the spline costs a little more
  with a higher degree.
- **Effect on results:** Changes the shape of the motion between waypoints, and
  so all three objectives. Lower degrees can give non-zero acceleration at the
  ends and jumps in the jerk. This is a design choice of the trajectory model;
  keep 5 unless the model itself is being studied.

---

## Start timing [SEARCH]

The start timing is a first feasible timing for each path. It is the `--safe`
timing of `bspline.py`, row 0 of the optimizer's initial population, and the
reference for the search bounds `LOW` and `HIGH`. The method: sample the
trajectory, compute for each segment how much it would have to be stretched to
keep the velocity and acceleration limits, change each segment a bit towards
that, and repeat. After each round the whole timing is stretched uniformly
until it is feasible; the shortest such timing is kept. Only velocity and
acceleration limits are used here (the optimizer checks all limits).

| Parameter | Default | What it does | Time | Results |
|---|---|---|---|---|
| `START_DT` | 1.0 s | Duration of every segment in the first guess | Low: a very bad guess needs more rounds to become good | Better start → better first individual and better-placed bounds |
| `START_ITERATIONS` | 100 | Number of update rounds | Low (linear; about 1 s per batch in the tests) | More rounds → a shorter start timing, up to convergence |
| `START_STEP` | 0.5 | Exponent of the update `dts *= factor**step`: 1 = jump fully to the needed stretch, 0.5 = half way (in log scale) | None per round | Smaller is more stable (segments influence each other), but converges more slowly |
| `START_RUNAWAY_FACTOR` | 3.0 | Stop if the total time exceeds this × the best timing found | Can stop the search early | Prevents runaway searches with very long timings (and memory use) |
| `START_SAFETY_FACTOR` | 1.001 | Extra stretch of every timing returned (0.1 %) | None | Margin against rounding at the limits |
| `START_MIN_SCALE`, `START_MAX_SCALE` | 0.2, 5.0 | Each segment stays within [min, max] × its first value (`START_DT`) | None | Limit how far a segment can move during the search; the final uniform stretch can still go beyond them |

Because the start timing also sets the optimizer's bounds (× `LOW`, × `HIGH`),
a poor start timing can shift the whole search range.

---

## Optimizer (NSGA-II) [SEARCH]

The decision variables are the segment durations of one path (one per segment
between waypoints). The search range of each one is
[`LOW` × start timing, `HIGH` × start timing]. The initial population is random
inside this range, plus the start timing itself as row 0.

### `POP_SIZE` and `N_GEN`

- **Defaults:** 60 and 100.
- **What they do:** The number of candidates per generation and the number of
  generations. Together, about `POP_SIZE` × `N_GEN` evaluations per path (6000
  by default).
- **Effect on time:** High. The optimization time is roughly proportional to
  the product.
- **Effect on results:**
  - `POP_SIZE`: how many points the front can hold, and the diversity of the
    search. Too small → a sparse front with gaps and early convergence to part
    of the front.
  - `N_GEN`: how far the front converges. More generations improve it with
    diminishing returns.
- **How to tune:** This is the main trade-off between time and quality. With a
  fixed budget (`POP_SIZE` × `N_GEN`), compare a few splits. Measure quality
  with the hypervolume of the front over several seeds, and stop increasing
  `N_GEN` when the hypervolume stops improving.

### Stopping rule: `STOP_RULE`, `STOP_TOL`, `STOP_PERIOD`

- **Defaults:** "generations", 0.005, 30.
- **What they do:**
  - `generations`: NSGA-II always runs exactly `N_GEN` generations, however
    early the front stops improving.
  - `converged`: NSGA-II also stops earlier, as soon as the front has stopped
    improving; `N_GEN` stays the maximum. "Improving" is measured with the
    **hypervolume**: the part of the objective space (time, energy, jerk) that
    the front dominates, one number that grows when the front moves towards
    better values or covers more of the trade-off. Every generation, the
    current front is compared with the front of `STOP_PERIOD` generations
    earlier (both scaled together to 0…1 per objective, reference point 1.1).
    The run stops when the hypervolume has grown by at most `STOP_TOL`
    (relative) over that window.
- **Why a window, and why the hypervolume:** NSGA-II keeps reshuffling the
  points along the front (crowding distance), so the front's extreme points
  jump from one generation to the next even when nothing improves; the
  hypervolume itself wobbles by about ±1–3 % per generation. A test between
  two consecutive generations therefore never stops (tried: pymoo's
  front-change test did not stop once in 150 generations). Measured over a
  window, the wobble averages out.
- **Effect on time:** High. Test (one path of `stage_a`, population 40,
  seed 1, `SAMPLE_DT` 0.01 s, collision check on): with the defaults the run
  stopped after 75 of 150 generations, in 296 s instead of 586 s.
- **Effect on results:** A less converged front. In the same test the front
  had 98.5 % of the hypervolume of the full 150-generation run, **but its
  extremes were clearly worse**: fastest 10.04 s instead of 9.27 s, lowest jerk
  0.48 instead of 0.25 (lowest energy equal). The hypervolume mostly measures
  the middle of the front; the extremes keep improving slowly after it has
  stopped growing. If the fastest (or smoothest) solution matters most, use a
  smaller `STOP_TOL` and a longer `STOP_PERIOD`, and compare the extremes, not
  only the hypervolume, against long runs. Every result records the generations and
  evaluations actually run (`batch.json`: `paths[].generations`,
  `paths[].evaluations`), so runs remain comparable.
- **Default:** "generations", so results stay comparable with earlier runs
  until the stopping values have been tuned.
- **How to tune:** `STOP_TOL` and `STOP_PERIOD` are tuning values themselves.
  Larger `STOP_TOL` or shorter `STOP_PERIOD` → earlier stops, more risk of
  stopping on a temporary plateau. Check them against long "generations"
  runs over several paths and seeds. With "converged", set `N_GEN` high
  (e.g. 300) as a safety limit only.

### `LOW` and `HIGH`

- **Defaults:** 0.5 and 3.0.
- **What they do:** The search range of each segment, relative to the start
  timing.
- **Effect on time:** Medium. Slow candidates (long durations) have more
  samples and cost more to evaluate. A larger `HIGH` allows longer, more
  expensive candidates. A wider range also needs more evaluations to cover.
- **Effect on results:**
  - `LOW` too high: the fast end of the front is cut off.
  - `HIGH` too low: the low-energy and low-jerk end is cut off.
  - Both too wide: the search spends evaluations in useless regions.
- **How to tune:** After a run, the optimizer reports how many solutions have a
  segment at a bound (tolerance `BOUND_TOLERANCE`). Many solutions at `LOW` →
  lower `LOW`; many at `HIGH` → raise `HIGH`. Shrink the range where no
  solutions are found.

### Variation operators: `SBX_*`, `PM_*`, `ELIMINATE_DUPLICATES`

The defaults are pymoo's own NSGA-II defaults, written out so they are visible.
None of them changes the cost of an evaluation. They change how quickly the
search finds good solutions, so they matter for **quality per unit of time**.
Tune them after `POP_SIZE`, `N_GEN`, `LOW` and `HIGH`, over several seeds.

| Parameter | Default | What it does |
|---|---|---|
| `SBX_PROB` | 0.9 | Probability that two parents are crossed (simulated binary crossover) |
| `SBX_ETA` | 15.0 | Distribution index: larger → children closer to their parents (fine search); smaller → wider exploration |
| `SBX_PROB_VAR` | 0.5 | Probability that each variable takes part in the crossover |
| `SBX_PROB_EXCH` | 1.0 | Probability that the crossed values are exchanged between the children |
| `SBX_PROB_BIN` | 0.5 | Probability of a binomial (vs. exponential) exchange |
| `PM_PROB` | 0.9 | Probability that an individual is mutated (polynomial mutation) |
| `PM_ETA` | 20.0 | Distribution index: larger → smaller mutations |
| `PM_PROB_VAR` | None | Probability per variable; None = min(0.5, 1 / number of variables) |
| `ELIMINATE_DUPLICATES` | True | Drops duplicate candidates in each generation. A small cost per generation, but it avoids evaluating the same timing twice and keeps diversity |

### `SEED` [REPORT]

- **Default:** 1.
- **What it does:** The random seed of the initial population and of NSGA-II.
  The same seed and settings give the same result.
- **Effect on time:** None directly. Run times differ a little between seeds
  because the candidates differ.
- **Effect on results:** Each seed is one random sample of what the settings
  can do. **When comparing settings, use several seeds** (e.g. 5) and compare
  medians, otherwise luck decides.

The planning seed is separate (`--seed` of `plan_paths.py`, "Planning seed" in
the GUI).

### `COMPROMISE_WEIGHTS` and `BOUND_TOLERANCE` [REPORT]

- `COMPROMISE_WEIGHTS` (1, 1, 1): weights of (time, energy, jerk) for the
  "compromise" pick, the front point closest to the ideal point after scaling
  each objective to 0…1. Only used after the optimization: **the front does
  not change**, only which point is called "compromise". A weight of 0
  ignores that objective for the pick.
- `BOUND_TOLERANCE` (0.01): relative tolerance for "this solution has a
  segment at `LOW` or `HIGH`" in the report (see `LOW`/`HIGH`). Reporting only.

---

## Planner [SEARCH]

Each path is planned by OMPL in joint space, with the same collision checker
as the optimizer (`COLLISION_*`, `SELF_COLLISION`). One **round** produces one
path: `ATTEMPTS` independent tries, combined into one shorter path, then
simplified. A path is kept if it differs enough from the paths already kept.
Several rounds run in parallel (CPU cores ÷ `ATTEMPTS`).

The number of waypoints of a path is the number of decision variables of the
optimizer (one duration per segment). Shorter, simpler paths therefore also
make the optimization easier.

| Parameter | Default | What it does | Time | Results |
|---|---|---|---|---|
| `PLANNER` | RRTConnect | The OMPL planner | High: RRTConnect stops at the first solution; asymptotically optimal planners (RRTstar, BITstar, …) use the whole `PLAN_TIME` | Optimal planners give shorter paths; RRTConnect is much faster |
| `PLANNER_RANGE` | 0 | Longest step [rad] of RRT-type planners (RRTConnect, RRT, RRTstar, KPIECE1, …) in joint space; 0 = OMPL's choice, 20 % of the joint-space diagonal (14.8 rad for the FR5 → **2.96 rad**). Ignored by PRM, BITstar and other planners without a step | Medium–High: shorter steps → more steps and collision checks per path, but fewer rejected long steps in cluttered scenes | Shorter steps follow narrow passages better and give paths with more, closer waypoints (more optimizer variables, unless simplified away); longer steps → faster in open space, fewer waypoints |
| `N_PATHS` | 10 | Number of different paths wanted | High: more rounds of planning; optimization of more paths (parallel up to the number of cores, then in steps) | More alternatives → a better combined front, with diminishing returns |
| `PLAN_TIME` | 10.0 s | Time limit per try | For RRTConnect only failing tries reach it; for optimal planners every try uses it | Too short → tries fail in tight scenes; longer → better paths with optimal planners |
| `ATTEMPTS` | 1 | Tries per path; their best parts are combined ("hybridization") | Medium–High: more tries per path, and fewer paths in parallel | Shorter paths with fewer detours |
| `MIN_PATH_DIFF` | 0.05 rad | Paths closer than this count as the same (largest distance between the two paths, compared at equal arc length) | Larger → more paths are rejected → more rounds | Larger → more distinct alternatives (e.g. around different sides of an obstacle) |
| `TRIES_PER_PATH` | 3 | Give up after `TRIES_PER_PATH` × `N_PATHS` rounds | Only the worst case (when not enough distinct paths are found) | Fewer paths than wanted if reached |
| `MAX_FAILED_ROUNDS` | 5 | Give up if this many rounds fail before the first path is found | Only the worst case (impossible start/goal/scene) | Stops early instead of trying in vain |
| `COMBINE_NEAR` | 3 | Shortcuts tried from each point to each other path when combining tries | Low (more collision checks) | More shortcuts → shorter combined path |
| `RESAMPLE_POINTS` | 50 | Points per path for the duplicate test | None | Precision of the `MIN_PATH_DIFF` comparison |
| `SIMPLIFY_ROUNDS` | 3 | Rounds of OMPL's path simplification (shortcutting, smoothing) | Low (more collision checks) | Shorter, smoother paths with fewer waypoints → fewer optimizer variables |

---

## What is not in `config.py`

These also change the results or the computation time, but are robot data,
run options, or choices fixed in the code. They belong in the documentation
of every experiment.

### Robot and cell data [SAFETY] / [MODEL]

| What | Where | Why it matters |
|---|---|---|
| Joint velocity limits (3.15 rad/s j1–j3, 3.2 rad/s j4–j6) | `src/ros/fairino5_v6_moveit2_config/config/joint_limits.yaml` (`max_velocity`) | [SAFETY] Hard constraint; with the acceleration limits it decides the fastest possible motion. Also sets the bound `SAMPLE_DT` ≤ `COLLISION_STEP` ÷ max speed |
| Joint acceleration limits (**0.7 rad/s² for every joint**) | same file (`max_acceleration`) | [SAFETY] Hard constraint and the main limit on the motion time f1 in the tests. **Check that 0.7 rad/s² is the real limit of the FR5** (it is the same value for all joints, which suggests a default from the MoveIt setup) |
| Joint position limits | URDF (`<limit lower upper>`) | [SAFETY] Hard constraint; also the planner's search space |
| Joint torque limits (150 N·m j1–j3, 28 N·m j4–j6) | URDF (`<limit effort>`) | [SAFETY] Hard constraint (with the `drive` model including friction and rotor inertia) |
| No jerk limit | – | [MODEL] Jerk is only minimized (f3), never limited |
| Masses, centres of mass, inertias, payload | URDF / xacro | [MODEL] Torques, energy and torque limits |
| Collision meshes (arm, gripper, payload) | URDF / xacro, `schnuck_fr_description` | [SAFETY] How exactly the robot's shape is checked; coarse meshes need a larger margin |
| Pairs never checked for self-collision | SRDF (`<disable_collisions>`) | [SAFETY] A pair listed there can collide unnoticed |
| Obstacles and workcell (size, position), `GAP` = 1 mm | `src/otsm/scenes/scenes.py` | [SAFETY] Must match the real cell; harder scenes also take longer to plan |
| Start and goal poses | `src/otsm/planning/poses.py` | Test cases; the distance and the obstacles between them decide planning and motion times |

The MoveIt settings in `joint_limits.yaml` (`default_robot_padding`, the 0.1
velocity/acceleration scaling factors) only apply to motions planned by MoveIt
in RViz. The optimizer and `play.py` do not use them.

### Run options (command line or GUI)

| Option | Where | Effect |
|---|---|---|
| `--jobs` | `plan_paths.py`, `optimize_batch.py` | CPU cores used. **Time only**: results do not change (planning rounds have their own seeds and are used in order). Exception: a planning try that only just finishes within `PLAN_TIME` can time out on a busier or slower machine |
| `--seed` | `plan_paths.py` ("Planning seed" in the GUI) | Which paths are planned; none = a new seed each run |
| `--tries` | `plan_paths.py` | Overrides `TRIES_PER_PATH` × `N_PATHS` |
| `--no-simplify` | `plan_paths.py` | Skips the path simplification (`SIMPLIFY_ROUNDS`): longer paths with more waypoints |
| `--start current` / "current (robot)" | `plan_paths.py`, GUI | Plans from the robot's pose (needs ROS) |
| `--no-collision` / "Collision check in the optimizer" | optimizers, GUI | [SAFETY] Turns the collision constraint off: faster, but the B-spline can leave the planner's collision-free path between waypoints. For tests only |
| Plots | GUI checkbox | Time only |

### Choices fixed in the code

Not settings, but they shape the method. Changing them means changing the
code.

| Choice | Where | Current behaviour |
|---|---|---|
| Offspring per generation | `optimize_path.py`, `optimize()` (pymoo default) | = `POP_SIZE` |
| Other pymoo stopping tests | `optimize_path.py`, `termination()` | Not used: only `N_GEN` and the hypervolume test (`STOP_RULE`). pymoo's default limit of 100,000 evaluations is not applied |
| Selection | pymoo NSGA-II default | Binary tournament (rank, then crowding distance) |
| Constraint handling | pymoo default | Feasible before infeasible; infeasible ranked by total constraint violation |
| Collision constraint value | `constraints/collision.py`, `g()` | Share of the checked poses in collision (0 … 1), so NSGA-II can rank colliding candidates |
| Initial population | `optimize_path.py`, `initial_population()` | Uniform random within the bounds, plus the start timing |
| Variables | `trajectory/bspline.py` | One duration per segment between waypoints; the spline passes exactly through every waypoint, with knots at the waypoint times |
| Other OMPL planner parameters | `planning/plan_paths.py`, `Planner` | OMPL's defaults, e.g. the goal bias of RRT/RRTstar (5 %). The step length is `PLANNER_RANGE` |
| Planner motion checks | `planning/plan_paths.py` | Spaced by `COLLISION_STEP` in joint-space (Euclidean) distance, which is at least as fine as the optimizer's per-joint spacing |
| Playback | `play.py` | Trajectory sent to the controller every 0.02 s; start tolerance 0.01 rad. Affects execution in Gazebo, not the optimization |

## Recommended tuning order

1. **Choose the safety settings:**
   - `COLLISION_MARGIN` from the requirements;
   - `COLLISION_STEP` from the margin;
   - `SAMPLE_DT` by convergence, within `SAMPLE_DT` ≤ `COLLISION_STEP` ÷ max
     joint speed;
   - keep `SELF_COLLISION` on.

   Keep them fixed from now on.
2. **Choose the model:** `ENERGY_MODEL` (with the drive data, once known) and
   `ENERGY_KIND` to match the real system; `MOTOR_EFFICIENCY` only scales the
   energy of the `efficiency` model. Keep `SPLINE_DEGREE` = 5. Check the joint
   limits in `joint_limits.yaml`, especially the acceleration limits.
3. **Fix a set of path batches** (fixed planning seeds) and tune the optimizer
   on them: first `POP_SIZE` × `N_GEN` (budget against hypervolume), then the
   stopping rule (`STOP_RULE` "converged" with `STOP_TOL`/`STOP_PERIOD`,
   checked against long runs), then `LOW`/`HIGH` (bound report), then the
   operators. Use several seeds for every setting.
4. **Tune the planner** separately (`PLANNER`, `PLANNER_RANGE`, `ATTEMPTS`,
   `PLAN_TIME`, `SIMPLIFY_ROUNDS`): time to get `N_PATHS` valid paths, path
   length and number of waypoints, and the effect of `N_PATHS` on the
   combined front.
5. **Check the final settings** with a few complete runs over several seeds.
