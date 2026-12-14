"""Central default settings of the whole pipeline.

Role in the pipeline: every script and function takes its default values from
here, so a value is set in exactly one place. Change a default here; the
command-line options of the scripts override it for a single run. Each result
file (path, Pareto front) stores the values used and a copy of this whole
module (see snapshot()), together with the git commit, so every result can be
reproduced.

The GUI (gui.py) changes values for one run without editing this file: it sets
the environment variable OTSM_CONFIG to a JSON object {NAME: value}, which
replaces the values below when this module is imported (see _apply_overrides()).
snapshot() then records the values actually used.

Not here, because they are experiment data rather than settings:
  - obstacles and workcell geometry  -> scenes/scenes.py
  - named start/goal poses           -> planning/poses.py
  - joint limits                     -> the URDF and joint_limits.yaml ($LIMITS)
  - robot model (masses, payload)    -> the URDF ($URDF)
"""

# ---------- robot model and energy (objective f2) ----------

# Motor efficiency mu: electrical energy = mechanical energy / mu. One constant
# for all joints and operating points (an assumption; 0.83 ... 0.92 typical).
MOTOR_EFFICIENCY = 0.85

# How braking (negative) power is counted, see objectives/f2_energy.py.
ENERGY_KINDS = ("bus", "positive", "abs")
ENERGY_KIND = "bus"

# ---------- trajectory (B-spline) ----------

SPLINE_DEGREE = 5  # 5 -> zero velocity and acceleration at both ends
SAMPLE_DT = 0.002  # [s] sampling step for objectives, limits and export

# ---------- collision check (planner AND optimizer) ----------

COLLISION_STEP = 0.01  # [rad] max joint motion between two checked poses
COLLISION_MARGIN = 0.01  # [m] closer than this counts as a collision
SELF_COLLISION = True  # also check robot vs. itself (pairs from the SRDF)

# ---------- start timing (constraints/start_timing.py) ----------

START_DT = 1.0  # [s] per segment, the first guess before adjusting
START_ITERATIONS = 100  # update rounds
START_STEP = 0.5  # exponent of the update dts *= factor**step (damping)
START_RUNAWAY_FACTOR = 3.0  # stop if total time > this x the best safe timing
START_SAFETY_FACTOR = 1.001  # stretch of the returned timing (0.1 % margin)
START_MIN_SCALE = 0.2  # each interval stays within [min, max] x its first value
START_MAX_SCALE = 5.0

# ---------- optimizer (NSGA-II, pymoo) ----------

POP_SIZE = 60  # candidates per generation
N_GEN = 100  # number of generations
SEED = 1  # random seed (initial population and NSGA-II)
LOW = 0.5  # lower bound of each interval = LOW x start timing
HIGH = 3.0  # upper bound of each interval = HIGH x start timing

# Variation operators. The values are pymoo 0.6.2's own NSGA-II defaults,
# written out so that they are visible, recorded and changeable.
SBX_PROB = 0.9  # simulated binary crossover: probability per mating
SBX_ETA = 15.0  # distribution index (larger -> children closer to parents)
SBX_PROB_VAR = 0.5  # probability that a variable is crossed
SBX_PROB_EXCH = 1.0  # probability that crossed values are exchanged
SBX_PROB_BIN = 0.5  # probability of a binomial (vs. exponential) exchange
PM_PROB = 0.9  # polynomial mutation: probability per individual
PM_ETA = 20.0  # distribution index (larger -> smaller mutations)
PM_PROB_VAR = None  # probability per variable; None = min(0.5, 1 / n_var)
ELIMINATE_DUPLICATES = True  # drop duplicate candidates in each generation

# Weights of (time, energy, jerk) when picking the "compromise" solution: the
# one closest to the ideal point after scaling each objective to 0..1.
COMPROMISE_WEIGHTS = (1.0, 1.0, 1.0)

# Relative tolerance for reporting solutions that lie at a bound (LOW/HIGH).
BOUND_TOLERANCE = 0.01

# ---------- planner (planning/plan_paths.py) ----------

PLANNER = "RRTConnect"  # OMPL planner
N_PATHS = 10  # number of different paths wanted
PLAN_TIME = 10.0  # [s] planning time per try
ATTEMPTS = 1  # tries per path; their best parts are combined
MIN_PATH_DIFF = 0.05  # [rad] paths closer than this count as the same
TRIES_PER_PATH = 3  # give up after TRIES_PER_PATH x N_PATHS planning rounds
MAX_FAILED_ROUNDS = 5  # give up if this many rounds fail before the first path
COMBINE_NEAR = 3  # shortcuts tried from each point to each other path
RESAMPLE_POINTS = 50  # points per path for the duplicate test
SIMPLIFY_ROUNDS = 3  # rounds of OMPL's path simplification


def snapshot():
    """All settings of this module as a dict, for storing in result files.

    Returns:
        dict: {NAME: value} for every upper-case name (tuples as lists).
    """
    return {
        name: list(value) if isinstance(value, tuple) else value
        for name, value in globals().items()
        if name.isupper()
    }


def _apply_overrides():
    """Replace settings with the values in $OTSM_CONFIG (JSON), if it is set.

    Unknown names are an error, so that a typo cannot be silently ignored.
    Lists are turned back into tuples where the default is a tuple.
    """
    import json
    import os

    text = os.environ.get("OTSM_CONFIG")
    if not text:
        return
    settings = globals()
    for name, value in json.loads(text).items():
        if not name.isupper() or name not in settings:
            raise ValueError(f"OTSM_CONFIG: unknown setting {name!r}")
        if isinstance(settings[name], tuple):
            value = tuple(value)
        settings[name] = value


_apply_overrides()
