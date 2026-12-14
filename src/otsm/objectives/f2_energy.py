"""Objective f2: electrical energy drawn by the motors [J].

Role in the pipeline: second of the three objectives computed by
evaluation/evaluate.py. The joint torques computed here are also used by the
torque limits (constraints/limits.py).

Joint torques come from the rigid-body dynamic model of the URDF (Pinocchio's
recursive Newton-Euler algorithm, RNEA). Two energy models
(config.ENERGY_MODEL):

  "efficiency"  P_i = tau_i * qd_i                  (mechanical power)
                energy = integral of P_supply / mu  (one constant efficiency)

  "drive"       per joint, with the drive data of config.py:
                tau_i = tau_RNEA,i + Fc_i sign(qd_i) + Fv_i qd_i
                        + u_G,i^2 J_m,i qdd_i       (friction, rotor inertia)
                i_i   = tau_i / (u_G,i k_t,i)       (motor current)
                P_i   = tau_i * qd_i + R_i i_i^2    (mechanical + copper loss)
                energy = integral of P_supply

How negative (braking) power is summed into P_supply is selected by `kind`
(config.ENERGY_KIND), for both models.
"""

import numpy as np

from otsm import config

# numpy >= 2.0 has np.trapezoid; older versions only have np.trapz.
_integrate = getattr(np, "trapezoid", None) or np.trapz

# Drive data needed by the "drive" model: config name -> (key, must be > 0).
DRIVE_SETTINGS = {
    "GEAR_RATIO": ("gear_ratio", True),
    "TORQUE_CONSTANT": ("torque_constant", True),
    "WINDING_RESISTANCE": ("resistance", False),
    "ROTOR_INERTIA": ("rotor_inertia", False),
    "FRICTION_VISCOUS": ("friction_viscous", False),
    "FRICTION_COULOMB": ("friction_coulomb", False),
}


def drive_data(settings=None):
    """The drive data of the "drive" energy model, checked.

    Args:
        settings: Dict {config name: value}; None = the values in config.py.

    Returns:
        dict of (6,) arrays: gear_ratio, torque_constant, resistance,
        rotor_inertia, friction_viscous, friction_coulomb.

    Raises:
        ValueError: If a value is missing (None), has not 6 entries, or is
            out of range.
    """
    if settings is None:
        settings = {name: getattr(config, name) for name in DRIVE_SETTINGS}
    data, problems = {}, []
    for name, (key, positive) in DRIVE_SETTINGS.items():
        value = settings.get(name)
        if value is None:
            problems.append(f"{name} is not set")
            continue
        value = np.asarray(value, dtype=float).reshape(-1)
        if value.shape != (6,):
            problems.append(f"{name} needs 6 values (one per joint), got {value.size}")
        elif (value <= 0).any() if positive else (value < 0).any():
            problems.append(f"{name} must be {'> 0' if positive else '>= 0'}")
        data[key] = value
    if problems:
        raise ValueError(
            'ENERGY_MODEL = "drive" needs the drive data in config.py: '
            + "; ".join(problems)
        )
    return data


class Robot:
    """Dynamic model of the 6-joint arm, loaded once from a URDF.

    Building the model is slow, so create one Robot and reuse it for every
    evaluation.

    Args:
        urdf_path: Path to the robot URDF.
        energy_model: "efficiency" or "drive" (default: config.ENERGY_MODEL).
        drive: Drive data (see drive_data()) for the "drive" model; None =
            read from config.py.

    Attributes:
        pin: The pinocchio module (imported lazily so that modules which only
            need the trajectory code do not require pinocchio).
        model: pinocchio.Model of the arm.
        data: pinocchio.Data work buffer belonging to `model`.
        drive: Drive data (dict of (6,) arrays) for the "drive" model, or
            None for the "efficiency" model.
    """

    def __init__(self, urdf_path, energy_model=None, drive=None):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        assert self.model.nq == 6, "expected a 6-joint arm"
        energy_model = energy_model or config.ENERGY_MODEL
        if energy_model not in config.ENERGY_MODELS:
            raise ValueError(f"unknown energy model: {energy_model}")
        if energy_model == "drive":
            self.drive = drive if drive is not None else drive_data()
        else:
            self.drive = None


def joint_torques(robot, samples):
    """Joint torques at every time sample.

    tau = M(q) qdd + C(q, qd) qd + g(q), evaluated with RNEA. With the "drive"
    model (robot.drive set) also friction and the rotor inertia seen at the
    joint: + Fc sign(qd) + Fv qd + u_G^2 J_m qdd, i.e. the torque the drive
    must deliver.

    Args:
        robot: Robot instance.
        samples: Dict from bspline.sample() with "t" (N,), and "q", "qd",
            "qdd" of shape (N, 6) [rad, rad/s, rad/s^2].

    Returns:
        ndarray (N, 6): Joint torques [N m]. The result is cached in
        samples["tau"], so the energy objective and the torque limits share
        a single RNEA pass.
    """
    if "tau" not in samples:
        pin, model, data = robot.pin, robot.model, robot.data
        tau = np.empty_like(samples["q"])
        for k in range(len(samples["t"])):
            tau[k] = pin.rnea(
                model, data, samples["q"][k], samples["qd"][k], samples["qdd"][k]
            )
        drive = robot.drive
        if drive is not None:
            qd, qdd = samples["qd"], samples["qdd"]
            tau = (
                tau
                + drive["friction_coulomb"] * np.sign(qd)
                + drive["friction_viscous"] * qd
                + drive["gear_ratio"] ** 2 * drive["rotor_inertia"] * qdd
            )
        samples["tau"] = tau
    return samples["tau"]


def energy_cost(robot, samples, mu=config.MOTOR_EFFICIENCY, kind=config.ENERGY_KIND):
    """Electrical energy [J] drawn by the motors along a trajectory.

    Args:
        robot: Robot instance; robot.drive decides the model (see the module
            docstring).
        samples: Dict from bspline.sample() (see joint_torques).
        mu: Motor efficiency, one constant (0.83 ... 0.92 typical; an
            assumption). Only used by the "efficiency" model.
        kind: How braking (negative power) is treated. The brake resistor
            burns it, nothing is returned to the grid:
              "bus"       max( sum_j P_j , 0 )   joints share one DC bus:
                                                 braking of one joint feeds the others
              "positive"  sum_j max( P_j , 0 )   no sharing: every joint's
                                                 braking energy is lost
              "abs"       sum_j |P_j|            braking counted as cost
                                                 (upper bound; not physical here)

    Returns:
        float: Energy [J], integrated with the trapezoidal rule over samples["t"].

    Raises:
        ValueError: If `kind` is not one of "bus", "positive", "abs".
    """
    tau = joint_torques(robot, samples)
    joint_power = tau * samples["qd"]  # mechanical power per joint [W], (N, 6)
    drive = robot.drive
    if drive is not None:
        current = tau / (drive["gear_ratio"] * drive["torque_constant"])  # [A]
        joint_power = joint_power + drive["resistance"] * current**2  # copper loss
        mu = 1.0  # the losses are modelled, not lumped into an efficiency
    if kind == "bus":
        supply_power = np.clip(joint_power.sum(axis=1), 0.0, None)
    elif kind == "positive":
        supply_power = np.clip(joint_power, 0.0, None).sum(axis=1)
    elif kind == "abs":
        supply_power = np.abs(joint_power).sum(axis=1)
    else:
        raise ValueError(f"unknown kind: {kind}")
    return float(_integrate(supply_power / mu, samples["t"]))
