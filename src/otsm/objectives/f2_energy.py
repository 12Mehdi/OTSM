"""Objective f2: electrical energy drawn by the motors [J].

Role in the pipeline: second of the three objectives computed by
evaluation/evaluate.py. The joint torques computed here are also used by the
torque limits (constraints/limits.py).

Joint torques come from the rigid-body dynamic model of the URDF (Pinocchio's
recursive Newton-Euler algorithm, RNEA). Mechanical power per joint is
tau_i * qd_i; how negative (braking) power is treated is selected by `kind`,
and a constant motor efficiency `mu` converts mechanical to electrical energy.
"""

import numpy as np

from otsm import config

# numpy >= 2.0 has np.trapezoid; older versions only have np.trapz.
_integrate = getattr(np, "trapezoid", None) or np.trapz


class Robot:
    """Dynamic model of the 6-joint arm, loaded once from a URDF.

    Building the model is slow, so create one Robot and reuse it for every
    evaluation.

    Args:
        urdf_path: Path to the robot URDF.

    Attributes:
        pin: The pinocchio module (imported lazily so that modules which only
            need the trajectory code do not require pinocchio).
        model: pinocchio.Model of the arm.
        data: pinocchio.Data work buffer belonging to `model`.
    """

    def __init__(self, urdf_path):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        assert self.model.nq == 6, "expected a 6-joint arm"


def joint_torques(robot, samples):
    """Inverse dynamics: joint torques at every time sample.

    tau = M(q) qdd + C(q, qd) qd + g(q), evaluated with RNEA.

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
        samples["tau"] = tau
    return samples["tau"]


def energy_cost(
    robot,
    samples,
    mu=config.MOTOR_EFFICIENCY,
    kind=config.ENERGY_KIND,
    fric_coulomb=None,
    fric_viscous=None,
    J_reflected=None,
):
    """Motor energy [J] = integral of P_supply / mu dt  (efficiency model).

    tau = M qdd + c + g          (RNEA, joint side)
        + Fc*sign(qd) + Fv*qd    (friction, joint side, optional)
        + J_reflected * qdd      (rotor inertia seen at the joint, optional)
    P_mech,i = tau_i * qd_i

    Args:
        robot: Robot instance.
        samples: Dict from bspline.sample() (see joint_torques).
        mu: Motor efficiency, one constant (0.83 ... 0.92 typical; an
            assumption).
        kind: How braking (negative power) is treated. The brake resistor
            burns it, nothing is returned to the grid:
              "bus"       max( sum_j P_j , 0 )   joints share one DC bus:
                                                 braking of one joint feeds the others
              "positive"  sum_j max( P_j , 0 )   no sharing: every joint's
                                                 braking energy is lost
              "abs"       sum_j |P_j|            braking counted as cost
                                                 (upper bound; not physical here)
        fric_coulomb: Coulomb friction Fc [N m], shape (6,), joint side.
            Default None (= 0).
        fric_viscous: Viscous friction Fv [N m s/rad], shape (6,), joint side.
            Default None (= 0).
        J_reflected: Rotor inertia reflected to the joint, u_G^2 * J_zz
            [kg m^2], shape (6,). Default None (= 0). With gear ratio
            u_G = 100: J_reflected = 10000 * J_zz.

    Returns:
        float: Energy [J], integrated with the trapezoidal rule over samples["t"].

    Raises:
        ValueError: If `kind` is not one of "bus", "positive", "abs".
    """
    tau = joint_torques(robot, samples)
    if fric_coulomb is not None:
        tau = tau + np.asarray(fric_coulomb, dtype=float) * np.sign(samples["qd"])
    if fric_viscous is not None:
        tau = tau + np.asarray(fric_viscous, dtype=float) * samples["qd"]
    if J_reflected is not None:
        tau = tau + np.asarray(J_reflected, dtype=float) * samples["qdd"]
    joint_power = tau * samples["qd"]  # mechanical power per joint [W], (N, 6)
    if kind == "bus":
        supply_power = np.clip(joint_power.sum(axis=1), 0.0, None)
    elif kind == "positive":
        supply_power = np.clip(joint_power, 0.0, None).sum(axis=1)
    elif kind == "abs":
        supply_power = np.abs(joint_power).sum(axis=1)
    else:
        raise ValueError(f"unknown kind: {kind}")
    return float(_integrate(supply_power / mu, samples["t"]))
