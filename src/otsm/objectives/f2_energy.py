"""f2 - Energy: joint torques from the dynamic model"""

import numpy as np

_integrate = getattr(np, "trapezoid", None) or np.trapz  # numpy < 2 compatibility


class Robot:
    """Loads the URDF once; reuse the same object for every evaluation."""

    def __init__(self, urdf_path):
        import pinocchio as pin

        self.pin = pin
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()
        assert self.model.nq == 6, "expected a 6-joint arm"


def joint_torques(robot, s):
    """Torque of every joint at every sample [N m], shape (N, 6).
    Stored in s["tau"], so energy and torque limits compute it only once."""
    if "tau" not in s:
        pin, m, d = robot.pin, robot.model, robot.data
        tau = np.empty_like(s["q"])
        for k in range(len(s["t"])):
            tau[k] = pin.rnea(m, d, s["q"][k], s["qd"][k], s["qdd"][k])
        s["tau"] = tau
    return s["tau"]


def energy_cost(
    robot,
    s,
    mu=0.85,
    kind="bus",
    fric_coulomb=None,
    fric_viscous=None,
    J_reflected=None,
):
    """Motor energy [J] = integral of P_supply / mu dt  (efficiency model).

    tau = M qdd + c + g                       (RNEA, joint side)
        + Fc*sign(qd) + Fv*qd                 (friction, joint side, optional)
        + J_reflected * qdd                   (rotor inertia seen at the joint, optional)
    P_mech,i = tau_i * qd_i

    mu    motor efficiency (one constant; 0.83 ... 0.92 typical, an assumption)
    kind  how braking (negative power) is treated. The brake resistor burns it, nothing is returned:
          "bus"       max( sum_j P_j , 0 )   joints share one DC bus: braking of one joint feeds the others
          "positive"  sum_j max( P_j , 0 )   no sharing: every joint's braking energy is lost
          "abs"       sum_j |P_j|            braking counted as cost (upper bound; not physical here)
    fric_coulomb, fric_viscous   Fc [N m], Fv [N m s/rad]  (6,) joint side, default 0
    J_reflected   u_G^2 * J_zz [kg m^2] (6,) rotor inertia reflected to the joint, default 0.
                  With u_G = 100: J_reflected = 10000 * J_zz.
    """
    tau = joint_torques(robot, s)
    if fric_coulomb is not None:
        tau = tau + np.asarray(fric_coulomb, dtype=float) * np.sign(s["qd"])
    if fric_viscous is not None:
        tau = tau + np.asarray(fric_viscous, dtype=float) * s["qd"]
    if J_reflected is not None:
        tau = tau + np.asarray(J_reflected, dtype=float) * s["qdd"]
    p = tau * s["qd"]  # mechanical power per joint [W]
    if kind == "bus":
        pw = np.clip(p.sum(axis=1), 0.0, None)
    elif kind == "positive":
        pw = np.clip(p, 0.0, None).sum(axis=1)
    elif kind == "abs":
        pw = np.abs(p).sum(axis=1)
    else:
        raise ValueError(f"unknown kind: {kind}")
    return float(_integrate(pw / mu, s["t"]))
