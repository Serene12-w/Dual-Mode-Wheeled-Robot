"""Sweep upright LQR pitch and effort weights on the existing A2 WIP scenario."""

import json

import numpy as np

from make_gains import discrete_lqr
from wip_study import A2, ROOT, W, linear_model, tracking_run


def main():
    params = json.loads((ROOT / "00_Shared/Robot_Parameters_V2.json").read_text(encoding="utf-8"))
    dt = float(params["sim"]["control_period"])
    stand = W["poses"]["stand"]
    a, b = linear_model(stand["d"], stand["Ip"])
    rows = []
    for q_theta in (25.0, 50.0, 100.0, 200.0, 400.0):
        q = np.diag([1.0, q_theta, 1.0, 1.0])
        for r in (0.25, 0.5, 1.0, 2.0, 4.0):
            ad, bd, gain, _ = discrete_lqr(a, b, dt, q=q, r=r)
            poles = np.linalg.eigvals(ad - bd @ gain[None, :])
            rows.append(dict(q_theta=q_theta, r=r, K=gain.tolist(),
                             max_closed_loop_pole_magnitude=float(np.max(np.abs(poles))),
                             tracking=tracking_run("lqr", gain, dt=dt)))

    output = dict(
        model="upright four-state nonlinear wheel inverted pendulum at stand pose",
        method="discrete LQR with the same second-order discretization as make_gains.py",
        protocol=dict(duration_s=8.0, acceleration_m_s2=0.5, target_speed_m_s=1.5,
                      push_N=30.0, push_duration_s=0.1, push_start_s=2.0,
                      total_wheel_torque_limit_Nm=18.0, dt_s=dt),
        q_diagonal=[1.0, "q_theta", 1.0, 1.0],
        q_theta_values=[25.0, 50.0, 100.0, 200.0, 400.0],
        r_values=[0.25, 0.5, 1.0, 2.0, 4.0],
        baseline=dict(q_theta=100.0, r=1.0),
        cases=rows)
    destination = A2 / "results/A2_lqr_weight_sweep.json"
    destination.parent.mkdir(exist_ok=True)
    destination.write_text(json.dumps(output, indent=2) + "\n", encoding="utf-8")
    print(destination)


if __name__ == "__main__":
    main()
