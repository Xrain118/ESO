"""Generate the corrected dynamics fixture without changing the frozen v1 data."""

import csv

import numpy as np

from .control import attitude_error_terms, skew_matrix
from .equations import load_paper_default
from .generate_attitude_golden_vectors import load_attitude_fixture_context
from .generate_control_golden_vectors import REPO_ROOT, _attitude_cases


def write_attitude_v2(path):
    paper = load_paper_default()
    inertia = load_attitude_fixture_context().inertia_kg_m2
    gains = paper.attitude.control
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        fields = (
            ("rotation", 9), ("desired_rotation", 9), ("inertia", 9),
            ("omega", 3), ("omega_d", 3), ("omega_d_dot", 3), ("beta", 3),
            ("beta_dot", 3), ("beta_ddot", 3), ("disturbance_hat", 3),
            ("qv_dot", 3), ("torque", 3),
        )
        writer.writerow(["case_id"] + [
            f"{name}_{index}" for name, count in fields for index in range(count)
        ])
        for case, v in _attitude_cases():
            # Reuse the frozen v1 quaternion extraction with zero reference rate.
            terms = attitude_error_terms(
                v["rotation"], v["desired_rotation"], v["omega"], np.zeros(3),
                v["beta"], v["beta_dot"], gains.lambda_diagonal,
            )
            actual_to_desired = terms.rotation_error
            desired_to_actual = actual_to_desired.T
            omega_error = v["omega"] - desired_to_actual @ v["omega_d"]
            q_dot = 0.5 * terms.q_matrix @ omega_error
            q0_dot = -0.5 * terms.qv @ omega_error
            matrix_dot = q0_dot * np.eye(3) + skew_matrix(q_dot)
            desired_to_actual_dot = terms.rotation_error_dot.T + (
                desired_to_actual @ skew_matrix(v["omega_d"])
            )
            gyro = np.linalg.solve(inertia, np.cross(v["omega"], inertia @ v["omega"]))
            f_q = 0.5 * (matrix_dot @ omega_error - terms.q_matrix @ (
                gyro + desired_to_actual_dot @ v["omega_d"]
                + desired_to_actual @ v["omega_d_dot"]
            ))
            z_dot = q_dot - v["beta_dot"]
            sliding = z_dot + gains.lambda_diagonal * (terms.qv - v["beta"])
            torque = 2 * inertia @ np.linalg.solve(
                terms.q_matrix,
                -f_q - 0.5 * terms.q_matrix @ v["disturbance_hat"] + v["beta_ddot"]
                - gains.lambda_diagonal * z_dot - gains.k_diagonal * sliding,
            )
            v.update(inertia=inertia, qv_dot=q_dot, torque=torque)
            writer.writerow([case] + [
                format(value, ".17g") for name, _ in fields for value in v[name].flat
            ])


if __name__ == "__main__":
    write_attitude_v2(REPO_ROOT / "test/pregme/data/attitude_control_v2.csv")
