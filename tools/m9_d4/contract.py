"""Frozen D4 contract, file safety and scoped results."""

import csv
import json
import re
from collections import defaultdict
from pathlib import Path
import numpy as np
from tools.calibration.common import ROOT, D0, HOME, check, sha, load, save, write
from tools.calibration import profile

HERE = Path(__file__).resolve().parent
SPEC = HERE / "schemas/contract.json"
PIN = "c80c294f5218a0c64b7535eddaeed3233d4b7f24beb62a23b2b99538221b2041"
check(sha(SPEC) == PIN, "合同摘要不符")
C = load(SPEC)
HARD = C["hard"]
P = C["phase"]
US = C["guard_us"]
FAIL, IE, NE, WARN, PASS, NA = C["priority"]
V, Q, W, S, A, R, F, T, Y, H = TOPICS = (
    "vehicle_local_position_v1",
    "vehicle_attitude",
    "vehicle_angular_velocity",
    "vehicle_status_v4",
    "control_allocator_status",
    "vehicle_local_position_setpoint",
    "vehicle_thrust_setpoint",
    "vehicle_torque_setpoint",
    "timesync_status",
    "status",
)
PRIMARY = (V, Q, W, F, T)
CHANNELS = ("position", "attitude")
VECTORS = dict(
    position=("h_v_ned_m_s", "innovation_ned_m_s", "disturbance_hat_ned_m_s2"),
    attitude=("h_omega_frd_rad_s", "innovation_frd_rad_s", "disturbance_hat_frd_rad_s2"),
)
MSG = D0 / "src/eso_interfaces/msg/PregmeStatus.msg"
FLAGS = {k: int(i) for k, i in re.findall(r"uint32 ((?:FAULT|VALID)_\w+)\s*=\s*(\d+)", MSG.read_text())}
RESETS = {
    k: 1 << int(i)
    for k, i in re.findall(
        r"(Reset\w+) = 1U << (\d+)", (D0 / "src/pregme_core/include/pregme_core/types.hpp").read_text()
    )
}
SAFETY = "active_mode requested_mode output_enabled offboard_preparing thrust_setpoint_frd torque_setpoint_frd".split()
ID = "fixture_id parameter_set_sha256 fixture_watermark has_placeholder".split()
FIELDS = {
    V: "x y z vx vy vz xy_valid z_valid v_xy_valid v_z_valid xy_reset_counter z_reset_counter vxy_reset_counter vz_reset_counter",
    Q: "q quat_reset_counter",
    W: "xyz",
    S: "arming_state failsafe",
    A: "motor_stop_mask handled_motor_failure_mask actuator_group_preflight_check_active torque_setpoint_achieved thrust_setpoint_achieved unallocated_thrust unallocated_torque",
    R: "x y z vx vy vz acceleration yaw yawspeed",
    F: "xyz",
    T: "xyz",
    Y: "remote_timestamp observed_offset estimated_offset round_trip_time source_protocol",
    H: " ".join(
        SAFETY
        + ID
        + [
            "input_valid fault_flags validity_flags reset_count reset_reason_flags eso_update_count eso_fault_count shadow_status_interval_ns",
            "position_eso_attitude_timestamp_sample position_eso_thrust_timestamp_sample attitude_eso_torque_timestamp_sample",
        ]
        + [
            ch + "_eso_" + k
            for ch in CHANNELS
            for k in (*VECTORS[ch], "timestamp_sample", "status", "dt_s")
        ]
    ),
}
REQ = {
    k: set(v.split()) | {"timestamp"} | ({"timestamp_sample"} if k in PRIMARY else set())
    for k, v in FIELDS.items()
}


def aggregate(values):
    vals = set(values)
    return next((v for v in C["priority"] if v in vals), NE)


def text(v):
    # CSV keeps the original non-finite marker for audit, JSON summaries reject it.
    return json.dumps(v, ensure_ascii=False, default=lambda x: x.tolist(), allow_nan=True)


def tab(path, rows, columns=None):
    fields = columns or list(dict.fromkeys(k for row in rows for k in row)) or ["no_records"]
    with path.open("x", encoding="utf-8-sig", newline="") as fp:
        out = csv.writer(fp)
        out.writerow(fields)
        for row in rows:
            vals = [row.get(k) for k in fields]
            out.writerow(
                [
                    (
                        text(v)
                        if isinstance(v, (list, dict, tuple, np.ndarray))
                        else "'" + v if isinstance(v, str) and v.startswith(("=", "+", "-", "@")) else v
                    )
                    for v in vals
                ]
            )


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as fp:
        f = csv.DictReader(fp, strict=True)
        check(f.fieldnames and len(set(f.fieldnames)) == len(f.fieldnames), "CSV 空或重复列")
        for r in f:
            check(None not in r and None not in r.values(), f"截断或多列，行 {f.line_num}")
            yield r


def hardware(params):
    check(
        params.keys() == {"hardware", "enable_control_output", "mode", "use_sim_time"}
        and params["enable_control_output"] is False
        and params["use_sim_time"] is False
        and type(params["mode"]) is int
        and params["mode"] in (0, 1),
        "非法 P1 顶层",
    )
    h = params["hardware"]
    if params == profile.read(D0 / "config/px4_v118_shadow.yaml"):
        return h
    profile.typed(h)
    j = np.array(h["inertia_cg_frd_kg_m2"]).reshape(3, 3)
    eig = np.linalg.eigvalsh(j)
    check(np.array_equal(j, j.T) and eig[0] > 0 and eig[2] <= eig[0] + eig[1], "非法惯量")
    check(
        h["identity"] == "synthetic_test_only"
        or (
            h["identity"] == "measured_frd"
            and h["source"].startswith("measurement:")
            and len(h["source"]) > 12
        ),
        "标定身份错误",
    )
    check(profile.digest(h) == h["parameter_set_sha256"], "P1 摘要不符")
    return h


class Audit:
    def __init__(self, out):
        self.out = out
        self.identity = "unknown"
        self.kind = "unknown"
        self.domain = "源时间 μs"
        self.evidence = {}
        self.h = {}
        self.files = {}
        self.rows = []
        self.summary = {}
        self.tables = defaultdict(list)
        self.checks = []
        self.metrics = {}
        self.series = {}
        self.writers = []
        self.life = False
        self.l3 = False
        self.issues = []
        self.windows = []
        self.clock_exact = False
        self.raw_count = 0
        self.info = {}
        self.mode0 = False

    def file(self, p):
        p = p.resolve()
        if p not in self.files:
            self.files[p] = sha(p)
        return self.files[p]

    def test(self, key, desc, need, threshold, value, n, result, why, path, unit="条", coverage=None):
        self.checks.append(
            dict(
                zip(
                    C["check_fields"],
                    [
                        key,
                        desc,
                        key[0],
                        need,
                        threshold,
                        value,
                        unit,
                        n,
                        coverage if coverage is not None else int(n > 0 and result not in (IE, NE, NA)),
                        result,
                        why,
                        path,
                        C["version"],
                    ],
                )
            )
        )

    def plot(self, key, x, y, labels, units, axis="源时间 s", window="全记录", scatter=False):
        if not len(x):
            return
        self.series[key] = (
            np.array(x, float),
            np.array(y, float).reshape(len(x), -1),
            labels,
            units,
            axis,
            window,
            scatter,
        )

    def verdict(self):
        def get(cats):
            return aggregate(c["verdict"] for c in self.checks if c["category"] in cats)

        safe = get("C")
        return dict(
            contract_version=C["version"],
            contract_sha256=PIN,
            tool_verification=NE,
            evidence_completeness=get("A"),
            software_consistency=get("BDEFG"),
            readonly_safety=safe,
            observer_performance=get("H"),
            hardware_acceptance=(
                FAIL if self.identity == "hardware_mode1" and get("ABCDEFG") == FAIL else IE
            ),
            calibration_status="INCOMPLETE",
            overall=get("ABCDEFGHI"),
            checks=self.checks,
        )
