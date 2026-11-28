"""Check T10 raw DDS samples, calibrated wrench and signed ESO response offline."""

import argparse
import csv
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

GRAVITY = 9.80665
NED_FROM_ENU = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
FLU_FROM_FRD = np.diag([1, -1, -1])
PREFIX = "/fmu/out/"
STATUS = "/eso/pregme/status"
MOTORS = "actuator_motors"
THRUST = "vehicle_thrust_setpoint"
TORQUE = "vehicle_torque_setpoint"
ALLOCATOR = "control_allocator_status"
POSITION = "vehicle_local_position"
ATTITUDE = "vehicle_attitude"
IMU = "sensor_combined"
OBSERVED = (MOTORS, THRUST, TORQUE, ALLOCATOR, POSITION, ATTITUDE, IMU, "vehicle_angular_velocity")
WORKSPACE = Path(__file__).resolve().parents[1]


def load_bag(path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    names = {PREFIX + topic for topic in OBSERVED} | {STATUS}
    types = {info.name: get_message(info.type) for info in reader.get_all_topics_and_types()
             if info.name in names}
    missing = names - types.keys()
    if missing:
        raise ValueError(f"missing bag topics: {sorted(missing)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    out = {topic.removeprefix(PREFIX): [] for topic in types}
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        out[topic.removeprefix(PREFIX)].append(deserialize_message(payload, types[topic]))
    return out


def field(records, name):
    return np.asarray([getattr(row, name) for row in records])


def between(time, phase, start_offset_s=0, tail_s=None):
    start, end = phase
    left = start + start_offset_s * 1e6 if tail_s is None else end - tail_s * 1e6
    return (time >= left) & (time < end)


def phase_table(path):
    with path.open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    phases = {}
    for row, next_row in zip(rows, rows[1:]):
        interval = (int(row["sim_us"]), int(next_row["sim_us"]))
        force = np.array([float(row[f"force_{axis}"]) for axis in "enu"])
        torque = np.array([float(row[f"torque_{axis}"]) for axis in "enu"])
        phases[row["phase"]] = interval, force, torque
    if rows[-1]["phase"] != "done":
        raise ValueError("capture did not finish")
    return phases


def nearest(source, target):
    """Map target timestamps to the nearest element in sorted source."""
    before = np.clip(np.searchsorted(source, target) - 1, 0, len(source) - 1)
    after = np.minimum(before + 1, len(source) - 1)
    return np.where(np.abs(source[after] - target) < np.abs(source[before] - target),
                    after, before)


def vector_csv(file, fields):
    data = np.genfromtxt(file, names=True, delimiter=",")
    time = np.asarray(data[fields[0]], dtype=np.int64)
    order = np.argsort(time, kind="stable")
    return time[order], np.column_stack([data[key] for key in fields[1:]])[order]


def as_json(array):
    return np.asarray(array).tolist()


def percentile(samples, value=99):
    return float(np.percentile(samples, value))


def timing(root, streams, phases):
    rows = streams[STATUS]
    span = (phases["hover"][0][0], phases["truth_disconnected"][0][1])
    arrival = np.genfromtxt(root / "dds_arrivals.csv", names=True, delimiter=",",
                            dtype=["U48", "i8", "i8", "i8"])
    summary = {}
    for topic in OBSERVED:
        data = arrival[(arrival["topic"] == topic) & between(arrival["clock_us"], span)]
        if len(data) < 100:
            raise ValueError(f"too few DDS samples for {topic}: {len(data)}")
        dt = np.diff(data["sample_us"]) * 1e-3
        sample_to_pub = (data["published_us"] - data["sample_us"]) * 1e-3
        clock_minus_pub = (data["clock_us"] - data["published_us"]) * 1e-3
        messages = streams[topic]
        sample_time = np.array(
            [getattr(msg, "timestamp_sample", msg.timestamp) for msg in messages],
            dtype=np.int64,
        )
        sample_time = sample_time[between(sample_time, span)]
        bag_dt = np.diff(sample_time) * 1e-3
        summary[topic] = {
            "n": len(data), "bag_n": len(sample_time),
            "bag_sample_period_p50_ms": percentile(bag_dt[bag_dt > 0], 50),
            "bag_sample_period_p99_ms": percentile(bag_dt[bag_dt > 0]),
            "bag_regressions": int(np.sum(bag_dt < 0)),
            "sample_period_p50_ms": percentile(dt[dt > 0], 50),
            "sample_period_p99_ms": percentile(dt[dt > 0]),
            "duplicates": int(np.sum(dt == 0)), "regressions": int(np.sum(dt < 0)),
            "intervals_over_twice_median": int(np.sum(dt > 2 * np.median(dt[dt > 0]))),
            "sample_to_publish_p99_ms": percentile(sample_to_pub),
            "clock_at_receipt_minus_publish_p99_ms": percentile(clock_minus_pub),
            "clock_at_receipt_minus_publish_min_ms": float(clock_minus_pub.min()),
        }
    status_time = field(rows, "timestamp").astype(np.int64)
    status = [row for row, keep in zip(rows, between(status_time, span))
              if keep and row.active_mode == 1]
    both = [row for row in status if row.position_eso_status == row.attitude_eso_status == 1]
    if not status or not both:
        raise ValueError("no valid shadow estimates")
    aligned = {}
    for source, observation, key in (
        ("position_eso_thrust_timestamp_sample", "position_eso_timestamp_sample", "thrust_to_position"),
        ("position_eso_attitude_timestamp_sample", "position_eso_timestamp_sample", "attitude_to_position"),
        ("attitude_eso_torque_timestamp_sample", "attitude_eso_timestamp_sample", "torque_to_rate"),
    ):
        lag = (field(both, observation).astype(np.int64) -
               field(both, source).astype(np.int64)) * 1e-3
        aligned[key] = {"max_ms": float(lag.max()), "p99_ms": percentile(lag),
                        "min_ms": float(lag.min())}
    disconnected = [row for row in both if between(row.timestamp, phases["truth_disconnected"][0])]
    updates = disconnected[-1].eso_update_count - disconnected[0].eso_update_count
    return summary, {
        "valid_fraction": len(both) / len(status), "valid_records": len(both),
        "position_dt_p50_ms": percentile(field(both, "position_eso_dt_s") * 1000, 50),
        "rate_dt_p50_ms": percentile(field(both, "attitude_eso_dt_s") * 1000, 50),
        "matched_input_lag": aligned, "updates_without_truth": updates,
        "output_enabled_records": int(np.count_nonzero(field(rows, "output_enabled"))),
        "mode2_records": int(np.count_nonzero(field(rows, "requested_mode") == 2)),
    }


def model_calibration(px4):
    folder = px4 / "Tools/simulation/gz/models"
    if not folder.is_dir() and (px4 / "models/x500/model.sdf").is_file():
        folder = px4 / "models"
    model = ET.parse(folder / "x500/model.sdf").getroot().find("model")
    base = ET.parse(folder / "x500_base/model.sdf").getroot().find("model")
    plugins = sorted((p for p in model.findall("plugin") if p.find("motorNumber") is not None),
                     key=lambda p: int(p.findtext("motorNumber")))

    def values(name):
        return np.array([float(p.findtext(name)) for p in plugins])

    links = {link.attrib["name"]: link for link in base.findall("link")}
    arms_frd = np.array([np.fromstring(links[p.findtext("linkName")].findtext("pose"),
                                      sep=" ")[:3] for p in plugins]) @ FLU_FROM_FRD
    directions = np.array([1 if p.findtext("turningDirection") == "ccw" else -1 for p in plugins])
    reaction = directions * values("momentConstant")
    arm_moments = np.cross(arms_frd, np.array([0, 0, -1]))
    arm_moments[:, 2] = reaction
    def pose(node):
        return np.fromstring(node.findtext("pose", "0 0 0 0 0 0"), sep=" ")

    parts = []
    for link in links.values():
        inertial = link.find("inertial")
        link_pose, inertial_pose = pose(link), pose(inertial)
        link_rotation = Rotation.from_euler("xyz", link_pose[3:]).as_matrix()
        center = link_pose[:3] + link_rotation @ inertial_pose[:3]
        local_rotation = link_rotation @ Rotation.from_euler("xyz", inertial_pose[3:]).as_matrix()
        tensor = inertial.find("inertia")
        local = np.array([[float(tensor.findtext("i" + "".join(sorted((a, b))), "0"))
                           for b in "xyz"] for a in "xyz"])
        parts.append((float(inertial.findtext("mass")), center,
                      local_rotation @ local @ local_rotation.T))
    mass = sum(item[0] for item in parts)
    combined_center = sum(item[0] * item[1] for item in parts) / mass
    inertia = np.zeros((3, 3))
    for part_mass, center, local in parts:
        offset = center - combined_center
        inertia += local + part_mass * ((offset @ offset) * np.eye(3) - np.outer(offset, offset))
    # The combined center changes the moment arms, but leaves reaction torque unchanged.
    arm_moments[:, :2] = np.cross(
        arms_frd - FLU_FROM_FRD @ combined_center, np.array([0, 0, -1]))[:, :2]
    inertia_frd = FLU_FROM_FRD @ inertia @ FLU_FROM_FRD
    return mass, inertia_frd, values("motorConstant"), values("rotorVelocitySlowdownSim"), arm_moments


def wrench_metrics(root, streams, phases, px4, config):
    mass, inertia, coefficient, slowdown, arms = model_calibration(px4)
    times, rotor = vector_csv(root / "joints.csv",
                             ["sim_us"] + [f"rotor{i}_rad_s" for i in range(4)])
    thrust_per_motor = coefficient * (rotor * slowdown) ** 2
    realized = np.column_stack([-np.sum(thrust_per_motor, axis=1), thrust_per_motor @ arms])

    motor = streams[MOTORS]
    motor_time = field(motor, "timestamp").astype(np.int64)
    motor_sample = field(motor, "timestamp_sample").astype(np.int64)
    order = np.argsort(motor_time, kind="stable")
    motor_time, motor_sample = motor_time[order], motor_sample[order]
    outputs = field(motor, "control")[order, :4]
    span = (phases["hover"][0][0], phases["truth_disconnected"][0][0])
    valid = between(motor_time, span) & np.all(np.isfinite(outputs), axis=1)
    motor_time, motor_sample, outputs = motor_time[valid], motor_sample[valid], outputs[valid]

    thrust_sample = field(streams[THRUST], "timestamp_sample").astype(np.int64)
    torque_sample = field(streams[TORQUE], "timestamp_sample").astype(np.int64)
    thrust_index = nearest(thrust_sample, motor_sample)
    torque_index = nearest(torque_sample, motor_sample)
    allocator_time = field(streams[ALLOCATOR], "timestamp").astype(np.int64)
    allocator_index = nearest(allocator_time, motor_time)
    matched = (thrust_sample[thrust_index] == motor_sample) & (
        torque_sample[torque_index] == motor_sample) & (
        np.abs(allocator_time[allocator_index] - motor_time) <= 8000)
    if np.count_nonzero(matched) < 500:
        raise ValueError("too few exact upstream sample / allocator-time matches")
    residual = np.column_stack([
        field(streams[ALLOCATOR], "unallocated_thrust")[allocator_index, 2],
        field(streams[ALLOCATOR], "unallocated_torque")[allocator_index],
    ])[matched]
    command = np.column_stack([
        field(streams[THRUST], "xyz")[thrust_index, 2],
        field(streams[TORQUE], "xyz")[torque_index],
    ])[matched]
    allocated = command - residual
    motor_time, outputs = motor_time[matched], outputs[matched]

    # Steady states compare actual joint velocity. For dynamic fits, estimate each
    # zone's sample lag from the declared motor response and the recorded joints.
    offsets = np.arange(0, 44000, 2000)
    search = between(motor_time, phases["excitation"][0], start_offset_s=2)
    speed_estimate = 150.0 + 850.0 * outputs
    score = []
    for offset in offsets:
        idx = nearest(times, motor_time[search] + offset)
        speed_error = np.abs(rotor[idx] * slowdown) - speed_estimate[search]
        score.append(np.mean(speed_error ** 2))
    lag = int(offsets[np.argmin(score)])
    joint_index = nearest(times, motor_time + lag)
    measured = realized[joint_index]
    modeled_thrust = coefficient * speed_estimate ** 2
    modeled = np.column_stack([-np.sum(modeled_thrust, axis=1), modeled_thrust @ arms])
    calibration = np.array([config["thrust_n_per_unit"], *config["torque_nm_per_unit"]])
    steady = {
        key: between(motor_time, phases[key][0], tail_s=8 if key != "hover" else 6)
        for key in ("hover", "positive", "negative")
    }
    sets = {}
    for key, take in steady.items():
        if np.count_nonzero(take) < 100:
            raise ValueError(f"too few calibrated actuator samples for {key}")
        sets[key] = {
            "pre_si": as_json(np.mean(command[take] * calibration, axis=0)),
            "allocated_si": as_json(np.mean(allocated[take] * calibration, axis=0)),
            "motor_output_si": as_json(np.mean(modeled[take], axis=0)),
            "joint_si": as_json(np.mean(measured[take], axis=0)),
        }
    physical_delta = np.array(sets["positive"]["joint_si"]) - np.array(sets["negative"]["joint_si"])
    predicted_delta = np.array(sets["positive"]["allocated_si"]) - np.array(sets["negative"]["allocated_si"])
    gz_time, gz_commands = vector_csv(
        root / "motor_speed.csv", ["clock_us"] + [f"rotor{i}_rad_s" for i in range(4)])
    hover_samples = steady["hover"]
    gz_idx = nearest(gz_time, motor_time[hover_samples])
    commanded_rads = gz_commands[gz_idx]
    normalized_speed_error = commanded_rads - speed_estimate[hover_samples]
    result = {
        "mass_kg": mass, "inertia_frd_kg_m2": as_json(inertia),
        "rotor_joint_lag_ms": lag * .001,
        "hover_output_driver_map_rmse_rad_s": float(np.sqrt(np.mean(normalized_speed_error ** 2))),
        "matched_allocator_samples": len(command), "matched_fraction": float(np.mean(matched)),
        "allocator_residual_abs_p99": as_json(np.percentile(np.abs(residual), 99, axis=0)),
        "actuator_speed_model_rmse_rad_s": float(np.sqrt(min(score))),
        "excitation_motor_reconstruction_rmse_si": as_json(
            np.sqrt(np.mean((modeled[search] - measured[search]) ** 2, axis=0))),
        "excitation_normalized_reconstruction_rmse_si": as_json(
            np.sqrt(np.mean((allocated[search] * calibration - measured[search]) ** 2, axis=0))),
        "excitation_correlation_by_axis": [
            float(np.corrcoef(allocated[search, i], measured[search, i])[0, 1]) for i in range(4)],
        "steady": sets,
        "signed_torque_ratio_measured_to_allocated": as_json(physical_delta[1:] / predicted_delta[1:]),
        "hover_joint_mg_ratio": -sets["hover"]["joint_si"][0] / (mass * GRAVITY),
        "hover_prediction_ratio": sets["hover"]["joint_si"][0] / sets["hover"]["allocated_si"][0],
    }
    return result


def coordinate_metrics(root, streams, phases, mass, inertia):
    truth_time, truth = vector_csv(root / "odometry.csv",
                                  ["sim_us", "east_m", "north_m", "up_m", "qw", "qx", "qy", "qz"])
    if len(truth_time) < 1000 or np.any(np.diff(truth_time) < 0):
        raise ValueError("invalid Gazebo odometry capture")
    rotation = Rotation.from_quat(truth[:, [4, 5, 6, 3]]).as_matrix()
    r_ned_frd = NED_FROM_ENU @ rotation @ FLU_FROM_FRD
    truth_ned = truth[:, :3] @ NED_FROM_ENU.T

    position = streams[POSITION]
    source_time = field(position, "timestamp_sample").astype(np.int64)
    select = between(source_time, phases["excitation"][0], start_offset_s=2)
    obs = np.column_stack([field(position, axis) for axis in "xyz"])[select]
    reference = truth_ned[nearest(truth_time, source_time[select])]
    corr = [float(np.corrcoef(reference[:, i], obs[:, i])[0, 1]) for i in range(3)]
    centered_error = (obs - reference) - np.mean(obs - reference, axis=0)

    attitude = streams[ATTITUDE]
    source_time = field(attitude, "timestamp_sample").astype(np.int64)
    select = between(source_time, phases["excitation"][0], start_offset_s=2)
    rotation = Rotation.from_quat(field(attitude, "q")[select][:, [1, 2, 3, 0]]).as_matrix()
    truth_attitude = r_ned_frd[nearest(truth_time, source_time[select])]
    difference = Rotation.from_matrix(np.transpose(rotation, (0, 2, 1)) @ truth_attitude).magnitude()

    imu = streams[IMU]
    accel = field(imu, "accelerometer_m_s2")
    imu_pub = field(imu, "timestamp").astype(np.int64)
    relative = field(imu, "accelerometer_timestamp_relative").astype(np.int64)
    valid_rel = relative != 2147483647
    imu_sample = imu_pub[valid_rel] + relative[valid_rel]
    integral_dt = field(imu, "accelerometer_integral_dt")[valid_rel].astype(np.float64) * 1e-3
    clipping = field(imu, "accelerometer_clipping")[valid_rel].astype(np.int64)
    use_ground = between(imu_pub, phases["ground"][0], tail_s=3) & valid_rel
    use = between(imu_pub, phases["hover"][0], tail_s=6) & valid_rel
    if np.count_nonzero(use_ground) < 100 or np.count_nonzero(use) < 100:
        raise ValueError("insufficient stationary or hover sensor_combined samples")
    imu_ground = np.median(accel[use_ground], axis=0)
    imu_hover = np.median(accel[use], axis=0)
    report = {
        "position_axis_correlations": corr,
        "position_axis_centered_rmse_m": as_json(np.sqrt(np.mean(centered_error ** 2, axis=0))),
        "attitude_error_p50_rad": percentile(difference, 50),
        "attitude_error_p99_rad": percentile(difference),
        "accel_ground_median_frd_m_s2": as_json(imu_ground),
        "accel_hover_median_frd_m_s2": as_json(imu_hover),
        "accel_relative_time_p99_ms": percentile(np.abs(relative[use]) * 1e-3),
        "accel_integral_dt_p50_ms": percentile(integral_dt, 50),
        "accel_sample_regressions": int(np.sum(np.diff(imu_sample) < 0)),
        "accel_clipping_samples": int(np.sum(clipping > 0)),
    }
    valid = [row for row in streams[STATUS]
             if row.active_mode == 1 and row.position_eso_status == row.attitude_eso_status == 1]
    position_time = field(valid, "position_eso_timestamp_sample").astype(np.int64)
    attitude_time = field(valid, "attitude_eso_timestamp_sample").astype(np.int64)
    position_estimate = field(valid, "position_eso_disturbance_hat_ned_m_s2")
    attitude_estimate = field(valid, "attitude_eso_disturbance_hat_frd_rad_s2")
    disturbance = {}
    for phase in ("positive", "negative"):
        span, linear_force, world_torque = phases[phase]
        pkeep = between(position_time, span, tail_s=8)
        akeep = between(attitude_time, span, tail_s=8)
        expected_linear = (NED_FROM_ENU @ linear_force) / mass
        attitude_reference = r_ned_frd[nearest(truth_time, attitude_time[akeep])]
        torques_body = np.einsum("nji,j->ni", attitude_reference, NED_FROM_ENU @ world_torque)
        expected_angular = np.mean(np.linalg.solve(inertia, torques_body.T).T, axis=0)
        disturbance[phase] = {
            "position_samples": int(np.sum(pkeep)), "attitude_samples": int(np.sum(akeep)),
            "expected_linear_m_s2": as_json(expected_linear),
            "observed_linear_m_s2": as_json(np.mean(position_estimate[pkeep], axis=0)),
            "expected_angular_rad_s2": as_json(expected_angular),
            "observed_angular_rad_s2": as_json(np.mean(attitude_estimate[akeep], axis=0)),
        }
    return report, disturbance


def acceptance(result, match_limit_ms):
    dds, observer, wrench, coords = (
        result[key] for key in ("dds", "observer", "wrench", "coordinates"))
    checks = {
        "dds_monotonic": all(row["regressions"] == row["bag_regressions"] == 0
                             for row in dds.values()),
        "causal_alignment": all(0 <= row["min_ms"] <= row["max_ms"] <= match_limit_ms
                                 for row in observer["matched_input_lag"].values()),
        "shadow_only": observer["output_enabled_records"] == observer["mode2_records"] == 0
        and observer["updates_without_truth"] > 100 and observer["valid_fraction"] > 0.95,
        "ned_position_axes": min(coords["position_axis_correlations"]) > 0.95
        and max(coords["position_axis_centered_rmse_m"]) < 0.06,
        "frd_attitude_and_acceleration": coords["attitude_error_p99_rad"] < 0.20
        and abs(coords["accel_ground_median_frd_m_s2"][2] + GRAVITY) < 0.25
        and max(map(abs, coords["accel_ground_median_frd_m_s2"][:2])) < 0.4
        and abs(coords["accel_hover_median_frd_m_s2"][2] + GRAVITY) < 0.25
        and max(map(abs, coords["accel_hover_median_frd_m_s2"][:2])) < 0.4
        and coords["accel_sample_regressions"] == 0
        and coords["accel_clipping_samples"] == 0,
        "allocator_pairing": wrench["matched_fraction"] > 0.95
        and max(wrench["allocator_residual_abs_p99"]) < 0.005,
        "hover_force_and_motor_interface": abs(wrench["hover_joint_mg_ratio"] - 1) < 0.025
        and abs(wrench["hover_prediction_ratio"] - 1) < 0.025
        and wrench["hover_output_driver_map_rmse_rad_s"] < 1.0,
        "nominal_torque_scale": all(0.75 < ratio < 1.25
                                    for ratio in wrench["signed_torque_ratio_measured_to_allocated"])
        and min(wrench["excitation_correlation_by_axis"]) > 0.7,
    }
    for phase, record in result["disturbance"].items():
        for part, units in (("linear", "m_s2"), ("angular", "rad_s2")):
            expected = np.array(record[f"expected_{part}_{units}"])
            observed = np.array(record[f"observed_{part}_{units}"])
            error = float(np.linalg.norm(observed - expected) / np.linalg.norm(expected))
            record[f"{part}_vector_relative_error"] = error
            checks[f"{phase}_{part}_sign_and_scale"] = bool(
                np.all(expected * observed > 0) and error < 0.4)
    return {name: bool(passed) for name, passed in checks.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, required=True)
    parser.add_argument("--px4-root", type=Path, default=None)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    px4_root = args.px4_root
    if px4_root is None:
        px4_root = args.recording if (args.recording / "models/x500/model.sdf").is_file() else Path("/home/ubuntu/PX4-Autopilot")
    profile = yaml.safe_load((WORKSPACE / "config/shadow_x500.yaml").read_text())[
        "pregme_control"]["ros__parameters"]
    fixture = profile["fixture"]
    inertia = np.array([fixture[f"inertia_{axis}_kg_m2"] for axis in ("xx", "yy", "zz")])
    data = load_bag(args.recording / "dds")
    phases = phase_table(args.recording / "phases.csv")
    dds, observer = timing(args.recording, data, phases)
    wrench = wrench_metrics(args.recording, data, phases, px4_root, profile["shadow"])
    coords, disturbance = coordinate_metrics(args.recording, data, phases,
                                             wrench["mass_kg"], np.asarray(wrench["inertia_frd_kg_m2"]))
    wrench["fixture_inertia_over_sdf_diagonal"] = as_json(
        inertia / np.diag(wrench["inertia_frd_kg_m2"]))
    result = {"profile": fixture["watermark"], "dds": dds, "observer": observer,
              "wrench": wrench, "coordinates": coords, "disturbance": disturbance}
    result["acceptance"] = acceptance(result, profile["shadow"]["match_tolerance_ms"])
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    failures = [name for name, passed in result["acceptance"].items() if not passed]
    if failures:
        raise SystemExit(f"T10 checks failed: {', '.join(failures)}")
    print(f"Passed {len(result['acceptance'])} T10 recording checks")


if __name__ == "__main__":
    main()
