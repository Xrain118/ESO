"""Score the three T13 recovery cases or verify the original failure signatures."""
import argparse
import json
from pathlib import Path

import numpy as np

from analyze_x500_t12 import IN, OUT, STATUS, read_bag
from x500_recovery import native_sample, recovery

CASES = {(1303, 3): {"remained_upright", "upright_landing"},
         (1304, 3): {"remained_upright"}, (1304, 0): {"remained_upright"}}


def score(directory, seed, mode, historical=False):
    flight = json.loads((directory / "flight.json").read_text())
    if (flight["seed"], flight["mode"]) != (seed, mode):
        raise ValueError("Flight identity mismatch")
    fault = flight["phases_us"]["fault"]
    data = read_bag(next((directory / "dds").glob("*.db3")))
    states = data[OUT + "vehicle_status_v1"]
    land = next(m.timestamp for m in states if m.timestamp >= fault and
                m.nav_state == m.NAVIGATION_STATE_AUTO_LAND)
    disarm = next(m.timestamp for m in states if m.timestamp >= land and m.arming_state != m.ARMING_STATE_ARMED)
    with np.load(directory / "truth.npz") as truth:
        result = recovery(truth, flight["t0"], fault, disarm)
    if mode == 3:
        lock = next(m.timestamp for m in data[STATUS] if m.timestamp >= fault and
                    m.fault_flags & m.FAULT_REENTRY_REQUIRED and not m.output_enabled)
        last = max(r.timestamp for topic in ("vehicle_torque_setpoint", "vehicle_thrust_setpoint", "offboard_control_mode")
                   for r in data[IN + topic])
        if last > lock or any(s.output_enabled for s in data[STATUS] if s.timestamp >= lock):
            raise ValueError("Research output after lock")
        native = native_sample(data, lock)
        result.update(fault_to_lock_ms=(lock-fault)/1000, lock_to_native_ms=(native-lock)/1000)
        commands = [m for m in data[IN + "vehicle_command"] if m.command == m.VEHICLE_CMD_NAV_LAND]
        if commands or not historical:
            if len(commands) != 1:
                raise ValueError("Expected one landing request")
            ack = next(m for m in data[OUT + "vehicle_command_ack"] if m.command == commands[0].command
                       and m.target_component == commands[0].source_component and m.timestamp >= commands[0].timestamp)
            if ack.result != ack.VEHICLE_CMD_RESULT_ACCEPTED:
                raise ValueError("PX4 rejected the landing request")
            result["land_ack_result"] = int(ack.result)
    else:
        native = native_sample(data, fault)
    if "airborne_request" in flight["phases_us"]:
        begin, end = (flight["phases_us"][k] for k in ("airborne_request", "airborne_request_end"))
        samples = [s for s in data[STATUS] if begin <= s.timestamp < end and s.requested_mode == 3]
        if not samples or not all(s.fault_flags & s.FAULT_GROUND_ADMISSION and not s.output_enabled
                                  and not s.offboard_preparing for s in samples):
            raise ValueError("Airborne admission was not continuously denied")
        if any(m.thrust_and_torque for m in data[IN + "offboard_control_mode"]) or any(
                data[IN + name] for name in ("vehicle_thrust_setpoint", "vehicle_torque_setpoint")):
            raise ValueError("Research output on native control flight")
        result["airborne_denied_samples"] = len(samples)
    if (directory / "firmware.log").exists():
        lines = (directory / "firmware.log").read_text(errors="replace").splitlines()
        updates = [line.split("x500 slew ")[1].split() for line in lines if "x500 slew " in line]
        if updates:
            restore = flight["phases_us"]["restore"]
            limited = [0] if seed == 1303 else range(4)
            applied = [row for row in updates if int(row[0]) <= fault][-1]
            slew_s = 120 if seed == 1303 else 30
            if any(float(applied[i + 1]) != (slew_s if i in limited else 0) for i in range(4)):
                raise ValueError("Allocator did not adopt expected fault limits")
            result["effective_release_ms_from_request"] = {
                str(i): (next(int(row[0]) for row in updates if restore <= int(row[0]) < disarm and
                              float(row[i + 1]) == 0) - restore) / 1000 for i in limited}
    if native >= disarm:
        raise ValueError("Missing native recovery before disarm")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--historical", action="store_true")
    parser.add_argument("--full", action="store_true", help="also apply every individual T13 flight check")
    args = parser.parse_args()
    passed = True
    for (seed, mode), expected in CASES.items():
        result = score(args.root / str(seed) / str(mode), seed, mode, args.historical)
        failures = {k for k in ("remained_upright", "upright_landing") if not result[k]}
        if args.full:
            from analyze_x500_t13 import replay
            stats, _ = replay(args.root / str(seed) / str(mode))
            result["failed_t13_checks"] = sorted(k for k, ok in stats["checks"].items() if not ok)
            passed &= set(result["failed_t13_checks"]) == (expected if args.historical else set())
        passed &= failures == (expected if args.historical else set())
        print(json.dumps(dict(seed=seed, mode=mode, **result)), flush=True)
    raise SystemExit(0 if passed else 1)
