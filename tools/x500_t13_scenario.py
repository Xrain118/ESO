"""Frozen paired x500 experiment. Times refer to the first trajectory sample (PX4 seconds)."""

import hashlib
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

# Each seed is a block. Every controller sees the same plant, loads and terminal fault in it.
CASES = {
    1301: "reset_position",
    1302: "drop_position",
    1303: "motor_slew",
    1304: "collective_authority",
    1305: "yaw_authority",
}
MOTION = dict(
    takeoff_height_m=1.0,
    takeoff_time_s=6.0,
    hover_time_s=4.0,
    translation_ned_m=[0.32, 0.20, -0.12],
    yaw_change_rad=0.25,
    maneuver_time_s=5.0,
)
# Time, force ENU [N], torque ENU [Nm]. Wind-equivalent load followed by a short wrench pulse.
LOADS = [
    (11.0, (0.30, -0.18, -0.20), (0.0, 0.0, 0.0)),
    (15.0, None, None),
    (16.0, (0.45, 0.20, -0.35), (0.012, -0.014, 0.010)),
    (16.5, None, None),
]
# Motor slew parameters specify seconds for a full-scale transition.
# Each entry is (limited motor indices, slew seconds, fault force ENU, torque ENU).
AUTHORITY = {
    "motor_slew": ((0,), 120.0, (0.0, 0.0, -4.0), (0.0, 0.0, 0.0)),
    "collective_authority": (tuple(range(4)), 30.0, (0.0, 0.0, -4.0), (0.0, 0.0, 0.0)),
    "yaw_authority": (tuple(range(4)), 30.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.09)),
}
SCORE = (10.0, 21.0)
FAULT_S = 23.0


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def quintic(t, duration):
    u = min(1.0, max(0.0, t / duration))
    return (
        u**3 * (10 - 15 * u + 6 * u * u),
        30 * u * u * (1 - u) ** 2 / duration,
        60 * u * (1 - u) * (1 - 2 * u) / duration**2,
    )


def reference(t, origin):
    up = quintic(t, MOTION["takeoff_time_s"])
    move = quintic(t - MOTION["takeoff_time_s"] - MOTION["hover_time_s"], MOTION["maneuver_time_s"])
    p, v, a = [
        [
            (origin[i] if k == 0 else 0.0)
            + d * move[k]
            - (MOTION["takeoff_height_m"] * up[k] if i == 2 else 0.0)
            for i, d in enumerate(MOTION["translation_ned_m"])
        ]
        for k in range(3)
    ]
    return (
        p,
        v,
        a,
        math.remainder(origin[3] + MOTION["yaw_change_rad"] * move[0], 2 * math.pi),
        MOTION["yaw_change_rad"] * move[1],
    )


def prepare(directory, models, world, root):
    """Change only the simulated plant; freeze and hash the exact inputs to each run."""
    overlay = directory / "models"
    for name in ("x500", "x500_base"):
        shutil.copytree(models / name, overlay / name)
    plant = overlay / "x500_base/model.sdf"
    tree = ET.parse(plant)
    body = tree.find(".//link[@name='base_link']/inertial")
    body.find("mass").text = "2.04"
    ET.SubElement(body, "pose").text = "0.001 -0.001 0 0 0 0"
    for axis in ("ixx", "iyy", "izz"):
        node = body.find("inertia/" + axis)
        node.text = str(1.03 * float(node.text))
    for noise in tree.findall(".//imu//stddev"):
        noise.text = str(1.10 * float(noise.text))
    tree.write(plant, encoding="utf-8", xml_declaration=True)
    read = lambda name: yaml.safe_load((root / "config" / name).read_text())["pregme_control"][
        "ros__parameters"
    ]
    cfg = read("bounded_x500.yaml")
    cfg.update(read("sitl_x500.yaml"))
    cfg["full_control"].update(MOTION)
    fixture = cfg["fixture"]
    fixture["id"] = "paired_x500_t13"
    del fixture["watermark"], fixture["parameter_set_sha256"]
    sha = hashlib.sha256(json.dumps(cfg, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
    fixture.update(parameter_set_sha256=sha, watermark="FIXTURE:paired_x500_t13:" + sha[:12])
    profile = directory / "profile.yaml"
    profile.write_text(yaml.safe_dump({"pregme_control": {"ros__parameters": cfg}}))
    return dict(
        world=digest(world),
        x500=digest(overlay / "x500/model.sdf"),
        base=digest(plant),
        profile=digest(profile),
    )
