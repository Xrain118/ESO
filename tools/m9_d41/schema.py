"""Generate bounded scalar copies from the exact installed .msg files."""
import hashlib
import json
import re
import sys
from pathlib import Path

TYPES = dict(bool="?", uint8="B", int8="b", uint16="H", uint32="I",
             uint64="Q", int64="q", float32="f", float64="d", string="s")
NAMES = """VehicleLocalPosition VehicleAttitude VehicleAngularVelocity VehicleStatus
ControlAllocatorStatus VehicleLocalPositionSetpoint VehicleThrustSetpoint
VehicleTorqueSetpoint TimesyncStatus PregmeStatus""".split()


def generate(px, status, out):
    code, schema = [], []
    for i, name in enumerate(NAMES):
        path = px / (name + ".msg") if i < 9 else status
        cls = "px4_msgs" if i < 9 else "eso_interfaces"
        code.append(f"inline void copy(Packet & p, const {cls}::msg::{name} & m) noexcept {{")
        fields = {}
        for line in path.read_text().splitlines():
            line = line.split("#")[0].strip()
            if not line or "=" in line:
                continue
            kind, key = line.split()
            t, n = re.fullmatch(r"(\w+)(?:\[(\d+)\])?", kind).groups()
            fields[key] = (n or "") + TYPES[t]
            code.append(f"  p.put(m.{key});")
        code.append("}")
        schema.append(dict(name=name, fields=fields, sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    layout = json.dumps(schema, indent=2)
    (out / "layout.json").write_text(layout)
    code.append('constexpr char layout_hash[] = "' + hashlib.sha256(layout.encode()).hexdigest() + '";')
    (out / "copy.inc").write_text("\n".join(code) + "\n")


if __name__ == "__main__":
    generate(*map(Path, sys.argv[1:]))
