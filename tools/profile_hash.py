"""Canonical SHA-256 and watermark calculation for PreGME runtime YAML profiles."""

import copy
import hashlib
import json
from pathlib import Path
import sys
import yaml


def compute_profile_hash(parameters: dict) -> tuple[str, str]:
    """Return (sha256, watermark) for a pregme_control ros__parameters dict."""
    cleaned = copy.deepcopy(parameters)
    fixture = cleaned.get("fixture")
    if not isinstance(fixture, dict) or not fixture.get("id") or fixture.get("id") == "none":
        raise ValueError("Profile does not declare a non-default fixture.id")
    fixture_id = fixture["id"]
    fixture.pop("parameter_set_sha256", None)
    fixture.pop("watermark", None)
    payload = json.dumps(cleaned, sort_keys=True, separators=(",", ":")).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()
    return digest, f"FIXTURE:{fixture_id}:{digest[:12]}"


def rehash_profile_file(path: Path, fixture_id: str | None = None) -> tuple[str, str]:
    """Recompute and write in-place the fixture SHA-256 and watermark of a YAML profile."""
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    params = document["pregme_control"]["ros__parameters"]
    if fixture_id is not None:
        params.setdefault("fixture", {})["id"] = fixture_id
    digest, watermark = compute_profile_hash(params)
    params["fixture"]["parameter_set_sha256"] = digest
    params["fixture"]["watermark"] = watermark
    path.write_text(yaml.safe_dump(document, sort_keys=False), encoding="utf-8")
    return digest, watermark


if __name__ == "__main__":
    target = Path(sys.argv[1])
    fid = sys.argv[2] if len(sys.argv) > 2 else None
    sha, mark = rehash_profile_file(target, fid)
    print(f"{sha} {mark}")
