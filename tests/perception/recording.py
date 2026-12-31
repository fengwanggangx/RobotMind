"""Generate a self-contained W2 recording. Only numbered raw files enter the replay directory."""
import hashlib
import json
from pathlib import Path
import sys

from w0.fixtures import ROOT, render

DEFAULT = ("A", "B", "absent", "wrong", "duplicate", "invalid_depth", "occluded", "A")


def digest(data):
    return hashlib.sha256(data).hexdigest()


def encode(value):
    return (json.dumps(value, sort_keys=True) + "\n").encode()


def generate(target, names=DEFAULT):
    spec = json.loads((ROOT / "fixtures.json").read_bytes())
    hashes = json.loads((ROOT / "w0/frames.json").read_bytes())
    target.mkdir(parents=True, exist_ok=False)
    calibration = encode(spec["calibration"])
    (target / "calibration.json").write_bytes(calibration)
    origin = 10000
    manifest = dict(schema_version=1, origin_ms=origin,
                    calibration_sha256=digest(calibration), frames=[])
    for i, name in enumerate(names):
        files = render(spec, spec["frames"][name])
        sample = origin + 5 + 100 * i
        frame = dict(sequence=101 + i, sample_ms=sample, receive_ms=sample + 5)
        for channel, suffix in (("color", "ppm"), ("depth", "pgm")):
            key = channel + "." + suffix
            data = files[key]
            if digest(data) != hashes[name][key] or digest(calibration) != hashes[name]["calibration.json"]:
                raise ValueError("W0 fixture digest mismatch: " + name)
            frame[channel] = f"{i:04}.{suffix}"
            frame[channel + "_sha256"] = digest(data)
            (target / frame[channel]).write_bytes(data)
        manifest["frames"].append(frame)
    (target / "manifest.json").write_bytes(encode(manifest))
    return manifest


if __name__ == "__main__":
    result = generate(Path(sys.argv[1]), sys.argv[2:] or DEFAULT)
    print("Recorded", len(result["frames"]), "synthetic frames")
