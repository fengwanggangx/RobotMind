"""Compare detector output with a separate oracle. No expected data enters the probe."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

from recording import DEFAULT, digest, encode, generate
from w0.fixtures import render
from w0.compare import HERE, compare, read, require, write


def accuracy(pose, expected, spec):
    xyz = pose["xyz_m"]
    q = pose["xyzw"]
    require(len(xyz) == 3 and len(q) == 4 and abs(math.hypot(*q) - 1) < 1e-8, "pose dimensions")
    position = math.dist(xyz, expected["xyz_m"])
    dot = sum(x*y for x, y in zip(q, expected["xyzw"]))
    angle = 2 * math.acos(min(1, abs(dot)))
    require(math.isfinite(dot) and position <= spec["position_error_m_max"], f"translation {position}")
    require(angle <= spec["rotation_error_rad_max"], f"angle {angle}")
    return dict(position_m=position, rotation_rad=angle)


def geometry(root, binary, spec):
    # Synthetic plane with a measured depth gradient, and an off-plane outlier.
    data = generate(root, ["A"]*4)
    fixture = read(HERE.parent / "fixtures.json")
    tile = fixture["tiles"]["left"]
    theta = 0.1
    for k, row in enumerate(data["frames"]):
        if k < 2:
            tile["quarter_turns_ccw"] = k + 2
            pixels = render(fixture, fixture["frames"]["A"])["color.ppm"]
            field = "color"
        else:
            field = "depth"
            pixels = bytearray((root / row[field]).read_bytes())
            offset = len(pixels) - 320*240*2
            for y in range(96, 144):
                z = round(800 / (1 - math.tan(theta)*(y-119.5)/400))
                start = offset + (y*320 + 96)*2
                pixels[start:start+96] = z.to_bytes(2, "big")*48
            if k == 3:
                pos = offset + (100*320 + 100)*2
                pixels[pos:pos+2] = (880).to_bytes(2, "big")
        (root / row[field]).write_bytes(pixels)
        row[field + "_sha256"] = digest(pixels)
    path = root / "manifest.json"
    path.write_bytes(encode(data))
    rows = subprocess.check_output([binary, path], timeout=30).decode().splitlines()
    require(len(rows) == 4 and rows[-1] == "REGISTRATION_ERROR", "off-plane rejection")
    expected = [
        dict(xyz_m=[0.26, 0, 0.1], xyzw=[0, 0, 1, 0]),
        dict(xyz_m=[0.27, -0.01, 0.1], xyzw=[0, 0, -math.sqrt(0.5), math.sqrt(0.5)]),
        dict(xyz_m=[0.28, 0.1*math.sin(theta), 0.2-0.1*math.cos(theta)],
             xyzw=[math.sin(theta/2), 0, 0, math.cos(theta/2)])]
    result = {"outlier": rows[-1]}
    for label, line, reference in zip(("180", "270", "tilt"), rows, expected):
        require(line.startswith("table 1 "), line)
        values = list(map(float, line.split()[2:]))
        pose = dict(xyz_m=values[:3], xyzw=values[3:])
        result[label] = dict(pose=pose, error=accuracy(pose, reference, spec))
    return result


def check(output, binary):
    spec = read(HERE.parent / "expected.json")
    reasons = dict(zip(spec["no_pose"], ["NO_MARKER", "WRONG_MARKER", "AMBIGUOUS_MARKER",
                                         "INVALID_DEPTH", "PARTIAL_MARKER"]))
    first = None
    for n in (1, 2):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "clip"
            generate(root)
            lines = subprocess.check_output([binary, root / "manifest.json"], timeout=30).decode().splitlines()
        require(len(lines) == len(DEFAULT), "missing frame")
        with tempfile.TemporaryDirectory() as tmp:
            report = {"geometry": geometry(Path(tmp) / "clip", binary, spec)}
        for name, line in zip(DEFAULT, lines):
            if name in reasons:
                compare(line, reasons[name], name)
                report[name] = line
                continue
            frame, rev, *values = line.split()
            require(frame == spec["frame"] and rev == "1", "frame or revision")
            data = list(map(float, values))
            pose = dict(xyz_m=data[:3], xyzw=data[3:])
            result = dict(pose=pose, error=accuracy(pose, spec["poses"][name], spec))
            compare(result, report.setdefault(name, result), "repeated detection")
        report["separation_m"] = math.dist(*(report[k]["pose"]["xyz_m"] for k in ("A", "B")))
        require(report["separation_m"] >= spec["min_separation_m"], "separation")
        write(output / "marker_accuracy" / f"round-{n}.json", report)
        if first is not None:
            compare(report, first)
        first = report
    print(json.dumps(report))


if __name__ == "__main__":
    check(Path(sys.argv[1]), sys.argv[2])
