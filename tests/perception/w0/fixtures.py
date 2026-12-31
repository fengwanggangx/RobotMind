"""Materialize the fixed W0 RGB-D inputs without reading pose expectations."""
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def render(spec, frame):
    cfg = spec["calibration"]
    width, height = cfg["size_px"]
    color = bytearray([220]) * (width * height * 3)
    depth = bytearray((1000).to_bytes(2, "big") * (width * height))
    change = frame.get("change")
    for tile in frame["tiles"]:
        placement = spec["tiles"][tile]
        z = placement["depth_mm"]
        marker = cfg["marker"]
        pattern = marker["rows_top_down"]
        size = round(marker["side_m"] * cfg["fx"] / (z * cfg["depth_scale_m"]))
        cell = size // len(pattern)
        left, top = [round(c - (size - 1) / 2) for c in placement["center_px"]]
        # A quarter turn of the image counterclockwise maps (row, col) to (N-1-col, row).
        if change == "wrong_id":
            pattern = ["000000", "010010", "001110", "010010", "011000", "000000"]
        for _ in range(placement["quarter_turns_ccw"]):
            pattern = list(zip(*pattern))[::-1]
        for y in range(size):
            for x in range(size):
                index = (top + y) * width + left + x
                level = 255 if pattern[y // cell][x // cell] == "1" else 0
                if change == "no_marker" or (change == "cover_half" and x < size // 2):
                    level = 180
                color[3 * index:3 * index + 3] = bytes([level]) * 3
                value = 0 if change == "zero_depth" else z
                depth[2 * index:2 * index + 2] = value.to_bytes(2, "big")
    return {
        "color.ppm": f"P6\n{width} {height}\n255\n".encode() + color,
        "depth.pgm": f"P5\n{width} {height}\n65535\n".encode() + depth,
    }


def generate(target):
    spec = json.loads((ROOT / "fixtures.json").read_bytes())
    target.mkdir(parents=True, exist_ok=False)
    hashes = {}
    for name, frame in spec["frames"].items():
        directory = target / name
        directory.mkdir()
        files = render(spec, frame)
        files["calibration.json"] = (json.dumps(spec["calibration"], sort_keys=True) + "\n").encode()
        hashes[name] = {}
        for filename, data in files.items():
            (directory / filename).write_bytes(data)
            hashes[name][filename] = hashlib.sha256(data).hexdigest()
    return hashes


if __name__ == "__main__":
    actual = generate(Path(sys.argv[1]))
    expected = json.loads((ROOT / "w0/frames.json").read_bytes())
    if actual != expected:
        raise ValueError("W0 frame or calibration digest mismatch")
    print("PASS W0 synthetic fixtures:", len(actual))
