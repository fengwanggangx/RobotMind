"""Exercise W2 with answer-free numbered recordings, including isolated corruptions."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

from recording import digest, encode, generate
from w0.compare import compare, require, write


def run(binary, manifest, *args):
    return subprocess.run([binary, manifest, *args], capture_output=True, timeout=20)


def malformed(binary, root):
    generate(root, ["A", "B"])
    source = root / "manifest.json"
    calibration = root / "calibration.json"
    original = {file: file.read_bytes() for file in root.iterdir()}
    results = {}

    def reject(name, path, cfg=None, row=None, payload=None, field=None, start="0"):
        for file, data in original.items():
            file.write_bytes(data)
        data = json.loads(original[source])
        first = data["frames"][0]
        if cfg:
            profile = json.loads(original[calibration])
            cfg(profile)
            calibration.write_bytes(encode(profile))
            data["calibration_sha256"] = digest(calibration.read_bytes())
        if row:
            row(data["frames"])
        if payload:
            file = root / first[field]
            file.write_bytes(payload(original[file]))
        source.write_bytes(encode(data))
        result = run(binary, source, start)
        message = result.stderr.decode().strip()
        require(result.returncode == 1 and not result.stdout and path in message, f"{name}: {message}")
        results[name] = message

    reject("camera", "calibration.camera", cfg=lambda c: c.update(camera="other"))
    reject("format", "calibration.color", cfg=lambda c: c.update(color="BGR"))
    reject("calibration", "calibration.revision", cfg=lambda c: c.update(revision=2))
    reject("missing_transform", "calibration.table_from_camera", cfg=lambda c: c.pop("table_from_camera"))
    reject("depth_unit", "calibration.depth_scale_m", cfg=lambda c: c.update(depth_scale_m=1))
    reject("quaternion", "xyzw", cfg=lambda c: c["marker_from_object"].update(xyzw=[0] * 4))
    reject("nonfinite", "INVALID_CONFIG", cfg=lambda c: c.update(fx=float("inf")))
    reject("intrinsics", "calibration.fx", cfg=lambda c: c.update(fx=0))
    reject("alignment", "calibration.alignment", cfg=lambda c: c.update(alignment="unknown"))
    reject("oversize", "calibration.size_px", cfg=lambda c: c.update(size_px=[9999999, 9999999]))
    reject("directory_escape", "$.frames[0].color", row=lambda f: f[0].update(color="../outside.ppm"))
    reject("unknown_answer", "$.frames[0].expected", row=lambda f: f[0].update(expected="forbidden"))
    reject("future", "$.frames[0].sample_ms", row=lambda f: f[0].update(sample_ms=10011))
    reject("rollback", "$.frames[1].sample_ms", row=lambda f: f[1].update(sample_ms=10004))
    reject("receive_rollback", "$.frames[1].receive_ms", row=lambda f: f[0].update(receive_ms=10200))
    reject("unaligned", "$.frames[0].sample_ms", row=lambda f: f[0].update(sample_ms=9999))
    reject("sequence", "$.frames[1].sequence", row=lambda f: f[1].update(sequence=101))
    reject("overflow", "$.frames[0].receive_ms", start=str(2**63 - 4))
    for field in ("color", "depth"):
        path = "$.frames[0]." + field
        reject(field + "_truncated", path, field=field, payload=lambda b: b[:-1])
        reject(field + "_header", "INVALID_PAYLOAD", field=field, payload=lambda b: b"P9" + b[2:])
        reject(field + "_digest_mismatch", path + "_sha256", field=field,
               payload=lambda b: b[:-1] + bytes([b[-1] ^ 1]))
        reject(field + "_extra", "INVALID_SIZE", field=field, payload=lambda b: b + b"x")
    calibration.write_bytes(original[calibration] + b" ")
    source.write_bytes(original[source])
    result = run(binary, source, "0")
    message = result.stderr.decode().strip()
    require(result.returncode == 1 and not result.stdout and "DIGEST_MISMATCH $.calibration_sha256" in message, message)
    results["calibration_digest"] = message
    return results


def check(output, case, replay, tests):
    first = None
    for i in (1, 2):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "recording"
            if case == "v02_05":
                report = malformed(replay, root)
            else:
                data = generate(root)
                path = root / "manifest.json"
                p = run(tests, path, case)
                require(not p.returncode, str((p.stdout + p.stderr)[-1000:]))
                checks = p.stdout.decode().splitlines()
                require(checks and all(line.startswith("PASS ") for line in checks), case)
                report = dict(checks=checks)
                if case == "v02_04":
                    p = run(replay, path, "1000")
                    require(not p.returncode, str(p.stderr))
                    rows = [json.loads(line) for line in p.stdout.splitlines()]
                    expected = []
                    for k, frame in enumerate(data["frames"]):
                        at = frame["sample_ms"] - data["origin_ms"] + 1000
                        received = at + frame["receive_ms"] - frame["sample_ms"]
                        expected.append(dict(command=2*k + 1, sequence=frame["sequence"], sample_ms=at,
                                             receive_ms=received, reply_ms=received, color_sha256=frame["color_sha256"],
                                             depth_sha256=frame["depth_sha256"], calibration_sha256=data["calibration_sha256"]))
                    compare(rows, expected, "recording")
                    report["frames"] = rows
                    data["frames"][1].update(sample_ms=10064, receive_ms=10081)
                    path.write_bytes(encode(data))
                    p = run(replay, path, "2000", "delay", "102", "31")
                    require(not p.returncode, str(p.stderr))
                    times = [[r["sample_ms"], r["receive_ms"], r["reply_ms"]]
                             for r in map(json.loads, p.stdout.splitlines())]
                    compare(times, [[2005, 2010, 2010], [2064, 2112, 2112]] +
                            [[2005+100*k, 2010+100*k, 2010+100*k] for k in range(2, 8)], "irregular")
                    report["irregular"] = times
                if case == "v02_08":
                    report["faults"] = {}
                    for fault, reason in (("reject", "LOCAL_REJECTION"), ("drop", "CAPTURE_TIMEOUT"),
                                          ("disconnect", "DEVICE_LOST"), ("corrupt", "INVALID_PAYLOAD")):
                        p = run(replay, path, "1000", fault, "102")
                        lines = p.stdout.splitlines()
                        require(p.returncode == 1 and p.stderr.decode().startswith(reason)
                                and len(lines) == 1 and json.loads(lines[0])["sequence"] == 101, fault)
                        report["faults"][fault] = reason
                    p = run(replay, path, "1000", "drop", "999")
                    require(p.returncode == 1 and not p.stdout and b"INVALID_CONFIG" in p.stderr, "fault target")
        write(output / case / f"round-{i}.json", report)
        if first is None:
            first = report
        else:
            compare(first, report, case)
    print("PASS", case, "x 2")


if __name__ == "__main__":
    check(Path(sys.argv[1]), *sys.argv[2:])
