"""Validate full V0.2 JUnit first, then run the unchanged V0.1 freeze on its subset."""
from collections import Counter
import json
from pathlib import Path
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

from check_locate import check_rejection
from check_closure import REASONS, validate
from recording import generate
from w0.compare import HERE, SCENARIOS, check_inventory, compare, digest, normalize, read, require, summarize, write


def select_baseline(tree, baseline, added):
    root = tree.getroot()
    tests = root.findall("testcase")
    names = [test.get("name", "") for test in tests]
    counts = Counter(names)
    expected = set(baseline + added)
    missing = sorted(expected - counts.keys())
    extra = sorted(counts.keys() - expected)
    duplicate = sorted(name for name, n in counts.items() if n > 1)
    require(not (missing or extra or duplicate),
            f"JUnit missing={missing} unexpected={extra} duplicate={duplicate}")
    require(root.tag == "testsuite" and len(tests) == int(root.get("tests")), "suite size")
    for field in ("failures", "errors", "disabled", "skipped"):
        require(int(root.get(field, 0)) == 0, field)
    for test in tests:
        name = test.get("name")
        require(test.get("status") == "run", f"{name} not run")
        for tag in ("skipped", "error", "failure"):
            require(test.find(tag) is None, f"{name} {tag}")
        if name in added:
            root.remove(test)
    root.set("tests", str(len(baseline)))
    root.attrib.pop("time", None)  # Wall time belongs to the unfiltered run.
    return names


def prepare(build, dest, baseline, added):
    dest.mkdir(parents=True)
    shutil.copyfile(build / "results.xml", dest / "full.xml")
    tree = ET.parse(dest / "full.xml")
    names = select_baseline(tree, baseline, added)
    write(dest / "selection.json", dict(all=names, selected=baseline, additional=added))
    tree.write(dest / "results.xml", encoding="utf-8", xml_declaration=True)
    for name in ("CMakeCache.txt", "build.ninja", "Testing/Temporary/LastTest.log"):
        (dest / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(build / name, dest / name)
    for name in ("m6", "perception"):
        shutil.copytree(build / name, dest / name)


def check_replay(directory, manifest):
    required = {
        "v02_04": ["camera.capture 1.0", "age 599", "age 600", "age 601", "clock rollback", "observe before reply"],
        "v02_05": ["future", "rollback", "unaligned", "calibration_digest", "color_truncated",
                   "depth_truncated", "color_digest_mismatch", "depth_digest_mismatch"],
        "v02_06": ["swapped frame", "changed sample", "object argument", "single consumption", "out of order"],
        "v02_08": ["session", "epoch", "capture generation", "recognizer generation", "revoke in flight",
                   "cancel cached frame", "observe timeout releases frame", "timeout cannot turn into success"],
    }
    observed = {}
    for mode in ("Debug", "Release"):
        for i in (1, 2):
            for case, checks in required.items():
                path = directory / mode / "perception" / case / f"round-{i}.json"
                report = read(path)
                compare(report, observed.setdefault(case, report), str(path))
                if case == "v02_05":
                    require(len(report) == 27 and set(checks) <= report.keys() and all(report.values()), str(path))
                else:
                    require(all("PASS " + item in report["checks"] for item in checks), str(path))
    clock = observed["v02_04"]
    expected = []
    for i, row in enumerate(manifest["frames"]):
        offset = 1000 - manifest["origin_ms"]
        expected.append(dict(command=2*i+1, sequence=row["sequence"], sample_ms=row["sample_ms"] + offset,
                             receive_ms=row["receive_ms"] + offset, reply_ms=row["receive_ms"] + offset,
                             color_sha256=row["color_sha256"], depth_sha256=row["depth_sha256"],
                             calibration_sha256=manifest["calibration_sha256"]))
    compare(clock["frames"], expected, "recording")
    compare(clock["irregular"][1], [2064, 2112, 2112], "delayed frame")
    compare(observed["v02_08"]["faults"], dict(reject="LOCAL_REJECTION", drop="CAPTURE_TIMEOUT",
            disconnect="DEVICE_LOST", corrupt="INVALID_PAYLOAD"), "injection")
    return dict(cases=list(required), frames=len(expected), malformed=len(observed["v02_05"]))


def check_closure(directory):
    cases = ("marker_accuracy", "closure_contract", "v02_02", "v02_03", "v02_10")
    observed = {}
    for mode in ("Debug", "Release"):
        for i in (1, 2):
            for case in cases:
                path = directory / mode / "perception" / case / f"round-{i}.json"
                raw = read(path)
                data = normalize(raw)
                compare(data, observed.setdefault(case, data), str(path))
    spec = read(HERE.parent / "expected.json")
    positions = observed["v02_02"]
    validate(positions["sim"], spec, ["A"], None)
    require("translation" in positions["oracle"]["rejected"], "oracle negative control")
    scenarios = {"A": ["A"], "B": ["B"], "absent": ["absent"]*3}
    failures = {k: [k]*3 for k in REASONS}
    failures.update(recovery=["occluded", "A"], late_recovery=["wrong", "duplicate", "B"])
    for group, examples in ((positions, scenarios), (observed["v02_03"], failures)):
        for key, names in examples.items():
            entry = group[key]
            error = validate(entry["result"], spec, names, entry["manifest"])
            compare(error, entry["error"], key)
            for name, row in zip(names, entry["manifest"]["frames"]):
                hashes = read(HERE / "frames.json")[name]
                compare(row["color_sha256"], hashes["color.ppm"], key)
                compare(row["depth_sha256"], hashes["depth.pgm"], key)
                compare(entry["manifest"]["calibration_sha256"], hashes["calibration.json"], key)
    checks = observed["closure_contract"]["checks"]
    require(len(checks) == 23, "contract evidence")
    for group in ("gate", "ingest", "review"):
        for age in (599, 600, 601):
            prefix = f"PASS {group}_{age} " + ("SUCCEEDED " if age == 599 else "FAILED ")
            require(any(line.startswith(prefix) for line in checks), prefix)
    compare(sorted(observed["v02_10"]), ["deliver", "device_command", "frame_path", "widen_scope"])
    return dict(cases=list(cases), positions={k: positions[k]["error"] for k in ("A", "B")},
                separation_m=observed["marker_accuracy"]["separation_m"], contracts=len(checks))


def check_scenarios(directory):
    reference = read(HERE / "reference.json")
    observed = {}
    for mode in ("Debug", "Release"):
        for i in (1, 2):
            for name in SCENARIOS + ["D.reject"]:
                group = "m6" if "/" in name else "perception"
                folder = directory / mode / group / name / f"round-{i}"
                raw = [json.loads(line) for line in (folder / "raw.log").read_bytes().splitlines()]
                if name == "D.reject":
                    pair = normalize(raw)
                    compare(check_rejection(raw), read(folder / "observed.json"), str(folder))
                else:
                    pair = normalize(raw, read(folder / "snapshot.json"))
                    summary = summarize(*pair)
                    compare(summary, reference[name], str(folder))
                    if name == "D.locate":
                        compare(summary, read(folder / "observed.json"), str(folder))
                compare(pair, observed.setdefault(name, pair), str(folder))


def verify(debug, release, output):
    check_inventory()
    inventory = read(HERE.parent / "cases.json")
    cases = inventory["offline"]
    baseline = read(HERE / "tests.json")
    added = inventory["component_tests"] + [case["ctest"] for case in cases.values() if case.get("implemented")]
    require(len(set(added)) == len(added) and set(added).isdisjoint(baseline), "additional tests")
    require(len(set(baseline)) == len(baseline) == 173 and added, "test inventory")
    output.mkdir(parents=True, exist_ok=False)
    for mode, build in (("Debug", debug), ("Release", release)):
        prepare(build, output / mode, baseline, added)
    check_scenarios(output)
    replay = check_replay(output, generate(output / "recording"))
    closure = check_closure(output)
    for script, target in (("freeze", "report"), ("verify_freeze", "controls")):
        subprocess.run([sys.executable, "-B", f"tests/acceptance/{script}.py",
                        output / "Debug", output / "Release", output / target], check=True)
    write(output / "summary.json", dict(result="PASS", baseline=len(baseline), additional=added,
                                         w0=SCENARIOS, rejection="D.reject", replay=replay,
                                         closure=closure, rounds_per_mode=2))
    files = sorted(path for path in output.rglob("*") if path.is_file())
    (output / "SHA256SUMS").write_text("".join(
        digest(path) + "  " + path.relative_to(output).as_posix() + "\n" for path in files), encoding="utf8")
    print("PASS V0.2", len(baseline), "+", len(added), "per configuration")


if __name__ == "__main__":
    verify(*(Path(arg).resolve() for arg in sys.argv[1:]))
