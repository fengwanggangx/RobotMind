"""Check two rounds per configuration against the v0.1.0 behavior lock."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "acceptance"))
from check import compare, digest, normalize, read, require, write

HEAD = "ab8473a2b4d360245ddbb06be7050e9d7ce8db91"
SCENARIOS = ["D.locate", "matrix/D.bottle", "matrix/D.plate", "matrix/D.box",
             "matrix/D.heavy", "matrix/C.box", "T16/lost"]


def verify_archive(report):
    manifest = read(report / "manifest.json")
    require(manifest["head"] == HEAD and manifest["result"] == "PASS", "wrong freeze")
    compare(read(report / "comparisons.json"), [])
    compare(digest(report / "inputs.sha256"), manifest["candidate"], "candidate")
    for line in (report / "SHA256SUMS").read_text(encoding="utf8").splitlines():
        expected, path = line.split("  ", 1)
        compare(digest(report / path), expected, path)
    names = read(HERE / "tests.json")
    require(len(set(names)) == len(names) == 173, "invalid frozen test list")
    for mode in ("Debug", "Release"):
        compare(sorted(read(report / mode / "tests.json")), sorted(names), mode)
    controls = read(report.parent / "controls/results.json")
    compare({k: v["exit"] for k, v in controls.items()},
            dict(clean=0, rename=0, plan=1, world=1, lease=1, expired=1), "controls")


def check_inventory():
    cases = read(HERE.parent / "cases.json")
    fixtures = read(HERE.parent / cases["fixtures"])
    compare(sorted(cases["offline"]), [f"V02-{i:02}" for i in range(1, 13)])
    compare(sorted(cases["device"]), [f"V02-H{i}" for i in range(1, 4)])
    names = [case["ctest"] for case in cases["offline"].values()]
    require(len(set(names)) == len(names) and set(names).isdisjoint(read(HERE / "tests.json")),
            "duplicate test name")
    known = set().union(*(fixtures[k] for k in ("frames", "sequences", "controls", "pending")))
    for group in ("offline", "device"):
        for name, case in cases[group].items():
            require(case["fixtures"] and known.issuperset(case["fixtures"]), name + " fixtures")
            branches = case["branches"]
            require(branches and len(set(branches)) == len(branches), name + " branches")
    oracle = read(HERE.parent / "expected.json")
    compare(sorted(fixtures["frames"]), sorted(read(HERE / "frames.json")))
    compare(sorted(fixtures["frames"]), sorted(list(oracle["poses"]) + oracle["no_pose"]))


def locate(run, mode, folder):
    folder.mkdir(parents=True)
    result = subprocess.run([run / ("probe-" + mode) / "W0Locate.exe"],
                            cwd=run / "src", capture_output=True, timeout=60)
    (folder / "raw.log").write_bytes(result.stdout)
    (folder / "snapshot.json").write_bytes(result.stderr)
    require(result.returncode == 0, str(result.stderr[:500]))
    snap = json.loads(result.stderr)
    compare(snap["request"], read(run / "src/configs/task-locate.json"), "P07 request")
    compare([c["operation"] for c in snap["calls"]], ["camera.capture", "scene.observe"])
    compare([c["role"] for c in snap["calls"]], ["capture", "observe"])
    compare([s["channel"] for s in snap["sources"]], ["identity", "pose"])


def summarize(events, snap):
    data = json.dumps([events, snap], sort_keys=True, separators=(",", ":"))
    end = events[-1]
    item = dict(sha256=hashlib.sha256(data.encode()).hexdigest(), events=len(events),
                time_ms=end["time_ms"], state=end["payload"]["state"],
                reason=end["payload"]["reason"], starts=len(snap["calls"]),
                verified=[[e["seq"], e["time_ms"], int(e["payload"]["world"])]
                          for e in events if e["event_type"] == "VERIFY"
                          and e["payload"]["status"] == "VERIFIED"])
    if end["scenario"] == "D.locate":
        item.update(snap)
        item["fact_version"] = int(end["payload"]["fact/Located/"])
    else:
        item.update({k: snap[k] for k in ("methods", "owners", "isolated", "carry", "stops")})
    return item


def collect(run, output):
    output.mkdir(parents=True, exist_ok=False)
    first = {}
    for mode in ("Debug", "Release"):
        for i in (1, 2):
            for name in SCENARIOS:
                if name == "D.locate":
                    folder = output / mode / name / f"round-{i}"
                    locate(run, mode, folder)
                else:
                    folder = run / "report" / mode / "cases" / name / f"round-{i}"
                events = [json.loads(line) for line in (folder / "raw.log").read_bytes().splitlines()]
                pair = normalize(events, read(folder / "snapshot.json"))
                compare(pair, first.setdefault(name, pair), f"{mode}/{name}/{i}")
    rows = {name: summarize(*pair) for name, pair in first.items()}
    write(output / "observed.json", rows)
    return rows


if __name__ == "__main__":
    root, destination = [Path(p).resolve() for p in sys.argv[1:]]
    check_inventory()
    verify_archive(root / "report")
    compare(collect(root, destination), read(HERE / "reference.json"), "W0")
    print("PASS W0: 173 names, 7 scenarios x 2 rounds x 2 builds")
