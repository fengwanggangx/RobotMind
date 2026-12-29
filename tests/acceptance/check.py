"""M6 offline checks. Run from the source root through CTest."""
from collections import Counter
from pathlib import Path
import copy
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, sort_keys=True, indent=2) + "\n", encoding="utf8")


def lines(path, data):
    path.write_text("".join(json.dumps(x, sort_keys=True) + "\n" for x in data), encoding="utf8")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def compare(a, b, path="$"):
    require(type(a) is type(b), path + " type")
    if isinstance(a, dict):
        require(a.keys() == b.keys(), f"{path} fields {a.keys() ^ b.keys()}")
        for k in sorted(a):
            compare(a[k], b[k], path + "." + k)
    elif isinstance(a, list):
        for i, (x, y) in enumerate(zip(a, b)):
            compare(x, y, f"{path}[{i}]")
        require(len(a) == len(b), f"{path} length {len(a)} vs {len(b)}")
    else:
        require(a == b, f"{path} {a!r} vs {b!r}")


def normalize(events):
    ids = {}
    return [dict(e, session_id=ids.setdefault(e["session_id"], len(ids))) for e in events]


def audit(events, snap):
    gates, started, proofs, retired = {}, {}, set(), set()
    now = -1
    for seq, e in enumerate(events, 1):
        require(e["seq"] == seq and e["time_ms"] >= now, f"sequence {seq}")
        now = e["time_ms"]
        op, p, cid = e["event_type"], e["payload"], e["command_id"]
        step = (e["step_id"], e["attempt_id"])
        if op == "PLAN_RETIRED":
            retired.add(e["plan_id"])
        if op == "GATE" and p["decision"] == "ALLOW":
            require(cid not in gates and p["lease"], f"gate {seq}")
            gates[cid] = e
        if op == "START":
            require(cid in gates and cid not in started and e["plan_id"] not in retired, f"start {seq}")
            gate = gates[cid]
            require(all(e[k] == gate[k] for k in ("session_id", "epoch", "task_id", "step_id", "attempt_id", "plan_id"))
                    and gate["payload"]["instance"] == p["provider"], f"scope {seq}")
            started[cid] = e
        if op == "VERIFY" and p["status"] == "VERIFIED":
            proofs.add(step)
        if op == "SUCCEEDED":
            require(step in proofs, f"proof {seq}")
    calls = snap["calls"]
    compare(list(started), [c["command_id"] for c in calls], "endpoint")
    for c, e in zip(calls, started.values()):
        p = e["payload"]
        require(c["time_ms"] == e["time_ms"] < c["deadline"] == int(p["deadline"])
                and c["leases"] and all(c["time_ms"] < x[1] for x in c["leases"])
                and c["operation"] == p["operation"] and c["step"] == e["step_id"]
                and c["provider"] == p["provider"].split("@")[0], f"endpoint {e['seq']}")
    end = events[-1]
    state = snap["state"]
    if state == "BLOCKED":
        require(snap["isolated"] and snap["stops"] and snap["carry"] == "UNCERTAIN", "isolation")
    else:
        require(not snap["owners"] and not snap["isolated"] and not snap["carry"], "resource leak")
        require(end["event_type"] == "TASK_TERMINAL", "terminal")
    require(end["payload"]["state"] == state and end["payload"]["reason"] == snap["reason"], "outcome")
    if state == "SUCCEEDED":
        require(snap["goal"] and snap["clauses"] == [True]*5, "goal")
        require(sum(k.startswith("fact/") for k in end["payload"]) >= 5, "goal evidence")
    return Counter(c["operation"] for c in calls)


def run_probe(folder, name, robot="C", item="box", cwd=None):
    folder.mkdir(parents=True, exist_ok=True)
    p = subprocess.run([runner, name, "robot_"+robot.lower(), item], cwd=cwd, capture_output=True, timeout=60)
    (folder/"raw.log").write_bytes(p.stdout)
    (folder/"snapshot.json").write_bytes(p.stderr)
    require(not p.returncode, str(p.stderr[:500]))
    if name in ("switch", "invalid"):
        if name == "invalid":
            require(len(p.stdout.splitlines()) == 6 and all(row.split()[-2].endswith(row.split()[-1])
                    for row in p.stdout.splitlines()), "invalid path")
        return p.stdout.decode()
    snap = json.loads(p.stderr)
    events = [json.loads(x) for x in p.stdout.splitlines()]
    lines(folder/"events.jsonl", events)
    lines(folder/"calls.jsonl", snap["calls"])
    lines(folder/"injections.jsonl", snap["faults"])
    write(folder/"inputs.json", dict(body=robot, item=item, variant=name, request=snap["request"]))
    counts = audit(events, snap)
    write(folder/"counts.json", counts)
    return [normalize(events), snap]


def pair(name, robot="C", item="box", cwd=None):
    runs = [run_probe(root/name/f"round-{i}", name, robot, item, cwd) for i in (1, 2)]
    compare(*runs, name)
    return runs[0]


def matrix():
    fixture = read("plan/RobotMind-scenarios.json")
    rows, total = {}, Counter()
    for robot in "ABCD":
        for item in ("bottle", "plate", "box", "heavy"):
            key = robot+"."+item
            expect = fixture["expected"][robot][item]
            events, snap = pair(key, robot, item)
            counts = Counter(c["operation"] for c in snap["calls"])
            total.update(counts)
            rows[key] = [snap["state"], snap["reason"], snap["methods"], counts]
            if expect in ("jaw", "cup"):
                tool = fixture["tools"][expect]
                compare(snap["methods"], [tool["pick"], tool["place"]], key)
                require(snap["state"] == "SUCCEEDED", key)
                physical = {"arm.move": 6}
                physical.update({"jaw.open": 2, "jaw.close": 1} if expect == "jaw"
                                else {"vacuum.on": 1, "vacuum.off": 1})
                compare({k:v for k,v in counts.items() if k.startswith(("arm.", "vacuum.", "jaw."))}, physical, key)
            else:
                require(snap["state"] == "FAILED" and snap["reason"] == expect and not counts, key)
    require(len(rows) == 16 and sum(total.values()) == 236 and total["camera.capture"] == 88
            and sum(r[0]=="SUCCEEDED" for r in rows.values()) == 7, str(total))
    write(root/"matrix.json", rows)


def special(case):
    if case == "T19":
        pair("switch")
    if case == "T24":
        pair("invalid")
    if case in ("T15", "T23"):
        events, s = pair("before")
        pick = [e for e in events if e["step_id"] == "s1"]
        stages = [e for e in pick if e["event_type"] in ("BIND","RECHECK","START")]
        compare([e["event_type"] for e in stages[:5]],
                ["BIND","RECHECK","BIND","RECHECK","START"], "T15/order")
        require(stages[1]["payload"]["status"] != "VALID"
                and stages[3]["payload"]["status"] == "VALID"
                and stages[0]["payload"]["registry"] != stages[2]["payload"]["registry"]
                and any(e["event_type"] == "PLAN_PUBLISHED" and "JawPick" in e["payload"]["detail"]
                        for e in events), "T15/original proposal")
        require(s["methods"] == ["VacuumPick", "VacuumPlace"] and s["state"] == "SUCCEEDED"
                and events[-1]["payload"]["replans"] == "0"
                and not any(c["operation"].startswith("jaw.") for c in s["calls"]), "rebind")
    if case in ("T16", "T23"):
        events, s = pair("lost")
        require(s["reason"] == "DEVICE_LOST" and s["state"] == "BLOCKED"
                and s["faults"] == [["lift", "disconnect", 1, True]]
                and not any(c["operation"].startswith("vacuum.") for c in s["calls"]), "disconnect")
    if case == "T23":
        for name in ("normal", "locate", "supplement", "replan"):
            events, s = pair(name)
            require(s["state"] == "SUCCEEDED", name)
            if name == "supplement":
                require(not any(c["operation"]=="arm.move" for c in s["calls"]), name)
            if name == "locate":
                require(s["methods"][0] == "VisualLocate", name)
            if name == "replan":
                compare([e["event_type"] for e in events if e["event_type"] in
                         ("PLAN_PUBLISHED","PLAN_RETIRED","REPLAN_STARTED")],
                        ["PLAN_PUBLISHED","PLAN_RETIRED","REPLAN_STARTED","PLAN_PUBLISHED"])
                require(all(e["plan_id"] == 2 for e in events if e["event_type"]=="START"), name)


def extension():
    for name in ("alternate", "reverse"):
        _, s = pair(name, "A")
        require(s["state"] == "SUCCEEDED" and [c["provider"] for c in s["calls"]
                if c["operation"].startswith("jaw.")] == ["alternate_jaw"]*3, name)
    _, s = pair("split", "A")
    require(s["reason"] == "TOOL_MISMATCH" and not s["calls"], "split")
    _, s = pair("plate-before", "A", "plate")
    require(s["reason"] == "UNSUITABLE" and not s["calls"], "plate-before")
    _, s = pair("plate-after", "C", "plate")
    compare(s["methods"], ["VacuumPick", "VacuumPlace"])
    with tempfile.TemporaryDirectory(dir=build) as tmp:
        tmp = Path(tmp)
        shutil.copytree("configs", tmp/"configs")
        shutil.copytree("plan/V0.0.1", tmp/"plan/V0.0.1")
        shutil.copy("plan/RobotMind-scenarios.json", tmp/"plan")
        cfg = tmp/"configs/strategies.json"
        catalog = read(cfg)
        for method in catalog["strategies"]:
            if method["id"].startswith("Vacuum"):
                method["method_template"] = method["id"]
                method["id"] = method["id"].replace("Vacuum", "Pad")
                if "release_strategy" in method:
                    method["release_strategy"]["id"] = "PadPlace"
        cfg.write_text(json.dumps(catalog), encoding="utf8")
        write(root/"strategies.json", read(cfg))
        _, s = pair("renamed", "C", "plate", tmp)
        compare(s["methods"], ["PadPick", "PadPlace"])
        require(s["state"] == "SUCCEEDED", "new methods")
        _, s = pair("cost", cwd=tmp)
        compare(s["methods"], ["JawPick", "JawPlace"])


def dependencies(graph, origins):
    for start in origins:
        queue, seen = [[start]], {start}
        for chain in queue:
            for dep in graph.get(chain[-1], []):
                require(not dep.startswith(("include/robotmind/adapters/", "src/adapters/", "tests/", "examples/")),
                        "dependency " + " -> ".join(chain + [dep]))
                if dep not in seen:
                    seen.add(dep)
                    queue.append(chain + [dep])


def architecture(ninja):
    graph, origins = {}, []
    for base in ("src", "include/robotmind"):
        for file in sorted(Path(base).rglob("*")):
            if file.suffix not in (".cpp", ".h"):
                continue
            name = file.as_posix()
            code = file.read_text(encoding="utf8")
            layer = file.relative_to(base).parts[0]
            if layer in ("planning","runtime","execution","safety","skill","strategy","domain","ports","condition"):
                origins.append(name)
                require(not re.search(r'RobotMind-scenarios|SimWorld|"robot_[abcd]"|robotmind/(device|provider)/', code), name)
            graph[name] = []
            for inc in re.findall(r'^\s*#\s*include\s*[<"]([^">]+)', code, re.M):
                for directory in (file.parent, Path("include")):
                    candidate = directory/inc
                    if candidate.is_file():
                        graph[name].append(candidate.resolve().relative_to(Path.cwd()).as_posix())
                        break
    write(root/"dependencies.json", graph)
    dependencies(graph, origins)
    links = re.findall(r"target_link_libraries\((robotmind(?:_planning)?\s+[^)]+)\)", Path("CMakeLists.txt").read_text(encoding="utf8"))
    require(links and all("demo" not in line and "Tests" not in line for line in links), "links")
    raw = subprocess.check_output([ninja, "-C", build, "-t", "deps"])
    (root/"dependencies.log").write_bytes(raw)
    require(b"runtime.h" in raw and b"planner.h" in raw and b"VALID" in raw, "missing Ninja dependencies")


def selfcheck():
    events, snap = pair("control")
    def rejects(rule, fun, *args):
        try:
            fun(*args)
        except ValueError as err:
            require(rule in str(err), str(err))
            return
        raise ValueError("missed " + rule)
    for kind, rule in (("GATE","start"), ("VERIFY","proof"), ("START","endpoint")):
        corrupt = copy.deepcopy(events)
        for row in corrupt:
            if row["event_type"] == kind:
                row["event_type"] = "REMOVED"
        rejects(rule, audit, corrupt, snap)
    changed = copy.deepcopy(events)
    changed[-1]["payload"]["fact/Stable/delivery"] = "999"
    rejects("fact/Stable", compare, events, changed)
    changed = copy.deepcopy(events)
    changed[0], changed[1] = changed[1], changed[0]
    rejects("sequence", audit, changed, snap)
    rejects("terminal", audit, events[:-1], snap)
    rejects("resource", audit, events, dict(snap, owners=1))
    rejects("dependency", dependencies, {"a":["b"], "b":["src/adapters/sim/world.cpp"]}, ["a"])
    compare(events, normalize([dict(e, session_id=55) for e in events]))
    rejects("session_id", compare, events, normalize([dict(events[0], session_id=2)] + events[1:]))


def legacy(case, ctest):
    mapping = read("tests/acceptance/cases.json")
    tests = json.loads(subprocess.check_output([ctest, "--test-dir", build, "--show-only=json-v1"]))["tests"]
    commands = {t["name"]: t["command"] for t in tests if "command" in t}
    for test in mapping[case]:
        require(not test.startswith("m6_"), "recursive case")
        for i in (1,2):
            p = subprocess.run(commands[test], capture_output=True, timeout=60)
            write(root/test/f"round-{i}.json", dict(exit=p.returncode, stdout=p.stdout.decode(),
                                                    stderr=p.stderr.decode(errors="replace")))
            require(not p.returncode and b"PASS " in p.stdout, f"{test} {p.stderr!r}")
        compare(read(root/test/"round-1.json"), read(root/test/"round-2.json"), test)
    special(case)
    return mapping[case]


if __name__ == "__main__":
    directory, case, ctest, ninja = sys.argv[1:]
    build = Path(directory)
    runner = build/("ScenarioRunner.exe" if sys.platform=="win32" else "ScenarioRunner")
    root = build/"m6"/case
    root.mkdir(parents=True, exist_ok=True)
    status = root/"checks.json"
    write(status, {"status":"ERROR"})
    if case == "architecture":
        architecture(ninja)
    elif case == "matrix":
        matrix()
    elif case == "extension":
        extension()
    elif case == "selfcheck":
        selfcheck()
    else:
        legacy(case, ctest)
    write(status, {"status":"PASS", "case":case, "tests":read("tests/acceptance/cases.json").get(case, [])})
