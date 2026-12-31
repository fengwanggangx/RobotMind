"""M6 offline checks. Run from the source root through CTest."""
from collections import Counter
from pathlib import Path
import copy
import hashlib
import json
import os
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


def normalize(events, snap=None):
    # One bijection per experiment, shared by the event, evidence and endpoint streams.
    ids = {}

    def visit(value):
        if isinstance(value, list):
            return [visit(v) for v in value]
        if isinstance(value, dict):
            return {k: ids.setdefault(v, len(ids)) if k == "session_id" else visit(v)
                    for k, v in value.items()}
        return value

    return visit(events if snap is None else [events, snap])


def text_probe(name, raw):
    rows = [line.split() for line in raw.decode().splitlines()]
    if name == "switch":
        require(len(rows) == 3 and rows[0][1] == rows[1][1] and int(rows[0][1]) > 0, "switch session")
        rows[0][1] = rows[1][1] = "session"
        compare(rows[:2], [["robot_a", "session", "2"], ["robot_c", "session", "3"]], "switch epoch")
        require(rows[2][0] == "unchanged" and int(rows[2][1]) > 0 and rows[2][2:] == ["rejected_seq","900"], "switch revision")
    elif name == "restart":
        require(len(rows) == 1 and int(rows[0][0]) != int(rows[0][1]) and min(map(int,rows[0][:2])) > 0, "restart session")
        rows[0][:2] = ["previous","current"]
        require(rows[0][2] == "1" and int(rows[0][3]) > 0 and rows[0][4:] ==
                ["35","SCOPE_MISMATCH","STALE_BINDING","SUCCEEDED"], "restart isolation")
    else:
        compare(rows, [["INVALID_CONFIG",prefix+key,key,"calls=0"]
                       for key in ("command","device","unexpected") for prefix in ("$.","goal.parameters.")],
                "invalid path")
    return rows


SCOPE = ("session_id","epoch","task_id","plan_id","step_id","attempt_id")


def scope(record):
    return tuple(record[k] for k in SCOPE)


def check_evidence(proof, event, after=None):
    seq = event["seq"]
    now = event["time_ms"]
    require(proof["true"] and proof["time_ms"] == now and proof["versions"] and proof["sources"]
            and all(proof[k] == event[k] for k in ("session_id","epoch")), f"proof scope {seq}")
    sources = set()
    for ev in proof["sources"]:
        require(ev["source"] and ev["generation"] > 0 and ev["seq"] > 0 and not ev["reason"]
                and ev["sample"] <= now < ev["until"]
                and (after is None or after < ev["sample"]), f"evidence window {seq} {ev}")
        sources.add(ev["predicate"])
    for key, version in proof["versions"].items():
        require(version > 0 and key.split("/")[1] in sources, f"fact source {seq} {key}")


def check_lease(gate, call):
    expected = []
    for field in ("lease","carry"):
        if gate[field]:
            head, *tokens = gate[field].split()
            expected.append([int(head.split("/")[-1]),sorted(tokens)])
    observed = []
    for lease in call["leases"]:
        require(len(lease) >= 4 and len(lease) % 2 == 0, "lease format")
        observed.append([lease[1], sorted(f"{path}#{token}" for path,token in zip(lease[2::2],lease[3::2]))])
    compare(expected, observed, f"lease token command {call['command_id']}")


def audit(events, snap):
    gates, started, proofs, retired = {}, {}, {}, set()
    selected, ready, windows, submitted = set(), set(), {}, {}
    history = {scope(row):row for row in snap["proofs"]}
    require(len(history) == len(snap["proofs"]), "duplicate proof")
    now = -1
    for seq, e in enumerate(events, 1):
        require(e["seq"] == seq and e["time_ms"] >= now, f"sequence {seq}")
        require(all(e[k] == events[0][k] for k in ("session_id","epoch","task_id")), f"session scope {seq}")
        now = e["time_ms"]
        op, p, cid = e["event_type"], e["payload"], e["command_id"]
        step = scope(e)
        if op == "PLAN_RETIRED":
            retired.add(e["plan_id"])
        if op == "STEP_SUBMITTED":
            require(e["step_id"] not in submitted, f"duplicate step {seq}")
            submitted[e["step_id"]] = e["plan_id"]
        if op == "BIND":
            ready.discard(step)
            selected.discard(step)
            if p["status"] == "SELECTED":
                selected.add(step)
        if op == "RECHECK":
            ready.discard(step)
            if p["status"] == "VALID" and step in selected:
                ready.add(step)
        if op == "WINDOW":
            windows[step] = (int(p["after"]), int(p["deadline"]))
        if op == "GATE" and p["decision"] == "ALLOW":
            require(cid not in gates and p["lease"] and step in ready
                    and submitted.get(e["step_id"]) == e["plan_id"], f"gate {seq}")
            gates[cid] = e
        if op == "START":
            require(cid in gates and cid not in started and e["plan_id"] not in retired, f"start {seq}")
            gate = gates[cid]
            require(scope(gate) == step and gate["payload"]["instance"] == p["provider"]
                    and gate["payload"]["stage"] == p["stage"], f"scope {seq}")
            started[cid] = e
        if op == "VERIFY" and p["status"] == "VERIFIED":
            require(step in history and submitted.get(e["step_id"]) == e["plan_id"]
                    and step not in proofs and e["plan_id"] not in retired, f"proof ownership {seq}")
            proof = history[step]
            require(int(p["world"]) == proof["world"] >= max(proof["versions"].values()), f"proof world {seq}")
            require(now < proof["deadline"] and (step not in windows or
                    windows[step] == (proof["after"], proof["deadline"])), f"impact window {seq}")
            check_evidence(proof, e, proof["after"])
            proofs[step] = seq
        if op == "SUCCEEDED":
            require(step in proofs, f"proof {seq}")
            del proofs[step], history[step]
    require(not proofs and not history, "unconsumed proof")
    calls = snap["calls"]
    compare(list(started), [c["command_id"] for c in calls], "endpoint")
    for c, e in zip(calls, started.values()):
        p = e["payload"]
        require(c["time_ms"] == e["time_ms"] < c["deadline"] == int(p["deadline"])
                and c["leases"] and all(c["time_ms"] < x[1] for x in c["leases"])
                and c["operation"] == p["operation"] and c["step"] == e["step_id"] and c["stage"] == p["stage"]
                and all(c[k] == e[k] for k in ("session_id","epoch","task_id","attempt_id"))
                and f"{c['provider']}@{c['generation']}" == p["provider"], f"endpoint {e['seq']}")
        check_lease(gates[c["command_id"]]["payload"], c)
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
        goal = snap["goal_proof"]
        check_evidence(goal, end)
        versions = {k:int(v) for k,v in end["payload"].items() if k.startswith("fact/")}
        compare(versions,goal["versions"],"goal facts")
        require(len(versions) == 5, "goal evidence")
    return Counter(c["operation"] for c in calls)


def run_probe(folder, name, robot="C", item="box", cwd=None):
    folder.mkdir(parents=True, exist_ok=True)
    arg = "robot_"+robot.lower()
    if name == "restart":
        first = subprocess.run([runner,"normal",arg,item],check=True,capture_output=True,timeout=60)
        arg = str(json.loads(first.stdout.splitlines()[0])["session_id"])
    p = subprocess.run([runner, name, arg, item], cwd=cwd, capture_output=True, timeout=60)
    (folder/"raw.log").write_bytes(p.stdout)
    (folder/"snapshot.json").write_bytes(p.stderr)
    require(not p.returncode, str(p.stderr[:500]))
    if name in ("switch", "invalid", "restart"):
        require(not p.stderr, "unexpected probe output")
        if name == "restart":
            require(p.stdout.split()[0].decode() == arg, "wrong prior session")
        return text_probe(name,p.stdout)
    snap = json.loads(p.stderr)
    events = [json.loads(x) for x in p.stdout.splitlines()]
    lines(folder/"events.jsonl", events)
    lines(folder/"calls.jsonl", snap["calls"])
    lines(folder/"injections.jsonl", snap["faults"])
    write(folder/"inputs.json", dict(body=robot, item=item, variant=name, request=snap["request"]))
    counts = audit(events, snap)
    write(folder/"counts.json", counts)
    return normalize(events, snap)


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
            if key == "A.heavy":
                detail = " ".join(e["payload"].get("detail","") for e in events)
                require("mass_kg=30.000000" in detail and "limit_kg=1.000000" in detail, "overload explanation")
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
    if case in ("T03","T05"):
        with tempfile.TemporaryDirectory(dir=build) as tmp:
            tmp = Path(tmp)
            shutil.copytree("configs", tmp/"configs")
            shutil.copytree("plan/V0.0.1", tmp/"plan/V0.0.1")
            fixture = tmp/"plan/RobotMind-scenarios.json"
            shutil.copy("plan/RobotMind-scenarios.json",fixture)
            if case == "T03":
                cfg = tmp/"configs/strategies.json"
                data = read(cfg)
                next(s for s in data["strategies"] if s["id"]=="JawPick")["roles"]["close"]["major"] = 2
                write(cfg,data)
                write(root/"major-2.json",data)
                for body in "ACD":
                    events, snap = pair("version-"+body,body,cwd=tmp)
                    if body == "A":
                        require(snap["reason"] == "VERSION_MISMATCH" and not snap["calls"] and
                                any("JawPick.close jaw.close required=2.0 available=1.0" in e["payload"].get("detail","")
                                    for e in events), "missing version diagnostic")
                    elif body == "C":
                        require(snap["methods"] == ["VacuumPick","VacuumPlace"] and snap["state"] == "SUCCEEDED"
                                and any(e["event_type"] == "CANDIDATE" and e["payload"]["reason"] == "VERSION_MISMATCH"
                                        for e in events), "version fallback")
                    else:
                        require(snap["reason"] == "NO_CAPABILITY" and not snap["calls"], "absent capability")
            else:
                for kg in (1.0,1.001):
                    data = read(fixture)
                    data["objects"]["box"].update(kg=kg,width_m=0.060)
                    write(fixture,data)
                    name = f"mass-{kg:.3f}"
                    write(root/(name+".json"),data)
                    events, snap = pair(name,"A",cwd=tmp)
                    if kg == 1.0:
                        require(snap["methods"] == ["JawPick","JawPlace"] and snap["state"]=="SUCCEEDED", name)
                    else:
                        details = " ".join(e["payload"].get("detail","") for e in events)
                        require(snap["reason"]=="OUT_OF_RANGE" and not snap["calls"] and
                                "mass_kg=1.001000" in details and "limit_kg=1.000000" in details, name)
    if case == "T19":
        pair("restart")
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


def layer(path):
    path = path.replace("\\","/").lower()
    for prefix in ("include/robotmind/", "src/"):
        if path.startswith(prefix):
            return path[len(prefix):].split("/")[0]
    return path.split("/")[0]


def dependencies(graph, origins):
    for start in origins:
        origin = layer(start)
        allowed = {"domain", "core", "common"} if origin == "domain" else {"domain", "ports", "core", "common", origin}
        if origin == "runtime":
            allowed.update(("planning","execution"))
        if origin == "safety":
            allowed.add("execution")
        queue, seen = [[start]], {start}
        for chain in queue:
            for dep in graph.get(chain[-1], []):
                require(layer(dep) in allowed, "dependency " + " -> ".join(chain + [dep]))
                if dep not in seen:
                    seen.add(dep)
                    queue.append(chain + [dep])


def compiled_dependencies(raw, origins, directory=Path(".")):
    # Ninja reports the transitive header set, including macro-expanded includes.
    expected = {name for name in origins if name.endswith(".cpp")}
    compiled = {}
    prefix = Path.cwd().as_posix().lower()+"/"
    current = None
    for line in raw.decode("utf8", errors="replace").replace("\\","/").splitlines():
        if not line.startswith(" "):
            current = None
            match = re.search(r"/(src/.*\.cpp)\.(?:obj|o): .* \(VALID\)$",line)
            if match and match[1] in expected:
                current = match[1]
                compiled[current] = []
        elif current:
            # Ninja lists same-drive dependencies relative to the build directory.
            header = Path(os.path.abspath(directory/line.strip())).as_posix()
            if header.lower().startswith(prefix):
                header = header[len(prefix):]
                if header.lower().startswith(("include/robotmind/","src/","examples/","tests/")):
                    compiled[current].append(header)
    missing = sorted(name for name in expected if not compiled.get(name))
    require(not missing, "missing Ninja dependencies "+str(missing))
    dependencies(compiled,expected)
    return {k:sorted(set(v)) for k,v in compiled.items()}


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
    links = re.findall(r"target_link_libraries\((robotmind(?:_planning|_replay|_marker)?\s+[^)]+)\)", Path("CMakeLists.txt").read_text(encoding="utf8"))
    require(links and all("demo" not in line and "Tests" not in line for line in links), "links")
    raw = subprocess.check_output([ninja, "-C", build, "-t", "deps"])
    (root/"dependencies.log").write_bytes(raw)
    write(root/"compiled.json",compiled_dependencies(raw,origins,build))


def selfcheck():
    events, snap = pair("control")
    detected = []
    def rejects(rule, fun, *args):
        try:
            fun(*args)
        except ValueError as err:
            require(rule in str(err), str(err))
            detected.append(dict(rule=rule,diagnostic=str(err)))
            return
        raise ValueError("missed " + rule)
    for kind, rule in (("GATE","start"), ("VERIFY","proof"), ("START","endpoint")):
        corrupt = copy.deepcopy(events)
        for row in corrupt:
            if row["event_type"] == kind:
                row["event_type"] = "REMOVED"
        rejects(rule, audit, corrupt, snap)
    for field, rule in (("plan_id","proof ownership"),("world","proof world"),("token","lease token"),("expiry","evidence window")):
        broken, snapshot = copy.deepcopy([events,snap])
        proof = next(e for e in broken if e["event_type"]=="VERIFY" and e["payload"]["status"]=="VERIFIED")
        if field == "plan_id":
            proof["plan_id"] = 999
        elif field == "world":
            proof["payload"]["world"] = "999"
        elif field == "token":
            snapshot["calls"][0]["leases"][0][3] = 999
        else:
            snapshot["proofs"][0]["sources"][0]["until"] = proof["time_ms"]
        rejects(rule,audit,broken,snapshot)
    changed = copy.deepcopy(events)
    changed[-1]["payload"]["fact/Stable/delivery"] = "999"
    rejects("fact/Stable", compare, events, changed)
    changed = copy.deepcopy(events)
    changed[0], changed[1] = changed[1], changed[0]
    rejects("sequence", audit, changed, snap)
    rejects("terminal", audit, events[:-1], snap)
    rejects("resource", audit, events, dict(snap, owners=1))
    origin = "src/planning/planner.cpp"
    mid = "include/robotmind/ports/resolution.h"
    dependencies({origin:[mid]},[origin])
    rejects("include/robotmind/domain/world.h -> include/robotmind/ports/world.h",
            dependencies,{"include/robotmind/domain/world.h":["include/robotmind/ports/world.h"]},
            ["include/robotmind/domain/world.h"])
    for bad in ("src/adapters/sim/world.cpp", "include/robotmind/strategy/resolver.h",
                "include/robotmind/device/device.h", "include/robotmind/provider/provider.h"):
        rejects(origin+" -> "+bad, dependencies,{origin:[bad]},[origin])
        rejects(mid+" -> "+bad, dependencies,{origin:[mid],mid:[bad]},[origin])
        raw = ("CMakeFiles/x.dir/"+origin+".obj: #deps 1 (VALID)\n    "+bad+"\n").encode()
        rejects("dependency", compiled_dependencies,raw,[origin])
    rejects("missing Ninja",compiled_dependencies,b"",[origin])
    relative = ("CMakeFiles/x.dir/"+origin+".obj: #deps 1 (VALID)\n    ../../"+mid+"\n").encode()
    compare(compiled_dependencies(relative,[origin],Path("out/build")), {origin:[mid]}, "relative headers")
    compare(events, normalize([dict(e, session_id=55) for e in events]))
    rejects("session_id",compare,normalize([{"session_id":1},{"session_id":2}]),
            normalize([{"session_id":3},{"session_id":3}]))
    rejects("session_id", compare, events, normalize([dict(events[0], session_id=2)] + events[1:]))

    write(root/"counterexamples.json",detected)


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
