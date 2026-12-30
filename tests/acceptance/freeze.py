"""Compare two independently built M6 evidence trees and archive a source snapshot."""
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from check import audit, compare, digest, normalize, text_probe, read, require, write

debug, release, output = map(Path, sys.argv[1:])
output.mkdir(parents=True, exist_ok=False)
issues = []
coverage = {}
cases = read("tests/acceptance/cases.json")
required = {f"T{i:02}" for i in range(1,25)}
require(set(cases) == required and all(cases.values()), "invalid coverage manifest")
required.update(["extension","matrix","architecture","selfcheck"])
baseline = set("model simulate_a registry registry_demo resolver resolver_demo capabilities jaw_request world_delivery world_conflict world_acceptance strategy_acceptance execution_acceptance planning_acceptance".split())
baseline.update("inspect_"+body for body in ("a","b","c","d","custom"))
for prefix, n in (("P",44),("E",32),("S",22),("W",28)):
    baseline.update(f"{prefix}{i:02}" for i in range(1,n+1))
expected = baseline | {"m6_"+case for case in required}
variants = {
    "T03": {"version-A","version-C","version-D"}, "T05": {"mass-1.000","mass-1.001"},
    "T15": {"before"}, "T16": {"lost"}, "T19": {"switch","restart"}, "T24": {"invalid"},
    "T23": {"before","lost","normal","locate","supplement","replan"},
    "matrix": {r+"."+obj for r in "ABCD" for obj in ("bottle","plate","box","heavy")},
    "extension": {"alternate","reverse","split","plate-before","plate-after","renamed","cost"},
    "selfcheck": {"control"}
}


def records(path):
    return [json.loads(x) for x in path.read_bytes().splitlines()]


def verify_delivery(events, snap, variant):
    kinds = [e["event_type"] for e in events]
    require(all(e["scenario"] == variant for e in events), variant+" identity")
    detail = " ".join(e["payload"].get("detail","") for e in events)
    if variant in ("version-A","version-D","mass-1.001","A.heavy"):
        reason = {"version-A":"VERSION_MISMATCH","version-D":"NO_CAPABILITY"}.get(variant,"OUT_OF_RANGE")
        require(snap["state"] == "FAILED" and snap["reason"] == reason and not snap["calls"], variant)
        if variant == "version-A":
            require("JawPick.close jaw.close required=2.0 available=1.0" in detail, variant+" diagnostic")
        if reason == "OUT_OF_RANGE":
            actual = 30.0 if variant == "A.heavy" else 1.001
            require(f"mass_kg={actual:.6f}" in detail and "limit_kg=1.000000" in detail, variant+" diagnostic")
    if variant in ("version-C","mass-1.000"):
        expected_methods = ["VacuumPick","VacuumPlace"] if variant == "version-C" else ["JawPick","JawPlace"]
        require(snap["state"] == "SUCCEEDED" and snap["methods"] == expected_methods, variant)
    if variant == "before":
        plan = events[kinds.index("PLAN_PUBLISHED")]
        require("JawPick" in plan["payload"]["detail"], "failure injected before jaw proposal")
        checks = [e["payload"]["status"] for e in events[:kinds.index("START")]
                  if e["event_type"]=="RECHECK"]
        compare(checks, ["REQUIRED_BINDING_LOST","VALID"], "pre-dispatch recheck")
        compare(snap["methods"], ["VacuumPick","VacuumPlace"], "fallback")
    if variant == "lost":
        positions = [kinds.index(k) for k in ("UNCERTAIN","STOP","LATE","STOP_REVIEW","BLOCKED")]
        require(positions == sorted(positions) and "START" not in kinds[positions[0]:], "stop sequence")
        require(events[positions[3]]["payload"]["fresh"] == "yes", "missing review")
        isolated = events[positions[4]]["payload"]["isolated"].split(",")
        compare(sorted(isolated), sorted(snap["isolated"]), "isolated")
        require(len(isolated) == 5 and snap["owners"] > 0, "lost original resources")
    if snap["state"] != "SUCCEEDED":
        return
    require(kinds.count("TASK_TERMINAL") == 1, "duplicate terminal")
    methods = [e["payload"]["detail"].split()[1] for e in events if e["event_type"]=="STEP_VERIFIED"]
    compare(methods, snap["methods"], "verified methods")
    facts = {k for k in events[-1]["payload"] if k.startswith("fact/")}
    require(facts == {"fact/At/delivery","fact/CarryFree/","fact/Holding/",
                      "fact/Stable/delivery","fact/SupportedBy/delivery_pad"}, "incomplete goal")
    if "arm.move" not in {c["operation"] for c in snap["calls"]}:
        return
    require([k for k in kinds if k in ("PENDING","HELD","RELEASING","CLEARED")] ==
            ["PENDING","HELD","RELEASING","CLEARED"], "carry order")
    held, cleared = [events[kinds.index(k)]["payload"]["lease"].split() for k in ("HELD","CLEARED")]
    require(held[0].split("@")[0] == cleared[0].split("@")[0] and held[1:] == cleared[1:],
            "changed carry lease")
    moves = [e["payload"] for e in events if e["event_type"]=="START" and e["payload"]["operation"]=="arm.move"]
    require(len({(e["provider"],e["tcp"]) for e in moves}) == 1, "changed arm or TCP")
    if variant == "C.box":
        candidates = {e["payload"]["method"] for e in events if e["event_type"]=="CANDIDATE"
                      and e["step_id"]=="s1" and e["payload"]["status"]=="ELIGIBLE"}
        require(candidates == {"JawPick","VacuumPick"} and methods[0]=="JawPick", "cost selection")


def verify_round(folder):
    raw = folder/"raw.log"
    if folder.parent.name in ("switch", "invalid", "restart"):
        require(raw.stat().st_size > 0, str(raw))
        require(not (folder/"snapshot.json").read_bytes(), str(folder))
        return text_probe(folder.parent.name,raw.read_bytes())
    events = records(raw)
    snap = read(folder/"snapshot.json")
    compare(events, records(folder/"events.jsonl"), str(raw))
    compare(snap["calls"], records(folder/"calls.jsonl"), str(raw))
    compare(snap["faults"], records(folder/"injections.jsonl"), str(raw))
    compare(snap["request"], read(folder/"inputs.json")["request"], str(raw))
    compare(dict(audit(events, snap)), read(folder/"counts.json"), str(raw))
    verify_delivery(events, snap, folder.parent.name)
    return normalize(events, snap)


canonical = {}


def inspect(mode, directory):
    dest = output/mode
    dest.mkdir()
    config = (directory/"CMakeCache.txt").read_text(encoding="utf8")
    require("CMAKE_BUILD_TYPE:STRING="+mode+"\n" in config, "wrong build type")
    for name in ("results.xml", "CMakeCache.txt", "build.ninja", "Testing/Temporary/LastTest.log"):
        shutil.copy(directory/name, dest)
    for log in directory.parent.glob(mode+"*.log"):
        shutil.copy(log, dest)
    tests = ET.parse(directory/"results.xml").findall(".//testcase")
    names = [t.get("name") for t in tests]
    write(dest/"tests.json", names)
    compare(sorted(names), sorted(expected), mode+".registered")
    for test in tests:
        require(test.get("status")=="run" and not any(test.find(tag) is not None for tag in
                ("failure","error","skipped")), f"{test.get('name')} failed or skipped")
    shutil.copytree(directory/"m6", dest/"cases")
    for case in sorted(required):
        folder = dest/"cases"/case
        compare(read(folder/"checks.json"), dict(case=case, status="PASS", tests=cases.get(case, [])), case)
        for branch in cases.get(case, []):
            first, second = [read(folder/branch/f"round-{i}.json") for i in (1, 2)]
            compare(first, second, case+"/"+branch)
            require(first["exit"] == 0 and "PASS " in first["stdout"], branch)
        if case == "matrix":
            require(len(read(folder/"matrix.json")) == 16, "matrix")
        for variant in sorted(variants.get(case, set())):
            pair = [verify_round(folder/variant/f"round-{i}") for i in (1,2)]
            compare(*pair, case+"/"+variant)
            canonical[mode,case,variant] = pair[0]
            if case == "matrix":
                snap = pair[0][1]
                compare(read(folder/"matrix.json")[variant], [snap["state"], snap["reason"],
                        snap["methods"], read(folder/variant/"round-1/counts.json")], variant)
    controls = read(dest/"cases/selfcheck/counterexamples.json")
    require({"proof ownership","proof world","lease token","evidence window","missing Ninja","session_id"}
            <= {row["rule"] for row in controls}, "missing counterexamples")
    require(read(dest/"cases/architecture/compiled.json"), "missing compiled dependencies")
    coverage[mode] = {k:dict(read(dest/"cases"/k/"checks.json"),
                         variants=sorted(variants.get(k, set()))) for k in sorted(required)}


for mode, directory in (("Debug",debug), ("Release",release)):
    try:
        inspect(mode, directory)
    except Exception as error:
        issues.append(mode+" "+str(error))

if not issues:
    for case, names in variants.items():
        for name in sorted(names):
            try:
                compare(canonical["Debug",case,name],canonical["Release",case,name],case+"/"+name)
            except ValueError as error:
                issues.append(str(error))

    def paths(mode):
        folder = output/mode/"cases"
        return {p.relative_to(folder):p for p in folder.rglob("*") if p.is_file() and p.name!="dependencies.log"}
    a, b = paths("Debug"), paths("Release")
    if a.keys()!=b.keys():
        issues.append("different evidence files "+str(a.keys() ^ b.keys()))
    for rel in sorted(a.keys() & b.keys()):
        # Raw and derived streams must agree inside verify_round. Compare their
        # joint normalized record above, never two independently renamed files.
        if (len(rel.parts)==4 and rel.parts[1] in variants.get(rel.parts[0],set())
                and rel.parts[2] in ("round-1","round-2")
                and rel.name in ("raw.log","events.jsonl","snapshot.json","calls.jsonl")):
            continue
        if digest(a[rel]) == digest(b[rel]):
            continue
        try:
            if rel.suffix==".json":
                compare(read(a[rel]), read(b[rel]), str(rel))
            else:
                compare(a[rel].read_bytes().splitlines(), b[rel].read_bytes().splitlines(), str(rel))
        except ValueError as error:
            issues.append(str(error))

write(output/"coverage.json", coverage)
write(output/"comparisons.json", issues)
files = [Path(x) for x in ("CMakeLists.txt","plan/RobotMind-scenarios.json","README.md")]
for tree in ("examples","tests","configs","plan/V0.0.1","src","include","third_party"):
    files.extend(p for p in Path(tree).rglob("*") if p.is_file() and
                 p.suffix in {".cpp",".h",".in",".cmake",".json",".py",".md",".hpp",".txt"})
for item in files:
    require(item.resolve().is_relative_to(Path.cwd()), str(item))
    dest = output/"source"/item
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(item, dest)
(output/"inputs.sha256").write_text("".join(digest(output/"source"/p)+"  "+p.as_posix()+"\n"
    for p in sorted(files)),encoding="utf8")
head = subprocess.check_output(["git","rev-parse","HEAD"]).decode().strip() if Path(".git").exists() else None
write(output/"manifest.json", dict(head=head,
      source="source", python=sys.version,
      candidate=digest(output/"inputs.sha256"), result="FAIL" if issues else "PASS", tests=len(expected)))
summary = "# RobotMind V0.1\n\n" + ("\n".join(issues) if issues else
          f"Debug + Release · {len(expected)} tests each · 16 matrix cases · 24 requirement groups · replay matched")
(output/"summary.md").write_text(summary+"\n",encoding="utf8")
(output/"SHA256SUMS").write_text("".join(digest(p)+"  "+p.relative_to(output).as_posix()+"\n"
    for p in sorted(output.rglob("*")) if p.is_file()),encoding="utf8")
print(summary)
sys.exit(bool(issues))
