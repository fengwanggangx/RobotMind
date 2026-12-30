"""Run from the repository root. Exercise the complete freeze CLI on disposable copies."""
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from check import read, write, lines, require


def rename_session(value, session):
    if isinstance(value, list):
        for child in value:
            rename_session(child, session)
    elif isinstance(value, dict):
        for key, child in value.items():
            if key == "session_id":
                value[key] = session
            else:
                rename_session(child, session)


def mutate(folder, kind, index):
    events = [json.loads(row) for row in (folder/"raw.log").read_bytes().splitlines()]
    snap = read(folder/"snapshot.json")
    proof = next(e for e in events if e["event_type"] == "VERIFY" and e["payload"]["status"] == "VERIFIED")
    require(proof["seq"] == 99 and proof["plan_id"] == 1 and proof["payload"]["world"] == "17",
            "unexpected C.box baseline")
    if kind == "rename":
        rename_session([events, snap], 11 + index)
    elif kind == "plan":
        proof["plan_id"] = 999
    elif kind == "world":
        proof["payload"]["world"] = "999"
    elif kind == "lease":
        lease = snap["calls"][0]["leases"][0]
        require(lease[2].endswith("/arm_main") and lease[3] == 2, "unexpected lease")
        lease[3] = 999
    elif kind == "expired":
        snap["proofs"][0]["sources"][0]["until"] = proof["time_ms"]
    else:
        raise ValueError(kind)
    lines(folder/"raw.log",events)
    lines(folder/"events.jsonl",events)
    lines(folder/"calls.jsonl",snap["calls"])
    write(folder/"snapshot.json",snap)


def run(debug, release, output):
    output.mkdir(parents=True,exist_ok=False)
    summary = {}
    rules = {"clean":None, "rename":None, "plan":"proof ownership 99", "world":"proof world 99",
             "lease":"lease token command 1", "expired":"evidence window 99"}
    with tempfile.TemporaryDirectory(dir=output) as work:
        root = Path(work)
        inputs = []
        for name, build in (("Debug",debug),("Release",release)):
            dest = root/name
            (dest/"Testing/Temporary").mkdir(parents=True)
            for file in ("results.xml","CMakeCache.txt","build.ninja","Testing/Temporary/LastTest.log"):
                shutil.copy(build/file,dest/file)
            shutil.copytree(build/"m6",dest/"m6")
            for i in (1,2):
                relative = f"m6/matrix/C.box/round-{i}"
                inputs.append((build/relative,dest/relative))
        for kind, rule in rules.items():
            if kind != "clean":
                for index,(original,folder) in enumerate(inputs):
                    for file in ("raw.log","snapshot.json"):
                        shutil.copy(original/file,folder/file)
                    mutate(folder,kind,index)
            with tempfile.TemporaryDirectory(dir=root) as temp:
                report = Path(temp)/"report"
                p = subprocess.run([sys.executable,"-B","tests/acceptance/freeze.py",root/"Debug",
                                    root/"Release",report],capture_output=True)
                require((report/"comparisons.json").is_file(), str(p.stderr[:500]))
                issues = read(report/"comparisons.json")
                summary[kind] = dict(exit=p.returncode,expected=rule,issues=issues)
                write(output/"results.json",summary)
                if rule is None:
                    require(p.returncode == 0 and not issues, f"{kind}: {issues}")
                else:
                    require(p.returncode == 1 and len(issues) == 2 and
                            all(any(msg.startswith(mode+" ") and rule in msg for msg in issues)
                                for mode in ("Debug","Release")), f"{kind}: {issues}")
                print("PASS",kind,flush=True)


if __name__ == "__main__":
    run(*map(Path,sys.argv[1:]))
