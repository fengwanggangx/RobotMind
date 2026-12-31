"""Run the P07 probe against the current build, keeping the W0 event contract."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

from w0.compare import HERE, compare, normalize, read, require, summarize, write


def check_rejection(events):
    # Normalized 22-event capture rejection from Station before the W1 split.
    expected = "60853d6735e6b9d97b5666a6f690cc2b4817abeca2a1a8a071426637af02181e"
    data = json.dumps(normalize(events), sort_keys=True, separators=(",", ":"))
    actual = hashlib.sha256(data.encode()).hexdigest()
    compare(actual, expected, "D.reject")
    return {"sha256": actual}


def check(target, tests, probe=None):
    name = "D.locate" if probe else "D.reject"
    if probe:
        subprocess.run([tests, "--assembly"], check=True, timeout=10)
        expected = read(HERE / "reference.json")[name]
    for i in (1, 2):
        folder = target / name / f"round-{i}"
        folder.mkdir(parents=True, exist_ok=True)
        run = subprocess.run([probe or tests], capture_output=True, timeout=20)
        (folder / "raw.log").write_bytes(run.stdout)
        (folder / ("snapshot.json" if probe else "stderr.log")).write_bytes(run.stderr)
        require(run.returncode == 0, str(run.stderr[:500]))
        events = [json.loads(line) for line in run.stdout.splitlines()]
        if probe:
            actual = summarize(*normalize(events, json.loads(run.stderr)))
            compare(actual, expected, f"{name}/{i}")
        else:
            actual = check_rejection(events)
        write(folder / "observed.json", actual)
    print("PASS", name, "x 2")


if __name__ == "__main__":
    check(Path(sys.argv[1]), *sys.argv[2:])
