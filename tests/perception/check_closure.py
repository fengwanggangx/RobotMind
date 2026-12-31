"""Independent W3 checker. The CLI receives a request and numbered image files only."""
import copy
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from check_marker import accuracy
from recording import generate
from w0.compare import HERE, compare, normalize, read, require, write

REQUEST = Path("configs/task-locate.json")
REASONS = {"absent": "NO_MARKER", "wrong": "WRONG_MARKER", "duplicate": "AMBIGUOUS_MARKER",
           "invalid_depth": "INVALID_DEPTH", "occluded": "PARTIAL_MARKER"}


def cli(binary, request, path=None, cwd=None):
    args = ["sim"] if path is None else ["replay", path]
    proc = subprocess.run([Path(binary).resolve(), *args, request], cwd=cwd, capture_output=True, timeout=30)
    require(proc.returncode == 0, str(proc.stderr))
    return json.loads(proc.stdout)


def validate(data, spec, names, manifest):
    replay = manifest is not None
    mode = "replay" if replay else "sim"
    success = names[-1] not in REASONS
    compare(data["request"], read(REQUEST))
    require(data["mode"] == mode and data["body"] == "robot_d" and data["initial_pose"] is None, "initial")
    require(data["state"] == ("SUCCEEDED" if success else "FAILED") and data["impact"] == "NONE", "terminal")
    require(data["now_ms"] < data["deadline_ms"] == 5000 and data["plan"] == 1, "budget")
    require(data["owners"] == data["isolated"] == data["motion_tool_starts"] == 0, "resources")
    require(data["task_events"][-1]["type"] == "TASK_TERMINAL" and
            data["task_events"][-2]["type"] == "GOAL_EVALUATED" and
            data["task_events"][-2]["detail"].endswith(" TRUE" if success else " UNKNOWN"), "task review")
    require([e["detail"] for e in data["task_events"] if e["type"] == "STEP_SUBMITTED"] == ["s1 LocateObject"], "skill")
    step, = data["steps"]
    require(step["method"] == "VisualLocate" and step["state"] == data["state"] and step["step"] == "s1", "step")
    require(step["proof"] == ("VERIFIED" if success else "WAITING"), "proof")
    events = data["events"]
    calls = data["calls"]
    require(len(calls) == 2*len(names), "calls")
    compare([e["command"] for e in events if e["type"] == "START"], [c["id"] for c in calls])
    compare([e["data"]["count"] for e in events if e["type"] == "SUPPLEMENT"],
            [str(i) for i in range(1, len(names))], "supplements")
    gates = [e for e in events if e["type"] == "GATE"]
    require(len(gates) == len(calls), "gates")
    for i, (cmd, gate) in enumerate(zip(calls, gates)):
        require(cmd["operation"] == ("camera.capture", "scene.observe")[i % 2], "order")
        require(cmd["task"] == data["task"] and cmd["step"] == step["step"] and
                cmd["attempt"] == cmd["authority"] == 1, "owner")
        require(gate["data"]["decision"] == "ALLOW" and cmd["id"] == gate["command"] == i+1, "gate")
        require(cmd["leases"] and all(l["access"] == "read" and l["token"] > 0 and
                cmd["at"] < l["until"] for l in cmd["leases"]), "read lease")
    if not replay:
        return
    require(data["recognizer"] == "grid6-kabsch-1" and not data["endpoint_error"], "recognizer")
    require(len(data["frames"]) == len(data["submissions"]) == len(names), "frames")
    require(len(data["replies"]) == len(calls), "replies")
    for i, (name, frame, batch) in enumerate(zip(names, data["frames"], data["submissions"])):
        original = manifest["frames"][i]
        capture, observe = calls[2*i:2*i+2]
        reason = REASONS.get(name, "")
        require(batch["identity"] == batch["pose"] == frame["missing"] == reason, "missing")
        require(batch["revision"] > data["initial_world"] and not batch["error"], "ingest")
        require(capture["id"] == frame["capture"] == batch["frame_id"] and observe["id"] == frame["observe"], "binding")
        require(original["sequence"] == batch["sequence"] == frame["sequence"], "sequence")
        require(frame["sample_ms"] == original["sample_ms"] - manifest["origin_ms"] == batch["sample_ms"], "exposure")
        require(frame["receive_ms"] == original["receive_ms"] - manifest["origin_ms"], "arrival")
        require(frame["calibration_revision"] == 1 and frame["calibration_sha256"] == manifest["calibration_sha256"], "calibration")
        for field in ("color_sha256", "depth_sha256"):
            compare(frame[field], original[field], field)
        for j in (2*i, 2*i+1):
            reply = data["replies"][j]
            require(reply["state"] == "SUCCEEDED" and reply["command"] == calls[j]["id"] and
                    calls[j]["at"] <= reply["reply_ms"] < calls[j]["deadline"], "valid reply")
        compare(reply["unknown_reasons"], [reason] if reason else [], "unknown reasons")
    if not success:
        require(data["code"] == "MISSING_EVIDENCE" and data["pose"] is None and
                not any(e["data"].get("status") == "VERIFIED" for e in events), "bounded failure")
        return
    require(data["pose"]["frame"] == spec["frame"] and data["pose"]["calibration_revision"] == 1, "pose basis")
    require(step["world"] == data["world"] == batch["revision"], "verification revision")
    compare(sorted(e["channel"] for e in data["sources"]), ["identity", "pose"])
    for ev in data["sources"]:
        require(ev["source"] == "sensor" and ev["generation"] == observe["generation"] and
                ev["sequence"] == frame["sequence"] and ev["frame_id"] == frame["capture"], "proof source")
        require(step["after"] < ev["sample_ms"] == frame["sample_ms"] and
                data["now_ms"] < ev["until_ms"] == ev["sample_ms"] + 600, "proof window")
    return accuracy(data["pose"], spec["poses"][names[-1]], spec)


def trials(tmp, case, binary, tests):
    spec = read(HERE.parent / "expected.json")
    root = tmp / "recording"
    path = root / "manifest.json"
    if case == "closure_contract":
        generate(root, ["A"])
        generate(tmp / "recovery", ["occluded", "A"])
        p = subprocess.run([tests, path, tmp / "recovery/manifest.json"], capture_output=True, timeout=60)
        require(not p.returncode, str(p.stdout+p.stderr))
        lines = p.stdout.decode().splitlines()
        require(len(lines) == 23 and all(line.startswith("PASS ") for line in lines), "contract checks")
        return {"checks": lines}
    if case == "v02_10":
        generate(root, ["A"])
        result = {}
        for key in ("deliver", "device_command", "frame_path", "widen_scope"):
            request = read(REQUEST)
            if key == "deliver":
                request = read(Path("configs/task-deliver.json"))
                request["goal"]["parameters"]["object"] = "bottle"
            elif key == "device_command":
                request["goal"]["kind"] = "camera.capture"
            elif key == "frame_path":
                request["goal"]["parameters"]["frame_path"] = "other.ppm"
            else:
                request["limits"]["allow_motion"] = True
            write(tmp / "request.json", request)
            p = subprocess.run([binary, "replay", path, tmp / "request.json"], capture_output=True, timeout=30)
            require(p.returncode == 1 and not p.stdout, key)
            reason = json.loads(p.stderr)
            require(reason["code"] in ("INVALID_CONFIG", "PERMISSION_DENIED") and reason["path"], key)
            result[key] = dict(request=request, rejection=reason)
        return result
    scenarios = {"A": ["A"], "B": ["B"], "absent": ["absent"]*3} if case == "v02_02" else {
        **{k: [k]*3 for k in REASONS}, "recovery": ["occluded", "A"], "late_recovery": ["wrong", "duplicate", "B"]}
    report = {}
    if case == "v02_02":
        data = cli(binary, REQUEST)
        validate(data, spec, ["A"], None)
        report["sim"] = data
    for key, names in scenarios.items():
        if root.exists():
            shutil.rmtree(root)
        manifest = generate(root, names)
        data = cli(binary, REQUEST, path)
        errors = validate(data, spec, names, manifest)
        report[key] = dict(manifest=manifest, result=data, error=errors)
        if key == "A":
            changed = copy.deepcopy(spec)
            changed["poses"]["A"]["xyz_m"][0] += 0.12
            # Run in an isolated workspace at the same relative input and oracle paths.
            shutil.copytree("configs", tmp / "configs")
            shutil.copytree("plan/V0.0.1", tmp / "plan/V0.0.1")
            oracle = tmp / "tests/perception/expected.json"
            write(oracle, spec)
            before = cli(binary, REQUEST, path, tmp)
            write(oracle, changed)
            second = cli(binary, REQUEST, path, tmp)
            compare(normalize(data), normalize(before), "isolated workspace")
            compare(normalize(before), normalize(second), "oracle isolation")
            try:
                validate(second, read(oracle), names, manifest)
            except ValueError as err:
                require("translation" in str(err), str(err))
                report["oracle"] = dict(rejected=str(err), changed=changed["poses"]["A"])
            else:
                raise ValueError("incorrect expectation accepted")
    return report


def check(output, case, binary, tests):
    first = None
    for n in (1, 2):
        with tempfile.TemporaryDirectory() as tmp:
            result = trials(Path(tmp), case, binary, tests)
        write(output / case / f"round-{n}.json", result)
        if first is not None:
            compare(normalize(result), normalize(first), case)
        first = result
    print("PASS", case, "x2")


if __name__ == "__main__":
    check(Path(sys.argv[1]), *sys.argv[2:])
