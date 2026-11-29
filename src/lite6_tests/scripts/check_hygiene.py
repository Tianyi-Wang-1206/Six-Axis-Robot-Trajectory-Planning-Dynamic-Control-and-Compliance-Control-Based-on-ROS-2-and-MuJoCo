#!/usr/bin/env python3
"""Verify that a test run leaves no simulation backend processes or test SHM segments behind.

``snapshot`` records the backend processes and lite6 SHM segments that exist before a run;
``verify`` compares the current state with that baseline and fails (exit 1) when the run leaked
a backend process or a test-namespace SHM segment. Pre-existing items are reported, not failed.
"""

import argparse
import json
import os
import pathlib
import re
import sys

BACKEND_EXECUTABLES = {
    "ros2_control_node", "robot_description_publisher", "lite6_planner_node",
    "lite6_studio_planner_node", "mujoco_viewer", "studio_gui", "gui_main", "spawner",
}
TEST_SHM = re.compile(r"^lite6_shm_(?:hil_debug|hil_studio|ut_[a-z]+|pytest_shm)_\d+")


def backend_processes():
    found = []
    euid = os.geteuid()
    for proc in pathlib.Path("/proc").glob("[0-9]*"):
        try:
            if proc.stat().st_uid != euid:
                continue
            argv = [token for token in (proc / "cmdline").read_bytes().split(b"\0") if token]
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        names = {os.path.basename(token.decode(errors="replace")) for token in argv}
        if names & BACKEND_EXECUTABLES:
            found.append({"pid": int(proc.name),
                          "cmdline": b" ".join(argv).decode(errors="replace")[:300]})
    return sorted(found, key=lambda item: item["pid"])


def shm_segments():
    return sorted(path.name for path in pathlib.Path("/dev/shm").glob("lite6_shm_*"))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = parser.add_subparsers(dest="command", required=True)
    snap = sub.add_parser("snapshot")
    snap.add_argument("--output", required=True, type=pathlib.Path)
    verify = sub.add_parser("verify")
    verify.add_argument("--baseline", required=True, type=pathlib.Path)
    verify.add_argument("--output", required=True, type=pathlib.Path)
    args = parser.parse_args()

    state = {"processes": backend_processes(), "shm": shm_segments()}
    if args.command == "snapshot":
        args.output.write_text(json.dumps(state, indent=2), encoding="utf-8")
        for process in state["processes"]:
            print(f"WARNING: simulation backend already running before the tests: "
                  f"pid {process['pid']}: {process['cmdline'][:120]}")
        return 0

    baseline = json.loads(args.baseline.read_text(encoding="utf-8"))
    old_pids = {process["pid"] for process in baseline["processes"]}
    leaked_processes = [p for p in state["processes"] if p["pid"] not in old_pids]
    leaked_shm = [name for name in state["shm"]
                  if TEST_SHM.match(name) and name not in baseline["shm"]]
    preexisting_shm = [name for name in state["shm"] if name in baseline["shm"]]
    report = {"leaked_processes": leaked_processes, "leaked_test_shm": leaked_shm,
              "preexisting_shm": preexisting_shm, "current": state}
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
    for process in leaked_processes:
        print(f"LEAK: backend process survived the run: pid {process['pid']}: "
              f"{process['cmdline'][:120]}")
    for name in leaked_shm:
        print(f"LEAK: test SHM segment survived the run: /dev/shm/{name}")
    if not leaked_processes and not leaked_shm:
        print("Hygiene: no leaked backend processes or test SHM segments")
    return 1 if leaked_processes or leaked_shm else 0


if __name__ == "__main__":
    sys.exit(main())
