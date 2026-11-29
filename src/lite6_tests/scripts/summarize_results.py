#!/usr/bin/env python3
"""Merge every JUnit/xUnit report of one test run into a per-test-case results summary.

Reads the GoogleTest XML, ament pytest xUnit and live-suite pytest JUnit files below an
artifact directory (including ``iteration_<n>/`` sub-directories created by repeated runs), and
writes ``summary.json`` and ``summary.md`` there. Each test case is listed with its outcome in
every iteration, so a test that both passed and failed across repetitions is reported as FLAKY.

Exit status: 0 when every recorded test case passed (or was skipped), 1 otherwise, 2 when no
report was found.
"""

import argparse
import json
import pathlib
import re
import sys
import xml.etree.ElementTree as ET
from collections import OrderedDict

ITERATION = re.compile(r"iteration_(\d+)")


def tier_of(path: pathlib.Path) -> str:
    parts = set(path.parts)
    if "junit" in parts:
        return "live"
    if "lite6_tests" in parts and path.name.endswith(".xunit.xml"):
        return "python"
    return "unit"


def iteration_of(path: pathlib.Path, root: pathlib.Path) -> int:
    match = ITERATION.search(str(path.relative_to(root)))
    return int(match.group(1)) if match else 1


def parse_report(path: pathlib.Path):
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError:
        return None
    if root.tag not in ("testsuites", "testsuite"):
        return None  # e.g. the CTest dashboard Test.xml
    cases = []
    for case in root.iter("testcase"):
        classname = case.get("classname", "")
        name = case.get("name", "")
        if case.find("failure") is not None or case.find("error") is not None:
            element = case.find("failure")
            if element is None:
                element = case.find("error")
            outcome = "failed"
            message = (element.get("message") or element.text or "").strip()
        elif case.find("skipped") is not None or case.get("status") in ("notrun", "skipped"):
            outcome = "skipped"
            element = case.find("skipped")
            message = "" if element is None else (element.get("message") or element.text or "")
        else:
            outcome = "passed"
            message = ""
        cases.append({
            "classname": classname, "name": name, "outcome": outcome,
            "time_s": float(case.get("time") or 0.0), "message": message.strip()[:600],
        })
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("artifact_dir", type=pathlib.Path)
    args = parser.parse_args()
    root = args.artifact_dir.resolve()

    reports = sorted(p for p in root.rglob("*.xml") if "build_logs" not in p.parts)
    tests = OrderedDict()
    sources = []
    for report in reports:
        cases = parse_report(report)
        if cases is None:
            continue
        sources.append(str(report.relative_to(root)))
        tier = tier_of(report)
        iteration = iteration_of(report, root)
        for case in cases:
            # ament prefixes gtest classnames with the package ("lite6_tests.Suite").
            key = (tier, case["classname"], case["name"])
            entry = tests.setdefault(key, {
                "tier": tier, "suite": case["classname"], "name": case["name"], "runs": []})
            entry["runs"].append({"iteration": iteration, "outcome": case["outcome"],
                                  "time_s": case["time_s"], "message": case["message"],
                                  "report": str(report.relative_to(root))})
    if not tests:
        print(f"No JUnit reports found below {root}", file=sys.stderr)
        return 2

    summary = {"artifact_dir": str(root), "reports": sources, "tests": []}
    counts = {"passed": 0, "failed": 0, "skipped": 0, "flaky": 0}
    for entry in tests.values():
        outcomes = {run["outcome"] for run in entry["runs"]}
        if outcomes == {"passed"}:
            verdict = "passed"
        elif outcomes <= {"skipped"}:
            verdict = "skipped"
        elif "failed" in outcomes and "passed" in outcomes:
            verdict = "flaky"
        elif "failed" in outcomes:
            verdict = "failed"
        else:
            verdict = "passed"  # passed + skipped across iterations
        entry["verdict"] = verdict
        entry["max_time_s"] = max(run["time_s"] for run in entry["runs"])
        counts[verdict] += 1
        summary["tests"].append(entry)
    summary["counts"] = counts
    iterations = max(run["iteration"] for entry in tests.values() for run in entry["runs"])
    summary["iterations"] = iterations
    (root / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    lines = [
        f"# Test results: {root.name}", "",
        f"Iterations: {iterations}  ",
        f"Test cases: {len(tests)} | passed {counts['passed']} | failed {counts['failed']} | "
        f"flaky {counts['flaky']} | skipped {counts['skipped']}", "",
        "| Tier | Suite | Test case | Verdict | Runs | Max time (s) |",
        "| --- | --- | --- | --- | --- | --- |",
    ]
    for entry in summary["tests"]:
        runs = "".join({"passed": "P", "failed": "F", "skipped": "S"}[run["outcome"]]
                       for run in sorted(entry["runs"], key=lambda r: r["iteration"]))
        lines.append(f"| {entry['tier']} | {entry['suite']} | {entry['name']} | "
                     f"{entry['verdict'].upper()} | {runs} | {entry['max_time_s']:.2f} |")
    problems = [entry for entry in summary["tests"] if entry["verdict"] in ("failed", "flaky")]
    if problems:
        lines += ["", "## Failures", ""]
        for entry in problems:
            for run in entry["runs"]:
                if run["outcome"] == "failed":
                    first = run["message"].splitlines()[0] if run["message"] else ""
                    lines.append(f"- `{entry['suite']}.{entry['name']}` (iteration "
                                 f"{run['iteration']}): {first[:300]}")
    skipped = [entry for entry in summary["tests"] if entry["verdict"] == "skipped"]
    if skipped:
        lines += ["", "## Skipped", ""]
        for entry in skipped:
            lines.append(f"- `{entry['suite']}.{entry['name']}`: {entry['runs'][0]['message'][:300]}")
    text = "\n".join(lines) + "\n"
    (root / "summary.md").write_text(text, encoding="utf-8")

    width = max(len(f"{e['suite']}.{e['name']}") for e in summary["tests"])
    print(f"{'TIER':<7} {'TEST CASE':<{width}}  {'VERDICT':<8} RUNS")
    for entry in summary["tests"]:
        runs = "".join({"passed": "P", "failed": "F", "skipped": "S"}[run["outcome"]]
                       for run in sorted(entry["runs"], key=lambda r: r["iteration"]))
        print(f"{entry['tier']:<7} {entry['suite'] + '.' + entry['name']:<{width}}  "
              f"{entry['verdict'].upper():<8} {runs}")
    print(f"\nTOTAL {len(tests)} test cases: {counts['passed']} passed, {counts['failed']} failed, "
          f"{counts['flaky']} flaky, {counts['skipped']} skipped ({iterations} iteration(s))")
    return 0 if counts["failed"] == 0 and counts["flaky"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
