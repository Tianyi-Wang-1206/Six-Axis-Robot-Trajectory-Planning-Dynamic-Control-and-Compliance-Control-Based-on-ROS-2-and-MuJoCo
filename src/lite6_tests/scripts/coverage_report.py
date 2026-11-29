#!/usr/bin/env python3
"""Aggregate gcov line/function coverage for the production C++ sources of the workspace.

The workspace has no gcovr/lcov dependency, so this tool drives ``gcov --json-format --stdout``
directly over every object (``.gcno``) of an instrumented colcon build tree, merges the per-object
results (a header compiled into several translation units is covered if any of them executed a
line) and writes:

* ``coverage_cpp.json``: machine-readable per-file line/function totals and uncovered lines,
* ``coverage_cpp.txt``: a fixed-width per-file table sorted by package.

Test sources, generated ROS interface code and third-party headers are excluded; only files
under ``<source-root>/<package>/{src,include}`` count. ``--fail-under`` turns the overall line
coverage into a gate.
"""

import argparse
import concurrent.futures
import json
import os
import pathlib
import subprocess
import sys
from collections import defaultdict

EXCLUDED_PACKAGES = {"lite6_tests"}
EXCLUDED_PARTS = {"test", "tests", "rosidl_generator_cpp", "rosidl_typesupport_cpp"}


def run_gcov(gcno: pathlib.Path):
    """Return the parsed gcov JSON documents for one object (empty on gcov failure).

    gcov reads the matching .gcda when present; without one (object never executed) it reports
    every line with a zero count, so never-run translation units still count as uncovered.
    """
    completed = subprocess.run(
        ["gcov", "--json-format", "--stdout", "--object-directory", str(gcno.parent), str(gcno)],
        cwd=gcno.parent, capture_output=True, text=True, check=False)
    documents = []
    for line in completed.stdout.splitlines():
        line = line.strip()
        if line.startswith("{"):
            try:
                documents.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return documents, completed.returncode, completed.stderr[-500:]


def production_file(path: str, source_root: pathlib.Path):
    """Return (package, relative path) for counted production files, else None."""
    try:
        resolved = pathlib.Path(path).resolve()
        relative = resolved.relative_to(source_root)
    except (OSError, ValueError):
        return None
    parts = relative.parts
    if len(parts) < 3 or parts[0] in EXCLUDED_PACKAGES or parts[1] not in ("src", "include"):
        return None
    if any(part in EXCLUDED_PARTS for part in parts):
        return None
    if resolved.suffix not in (".cpp", ".hpp", ".h", ".cc"):
        return None
    return parts[0], str(relative)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--build-base", required=True, type=pathlib.Path)
    parser.add_argument("--source-root", required=True, type=pathlib.Path)
    parser.add_argument("--output-dir", required=True, type=pathlib.Path)
    parser.add_argument("--fail-under", type=float, default=None,
                        help="Exit 1 when overall line coverage (percent) is below this value")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 4)
    args = parser.parse_args()

    source_root = args.source_root.resolve()
    build_base = args.build_base.resolve()
    gcno_files = sorted(build_base.rglob("*.gcno"))
    executed = sum(1 for gcno in gcno_files if gcno.with_suffix(".gcda").is_file())
    if not gcno_files:
        print(f"No .gcno files under {args.build_base}; build with --coverage first.",
              file=sys.stderr)
        return 2
    if executed == 0:
        print(f"No .gcda files under {args.build_base}; was the instrumented build exercised?",
              file=sys.stderr)
        return 2

    # line_hits[file][line] = max execution count over all objects that compiled the line.
    line_hits = defaultdict(dict)
    function_hits = defaultdict(dict)
    gcov_failures = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as pool:
        for gcno, (documents, returncode, stderr) in zip(
                gcno_files, pool.map(run_gcov, gcno_files)):
            if returncode != 0 and not documents:
                gcov_failures.append({"object": str(gcno), "stderr": stderr})
            for document in documents:
                for record in document.get("files", []):
                    key = production_file(record.get("file", ""), source_root)
                    if key is None:
                        continue
                    lines = line_hits[key]
                    for line in record.get("lines", []):
                        number = int(line["line_number"])
                        lines[number] = max(lines.get(number, 0), int(line["count"]))
                    functions = function_hits[key]
                    for function in record.get("functions", []):
                        name = function.get("demangled_name") or function.get("name")
                        functions[name] = max(functions.get(name, 0),
                                              int(function.get("execution_count", 0)))

    per_file = []
    for (package, relative), lines in sorted(line_hits.items()):
        functions = function_hits[(package, relative)]
        covered = sum(1 for count in lines.values() if count > 0)
        per_file.append({
            "package": package, "file": relative, "lines": len(lines), "covered_lines": covered,
            "line_percent": 100.0 * covered / len(lines) if lines else 100.0,
            "functions": len(functions),
            "covered_functions": sum(1 for count in functions.values() if count > 0),
            "uncovered_lines": sorted(number for number, count in lines.items() if count == 0),
        })

    packages = defaultdict(lambda: {"lines": 0, "covered_lines": 0, "functions": 0,
                                    "covered_functions": 0})
    for entry in per_file:
        for field in ("lines", "covered_lines", "functions", "covered_functions"):
            packages[entry["package"]][field] += entry[field]
    total_lines = sum(entry["lines"] for entry in per_file)
    total_covered = sum(entry["covered_lines"] for entry in per_file)
    total_functions = sum(entry["functions"] for entry in per_file)
    total_covered_functions = sum(entry["covered_functions"] for entry in per_file)
    overall = 100.0 * total_covered / total_lines if total_lines else 0.0

    args.output_dir.mkdir(parents=True, exist_ok=True)
    report = {
        "objects": len(gcno_files), "executed_objects": executed, "gcov_failures": gcov_failures,
        "overall": {"lines": total_lines, "covered_lines": total_covered, "line_percent": overall,
                    "functions": total_functions, "covered_functions": total_covered_functions},
        "packages": {name: dict(values, line_percent=100.0 * values["covered_lines"] /
                                max(1, values["lines"]))
                     for name, values in sorted(packages.items())},
        "files": per_file,
    }
    (args.output_dir / "coverage_cpp.json").write_text(json.dumps(report, indent=2), encoding="utf-8")

    rows = [f"{'file':<72} {'lines':>7} {'cover':>7} {'line%':>7} {'func%':>7}"]
    for entry in per_file:
        func_percent = 100.0 * entry["covered_functions"] / max(1, entry["functions"])
        rows.append(f"{entry['file']:<72} {entry['lines']:>7} {entry['covered_lines']:>7} "
                    f"{entry['line_percent']:>6.1f}% {func_percent:>6.1f}%")
    rows.append("-" * len(rows[0]))
    for name, values in sorted(packages.items()):
        rows.append(f"{'[package] ' + name:<72} {values['lines']:>7} {values['covered_lines']:>7} "
                    f"{100.0 * values['covered_lines'] / max(1, values['lines']):>6.1f}% "
                    f"{100.0 * values['covered_functions'] / max(1, values['functions']):>6.1f}%")
    rows.append(f"{'[overall]':<72} {total_lines:>7} {total_covered:>7} {overall:>6.1f}% "
                f"{100.0 * total_covered_functions / max(1, total_functions):>6.1f}%")
    text = "\n".join(rows) + "\n"
    (args.output_dir / "coverage_cpp.txt").write_text(text, encoding="utf-8")
    print(text, end="")
    if gcov_failures:
        print(f"WARNING: gcov failed on {len(gcov_failures)} object(s); see coverage_cpp.json",
              file=sys.stderr)
    if args.fail_under is not None and overall < args.fail_under:
        print(f"FAIL: C++ line coverage {overall:.2f}% is below --fail-under {args.fail_under}%",
              file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
