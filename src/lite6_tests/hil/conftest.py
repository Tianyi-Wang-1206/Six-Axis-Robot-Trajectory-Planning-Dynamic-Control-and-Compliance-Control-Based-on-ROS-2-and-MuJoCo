"""Persist pytest outcomes next to each live test's logs and telemetry."""
import json
import pathlib
import fcntl
import os
import pytest


@pytest.fixture(scope="session", autouse=True)
def exclusive_live_simulation():
    # Share the lock across workspace checkouts and direct pytest invocations.
    with open(f"/tmp/lite6_live_tests_{os.geteuid()}.lock", "a", encoding="utf-8") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            pytest.fail("Another live simulation test session owns the test lock")
        yield
        fcntl.flock(lock, fcntl.LOCK_UN)


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    outcome = yield
    report = outcome.get_result()
    for key, value in item.user_properties:
        if key == "artifacts":
            path = pathlib.Path(value)
            (path / f"pytest_{report.when}.json").write_text(json.dumps({
                "nodeid": report.nodeid, "outcome": report.outcome, "duration": report.duration,
                "failure": str(report.longrepr) if report.failed else "",
            }, indent=2), encoding="utf-8")
