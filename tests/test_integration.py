"""End-to-end: real firmware binaries + link emulator + gateway.

The fixed release must pass every test case. The baseline must keep failing
exactly the test cases that exposed its defects, so the regressions stay
reproducible."""
import shutil
from pathlib import Path

import pytest

from vibnode.testcases import run_suite

BASELINE_EXPECTED_FAIL = {"TC-03", "TC-05", "TC-06", "TC-07", "TC-08", "TC-10"}


@pytest.fixture(scope="module")
def fixed(tmp_path_factory):
    return run_suite("1.1", "1.1", Path(tmp_path_factory.mktemp("fixed")), verbose=False)


@pytest.fixture(scope="module")
def baseline(tmp_path_factory):
    return run_suite("1.0", "1.0", Path(tmp_path_factory.mktemp("baseline")), verbose=False)


def test_fixed_release_passes_every_test_case(fixed):
    failed = [(r.tc, r.checks) for r in fixed if r.passed is False]
    assert not failed


def test_mqtt_case_ran_when_broker_available(fixed):
    tc11 = next(r for r in fixed if r.tc == "TC-11")
    if shutil.which("mosquitto"):
        assert tc11.passed is True
    else:
        assert tc11.passed is None


def test_baseline_reproduces_known_defects(baseline):
    failed = {r.tc for r in baseline if r.passed is False}
    assert failed == BASELINE_EXPECTED_FAIL
