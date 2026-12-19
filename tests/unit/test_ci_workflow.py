"""Regression tests for CI workflow validity.

Issue #167: ci-standard.yml must not contain merge conflict markers and
must be valid YAML so that GitHub Actions can parse and execute the workflow.
"""

from __future__ import annotations

import pathlib
import re

import pytest

_REPO_ROOT = pathlib.Path(__file__).parents[2]
_CI_WORKFLOW = _REPO_ROOT / ".github" / "workflows" / "ci-standard.yml"

_CONFLICT_MARKERS = ("<<<<<<", "=======", ">>>>>>>")


def test_ci_workflow_has_no_conflict_markers() -> None:
    """Regression for #167: ci-standard.yml must not contain Git conflict markers.

    Merge conflict markers make the file invalid YAML, which prevents GitHub
    Actions from loading the workflow for push/pull_request triggers.
    """
    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    found = [m for m in _CONFLICT_MARKERS if m in text]
    msg = f"Conflict markers found in ci-standard.yml: {found}"
    assert not found, msg


def test_ci_workflow_is_valid_yaml() -> None:
    """ci-standard.yml must parse as valid YAML with expected structure."""
    import yaml  # noqa: PLC0415

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    result = yaml.safe_load(text)
    assert isinstance(result, dict), "ci-standard.yml parsed to unexpected type"
    assert "jobs" in result, "ci-standard.yml is missing 'jobs' key"


def test_ci_workflow_has_required_jobs() -> None:
    """CI workflow must define required CI jobs."""
    import yaml  # noqa: PLC0415

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    result = yaml.safe_load(text)
    jobs = result.get("jobs", {})
    assert "quality-gate" in jobs, "CI workflow is missing 'quality-gate' job"
    assert "tests" in jobs, "CI workflow is missing 'tests' job"
    assert "profiling" in jobs, "CI workflow is missing 'profiling' job"


def test_ci_workflow_profiles_on_schedule_or_manual_only() -> None:
    """Regression for #201: profiling is available without slowing PR CI."""
    import yaml  # noqa: PLC0415

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    result = yaml.safe_load(text)
    triggers = result.get("on", result.get(True, {}))
    profiling = result["jobs"]["profiling"]

    assert "schedule" in triggers, "CI workflow is missing a scheduled trigger"
    assert "workflow_dispatch" in triggers, "CI workflow is missing manual trigger"
    # Fork PR guard (RM#1989) is ANDed in front of the original condition.
    assert profiling["if"] == (
        "(!github.event.pull_request || "
        "github.event.pull_request.head.repo.full_name == github.repository) && "
        "(github.event_name == 'schedule' || github.event_name == 'workflow_dispatch')"
    )


def test_ci_workflow_runs_in_merge_queue() -> None:
    """Required checks must report on merge-queue commits (RM#1890)."""
    import yaml  # noqa: PLC0415

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    result = yaml.safe_load(text)
    triggers = result.get("on", result.get(True, {}))

    assert "merge_group" in triggers, "CI workflow is missing merge_group trigger"


def test_ci_workflow_uploads_line_profiler_report() -> None:
    """Profiling job must produce and upload line_profiler report artifacts."""
    import yaml  # noqa: PLC0415

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    result = yaml.safe_load(text)
    steps = result["jobs"]["profiling"]["steps"]
    run_blocks = "\n".join(step.get("run", "") for step in steps)
    artifact_steps = [
        step
        for step in steps
        if step.get("uses", "").startswith("actions/upload-artifact@")
    ]

    assert "python3 -m kernprof" in run_blocks
    assert "python3 -m line_profiler" in run_blocks
    assert "profiling/model-generation.lprof" in run_blocks
    assert "profiling/model-generation-line-profiler.txt" in run_blocks
    assert artifact_steps, "profiling job must upload the line_profiler reports"


def test_ci_picker_is_zero_polling_and_reversible() -> None:
    """Public CI routing must not inventory the local fleet before starting."""
    import yaml  # noqa: PLC0415

    workflow = yaml.safe_load(_CI_WORKFLOW.read_text(encoding="utf-8"))
    picker = workflow["jobs"]["pick-runner"]
    scripts = "\n".join(step.get("run", "") for step in picker["steps"])

    assert "CI_RUNNER_MODE != 'local'" in picker["runs-on"]
    assert "gh api" not in scripts
    assert "runner=ubuntu-latest" in scripts


def test_lightweight_ci_is_hosted_eligible_but_heavy_jobs_stay_local() -> None:
    """Only lightweight test/gate lanes participate in the hosted fast lane."""
    import yaml  # noqa: PLC0415

    jobs = yaml.safe_load(_CI_WORKFLOW.read_text(encoding="utf-8"))["jobs"]

    # Fork PRs are routed to a hosted runner first (RM#1989).
    assert jobs["tests"]["runs-on"] == (
        "${{ github.event.pull_request && "
        "github.event.pull_request.head.repo.full_name != github.repository && "
        "'ubuntu-latest' || needs.pick-runner.outputs.runner }}"
    )
    assert jobs["tests"]["strategy"]["max-parallel"] == 3
    for job_name in ("benchmarks", "profiling"):
        assert "d-sorg-fleet" in jobs[job_name]["runs-on"]


def test_ci_marker_expressions_use_registered_markers(
    pytestconfig: pytest.Config,
) -> None:
    """Regression for #512: every marker in a CI ``-m`` expression is registered.

    With ``--strict-markers``, pytest 9.2 rejects unknown markers in ``-m``
    expressions; under xdist the usage error surfaces as an INTERNALERROR
    worker crash instead of a readable message.
    """
    declared = pytestconfig.getini("markers")
    registered = {entry.split(":", 1)[0].strip() for entry in declared}

    text = _CI_WORKFLOW.read_text(encoding="utf-8")
    expressions = re.findall(r'-m\s+"([^"]+)"', text)
    used = {
        word
        for expression in expressions
        for word in re.findall(r"[A-Za-z_]\w*", expression)
        if word not in {"and", "or", "not"}
    }

    assert expressions, "expected a -m marker expression in ci-standard.yml"
    assert used <= registered, f"unregistered markers: {sorted(used - registered)}"


def test_ci_profiling_pins_python314_compatible_line_profiler() -> None:
    """Profiling job must pin a line_profiler release with Python 3.14 wheels.

    line_profiler==4.2.0 lacks cp314 wheels and its sdist setup.py fails on
    Python 3.14 with ``AttributeError: 'Constant' object has no attribute 's'``.
    """
    import yaml  # noqa: PLC0415

    workflow = yaml.safe_load(_CI_WORKFLOW.read_text(encoding="utf-8"))
    steps = workflow["jobs"]["profiling"]["steps"]
    install_blocks = "\n".join(
        step.get("run", "")
        for step in steps
        if step.get("name") == "Install profiling dependencies"
    )

    assert "line_profiler==4.2.0" not in install_blocks
    match = re.search(r"line_profiler==(\d+)\.(\d+)", install_blocks)
    assert match is not None, "expected pinned line_profiler==X.Y in profiling job"
    major, minor = int(match.group(1)), int(match.group(2))
    assert (major, minor) >= (5, 1), (
        f"line_profiler=={major}.{minor} must be >= 5.1 for Python 3.14 wheel support"
    )
