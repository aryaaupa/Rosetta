"""Verification failures must not be reported as RTL bugs caught by tests."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

PATH = Path(__file__).resolve().parents[1] / "engine" / "mutation_test.py"
spec = importlib.util.spec_from_file_location("mutation_runner", PATH)
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def report(tmp_path, content):
    path = tmp_path / "results.xml"
    path.write_text(f'<testsuites><testsuite><testcase name="one" classname="test_edges">{content}</testcase></testsuite></testsuites>')
    return path


def test_real_assertion_counts_as_detection(tmp_path):
    result = runner.read_results(report(tmp_path, '<failure type="AssertionError"/>'), 2, "test_edges")
    assert result.failures == {"one"}


def test_passing_test_is_a_survivor(tmp_path):
    assert not runner.read_results(report(tmp_path, ""), 0, "test_edges").failures


@pytest.mark.parametrize("content", ["<skipped/>", "<error/>", '<failure type="ImportError"/>', '<failure type="CalledProcessError"/>'])
def test_missing_execution_is_not_detection(tmp_path, content):
    with pytest.raises(RuntimeError):
        runner.read_results(report(tmp_path, content), 1, "test_edges")


def test_failed_command_with_passing_xml_is_not_a_detection(tmp_path):
    with pytest.raises(RuntimeError, match="make exited"):
        runner.read_results(report(tmp_path, ""), 2, "test_edges")


def test_missing_simulator_does_not_reuse_stale_results(tmp_path, monkeypatch):
    report(tmp_path, '<failure type="AssertionError"/>')
    monkeypatch.setattr(runner.subprocess, "run", lambda *a, **kw: SimpleNamespace(
        returncode=2, stdout="", stderr="iverilog: not found"))
    with pytest.raises(RuntimeError, match="infrastructure failed"):
        runner.run_module("src", "test_edges", tmp_path, {})
    assert not (tmp_path / "results.xml").exists()


def test_empty_xml_is_not_a_simulation_pass(tmp_path):
    path = tmp_path / "results.xml"
    path.write_text("<testsuites/>")
    with pytest.raises(RuntimeError, match="no test cases"):
        runner.read_results(path, 0, "test_edges")
