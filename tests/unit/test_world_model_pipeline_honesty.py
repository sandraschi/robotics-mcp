"""The world-model pipeline stages must never present mock numbers as model output."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

PIPELINE = Path(__file__).resolve().parents[2] / "pipeline"


def _load(filename: str):
    # The stage files start with a digit, so a normal import statement cannot reach them.
    name = "stage_" + filename.removesuffix(".py")
    spec = importlib.util.spec_from_file_location(name, PIPELINE / filename)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def genie():
    return _load("11_genie4_world_model_evaluator.py")


@pytest.fixture(scope="module")
def cosmos():
    return _load("12_cosmos_world_foundation_runner.py")


@pytest.mark.parametrize("key", [None, "some-key"])
def test_genie_live_mode_is_not_implemented(genie, monkeypatch, key):
    monkeypatch.delenv("GOOGLE_API_KEY", raising=False)
    if key:
        monkeypatch.setenv("GEMINI_API_KEY", key)
    else:
        monkeypatch.delenv("GEMINI_API_KEY", raising=False)
    with pytest.raises(NotImplementedError, match="not_implemented"):
        genie.Genie4WorldModelEvaluator(mode="live")


def test_genie_rejects_unknown_mode(genie):
    with pytest.raises(ValueError, match="mode"):
        genie.Genie4WorldModelEvaluator(mode="lvie")


def test_genie_live_cli_fails_and_writes_no_report(genie, monkeypatch, capsys, tmp_path):
    out = tmp_path / "report.json"
    monkeypatch.setattr(sys, "argv", ["stage11", "--mode", "live", "--out", str(out)])
    assert genie.main() == 2
    assert json.loads(capsys.readouterr().out)["error_type"] == "not_implemented"
    assert not out.exists()


def test_genie_mock_report_names_no_model(genie):
    report = genie.Genie4WorldModelEvaluator().generate_rollout("wet floor")
    assert report.execution_mode == "mock"
    assert report.metadata["foundation_model"] is None
    assert report.metadata["model_called"] is False


def test_genie_mock_numbers_are_unchanged(genie):
    report = genie.Genie4WorldModelEvaluator().generate_rollout("wet floor with a box")
    assert len(report.frames) == 32
    assert report.frames[0].friction_coefficient == 0.36
    assert "hazard:dynamic_obstacle" in report.frames[14].semantic_labels


def test_cosmos_report_says_mock(cosmos):
    report = cosmos.NVIDIACosmosRunner(force_single_gpu=True).run_rollout("wet stone")
    assert report.execution_mode == "mock"
    assert report.metadata["model_called"] is False
    assert report.model_name != "NVIDIA Cosmos WFM"
