"""The app id of the "open app" route must not lead out of the repos folder."""

import subprocess
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from robotics_mcp.server import RoboticsConfig, RoboticsMCP


@pytest.fixture(scope="module")
def client():
    server = RoboticsMCP(config=RoboticsConfig(enable_http=True))
    return TestClient(server.http_app, raise_server_exceptions=False)


@pytest.fixture
def ensure(client, monkeypatch):
    started = []

    def popen(cmd, **kwargs):
        started.append(cmd)
        raise OSError("not started in tests")

    def call(app_id):
        with monkeypatch.context() as m:
            m.setattr(subprocess, "Popen", popen)
            m.setattr(Path, "exists", lambda self: True)
            client.post("/api/apps/ensure", json={"id": app_id, "port": 1})
        return started

    return call


@pytest.mark.parametrize("app_id", ["../evil", "..", "..-mcp", "a/../../evil", "C:/evil", r"\\host\share", "/evil"])
def test_id_that_leaves_the_repos_folder_starts_nothing(ensure, app_id):
    assert ensure(app_id) == []


def test_registry_id_still_starts(ensure):
    assert len(ensure("yahboom-mcp")) == 1
