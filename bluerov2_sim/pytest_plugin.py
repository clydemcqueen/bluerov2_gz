"""Pytest options and fixtures for bluerov2_gz Gazebo + ArduSub SITL tests."""

from __future__ import annotations

import os
import re
from pathlib import Path
from typing import Any, Callable, Iterator

import pytest

from .session import GazeboSimSession, SimConfig


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line(
        "filterwarnings",
        r"ignore:Type google\.protobuf\.pyext\._message\..* uses PyType_Spec with a metaclass:DeprecationWarning",
    )
    config.addinivalue_line(
        "filterwarnings",
        r"ignore:datetime\.datetime\.utcfromtimestamp\(\) is deprecated:DeprecationWarning:google\.protobuf\.internal\.well_known_types",
    )


def pytest_addoption(parser: pytest.Parser) -> None:
    group = parser.getgroup("bluerov2_sim")
    group.addoption(
        "--sim-speedup",
        type=float,
        default=None,
        help="Override ArduSub SITL speedup factor (defaults to BLUEROV2_TEST_SPEEDUP or 1.0)",
    )
    group.addoption(
        "--sim-artifacts-dir",
        type=str,
        default=None,
        help="Directory for per-test simulation artifacts (defaults to BLUEROV2_ARTIFACTS_DIR or tmp_path)",
    )
    group.addoption(
        "--sim-gui",
        action="store_true",
        default=False,
        help="Run Gazebo with GUI instead of headless mode",
    )


def _sanitize_nodeid(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", name).strip("_") or "sim_test"


@pytest.fixture
def gazebo_sim_factory(
    request: pytest.FixtureRequest,
    tmp_path: Path,
) -> Iterator[Callable[..., GazeboSimSession]]:
    """Return a factory creating GazeboSimSession instances with per-test artifact dirs."""
    speedup_opt = request.config.getoption("--sim-speedup")
    if speedup_opt is None:
        env_speedup = os.environ.get("BLUEROV2_TEST_SPEEDUP")
        speedup_opt = float(env_speedup) if env_speedup else None

    artifacts_opt = request.config.getoption("--sim-artifacts-dir") or os.environ.get(
        "BLUEROV2_ARTIFACTS_DIR"
    )
    headless_default = not bool(request.config.getoption("--sim-gui"))
    created: list[GazeboSimSession] = []

    def _make_sim(**kwargs: Any) -> GazeboSimSession:
        if "speedup" not in kwargs and speedup_opt is not None:
            kwargs["speedup"] = speedup_opt
        if "headless" not in kwargs:
            kwargs["headless"] = headless_default
        if "run_dir" not in kwargs:
            if artifacts_opt:
                base = Path(artifacts_opt) / _sanitize_nodeid(request.node.name)
            else:
                base = tmp_path / "sim_run"
            if len(created) > 0:
                base = base.parent / f"{base.name}_{len(created)}"
            kwargs["run_dir"] = base
        session = GazeboSimSession(SimConfig(**kwargs))
        created.append(session)
        return session

    yield _make_sim

    for sess in created:
        if sess._gz_proc is not None or sess._ardusub_proc is not None:
            sess.__exit__(None, None, None)


@pytest.fixture
def bluerov2_ping_sim(
    gazebo_sim_factory: Callable[..., GazeboSimSession],
) -> GazeboSimSession:
    """Preconfigured GazeboSimSession for bluerov2_ping.world with JSON rangefinder."""
    return gazebo_sim_factory(
        world="bluerov2_ping.world",
        extra_params={
            "RNGFND1_TYPE": 100,
            "RNGFND1_ORIENT": 25,
            "RNGFND1_FUNCTION": 0,
            "RNGFND1_MIN": 0.2,
            "RNGFND1_MAX": 50.0,
            "RNGFND1_POS_X": -0.18,
            "RNGFND1_POS_Z": -0.095,
            "FS_GCS_ENABLE": 0,
        },
    )
