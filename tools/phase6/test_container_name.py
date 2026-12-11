"""Phase 6 Task 1: the host tools read the container's name from MM_CONTAINER (design 5.2: what a PC needs)."""
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
DEFAULT = "mm-motion-planning-ma-robot-sim-1"
CONSTANT = ["tools/plant/plant_campaign.py", "tools/plant/model_rollout.py", "tools/plant/compare_lidar.py",
            "tools/medium_bench.py"]


def constant_of(path, env):
    code = (f"import sys; sys.path.insert(0, {str((ROOT / path).parent)!r}); "
            f"import {Path(path).stem} as m; print(m.CONTAINER)")
    return subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True,
                          env=dict(os.environ, **env)).stdout.strip()


@pytest.mark.parametrize("path", CONSTANT)
def test_the_container_name_comes_from_the_environment(path):
    assert constant_of(path, {"MM_CONTAINER": "mm-stack-2-stack-1"}) == "mm-stack-2-stack-1"


@pytest.mark.parametrize("path", CONSTANT)
def test_the_container_name_defaults_to_the_development_container(path):
    env = {k: v for k, v in os.environ.items() if k != "MM_CONTAINER"}
    code = (f"import sys; sys.path.insert(0, {str((ROOT / path).parent)!r}); "
            f"import {Path(path).stem} as m; print(m.CONTAINER)")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=True, env=env)
    assert out.stdout.strip() == DEFAULT


def test_run_nav_scenario_takes_the_default_from_the_environment():
    out = subprocess.run([sys.executable, str(ROOT / "tools/run_nav_scenario.py"), "--help"], capture_output=True,
                         text=True, check=True, env=dict(os.environ, MM_CONTAINER="mm-stack-2-stack-1"))
    assert "mm-stack-2-stack-1" in out.stdout
