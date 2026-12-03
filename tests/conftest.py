"""Shared helpers: copy the synthetic fixture tree and tweak aircraft files."""

from __future__ import annotations

import shutil
from collections.abc import Callable
from pathlib import Path
from typing import Any

import pytest
import yaml

FIXTURES = Path(__file__).parent / "fixtures"
REPO = Path(__file__).parent.parent


@pytest.fixture
def data_root(tmp_path: Path) -> Path:
    """A writable copy of tests/fixtures."""
    root = tmp_path / "data"
    shutil.copytree(FIXTURES, root)
    return root


AircraftWriter = Callable[[Callable[[dict[str, Any]], None]], Path]


@pytest.fixture
def make_aircraft(data_root: Path) -> AircraftWriter:
    """Write a modified copy of testquad.yaml and return its path."""

    def write(modify: Callable[[dict[str, Any]], None], name: str = "variant") -> Path:
        base = yaml.safe_load((data_root / "aircraft" / "testquad.yaml").read_text())
        modify(base)
        path = data_root / "aircraft" / f"{name}.yaml"
        path.write_text(yaml.safe_dump(base))
        return path

    return write
