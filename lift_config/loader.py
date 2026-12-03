"""Load yaml files, validate them and resolve cross-file references.

Directory layout (``data_root`` defaults to the parent of the aircraft file's folder)::

    <data_root>/aircraft/<name>.yaml
    <data_root>/motors/<model>.yaml
    <data_root>/batteries/<model>.yaml
    <data_root>/environment/<name>.yaml
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, TypeVar

import yaml
from pydantic import BaseModel, ValidationError

from lift_config.schema import Aircraft, BatteryModel, Environment, MotorModel

TODO_MARKER = "TODO"
ESTIMATE_MARKER = "# ESTIMATE"

M = TypeVar("M", bound=BaseModel)


class ConfigError(Exception):
    """One or more problems in configuration files."""

    def __init__(self, problems: list[str]) -> None:
        self.problems = problems
        super().__init__("\n".join(problems))


class IncompleteConfigError(ConfigError):
    """A file still contains TODO placeholders (e.g. a datasheet not yet in hand)."""


@dataclass(frozen=True)
class Estimate:
    """A yaml line marked ``# ESTIMATE``."""

    file: Path
    line: int
    key: str


@dataclass(frozen=True)
class LoadedAircraft:
    """An aircraft with its motor models and battery resolved."""

    path: Path
    aircraft: Aircraft
    motor_models: dict[str, MotorModel]
    battery: BatteryModel
    estimates: tuple[Estimate, ...] = field(default=())

    def motor_model(self, motor_id: str) -> MotorModel:
        for m in self.aircraft.motors:
            if m.id == motor_id:
                return self.motor_models[m.model]
        raise KeyError(motor_id)


class _StrictLoader(yaml.SafeLoader):
    """SafeLoader that rejects duplicate keys (plain PyYAML keeps the last one silently)."""


def _construct_mapping(loader: _StrictLoader, node: yaml.MappingNode) -> dict[Any, Any]:
    seen: set[Any] = set()
    for key_node, _ in node.value:
        key = loader.construct_object(key_node)
        if key in seen:
            raise yaml.constructor.ConstructorError(
                None, None, f"duplicate key '{key}'", key_node.start_mark
            )
        seen.add(key)
    return loader.construct_mapping(node)


_StrictLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_mapping)


def read_yaml(path: Path) -> Any:
    if not path.is_file():
        raise ConfigError([f"{path}: file not found"])
    try:
        with path.open(encoding="utf-8") as f:
            return yaml.load(f, Loader=_StrictLoader)
    except yaml.YAMLError as exc:
        raise ConfigError([f"{path}: invalid yaml: {exc}"]) from exc


def find_todos(data: Any, prefix: str = "") -> list[str]:
    """Paths of every value equal to the TODO marker (also inside lists)."""
    found: list[str] = []
    if isinstance(data, dict):
        for k, v in data.items():
            found += find_todos(v, f"{prefix}.{k}" if prefix else str(k))
    elif isinstance(data, list):
        for i, v in enumerate(data):
            found += find_todos(v, f"{prefix}[{i}]")
    elif isinstance(data, str) and data.strip().upper() == TODO_MARKER:
        found.append(prefix or "<root>")
    return found


_KEY_RE = re.compile(r"^\s*-?\s*([A-Za-z0-9_]+)\s*:")


def find_estimates(path: Path) -> list[Estimate]:
    """Lines carrying the ``# ESTIMATE`` comment, with the key they belong to."""
    out: list[Estimate] = []
    for i, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        if ESTIMATE_MARKER in line and not line.lstrip().startswith("#"):
            match = _KEY_RE.match(line)
            out.append(Estimate(path, i, match.group(1) if match else line.strip()))
    return out


def format_validation_error(path: Path, exc: ValidationError) -> list[str]:
    problems = []
    for err in exc.errors():
        loc = ".".join(str(p) for p in err["loc"]) or "<root>"
        msg = err["msg"].removeprefix("Value error, ")
        problems.append(f"{path}: {loc}: {msg}")
    return problems


def parse_model(path: Path, model: type[M]) -> M:
    """Read and validate one file. Raises IncompleteConfigError if it has TODO values."""
    data = read_yaml(path)
    todos = find_todos(data)
    if todos:
        raise IncompleteConfigError(
            [f"{path}: incomplete, {len(todos)} value(s) still TODO: {', '.join(todos)}"]
        )
    if not isinstance(data, dict):
        raise ConfigError([f"{path}: expected a mapping at the top level"])
    try:
        return model.model_validate(data)
    except ValidationError as exc:
        raise ConfigError(format_validation_error(path, exc)) from exc


def default_data_root(aircraft_path: Path) -> Path:
    return aircraft_path.resolve().parent.parent


def default_environment(aircraft_path: Path) -> Path:
    """environment/default.yaml next to the aircraft's data root, else the repo's."""
    candidate = default_data_root(aircraft_path) / "environment" / "default.yaml"
    if candidate.is_file():
        return candidate
    return Path(__file__).resolve().parent.parent / "environment" / "default.yaml"


def load_motor(path: Path) -> MotorModel:
    return parse_model(path, MotorModel)


def load_battery(path: Path) -> BatteryModel:
    return parse_model(path, BatteryModel)


def load_environment(path: Path) -> Environment:
    return parse_model(path, Environment)


def load_aircraft(path: Path | str, data_root: Path | None = None) -> LoadedAircraft:
    """Load an aircraft and everything it references. Collects all problems before raising."""
    path = Path(path)
    root = data_root if data_root is not None else default_data_root(path)
    aircraft = parse_model(path, Aircraft)
    problems: list[str] = []
    incomplete = False

    motor_models: dict[str, MotorModel] = {}
    estimates = find_estimates(path)
    for name in sorted({m.model for m in aircraft.motors}):
        mpath = root / "motors" / f"{name}.yaml"
        users = ", ".join(m.id for m in aircraft.motors if m.model == name)
        if not mpath.is_file():
            problems.append(
                f"{path}: motor(s) {users} use model '{name}' but {mpath} does not exist"
            )
            continue
        try:
            model = load_motor(mpath)
        except IncompleteConfigError as exc:
            incomplete = True
            problems += [f"{p} (referenced by motor(s) {users})" for p in exc.problems]
            continue
        except ConfigError as exc:
            problems += exc.problems
            continue
        if model.name != name:
            problems.append(f"{mpath}: name '{model.name}' does not match file name '{name}'")
        motor_models[name] = model
        estimates += find_estimates(mpath)

    bpath = root / "batteries" / f"{aircraft.battery}.yaml"
    battery: BatteryModel | None = None
    if not bpath.is_file():
        problems.append(f"{path}: battery '{aircraft.battery}' but {bpath} does not exist")
    else:
        try:
            battery = load_battery(bpath)
            estimates += find_estimates(bpath)
        except IncompleteConfigError as exc:
            incomplete = True
            problems += exc.problems
        except ConfigError as exc:
            problems += exc.problems

    if problems or battery is None:
        raise (IncompleteConfigError if incomplete else ConfigError)(problems)
    return LoadedAircraft(path, aircraft, motor_models, battery, tuple(estimates))
