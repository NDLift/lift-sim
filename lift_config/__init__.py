"""Aircraft, motor, battery and environment configuration: schema, loading and validation.

All numbers describing the aircraft live in yaml files. This package converts them to SI
units, validates them and resolves cross-references (aircraft -> motor model -> battery).
"""

from lift_config.loader import (
    ConfigError,
    IncompleteConfigError,
    LoadedAircraft,
    load_aircraft,
    load_environment,
)

__all__ = [
    "ConfigError",
    "IncompleteConfigError",
    "LoadedAircraft",
    "load_aircraft",
    "load_environment",
]
