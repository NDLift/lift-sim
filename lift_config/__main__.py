"""Validate config files and print a sanity summary.

    python -m lift_config                       # check every file in the repo
    python -m lift_config aircraft/v1-tandem.yaml [--list-estimates]
    python -m lift_config aircraft/v1-tandem.yaml --params build/v1-tandem.parm

Exit status 1 if any file is invalid, or if an aircraft references an incomplete (TODO)
file. A motor/battery template that is incomplete but unused only prints a note.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from lift_config.gen_params import write_parm
from lift_config.loader import (
    ConfigError,
    IncompleteConfigError,
    default_data_root,
    load_aircraft,
    load_battery,
    load_environment,
    load_motor,
)
from lift_config.summary import format_summary, summarize

REPO_ROOT = Path(__file__).resolve().parent.parent
_LOADERS = {"motors": load_motor, "batteries": load_battery, "environment": load_environment}


def _all_files(root: Path) -> list[Path]:
    return sorted(
        p
        for d in ("aircraft", "motors", "batteries", "environment")
        for p in (root / d).glob("*.yaml")
    )


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(
        prog="python -m lift_config",
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    ap.add_argument("files", nargs="*", type=Path, help="yaml files (default: all in the repo)")
    ap.add_argument("--environment", type=Path, help="environment yaml for the summary")
    ap.add_argument("--list-estimates", action="store_true", help="list every ESTIMATE value")
    ap.add_argument("--params", type=Path, help="write ArduPilot actuator params (one aircraft)")
    ap.add_argument("--quiet", action="store_true", help="no summary, only errors")
    args = ap.parse_args(argv)

    files = args.files or _all_files(REPO_ROOT)
    aircraft_files = [f for f in files if f.resolve().parent.name == "aircraft"]
    if args.params and len(aircraft_files) != 1:
        ap.error("--params needs exactly one aircraft file")

    failed = False
    for path in files:
        kind = path.resolve().parent.name
        try:
            if kind == "aircraft":
                loaded = load_aircraft(path)
                env_path = args.environment or (
                    default_data_root(path) / "environment" / "default.yaml"
                )
                if not args.quiet:
                    summary = summarize(loaded, load_environment(env_path))
                    print(format_summary(summary, args.list_estimates))
                else:
                    print(f"OK          {path}")
                if args.params:
                    print(f"wrote {write_parm(loaded, args.params)}")
            elif kind in _LOADERS:
                _LOADERS[kind](path)
                print(f"OK          {path}")
            else:
                print(f"SKIPPED     {path} (not in aircraft/, motors/, batteries/ or environment/)")
        except IncompleteConfigError as exc:
            if kind == "aircraft":
                failed = True
                print(f"INVALID     {path}", file=sys.stderr)
                for p in exc.problems:
                    print(f"  {p}", file=sys.stderr)
            else:
                print(f"INCOMPLETE  {path} (template with TODO values; fine while unused)")
        except ConfigError as exc:
            failed = True
            print(f"INVALID     {path}", file=sys.stderr)
            for p in exc.problems:
                print(f"  {p}", file=sys.stderr)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
