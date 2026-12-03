# CLAUDE.md

Guidance for Claude (and anyone else) working in this repo. Keep it current: see
[Documentation](#documentation).

## Project

`lift-sim` is a data-driven 6-DOF physics simulation of the NDLift VTOL, driven by
ArduPilot through the JSON SITL interface. What we build here will eventually fly
**real hardware**, so correctness and testing come before speed.

| Path | Contents |
| --- | --- |
| `lift_config/` | Pydantic schema, unit conversion and YAML loader |
| `physics/` | Rigid body, mass, aero, motor, battery, ground, frames, sim loop |
| `aircraft/` | Aircraft definitions (e.g. `v1-tandem.yaml`), owned by Mechanical/Electrical |
| `motors/`, `batteries/`, `environment/` | Component and environment YAML |
| `scenarios/`, `params/`, `scripts/`, `viz/` | Test scenarios, ArduPilot params, tooling, visualization |
| `tests/` | pytest suite; `tests/fixtures/` holds test-only YAML |

Tooling (see `pyproject.toml`): Python >= 3.11, `pytest`, `ruff` (line length 100), `mypy`.

## Workflow

- **One branch per feature**, created from `main`, named by type:
  `feat/<name>`, `fix/<name>`, `docs/<name>`, `test/<name>`, `chore/<name>`,
  `refactor/<name>` (kebab-case, e.g. `feat/motor-thrust-curve`).
- **Commits**: small and focused, with conventional messages (`feat:`, `fix:`,
  `test:`, `docs:`, `chore:`, `refactor:`). No limit on how many, but each one should
  be a meaningful step and not noise.
- **Every feature ends in a Pull Request.** PRs are how Claude's work gets reviewed.

### Never push without authorization

- Work **locally only**. Never `git push`, never open a PR, without the user's
  explicit approval **for that push**.
- When the work is ready, stop and ask. Only after approval: push the branch and
  open the PR.
- Approval for one push does not cover later pushes.

## Documentation

Documentation matters as much as code.

- When you change something important (behaviour, interfaces, config format,
  conventions), update the related docs in the same PR: README, docstrings and this file.
- **Every PR updates CLAUDE.md** with any new context that would help future work
  (new modules, decisions, known issues, gotchas).

## Testing and hardware safety

- **Everything must work in simulation before it runs on real hardware.** No exceptions.
- Run `pytest` before saying a change works. Also run `ruff check .` and `mypy`.
- Report results honestly: if something fails, say so and include the output.
- **New physics needs a unit test with a hand-checkable case**, such as hover
  equilibrium, free fall or pure torque, where the expected answer can be worked out
  on paper.

## Conventions

- **SI units internally.** YAML may use lb/in etc. with explicit unit suffixes;
  convert on load (`lift_config/units.py`, `lift_config/loader.py`).
- **`aircraft/*.yaml` is owned by Mechanical/Electrical.** Never change its values to
  make a test pass. Values marked `# ESTIMATE` are guesses, not data.
- **JSON SITL packet format** comes from
  `$ARDUPILOT_HOME/libraries/SITL/examples/JSON/`. Read it; don't guess.

## Rules

- Don't tune controller gains or physics constants to hide a failing scenario.
  Report the failure and the numbers.
- Wing lift in hover is an open question (assumed 90% of thrust). Never assume the
  wing adds lift beyond thrust.
- Don't edit the ArduPilot fork from this repo. Firmware changes go in a separate PR
  on `NDLift/ardupilot`.
- Ask before adding a dependency.
