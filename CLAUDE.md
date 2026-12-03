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

## Notes and decisions

Context that is not obvious from the code. Add to it in every PR.

### Config layer (`lift_config/`)

- `units.py`: unit tables and `convert_quantities`. `schema.py`: pydantic models;
  each `QuantityModel` declares `unit_fields`, and a before-validator turns
  `<field>_<unit>` keys into SI values. Exactly one unit suffix is allowed per field.
- `loader.py`: `load_aircraft` resolves aircraft -> motor and battery files and checks
  cross-references (unknown ids, duplicate servo channels). Errors are collected and
  raised together as `ConfigError` (one line per problem, with file and field).
- A literal `TODO` value marks a file as incomplete. Such a file may exist, but an
  aircraft that references it raises `IncompleteConfigError`.
- `motors/eV10.yaml` stays all-TODO until we have the CR Flight datasheet. Never fill it
  from memory or by guessing.
- Lines tagged `# ESTIMATE` are collected into `LoadedAircraft.estimates` so they can be
  listed and replaced.

- `loader.py` uses a strict yaml loader that rejects duplicate keys (plain PyYAML keeps
  the last one silently, which hid a real bug once).
- Surfaces have two flags: `reversed` is physical (the sim flips the deflection) and
  `ap_reversed` is firmware (`SERVOn_REVERSED` in the generated params). Keep them
  separate so a side is never flipped twice.
- `summary.py` + `python -m lift_config [files]`: validates config and prints mass, CG,
  thrust-to-weight and hover point. `gen_params.py` writes `SERVOn_*` params from the
  yaml (`--params`).

### Physics (`physics/`)

- Frame conventions are documented once, in `physics/__init__.py` (NED world, FRD body,
  quaternion `[w, x, y, z]` body->NED, specific force for the IMU). Read it first.
- RK4 at a fixed 1 ms step. Motor and aero forces are held constant over a step; ground
  contact and rotational damping are evaluated inside each RK stage.
- Prop wash over the wing (`aero.py`): in hover the wing turns at most
  `wing_lift_factor` (0.9, ESTIMATE) of the thrust. The total force from a motor + its
  wing never exceeds the thrust. Tests assert this; don't change the model to add lift.
- Motor tables interpolate bilinearly in (throttle, voltage); spin-up lag uses the exact
  first-order step `1 - exp(-dt/tau)`. Battery voltage = OCV(SoC) - I*R with the
  previous step's current.
- Hot loop: `physics/frames.py` has its own `cross`, because `np.cross` dominated runtime
  on 3-vectors.

### 3D view (`viz/`)

- `viz/geometry.py` holds pure transforms (tested without meshcat); `meshcat_view.py`
  draws. Meshcat is an optional extra (`.[viz]`), so nothing else may import `viz` at
  module level.
- Colours, sizes and update rate in `meshcat_view.py` are display choices, not aircraft
  data, so they may live in code.

### SITL bridge (`sitl_bridge.py`, `scripts/run_sitl.sh`, `params/`)

- Protocol (from `libraries/SITL/examples/JSON/` and `SIM_JSON.cpp`): servo packet
  `<HHI16H>` magic 18458 or `<HHI32H>` magic 29569; reply `\n{json}\n` to the sender.
  A frame_count that goes backwards means SITL restarted: reset the sim. A repeated
  frame gets a reply without stepping. The JSON backend ignores wind, so we don't send it.
- `sim_vehicle.py -f JSON` has no ArduPlane frame entry and loads no default params, so
  `params/sitl-common.parm` repeats the SITL essentials from `models/plane.parm`.
- `--add-param-file` values are *defaults*: they only apply after wiping EEPROM (`-w`),
  which is why `run_sitl.sh` wipes unless `KEEP_EEPROM=1`. `--speedup` must be an int.
- Arming needs `Q_ASSIST_SPEED` set (not 0) on non-tailsitters.
- Output callbacks (CSV, viewer) run inside the bridge loop; an exception there is
  counted in `callback_errors` and never stops stepping.
- Status: SITL connects, EKF aligns and uses GPS on the reference quad fixture. A full
  armed flight has not been verified yet.

### Scenarios (`scenarios/`)

- `scenarios/common.py`: `run()` starts the bridge in-process plus
  `sim_vehicle.py --no-mavproxy -w`, connects pymavlink on `tcp:127.0.0.1:5760` and
  times everything in *sim* time. Thresholds are test criteria at the top of each file.
- `tests/fixtures/aircraft/sitl-quadx.yaml` is a reference quad X that stock ArduPlane
  quadplane code can fly: use it to separate bridge bugs from v1 tuning problems.
- Status: not yet verified end to end. The last run of `takeoff_hover` on the reference
  quad got EKF/GPS healthy and then failed pre-arm on `Q_ASSIST_SPEED` (now set to -1
  in the fixture, not yet re-run). v1-tandem has no frame class or gains yet
  (`params/v1-tandem-tuning.parm`), so its scenarios are expected to fail until the
  software team configures it.

### Repo state

- Work is landing as a stack of small PRs: config -> physics + summary CLI -> SITL
  bridge -> 3D view -> scenarios -> CI. `pyproject.toml` lists only packages and
  dependencies that already exist; add new ones in the PR that adds their code.
- CI (`.github/workflows/ci.yml`): ruff, ruff format, mypy, pytest and
  `python -m lift_config` on Python 3.11 and 3.12. It does not run SITL scenarios.
- `.github/pull_request_template.md` is written for undergrad CS/CPEG reviewers. Fill
  in every section; keep the language plain.
- The `lift-v1` branch of NDLift/ardupilot does not exist yet (only `master`). The JSON
  protocol was read from `master`'s `libraries/SITL/examples/JSON/`.
