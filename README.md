# lift-sim

Physics simulation of the NDLift VTOL (DARPA Lift Challenge 2028) for flight-control
development before the aircraft exists. ArduPilot will fly the simulated aircraft
through its JSON SITL (software-in-the-loop) interface.

The design is still changing, so **every number that describes the aircraft lives in
yaml files** that Mechanical and Electrical edit. The Python code holds no aircraft,
motor or battery numbers.

> Status: being built in small PRs. So far: the **configuration layer** (yaml files,
> schema, unit conversion, validation) the **physics model**, a **3D view** and the
> **ArduPilot SITL bridge**. Flight scenarios come in a later PR.

## Setup (Ubuntu or WSL2)

```bash
sudo apt install python3 python3-venv     # Python 3.11 or newer
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
pytest                                     # all tests should pass
```

## Load an aircraft

```python
from lift_config import load_aircraft

ac = load_aircraft("aircraft/v1-tandem.yaml")
print(ac.aircraft.mass.empty)  # 6.80388555  (kg: the yaml says 15 lb)
print(len(ac.estimates))  # how many values are still guesses
```

`load_aircraft` reads the aircraft file and the motor and battery files it names,
converts everything to SI units and checks it. If something is wrong it raises
`ConfigError` with one line per problem (file, field, reason).

## Where the data lives

| Folder | Contents | Owner |
| --- | --- | --- |
| `aircraft/` | Geometry, mass, motors, control surfaces, servo channels | Mechanical / Electrical |
| `motors/` | Motor + propeller thrust/current tables | Electrical |
| `batteries/` | Cells, capacity, internal resistance, voltage curve | Electrical |
| `environment/` | Gravity, air density, field location | Software |

### Units: put the unit in the key name

Every number's key ends in its unit, so nobody has to guess:

```yaml
mass:
  empty_lb: 15.0            # pounds -> converted to kg on load
  empty_cg_in: [-31, 0, 1]  # inches -> converted to m
```

Use whichever unit your source uses (`mass_g`, `mass_kg`, `thrust_lbf`, `thrust_kgf`...).
The allowed suffixes are listed in `lift_config/units.py`. Inside the code everything
is SI (kg, m, s, N, rad).

### ESTIMATE and TODO

- `# ESTIMATE - replace with measured` after a value means it is a guess. Replace it
  with a measured value and name the source (`# source: scale, 2027-01-10`).
- `TODO` as a value means "unknown, do not guess". A file may contain TODOs (see
  `motors/eV10.yaml`, waiting for its datasheet), but loading an aircraft that uses
  such a file fails with a clear message.

### Coordinate frames

- **Body frame, FRD:** x forward, y right, z down. Positions are measured from the
  datum named in the aircraft file (the CAD origin).
- **World frame, NED:** x north, y east, z down (so altitude is `-z`).

## Check an aircraft file

After editing any yaml, run:

```bash
python -m lift_config aircraft/v1-tandem.yaml      # one aircraft
python -m lift_config                              # every file in the repo
python -m lift_config aircraft/v1-tandem.yaml --list-estimates
```

It prints mass, centre of gravity, thrust-to-weight at full load and with a sagging
battery, and the throttle needed to hover. It exits with an error (and the file and field)
if anything is wrong. With `--params build/v1-tandem.parm` it also writes the ArduPilot
servo mapping for the aircraft.

## 3D view (optional)

`viz/` draws the aircraft in a browser with [Meshcat](https://github.com/meshcat-dev/meshcat-python):
wings, control surfaces and motors come straight from the aircraft yaml (or a CAD export
if `visual.stl_path` is set). Each motor gets a red arrow whose length shows its thrust,
and surfaces rotate as they deflect. Install it with `pip install -e ".[viz,dev]"`. Start
the bridge with `--viz` (or `SIM_VIZ=1 scripts/run_sitl.sh ...`) and open the printed URL.

## Fly it with ArduPilot SITL

SITL ("software in the loop") is ArduPilot's real flight code compiled for a PC. With
`-f JSON` it sends motor and servo outputs over UDP to our `sitl_bridge.py`, which steps
the physics and answers with the simulated IMU, position and battery.

```
ArduPlane SITL --(servo PWM, UDP 9002)--> sitl_bridge.py --> physics
              <--(JSON: gyro, accel, position, attitude, battery)--
```

One-time setup: build ArduPlane SITL in the fork (`../ardupilot`, or set `ARDUPILOT_HOME`).
Follow ArduPilot's "Setting up the Build Environment (Linux/Ubuntu)" guide, then:

```bash
cd ../ardupilot
./waf configure --board sitl && ./waf plane
```

Run:

```bash
scripts/run_sitl.sh aircraft/v1-tandem.yaml
# options: SIM_VIZ=1 (3D view)  SIM_CSV=logs/run.csv  SIM_CONSOLE=0  KEEP_EEPROM=1
```

The script validates the aircraft, writes `build/<aircraft>.parm` (servo mapping from the
yaml), starts the bridge and then `sim_vehicle.py -v ArduPlane -f JSON` with
`params/sitl-common.parm`, the generated file and `params/<aircraft>-tuning.parm`.
The tuning file belongs to the software team; for v1 it is still empty (no frame class
or gains chosen yet), so v1 will not fly well until it is filled in.

## Flight scenarios

Automated test flights through SITL, driven over MAVLink with `pymavlink`:

| Scenario | What it checks |
| --- | --- |
| `takeoff_hover` | Climb to 10 m at full payload and hold altitude, attitude and position |
| `payload_release` | Drop the payload in hover (gripper servo) and re-stabilise |
| `crosswind` | Wind steps while holding position |
| `motor_saturation` | How close the motors get to full throttle, and whether attitude holds |
| `battery_sag` | Long hover: the sim's battery voltage matches what ArduPilot reports |

```bash
python -m scenarios.takeoff_hover aircraft/v1-tandem.yaml [--speedup 5]
python -m scenarios.takeoff_hover tests/fixtures/aircraft/sitl-quadx.yaml   # reference quad
```

Each run prints PASS/FAIL per check, exits 1 on failure and writes a CSV to `logs/`.
`sim_vehicle.py` needs ArduPilot's Python tools (MAVProxy, pexpect, empy) on `PATH`.
Pass/fail thresholds sit at the top of each scenario file. If a scenario fails, report
the numbers; don't loosen the thresholds or the physics to make it pass.

## Physics model (short version)

- 6 degrees of freedom: position and attitude, integrated with RK4 at 1 ms.
- Motors: thrust and current from the motor's table, read at the battery's present
  (sagging) voltage, with a first-order spin-up delay.
- Prop wash over the wing: in hover the wing turns the slipstream downward, but can
  never produce more force than the thrust. It is assumed to deliver 90% of it
  (`wing_lift_factor`, an ESTIMATE). In forward flight the wing lifts normally.
- Control surfaces: force proportional to deflection and to the dynamic pressure they
  see (prop wash plus airspeed).
- Ground: spring-damper contact points with friction.

Frame conventions are in the docstring of `physics/__init__.py`.

### Known limitations

- Quasi-steady aerodynamics; a simple slipstream model; no ground effect.
- The 0.9 wing lift factor in hover is an assumption, not a measurement.
- Motor time limits (thermal) are flagged, not enforced.

## Continuous integration

Every pull request runs `.github/workflows/ci.yml` on Python 3.11 and 3.12: ruff (lint
and format), mypy, pytest, and `python -m lift_config` over every yaml file in the repo.
SITL scenarios are not run in CI (they need an ArduPilot build); run them locally.
