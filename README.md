# lift-sim

Physics simulation of the NDLift VTOL (DARPA Lift Challenge 2028) for flight-control
development before the aircraft exists. ArduPilot will fly the simulated aircraft
through its JSON SITL (software-in-the-loop) interface.

The design is still changing, so **every number that describes the aircraft lives in
yaml files** that Mechanical and Electrical edit. The Python code holds no aircraft,
motor or battery numbers.

> Status: being built in small PRs. This one adds the **configuration layer**: yaml
> files, their schema, unit conversion and validation. Physics, the SITL bridge, the 3D
> view and flight scenarios come in later PRs.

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
