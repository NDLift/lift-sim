"""Generate the ArduPilot actuator-mapping parameters from an aircraft yaml.

Writes SERVOn_FUNCTION / MIN / MAX / TRIM / REVERSED for every channel the yaml uses,
sets SERVOn_FUNCTION = 0 for every other channel (so no stale mapping survives), adds
BATT_CAPACITY from the battery file and the yaml's ``ardupilot_params``. Control tuning
is not generated: it lives in a hand-written params/<aircraft>-tuning.parm.
"""

from __future__ import annotations

from pathlib import Path

from lift_config.loader import ConfigError, LoadedAircraft

_CHANNELS_16 = 16
_CHANNELS_32 = 32
_AP_FUNCTION_GRIPPER = 28  # SRV_Channel::k_gripper


def generate_params(loaded: LoadedAircraft) -> dict[str, float]:
    ac = loaded.aircraft
    params: dict[str, float] = {}
    used: set[int] = set()

    def servo(ch: int, function: int, lo: float, hi: float, trim: float, rev: bool) -> None:
        used.add(ch)
        params[f"SERVO{ch}_FUNCTION"] = function
        params[f"SERVO{ch}_MIN"] = lo
        params[f"SERVO{ch}_MAX"] = hi
        params[f"SERVO{ch}_TRIM"] = trim
        params[f"SERVO{ch}_REVERSED"] = 1 if rev else 0

    for m in ac.motors:
        servo(m.servo_channel, m.ap_function, m.pwm_min, m.pwm_max, m.pwm_min, False)
    for s in ac.surfaces:
        servo(s.servo_channel, s.ap_function, s.pwm_min, s.pwm_max, s.pwm_trim, s.ap_reversed)
    if ac.payload_release is not None:
        r = ac.payload_release
        servo(r.servo_channel, r.ap_function, r.pwm_min, r.pwm_max, r.pwm_min, False)
        if r.ap_function == _AP_FUNCTION_GRIPPER:
            # Servo gripper: grab = pwm_min, release = pwm_max (above release_above).
            params.update(
                {
                    "GRIP_ENABLE": 1,
                    "GRIP_TYPE": 1,
                    "GRIP_GRAB": r.pwm_min,
                    "GRIP_NEUTRAL": r.pwm_min,
                    "GRIP_RELEASE": r.pwm_max,
                }
            )

    n_channels = _CHANNELS_32 if max(used) > _CHANNELS_16 else _CHANNELS_16
    if n_channels == _CHANNELS_32:
        params["SERVO_32_ENABLE"] = 1
    for ch in range(1, n_channels + 1):
        if ch not in used:
            params[f"SERVO{ch}_FUNCTION"] = 0

    params["BATT_CAPACITY"] = round(loaded.battery.capacity / 3.6)

    clashes = sorted(set(ac.ardupilot_params) & set(params))
    if clashes:
        raise ConfigError(
            [
                f"{loaded.path}: ardupilot_params sets {', '.join(clashes)}, which are generated "
                "from the motors/surfaces/battery; change those entries instead"
            ]
        )
    params.update(ac.ardupilot_params)
    return params


def format_parm(loaded: LoadedAircraft, params: dict[str, float]) -> str:
    header = [
        f"# GENERATED from {loaded.path.name} by lift_config.gen_params - do not edit.",
        "# Edit the aircraft yaml (servo channels, PWM ranges, ap_function) and regenerate.",
    ]
    body = [f"{k:<20} {_fmt(v)}" for k, v in sorted(params.items(), key=lambda kv: _key(kv[0]))]
    return "\n".join(header + body) + "\n"


def write_parm(loaded: LoadedAircraft, out: Path) -> Path:
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(format_parm(loaded, generate_params(loaded)), encoding="utf-8")
    return out


def _fmt(v: float) -> str:
    return str(int(v)) if float(v).is_integer() else repr(float(v))


def _key(name: str) -> tuple[str, int, str]:
    """Sort SERVO10 after SERVO9."""
    if name.startswith("SERVO") and "_" in name and name[5 : name.index("_")].isdigit():
        return ("SERVO", int(name[5 : name.index("_")]), name)
    return (name, 0, name)
