"""Pydantic schema for aircraft, motor, battery and environment files.

Every field holding a physical quantity is declared in the model's ``unit_fields`` table
and must appear in yaml with a unit suffix (see :mod:`lift_config.units`). After
validation all values are SI. Vectors are in the body FRD frame (x forward, y right,
z down) relative to the aircraft's reference datum, unless stated otherwise.
"""

from __future__ import annotations

import itertools
import math
from typing import Any, ClassVar, Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from lift_config import units as u

Vec3 = tuple[float, float, float]
Mat3 = tuple[Vec3, Vec3, Vec3]


class QuantityModel(BaseModel):
    """Base model: forbids unknown keys and converts unit-suffixed keys to SI fields."""

    model_config = ConfigDict(extra="forbid", frozen=True)
    unit_fields: ClassVar[u.UnitTable] = {}

    @model_validator(mode="before")
    @classmethod
    def _convert_units(cls, data: Any) -> Any:
        if not isinstance(data, dict):
            return data
        plain = set(cls.model_fields) - set(cls.unit_fields)
        return u.convert_quantities(data, cls.unit_fields, plain)


def _unit_vector(v: Vec3, name: str) -> Vec3:
    norm = math.sqrt(sum(c * c for c in v))
    if norm < 1e-9:
        raise ValueError(f"{name} must be a non-zero vector")
    return (v[0] / norm, v[1] / norm, v[2] / norm)


def _strictly_increasing(values: tuple[float, ...], name: str) -> None:
    if any(b <= a for a, b in itertools.pairwise(values)):
        raise ValueError(f"{name} must be strictly increasing")


# --------------------------------------------------------------------------- motors


class MotorTable(QuantityModel):
    """Performance of the motor + propeller combination at one supply voltage."""

    unit_fields: ClassVar[u.UnitTable] = {
        "voltage": u.VOLTAGE,
        "throttle": u.FRACTION,
        "thrust": u.FORCE,
        "current": u.CURRENT,
        "power": u.POWER,
    }

    voltage: float = Field(gt=0)
    throttle: tuple[float, ...]
    thrust: tuple[float, ...]
    current: tuple[float, ...]
    power: tuple[float, ...] | None = None
    rpm: tuple[float, ...] | None = None
    source: str

    @model_validator(mode="after")
    def _check_columns(self) -> MotorTable:
        n = len(self.throttle)
        if n < 2:
            raise ValueError("a motor table needs at least two throttle points")
        for name in ("thrust", "current", "power", "rpm"):
            col = getattr(self, name)
            if col is not None and len(col) != n:
                raise ValueError(f"column '{name}' has {len(col)} rows, throttle has {n}")
        _strictly_increasing(self.throttle, "throttle")
        if self.throttle[0] < 0 or self.throttle[-1] > 1:
            raise ValueError("throttle must lie within 0..1 (use throttle_pct for percent)")
        if any(t < 0 for t in self.thrust) or any(c < 0 for c in self.current):
            raise ValueError("thrust and current must be non-negative")
        return self


class TimeLimit(QuantityModel):
    """Maximum continuous time the motor may run at or above a thrust level."""

    unit_fields: ClassVar[u.UnitTable] = {"thrust": u.FORCE, "max_duration": u.TIME}
    thrust: float = Field(gt=0)
    max_duration: float = Field(gt=0)
    source: str


class MotorModel(QuantityModel):
    """A motor + propeller combination (``motors/<model>.yaml``)."""

    unit_fields: ClassVar[u.UnitTable] = {
        "mass": u.MASS,
        "prop_diameter": u.LENGTH,
        "reaction_torque": u.TORQUE_PER_THRUST,
        "spinup_time_constant": u.TIME,
    }

    name: str
    description: str = ""
    mass: float = Field(gt=0)
    prop_diameter: float = Field(gt=0)
    reaction_torque: float = Field(ge=0, description="propeller torque per unit thrust")
    spinup_time_constant: float = Field(gt=0)
    tables: tuple[MotorTable, ...] = Field(min_length=1)
    time_limits: tuple[TimeLimit, ...] = ()

    @model_validator(mode="after")
    def _check_tables(self) -> MotorModel:
        _strictly_increasing(tuple(t.voltage for t in self.tables), "table voltages")
        return self


# ------------------------------------------------------------------------ batteries


class BatteryModel(QuantityModel):
    """A battery pack (``batteries/<model>.yaml``)."""

    unit_fields: ClassVar[u.UnitTable] = {
        "capacity": u.CHARGE,
        "state_of_charge": u.FRACTION,
        "internal_resistance": u.RESISTANCE,
        "mass": u.MASS,
        "cell_voltage": u.VOLTAGE,
    }

    name: str
    description: str = ""
    cells_in_series: int = Field(gt=0)
    capacity: float = Field(gt=0)
    internal_resistance: float = Field(ge=0, description="whole pack")
    mass: float = Field(gt=0)
    state_of_charge: tuple[float, ...] = Field(description="0..1, increasing")
    cell_voltage: tuple[float, ...] = Field(description="open-circuit, per cell")
    source: str

    @model_validator(mode="after")
    def _check_curve(self) -> BatteryModel:
        if len(self.state_of_charge) != len(self.cell_voltage):
            raise ValueError("state_of_charge and cell_voltage must have the same length")
        if len(self.state_of_charge) < 2:
            raise ValueError("the voltage curve needs at least two points")
        _strictly_increasing(self.state_of_charge, "state_of_charge")
        if self.state_of_charge[0] < 0 or self.state_of_charge[-1] > 1:
            raise ValueError("state_of_charge must lie within 0..1")
        return self


# ------------------------------------------------------------------------- aircraft


class PayloadMass(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {"mass": u.MASS, "cg": u.LENGTH, "inertia": u.INERTIA}
    mass: float = Field(ge=0)
    cg: Vec3
    inertia: Mat3 | None = Field(default=None, description="about the payload's own CG")


class MassProperties(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "empty": u.MASS,
        "empty_cg": u.LENGTH,
        "empty_inertia": u.INERTIA,
    }
    empty: float = Field(gt=0, description="everything except payload, battery included")
    empty_cg: Vec3
    empty_inertia: Mat3 = Field(description="about the empty CG, body axes")
    payload: PayloadMass

    @field_validator("empty_inertia")
    @classmethod
    def _symmetric_positive(cls, m: Mat3) -> Mat3:
        for i in range(3):
            for j in range(3):
                if abs(m[i][j] - m[j][i]) > 1e-9 * max(1.0, abs(m[i][j])):
                    raise ValueError("inertia tensor must be symmetric")
            if m[i][i] <= 0:
                raise ValueError("inertia tensor diagonal must be positive")
        return m


class MotorInstance(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "position": u.LENGTH,
        "pwm_min": u.PWM,
        "pwm_max": u.PWM,
    }
    id: str
    model: str = Field(description="file name in motors/ without .yaml")
    position: Vec3 = Field(description="propeller hub")
    thrust_direction: Vec3 = Field(description="body unit vector of the thrust force")
    spin: Literal["cw", "ccw"] = Field(
        description="prop rotation seen from the side the thrust points towards"
    )
    servo_channel: int = Field(ge=1, le=32)
    pwm_min: float
    pwm_max: float
    ap_function: int = Field(description="ArduPilot SERVOn_FUNCTION value")
    wash_wing: str | None = Field(default=None, description="wing id this prop blows over")

    @field_validator("thrust_direction")
    @classmethod
    def _norm(cls, v: Vec3) -> Vec3:
        return _unit_vector(v, "thrust_direction")

    @model_validator(mode="after")
    def _pwm(self) -> MotorInstance:
        if self.pwm_max <= self.pwm_min:
            raise ValueError("pwm_max must be greater than pwm_min")
        return self


class Wing(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "position": u.LENGTH,
        "area": u.AREA,
        "span": u.LENGTH,
        "chord": u.LENGTH,
        "cl_alpha": u.PER_ANGLE,
        "incidence": u.ANGLE,
    }
    id: str
    position: Vec3 = Field(description="aerodynamic centre")
    area: float = Field(gt=0)
    span: float = Field(gt=0)
    chord: float = Field(gt=0)
    incidence: float = 0.0
    cl0: float
    cl_alpha: float = Field(gt=0)
    cl_max: float = Field(gt=0)
    cd0: float = Field(ge=0)
    cd_90: float = Field(gt=0, description="flat-plate drag coefficient at 90 deg")
    oswald_efficiency: float = Field(gt=0, le=1)
    wing_lift_factor: float = Field(
        gt=0,
        le=1,
        description="fraction of prop thrust turned into hover force by this wing (eta)",
    )
    hover_force_direction: Vec3 = Field(description="body direction of the turned force")

    @field_validator("hover_force_direction")
    @classmethod
    def _norm(cls, v: Vec3) -> Vec3:
        return _unit_vector(v, "hover_force_direction")


class Surface(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "position": u.LENGTH,
        "area": u.AREA,
        "deflection_min": u.ANGLE,
        "deflection_max": u.ANGLE,
        "max_rate": u.ANGULAR_RATE,
        "cl_delta": u.PER_ANGLE,
        "pwm_min": u.PWM,
        "pwm_max": u.PWM,
        "pwm_trim": u.PWM,
    }
    id: str
    position: Vec3 = Field(description="centre of pressure of the surface")
    hinge_axis: Vec3
    force_direction: Vec3 = Field(description="body direction of force for positive deflection")
    area: float = Field(gt=0)
    cl_delta: float = Field(gt=0, description="effectiveness: lift coefficient per deflection")
    deflection_min: float
    deflection_max: float
    max_rate: float = Field(gt=0)
    in_prop_wash: bool
    wash_motors: tuple[str, ...] = ()
    servo_channel: int = Field(ge=1, le=32)
    pwm_min: float
    pwm_max: float
    pwm_trim: float
    reversed: bool = Field(
        default=False, description="physical: increasing PWM moves toward deflection_min"
    )
    ap_function: int
    ap_reversed: bool = Field(default=False, description="ArduPilot SERVOn_REVERSED")

    @field_validator("hinge_axis")
    @classmethod
    def _norm_hinge(cls, v: Vec3) -> Vec3:
        return _unit_vector(v, "hinge_axis")

    @field_validator("force_direction")
    @classmethod
    def _norm_force(cls, v: Vec3) -> Vec3:
        return _unit_vector(v, "force_direction")

    @model_validator(mode="after")
    def _limits(self) -> Surface:
        if not self.deflection_min < 0 < self.deflection_max:
            raise ValueError("need deflection_min < 0 < deflection_max")
        if not self.pwm_min < self.pwm_trim < self.pwm_max:
            raise ValueError("need pwm_min < pwm_trim < pwm_max")
        if self.in_prop_wash and not self.wash_motors:
            raise ValueError("in_prop_wash is true but wash_motors is empty")
        if not self.in_prop_wash and self.wash_motors:
            raise ValueError("wash_motors given but in_prop_wash is false")
        return self


class Drag(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "cda": u.AREA,
        "rotational_damping": u.ROT_DAMPING,
    }
    cda: Vec3 = Field(description="drag coefficient x area per body axis (fuselage etc.)")
    rotational_damping: Vec3 = Field(description="aerodynamic damping torque per rad/s")


class GroundContact(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "position": u.LENGTH,
        "stiffness": u.STIFFNESS,
        "damping": u.DAMPING,
    }
    id: str
    position: Vec3
    stiffness: float = Field(gt=0)
    damping: float = Field(ge=0)
    friction: float = Field(ge=0)


class PayloadRelease(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {
        "release_above": u.PWM,
        "pwm_min": u.PWM,
        "pwm_max": u.PWM,
    }
    servo_channel: int = Field(ge=1, le=32)
    release_above: float
    pwm_min: float
    pwm_max: float
    ap_function: int

    @model_validator(mode="after")
    def _range(self) -> PayloadRelease:
        if not self.pwm_min < self.release_above < self.pwm_max:
            raise ValueError("need pwm_min < release_above < pwm_max")
        return self


class VisualBox(QuantityModel):
    unit_fields: ClassVar[u.UnitTable] = {"position": u.LENGTH, "size": u.LENGTH}
    id: str
    position: Vec3
    size: Vec3
    color: str = "#888888"


class Visual(QuantityModel):
    stl_path: str | None = Field(default=None, description="relative to the aircraft file")
    stl_scale: float = 1.0
    boxes: tuple[VisualBox, ...] = ()


class Aircraft(QuantityModel):
    """An aircraft (``aircraft/<name>.yaml``)."""

    unit_fields: ClassVar[u.UnitTable] = {
        "imu_position": u.LENGTH,
        "avionics_current": u.CURRENT,
    }
    name: str
    description: str = ""
    reference: str = Field(description="what the body-frame origin (datum) is")
    mass: MassProperties
    imu_position: Vec3
    battery: str = Field(description="file name in batteries/ without .yaml")
    avionics_current: float = Field(ge=0)
    motors: tuple[MotorInstance, ...] = Field(min_length=1)
    wings: tuple[Wing, ...] = ()
    surfaces: tuple[Surface, ...] = ()
    drag: Drag
    ground_contacts: tuple[GroundContact, ...] = Field(min_length=3)
    payload_release: PayloadRelease | None = None
    visual: Visual = Visual()
    ardupilot_params: dict[str, float] = Field(
        default_factory=dict, description="airframe-level ArduPilot params, e.g. Q_ENABLE"
    )

    @model_validator(mode="after")
    def _cross_refs(self) -> Aircraft:
        errors: list[str] = []
        ids = (
            [m.id for m in self.motors] + [w.id for w in self.wings] + [s.id for s in self.surfaces]
        )
        dupes = sorted({i for i in ids if ids.count(i) > 1})
        if dupes:
            errors.append(f"duplicate ids: {', '.join(dupes)}")
        wing_ids = {w.id for w in self.wings}
        motor_ids = {m.id for m in self.motors}
        for m in self.motors:
            if m.wash_wing is not None and m.wash_wing not in wing_ids:
                errors.append(f"motor '{m.id}': wash_wing '{m.wash_wing}' is not a wing id")
        for s in self.surfaces:
            for wm in s.wash_motors:
                if wm not in motor_ids:
                    errors.append(f"surface '{s.id}': wash motor '{wm}' is not a motor id")
        channels: dict[int, str] = {}
        actuators: list[tuple[str, int]] = [(m.id, m.servo_channel) for m in self.motors]
        actuators += [(s.id, s.servo_channel) for s in self.surfaces]
        if self.payload_release is not None:
            actuators.append(("payload_release", self.payload_release.servo_channel))
        for name, ch in actuators:
            if ch in channels:
                errors.append(f"servo channel {ch} used by both '{channels[ch]}' and '{name}'")
            channels[ch] = name
        if errors:
            raise ValueError("; ".join(errors))
        return self


# ---------------------------------------------------------------------- environment


class Environment(QuantityModel):
    """Site and simulation settings (``environment/<name>.yaml``)."""

    unit_fields: ClassVar[u.UnitTable] = {
        "gravity": u.ACCELERATION,
        "air_density": u.DENSITY,
        "timestep": u.TIME,
        "wind_ned": u.SPEED,
        "friction_regularisation_speed": u.SPEED,
    }
    gravity: float = Field(gt=0)
    air_density: float = Field(gt=0)
    timestep: float = Field(gt=0, le=0.01)
    wind_ned: Vec3 = (0.0, 0.0, 0.0)
    friction_regularisation_speed: float = Field(gt=0)
