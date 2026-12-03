"""Live Meshcat view of the aircraft, drawn from its yaml.

Wings, surfaces, motors and extra boxes come from the aircraft file; if ``visual.stl_path``
is set, the CAD export is drawn instead of the boxes. Each motor has a thrust arrow whose
length is thrust / (total weight) x the reference length; surfaces rotate with their
deflection. Run via ``python sitl_bridge.py aircraft.yaml --viz`` and open the printed URL.
"""

from __future__ import annotations

import math
import time
from pathlib import Path

import meshcat
import meshcat.geometry as g
import numpy as np

from lift_config.loader import LoadedAircraft
from physics import SimOutput
from physics.frames import Vec
from viz.geometry import FLIP, arrow_transform, axis_rotation, body_pose, homogeneous

# Display-only choices (not aircraft data).
_UPDATE_HZ = 30.0
_WING_THICKNESS_RATIO = 0.12
_PROP_DISK_THICKNESS_M = 0.01
_ARROW_RADIUS_M = 0.015
_COLORS = {"wing": 0x3B6EA5, "surface": 0xE0A030, "motor": 0x333333, "arrow": 0xD03030}


def _material(color: int, opacity: float = 1.0) -> g.MeshLambertMaterial:
    return g.MeshLambertMaterial(color=color, opacity=opacity, transparent=opacity < 1.0)


class MeshcatView:
    def __init__(self, loaded: LoadedAircraft, vis: meshcat.Visualizer | None = None) -> None:
        self.loaded = loaded
        self.vis = vis if vis is not None else meshcat.Visualizer()
        print(f"[viz] open {self.vis.url()}", flush=True)
        ac = loaded.aircraft
        self._weight_ref = (ac.mass.empty + ac.mass.payload.mass) * 9.80665
        spans = [w.span for w in ac.wings]
        self._length_ref = max(spans) if spans else 1.0
        self._last = 0.0
        self._draw_static()

    def _draw_static(self) -> None:
        ac = self.loaded.aircraft
        root = self.vis["aircraft"]
        root.delete()
        if ac.visual.stl_path:
            stl = (self.loaded.path.parent / ac.visual.stl_path).resolve()
            root["cad"].set_object(g.StlMeshGeometry.from_file(str(stl)), _material(0xAAAAAA))
            root["cad"].set_transform(homogeneous(FLIP * ac.visual.stl_scale, np.zeros(3)))
        else:
            for b in ac.visual.boxes:
                color = int(b.color.lstrip("#"), 16)
                root["boxes"][b.id].set_object(g.Box(list(b.size)), _material(color))
                root["boxes"][b.id].set_transform(
                    homogeneous(np.eye(3), FLIP @ np.array(b.position))
                )
            for w in ac.wings:
                size = [w.chord, w.span, w.chord * _WING_THICKNESS_RATIO]
                root["wings"][w.id].set_object(g.Box(size), _material(_COLORS["wing"]))
                root["wings"][w.id].set_transform(
                    homogeneous(np.eye(3), FLIP @ np.array(w.position))
                )
        for m in ac.motors:
            radius = self.loaded.motor_models[m.model].prop_diameter / 2
            disk = g.Cylinder(_PROP_DISK_THICKNESS_M, radius)
            root["motors"][m.id].set_object(disk, _material(_COLORS["motor"], 0.4))
            root["motors"][m.id].set_transform(
                arrow_transform(np.array(m.position), np.array(m.thrust_direction), 0.0)
            )
            root["thrust"][m.id].set_object(
                g.Cylinder(1.0, _ARROW_RADIUS_M), _material(_COLORS["arrow"])
            )
        for s in ac.surfaces:
            side = math.sqrt(s.area)
            root["surfaces"][s.id].set_object(
                g.Box([side, side, side * 0.05]), _material(_COLORS["surface"])
            )

    def update(self, out: SimOutput) -> None:
        ac = self.loaded.aircraft
        root = self.vis["aircraft"]
        root.set_transform(body_pose(out.position_ned, out.quaternion))
        for m in ac.motors:
            length = out.motor_thrust[m.id] / self._weight_ref * self._length_ref
            root["thrust"][m.id].set_transform(
                arrow_transform(np.array(m.position), np.array(m.thrust_direction), length)
            )
        for s in ac.surfaces:
            rot: Vec = (
                FLIP @ axis_rotation(np.array(s.hinge_axis), out.surface_deflection[s.id]) @ FLIP
            )
            root["surfaces"][s.id].set_transform(homogeneous(rot, FLIP @ np.array(s.position)))

    def throttled_update(self, out: SimOutput) -> None:
        """Bridge callback: redraw at most _UPDATE_HZ times per wall-clock second."""
        now = time.monotonic()
        if now - self._last >= 1.0 / _UPDATE_HZ:
            self._last = now
            self.update(out)


def main() -> None:
    """Preview an aircraft file without SITL: python -m viz.meshcat_view aircraft.yaml"""
    import argparse

    from lift_config import load_aircraft

    ap = argparse.ArgumentParser()
    ap.add_argument("aircraft", type=Path)
    args = ap.parse_args()
    from sitl_bridge import build_simulator

    sim = build_simulator(args.aircraft)
    view = MeshcatView(load_aircraft(args.aircraft))
    view.update(sim.output())
    input("press Enter to quit ")


if __name__ == "__main__":
    main()
