"""6-DOF rigid-body physics for the NDLift VTOL, generic over any number of motors/surfaces.

Frame conventions (used everywhere in this package)
--------------------------------------------------
World frame: NED, local tangent plane at home. x north, y east, z down (m). The ground is
    the plane z = 0; altitude above ground is -z.
Body frame: FRD. x forward (nose), y right (starboard wing), z down. Fixed to the airframe.
Positions in the aircraft yaml are body-frame vectors measured from the yaml's reference
    datum, not from the CG. The CG moves when payload changes; forces and moments are
    always summed about the *current* CG.
Attitude: unit quaternion q = [w, x, y, z] rotating body vectors into the world frame,
    v_ned = R(q) @ v_body. This is the same convention as ArduPilot's Quaternion
    (q1 = w) and its body-to-earth DCM. Euler angles are ZYX (yaw, pitch, roll).
Angular velocity omega: body frame, rad/s, [p, q, r] = [roll rate, pitch rate, yaw rate].
Specific force (what an accelerometer measures): f = a - g, body frame, m/s^2. At rest on
    level ground it is [0, 0, -g].
Units: SI throughout (kg, m, s, N, rad, V, A). Conversions happen only when yaml is loaded.
Thrust direction: the direction of the force the propeller applies to the aircraft.
Spin: propeller rotation as seen from the side the thrust points towards. A "ccw" prop
    turns with angular velocity along +thrust_direction, so its reaction torque on the
    body is -k*T*thrust_direction ("cw" gives +k*T*thrust_direction).
"""

from physics.sim import SimOutput, Simulator

__all__ = ["SimOutput", "Simulator"]
