"""Bounded simulation of a timed spray pulse and its ground footprint.

This is a ballistic engineering estimate. Droplet size, nozzle flow, downwash,
wind coupling, and hardware response must be measured before calibration.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SprayParameters:
    flow_ml_s: float = 1.2
    pulse_s: float = 0.35
    open_delay_s: float = 0.08
    downward_speed_m_s: float = 4.0
    cone_half_angle_deg: float = 5.0
    minimum_radius_m: float = 0.015
    reservoir_ml: float = 100.0
    nozzle_offset_m: tuple = (0.075, -0.01972409, -0.240)
    wind_m_s: tuple = (0.0, 0.0)

    def __post_init__(self):
        positive = (self.flow_ml_s, self.pulse_s, self.downward_speed_m_s,
                    self.minimum_radius_m, self.reservoir_ml)
        if any(not math.isfinite(v) or v <= 0 for v in positive):
            raise ValueError('spray parameters must be finite and positive')
        if not 0 <= self.open_delay_s < self.pulse_s:
            raise ValueError('open delay must be shorter than pulse')
        if not 0 <= self.cone_half_angle_deg < 45:
            raise ValueError('invalid spray cone angle')


def rotate_wxyz(vector, q):
    w, x, y, z = (float(v) for v in q)
    norm = math.sqrt(w*w+x*x+y*y+z*z)
    if norm < 1e-9:
        raise ValueError('invalid orientation')
    w, x, y, z = (v/norm for v in (w,x,y,z))
    vx, vy, vz = vector
    # Quaternion rotation via q * v * conjugate(q).
    cross = (y*vz-z*vy, z*vx-x*vz, x*vy-y*vx)
    cross2 = (y*cross[2]-z*cross[1], z*cross[0]-x*cross[2], x*cross[1]-y*cross[0])
    return tuple(vector[i] + 2*(w*cross[i]+cross2[i]) for i in range(3))


class SprayActuatorModel:
    def __init__(self, parameters=SprayParameters()):
        self.parameters = parameters
        self.remaining_ml = parameters.reservoir_ml
        self.attempts = {}

    def deposit(self, attempt_id, position_m, velocity_m_s, quaternion_wxyz, ground_z_m=0.0):
        if attempt_id in self.attempts:
            return self.attempts[attempt_id]
        p = self.parameters
        volume = p.flow_ml_s * (p.pulse_s-p.open_delay_s)
        if self.remaining_ml + 1e-9 < volume:
            raise ValueError('reservoir below pulse volume')
        offset = rotate_wxyz(p.nozzle_offset_m, quaternion_wxyz)
        nozzle = tuple(position_m[i]+velocity_m_s[i]*p.open_delay_s+offset[i]
                       for i in range(3))
        height = nozzle[2]-ground_z_m
        if not math.isfinite(height) or height <= 0:
            raise ValueError('nozzle is at or below ground')
        # h = v0*t + 0.5*g*t^2, with v0 directed downward.
        fall = (math.sqrt(p.downward_speed_m_s**2+2*9.81*height)
                -p.downward_speed_m_s)/9.81
        center = (nozzle[0]+(velocity_m_s[0]+p.wind_m_s[0])*fall,
                  nozzle[1]+(velocity_m_s[1]+p.wind_m_s[1])*fall,
                  ground_z_m)
        radius = max(p.minimum_radius_m,
                     height*math.tan(math.radians(p.cone_half_angle_deg)))
        result = {'actual_m': center, 'volume_ml': volume,
                  'footprint_radius_m': radius, 'fall_time_s': fall,
                  'nozzle_height_m': height}
        self.remaining_ml -= volume
        self.attempts[attempt_id] = result
        return result
