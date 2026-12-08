"""Seeded simulation disturbances; coefficients are study assumptions, not calibration."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class DisturbanceProfile:
    seed: int
    mean_wind_m_s: tuple[float, float, float]
    gust_sigma_m_s: float
    gust_time_s: float
    position_sigma_m: float
    position_bias_m: tuple[float, float, float]
    velocity_sigma_m_s: float
    sensor_time_s: float
    airframe_drag_area_m2: float
    spray_dropout_probability: float

    @classmethod
    def load(cls, path):
        import yaml

        raw = yaml.safe_load(path.read_text())
        if not isinstance(raw, dict) or raw.keys() != cls.__dataclass_fields__.keys():
            raise ValueError('Disturbance profile must specify exactly: ' +
                             ', '.join(cls.__dataclass_fields__))
        for key in ('mean_wind_m_s', 'position_bias_m'):
            values = raw[key]
            if not isinstance(values, list) or len(values) != 3 or not all(
                    type(value) in (int, float) and math.isfinite(value) for value in values):
                raise ValueError(f'{key} needs three finite numbers in site XYZ')
            raw[key] = tuple(values)
        if type(raw['seed']) is not int or raw['seed'] < 0:
            raise ValueError('seed must be a nonnegative integer')
        for key in raw.keys() - {'seed', 'mean_wind_m_s', 'position_bias_m'}:
            value = raw[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError(f'{key} must be finite and nonnegative')
        if min(raw['gust_time_s'], raw['sensor_time_s']) <= 0:
            raise ValueError('correlation times must be positive')
        if raw['spray_dropout_probability'] > 1:
            raise ValueError('spray_dropout_probability cannot exceed 1')
        return cls(**raw)


class Disturbances:
    def __init__(self, profile):
        self.profile = profile
        wind, sensor, spray = np.random.SeedSequence(profile.seed).spawn(3)
        self.wind_rng = np.random.default_rng(wind)
        self.sensor_rng = np.random.default_rng(sensor)
        self.spray_rng = np.random.default_rng(spray)
        self.gust = self.wind_rng.normal(0, profile.gust_sigma_m_s, 3)
        self.sensor_noise = self.sensor_rng.normal(
            0, np.repeat([profile.position_sigma_m, profile.velocity_sigma_m_s], 3))

    @staticmethod
    def correlated(previous, sigma, dt, timescale, rng):
        decay = math.exp(-dt / timescale)
        return decay * previous + rng.normal(0, sigma, previous.size) * math.sqrt(
            -math.expm1(-2 * dt / timescale))

    def step(self, position, velocity, dt):
        p = self.profile
        self.gust = self.correlated(self.gust, p.gust_sigma_m_s, dt, p.gust_time_s, self.wind_rng)
        self.sensor_noise = self.correlated(
            self.sensor_noise, np.repeat([p.position_sigma_m, p.velocity_sigma_m_s], 3),
            dt, p.sensor_time_s, self.sensor_rng)
        wind = p.mean_wind_m_s + self.gust
        relative = wind - velocity
        # ISA sea-level density; the equivalent drag area is not measured on the airframe.
        force = .5 * 1.225 * p.airframe_drag_area_m2 * np.linalg.norm(relative) * relative
        return (wind, force, position + p.position_bias_m + self.sensor_noise[:3],
                velocity + self.sensor_noise[3:])

    def spray_available(self):
        return self.spray_rng.random() >= self.profile.spray_dropout_probability
