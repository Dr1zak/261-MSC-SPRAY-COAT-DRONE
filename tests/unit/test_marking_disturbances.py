from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
from marking_disturbances import DisturbanceProfile, Disturbances

PROFILE = ROOT / 'config/x650_marking_disturbances.yaml'


def test_wind_and_sensor_samples_repeat_for_the_same_seed():
    profile = DisturbanceProfile.load(PROFILE)
    left, right = Disturbances(profile), Disturbances(profile)
    origin = np.zeros(3)
    first_wind = left.gust.copy()
    for _ in range(10):
        wind, force, measured, velocity = left.step(origin, origin, 1 / 60)
        assert np.array_equal(np.stack((wind, force, measured, velocity)),
                              np.stack(right.step(origin, origin, 1 / 60)))
        assert left.spray_available() == right.spray_available()
        assert np.dot(wind, force) > 0
    assert not np.array_equal(left.gust, first_wind)
    assert np.array_equal(origin, np.zeros(3))


def test_air_drag_uses_relative_wind_and_total_spray_failure():
    profile = replace(DisturbanceProfile.load(PROFILE), gust_sigma_m_s=0, spray_dropout_probability=1)
    effects = Disturbances(profile)
    _, force, _, _ = effects.step(np.zeros(3), np.asarray(profile.mean_wind_m_s), 1 / 60)
    assert np.array_equal(force, np.zeros(3))
    assert not effects.spray_available()


def test_profile_rejects_invalid_time_constants(tmp_path):
    settings = yaml.safe_load(PROFILE.read_text())
    settings['gust_time_s'] = 0
    path = tmp_path / 'bad.yaml'
    path.write_text(yaml.safe_dump(settings))
    with pytest.raises(ValueError, match='correlation times'):
        DisturbanceProfile.load(path)
