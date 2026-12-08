import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
from marking_mission import MarkingMission, read_plan


def test_waypoint_plan_preserves_order_and_repeat_locations(tmp_path):
    plan = tmp_path / 'plan.csv'
    plan.write_text('waypoint,x_m,y_m,z_m\n4,12,8,3\n1,6,6,1\n5,12,8,0.5\n')
    points = read_plan(plan)
    assert [p.name for p in points] == ['4', '1', '5']
    assert [p.xy for p in points] == [(12, 8), (6, 6), (12, 8)]

    plan.write_text('x_m,y_m\nNaN,8\n')
    with pytest.raises(ValueError, match='Invalid coordinate'):
        read_plan(plan)


def test_droplet_ignores_airframe_but_not_nearer_obstructions():
    class Query:
        def raycast_closest(self, *args):
            return {'hit': True, 'collision': '/World/X650/Geometry/Nozzle'}

        def raycast_all(self, origin, direction, distance, callback):
            for path, depth in [
                ('/World/Ground', .8),
                ('/World/X650/Geometry/Nozzle', .01),
                ('/World/Obstruction', .5),
            ]:
                assert callback(SimpleNamespace(collision=path, distance=depth,
                                                position=(0, 0, 1-depth), normal=(0, 0, 1)))

    mission = MarkingMission.__new__(MarkingMission)
    mission.query = Query()
    mission.airframe_path = '/World/X650/'
    assert mission.raycast((0, 0, 1), (0, 0, -1), 1)['collision'] == '/World/Obstruction'


def test_hold_timeout_retries_once_then_routes_home():
    from marking_mission import Target

    mission = MarkingMission.__new__(MarkingMission)
    target = Target('A', 5., 5.)
    mission.actions = [('lower', (5., 5., .74), target)]
    mission.index = 0
    mission.started = 0.
    mission.phase_log = []
    mission.recoveries = []
    mission.retried = set()
    mission.abort_reason = None
    mission.cruise_z = 3.
    mission.home = (2., 2.)
    mission.home_ground = {'position': (2., 2., 0.)}
    mission.planner = SimpleNamespace(path=lambda a, b: [a, b])

    assert mission.recover((5., 5., .74), 25.) == (5., 5., 3.)
    assert [phase for phase, *_ in mission.actions[mission.index:]] == ['recover_climb', 'hover', 'lower']
    assert mission.recoveries[-1]['action'] == 'retry'
    mission.advance(27.)
    mission.advance(28.)
    assert mission.recover((5., 5., .74), 53.) == (5., 5., 3.)
    assert [phase for phase, *_ in mission.actions[mission.index:]] == ['recover_climb', 'transit', 'land']
    assert mission.recoveries[-1]['action'] == 'return_home'
    assert 'timed out in lower' in mission.abort_reason


def test_spray_tops_up_and_is_bounded_under_total_dropout():
    import numpy as np
    from marking_mission import Target

    target = Target('A', 5., 5.)
    goal = (5., 5., .74)
    for lost, expected_emissions, expected_ticks in [(6, 144, 30), (100, 0, 36)]:
        mission = MarkingMission.__new__(MarkingMission)
        mission.actions = [('spray', goal, (target, {'position': (5., 5., 0.)}))]
        mission.index = 0
        mission.tip_offset = np.array([0., 0., -.24])
        mission.flight_limits = SimpleNamespace(free=lambda xy: True)
        mission.rng = np.random.default_rng(4)
        mission.started = mission.stable = 0.
        mission.deadline = None
        mission.phase_log = []
        mission.hits = []
        mission.droplets = []
        mission.spray_ticks = mission.emitted = mission.dropped_ticks = 0
        mission.integrate = lambda *args: mission.droplets.clear()
        record = []
        mission.finish_mark = lambda *args: record.append((mission.emitted, mission.spray_ticks))
        availability = iter([False]*lost + [True]*100)

        for frame in range(100):
            mission.step(np.array(goal), [1, 0, 0, 0], np.zeros(3), frame/60, 1/60,
                         spray_available=lambda: next(availability))
            if mission.index == 1:
                break
        assert record == [(expected_emissions, expected_ticks)]
