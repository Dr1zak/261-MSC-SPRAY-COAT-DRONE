import math
import sys
from pathlib import Path

import yaml
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts'))
from construction_site import (OBSTACLES, WAYPOINTS, SAND_MOUNDS,
                               marking_tour, sample_marking_tour, sand_height,
                               validate_flight_path, validate_sand_mounds)
from site_environment import site_objects
from construction_autonomy.core import GridPlanner, load_config, load_layout, route


def test_construction_flight_matches_site_collision_map():
    scenario = yaml.safe_load((ROOT / 'config/scenarios/construction_site.yaml').read_text())
    assert tuple(tuple(rect) for rect in scenario['obstacles']) == OBSTACLES
    assert tuple(scenario['home']) == WAYPOINTS[0][:2] == WAYPOINTS[-1][:2]
    validate_flight_path(tuple(scenario['bounds']))


def test_sand_hills_clear_targets_and_route():
    import csv
    with (ROOT/'data/layouts/construction_site.csv').open(newline='') as stream:
        targets = [(float(row['x_m']),float(row['y_m'])) for row in csv.DictReader(stream)]
    validate_sand_mounds(targets)
    assert len(SAND_MOUNDS) >= 3
    assert sand_height(0,0,1,0) > .8
    assert sand_height(1,0,1,0) == 0


def test_every_marking_waypoint_has_a_stationary_spray_phase():
    import csv
    with (ROOT/'data/layouts/construction_site.csv').open(newline='') as stream:
        targets = [(float(row['x_m']),float(row['y_m'])) for row in csv.DictReader(stream)]
    assert [waypoint[:2] for waypoint in WAYPOINTS[1:-1]] == targets
    segments = marking_tour()
    sprays = [segment for segment in segments if segment['kind']=='spray']
    assert len(sprays) == len(targets) == 8
    for index, spray in enumerate(sprays):
        assert spray['target_index'] == index
        assert spray['from'] == spray['to'] == (*targets[index], 1.5)
        assert abs(spray['end_s']-spray['start_s']-.35) < 1e-9
        assert sample_marking_tour(segments,(spray['start_s']+spray['end_s'])/2) == spray['from']
        previous = segments[segments.index(spray)-1]
        assert previous['kind']=='stabilize'
        assert abs(previous['end_s']-previous['start_s']-1.5) < 1e-9
    assert all(abs(a-b) < 1e-9 for a,b in zip(
        sample_marking_tour(segments,segments[-1]['end_s']), WAYPOINTS[-1]))


@pytest.mark.parametrize(('name', 'target_count'), [
    ('staging_yard', 8), ('warehouse_apron', 16), ('utility_works', 50),
])
def test_scenario_routes_clear_colliders_and_visit_every_mark(name, target_count):
    config = load_config(ROOT/'config/scenarios'/f'{name}.yaml')
    geometry = site_objects(config)
    for spec, rectangle in zip(config['site_objects'], config['obstacles'], strict=True):
        prefix = f"/World/Site/Obstacles/{spec['name']}/"
        bodies = [obj for obj in geometry if obj['path'].startswith(prefix)]
        assert sum(obj['collision'] for obj in bodies) >= 4
        base = next(obj for obj in bodies if obj['name']=='Base')
        x, y, z = base['center']
        width, depth, height = base['size']
        assert base['collision'] and z-height/2 == pytest.approx(0.0)
        assert (x-width/2, x+width/2, y-depth/2, y+depth/2) == pytest.approx(rectangle)
        xmin, xmax, ymin, ymax = rectangle
        for body in bodies:
            x, y, z = body['center']
            if body['shape']=='box':
                width, depth, height = body['size']
            else:
                width = depth = 2*body['radius']
                height = body['height']
            assert xmin-1e-8 <= x-width/2 and x+width/2 <= xmax+1e-8
            assert ymin-1e-8 <= y-depth/2 and y+depth/2 <= ymax+1e-8
            assert z-height/2 >= -1e-8 and z+height/2 <= spec['height_m']+1e-8

    points, rejected = load_layout(ROOT/config['layout'], config['bounds'])
    assert not rejected and len(points) == target_count
    assert len({point.xy for point in points}) == target_count
    planner = GridPlanner(config['bounds'], config['obstacles'], config['robot_radius'],
                          config['clearance'], config['grid_resolution'])
    ordered = route(points, config['home'], planner, config['default_route_method'])
    assert set(ordered) == set(points)
    assert [point.priority for point in ordered] == sorted(point.priority for point in points)
    spray = yaml.safe_load((ROOT/'config/spray_model.yaml').read_text())
    ox, oy = spray['nozzle_offset_m'][:2]
    goals = [tuple(config['home']), *((p.x-ox,p.y-oy) for p in ordered), tuple(config['home'])]
    for start, end in zip(goals, goals[1:]):
        path = planner.path(start, end)
        assert path and path[0] == start and path[-1] == end
        assert math.dist(start,end) > 0
        assert all(planner.segment_free(a,b) for a,b in zip(path,path[1:]))
