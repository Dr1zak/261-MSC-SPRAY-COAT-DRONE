#!/usr/bin/env python3
"""Isaac 6.0 site with the selected imported airframe."""
import argparse
import json
import os
from pathlib import Path

from x650_asset_freshness import checked_manifest

parser = argparse.ArgumentParser(allow_abbrev=False)
parser.add_argument('--workspace', type=Path, required=True)
parser.add_argument('--isaac-root', type=Path,
                    default=Path(os.environ.get('ISAAC_SIM_ROOT', Path.home() / 'isaacsim')))
parser.add_argument('--scenario', default='baseline')
parser.add_argument('--airframe', choices=('x650','x500'), default='x650')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--frames', type=int, default=600)
parser.add_argument('--no-ros-clock', action='store_true')
args, _ = parser.parse_known_args()
root = args.workspace.resolve()
if args.airframe == 'x650':
    record = checked_manifest(root, args.isaac_root)
else:
    manifest_path = root / 'assets/generated/asset_manifest.json'
    record = json.loads(manifest_path.read_text()).get('isaac_import')
    if record is None:
        raise SystemExit('Convert the X500 URDF first: ./scripts/convert_model.sh --airframe x500')
usd_path = root / record['usd_path']
if not usd_path.is_file():
    raise SystemExit(f'Converted robot USD missing: {usd_path}')
if args.frames < 0:
    raise SystemExit('--frames must be nonnegative')

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless,
                     'renderer': 'MinimalRendering' if args.headless else 'RealTimePathTracing',
                     'disable_viewport_updates': args.headless})

try:
    print('Isaac scene: app initialized', flush=True)
    import csv
    import yaml
    import omni.usd
    import isaacsim.core.experimental.utils.app as app_utils
    import isaacsim.core.experimental.utils.stage as stage_utils
    from isaacsim.core.experimental.objects import DistantLight, GroundPlane
    from isaacsim.core.experimental.prims import XformPrim
    from isaacsim.core.simulation_manager import SimulationManager
    from pxr import Gf, UsdGeom, UsdPhysics

    scenario_path = root / 'config/scenarios' / f'{args.scenario}.yaml'
    config = yaml.safe_load(scenario_path.read_text())
    if not args.no_ros_clock:
        import omni.graph.core as og
        app_utils.enable_extension('isaacsim.ros2.bridge')
        app.update()
    print('Isaac scene: ROS extension configured', flush=True)

    stage_utils.create_new_stage()
    print('Isaac scene: stage created', flush=True)
    stage_utils.set_stage_units(meters_per_unit=1.0)
    GroundPlane('/World/GroundPlane', positions=[0, 0, 0])
    light = DistantLight('/World/DistantLight')
    light.set_intensities(300)
    robot_path = '/World/' + args.airframe.upper()
    stage_utils.add_reference_to_stage(usd_path=str(usd_path), path=robot_path)
    print('Isaac scene: robot USD referenced', flush=True)
    XformPrim(robot_path, reset_xform_op_properties=True).set_world_poses(
        positions=[config['home'][0], config['home'][1],
                   0.431 if config.get('environment') == 'construction_site' else 0.281])
    stage = omni.usd.get_context().get_stage()
    site_geometry = []

    def sphere(name, x, y, radius, color):
        prim = UsdGeom.Sphere.Define(stage, name)
        prim.CreateRadiusAttr(radius)
        prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        UsdGeom.XformCommonAPI(prim).SetTranslate((float(x), float(y), radius))

    def box(name, x, y, z, sx, sy, sz, color, collision=False):
        prim = UsdGeom.Cube.Define(stage, name)
        prim.CreateSizeAttr(1.0)
        prim.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        xf = UsdGeom.XformCommonAPI(prim)
        xf.SetTranslate((x, y, z))
        xf.SetScale((sx, sy, sz))
        if collision:
            UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        if name.startswith('/World/Construction/') or name.startswith('/World/Site/Obstacles/'):
            site_geometry.append({'name': name.rsplit('/', 1)[-1], 'path': name,
                                  'shape': 'box', 'center': [x, y, z],
                                  'size': [sx, sy, sz], 'color': list(color),
                                  'collision': bool(collision)})

    xmin, xmax, ymin, ymax = map(float, config['bounds'])
    for name, x, y, sx, sy in (
        ('South', (xmin+xmax)/2, ymin, xmax-xmin, .08),
        ('North', (xmin+xmax)/2, ymax, xmax-xmin, .08),
        ('West', xmin, (ymin+ymax)/2, .08, ymax-ymin),
        ('East', xmax, (ymin+ymax)/2, .08, ymax-ymin),
    ):
        box('/World/Site/Boundary/'+name, x, y, .025, sx, sy, .05, (.2,.4,.8))
    for i,(x,y) in enumerate(((xmin,ymin),(xmin,ymax),(xmax,ymin),(xmax,ymax))):
        sphere(f'/World/Site/Control/Corner_{i}',x,y,.17,(.1,.8,.2))
    layout = root / config['layout']
    with layout.open(newline='') as stream:
        targets = list(csv.DictReader(stream))
    for row in targets:
        sphere('/World/Site/Targets/'+row['point_id'],float(row['x_m']),float(row['y_m']),.09,(.9,.6,.05))
    if config.get('environment') == 'construction_site':
        light.set_intensities(2500)
        from construction_site import OBSTACLES, build, validate_flight_path, validate_sand_mounds
        if tuple(tuple(map(float, item)) for item in config.get('obstacles', [])) != OBSTACLES:
            raise ValueError('Construction scenario obstacle footprints differ from its USD structures')
        validate_flight_path(tuple(map(float, config['bounds'])))
        validate_sand_mounds([(float(row['x_m']),float(row['y_m'])) for row in targets])
        def record_cylinder(name, x, y, z, radius, height, color, solid):
            site_geometry.append({'name': name.rsplit('/', 1)[-1], 'path': name,
                                  'shape': 'cylinder', 'center': [x, y, z],
                                  'radius': radius, 'height': height,
                                  'color': list(color), 'collision': bool(solid)})
        def record_terrain(name, vertices, triangles, color):
            site_geometry.append({'name': name.rsplit('/', 1)[-1], 'path': name,
                                  'shape': 'mesh', 'vertices': vertices,
                                  'triangles': triangles, 'color': list(color),
                                  'collision': True})
        build(stage, box, record_cylinder, record_terrain)
    else:
        sphere('/World/Site/Home',*config['home'],.2,(.1,.5,.95))
        if 'site_objects' in config:
            from site_environment import site_objects

            light.set_intensities(1100)
            box('/World/Site/Surface', (xmin+xmax)/2, (ymin+ymax)/2, -.001,
                xmax-xmin, ymax-ymin, .004, config['site_surface'])
            for obj in site_objects(config):
                if obj['shape'] == 'box':
                    box(obj['path'], *obj['center'], *obj['size'], obj['color'],
                        collision=obj['collision'])
                else:
                    cylinder = UsdGeom.Cylinder.Define(stage, obj['path'])
                    cylinder.CreateAxisAttr(UsdGeom.Tokens.z)
                    cylinder.CreateRadiusAttr(obj['radius'])
                    cylinder.CreateHeightAttr(obj['height'])
                    cylinder.CreateDisplayColorAttr([Gf.Vec3f(*obj['color'])])
                    UsdGeom.XformCommonAPI(cylinder).SetTranslate(obj['center'])
                    if obj['collision']:
                        UsdPhysics.CollisionAPI.Apply(cylinder.GetPrim())
                    site_geometry.append(obj)
        else:
            for index,(xa,xb,ya,yb) in enumerate(config.get('obstacles',[])):
                box(f'/World/Site/Obstacles/Obstacle_{index}',(xa+xb)/2,(ya+yb)/2,1.5,
                    xb-xa,yb-ya,3.0,(.8,.15,.15),collision=True)

    if not args.no_ros_clock:
        og.Controller.edit(
            {'graph_path':'/World/ROSClock','evaluator_name':'execution'},
            {og.Controller.Keys.CREATE_NODES:[
                ('Tick','omni.graph.action.OnPlaybackTick'),
                ('SimTime','isaacsim.core.nodes.IsaacReadSimulationTime'),
                ('Clock','isaacsim.ros2.bridge.ROS2PublishClock')],
             og.Controller.Keys.CONNECT:[
                ('Tick.outputs:tick','Clock.inputs:execIn'),
                ('SimTime.outputs:simulationTime','Clock.inputs:timeStamp')],
             og.Controller.Keys.SET_VALUES:[('Clock.inputs:topicName','/clock')]})

    output = root / 'assets/generated' / f'{args.airframe}_site_{args.scenario}.usd'
    stage.GetRootLayer().Export(str(output))
    geometry_path = root / 'assets/generated' / f'{args.airframe}_site_{args.scenario}_geometry.json'
    geometry_path.write_text(json.dumps({'scene': str(output.relative_to(root)),
                                         'bounds': config['bounds'],
                                         'objects': site_geometry}, indent=2) + '\n')
    print(f'Saved Isaac site scene: {output}; targets={len(targets)}; robot={usd_path}', flush=True)
    print('Physics preview only: no thrust controller or autonomous mission is connected.')
    SimulationManager.set_physics_dt(1.0/60.0)
    app_utils.play()
    app.update()
    start_time = SimulationManager.get_simulation_time()
    for _ in range(args.frames):
        if not app.is_running():
            break
        app.update()
    end_time = SimulationManager.get_simulation_time()
    if args.frames and end_time <= start_time:
        raise RuntimeError('Isaac physics time did not advance')
    print(f'Isaac physics time advanced {end_time-start_time:.3f} s over requested {args.frames} frames', flush=True)
    app_utils.stop()
except BaseException:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
