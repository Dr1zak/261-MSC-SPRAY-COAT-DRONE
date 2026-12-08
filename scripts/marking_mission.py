"""Ordered, force-controlled marking with ballistic droplets and PhysX surface queries."""
from __future__ import annotations

import csv
import math
import os
import sys
from dataclasses import dataclass

import numpy as np

from flight_dynamics import rotation_from_wxyz


@dataclass(frozen=True)
class Target:
    name: str
    x: float
    y: float

    @property
    def xy(self):
        return self.x, self.y


def read_plan(path):
    """The file supplies ordered XY locations; the physics scene supplies the ground Z."""
    with path.open(newline='', encoding='utf-8-sig') as file:
        reader = csv.DictReader(file)
        if not {'x_m', 'y_m'}.issubset(reader.fieldnames or ()):
            raise ValueError('Plan needs x_m and y_m columns in meters')
        points, names = [], set()
        for line, row in enumerate(reader, 2):
            name = (row.get('point_id') or row.get('waypoint') or str(line - 1)).strip()
            try:
                x, y = float(row['x_m']), float(row['y_m'])
            except (TypeError, ValueError) as exc:
                raise ValueError(f'Invalid XY coordinate on plan line {line}') from exc
            if not name or name in names or not math.isfinite(x) or not math.isfinite(y):
                raise ValueError(f'Invalid coordinate or duplicate/empty point ID on plan line {line}')
            if row.get('mark_type', 'dot') != 'dot':
                raise ValueError(f'Unsupported mark type on plan line {line}; expected dot')
            points.append(Target(name, x, y))
            names.add(name)
    if not points:
        raise ValueError('Plan has no marking points')
    return points


def prepare_airframe(stage, airframe):
    """Turn the industrial preview's kinematic model back into a PhysX articulation."""
    from pxr import Usd, UsdGeom

    preview = stage.GetPrimAtPath('/World/Drone/X650')
    if not preview:
        return '/World/X650/Geometry/base_link', False
    if airframe != 'x650':
        raise ValueError('The industrial marking scene needs the X650')
    # Override the animation rather than clearing samples on its source layer.
    anchor = UsdGeom.Xformable(preview.GetParent())
    start = anchor.ComputeLocalToWorldTransform(Usd.TimeCode(stage.GetStartTimeCode())).ExtractTranslation()
    anchor.ClearXformOpOrder()
    anchor.AddTranslateOp(opSuffix='missionHome').Set(start)
    if not preview.GetVariantSets().GetVariantSet('Physics').SetVariantSelection('physx'):
        raise RuntimeError('Could not activate the X650 PhysX articulation')
    return '/World/Drone/X650/Geometry/base_link', True


class MarkingMission:
    # Bounded presets for the X650 visualization, not hardware spray calibration.
    cruise_height = 3.0
    nozzle_height = .50
    tolerance = .16
    spray_time = .40
    max_spray_time = .60
    gravity = np.array([0., 0., -9.81])

    def __init__(self, stage, root, plan, home, tip_offset, industrial, route_order="original"):
        from omni.physx import get_physx_scene_query_interface
        from pxr import Usd, UsdGeom
        import yaml

        sys.path.insert(0, str(root / 'src/construction_autonomy'))
        from construction_autonomy.core import GridPlanner, Point, route, route_cost

        self.stage = stage
        self.query = get_physx_scene_query_interface()
        self.airframe_path = '/World/Drone/X650/' if industrial else '/World/X650/'
        self.tip_offset = tip_offset
        self.home = tuple(home[:2])
        self.rng = np.random.default_rng(4)
        self.records = []
        self.droplets = []
        config = yaml.safe_load((root / 'config/scenarios/construction_site.yaml').read_text())
        bounds, obstacles = config['bounds'], config['obstacles']
        if industrial:
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default','render'], False, True)
            ground = cache.ComputeWorldBound(stage.GetPrimAtPath('/World/Ground')).ComputeAlignedRange()
            low, high = ground.GetMin(), ground.GetMax()
            bounds = (low[0],high[0],low[1],high[1])
            obstacles = []
            for prim in stage.GetPrimAtPath('/World/Collision').GetChildren():
                box = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                low, high = box.GetMin(), box.GetMax()
                obstacles.append((low[0],high[0],low[1],high[1]))
        self.planner = GridPlanner(bounds, obstacles, radius=.45, clearance=.50, resolution=.5)
        self.flight_limits = GridPlanner(bounds, obstacles, radius=.43, clearance=.10, resolution=.5)
        self.home_ground = self.ground(self.home)
        by_name = {target.name: target for target in plan}
        origin = self.home
        candidates, surfaces = [], {}
        for target in plan:
            # The controller holds world yaw zero, so this also accounts for an off-center nozzle.
            hover_xy = tuple(np.array(target.xy) - tip_offset[:2])
            if not self.planner.free(target.xy) or not self.planner.free(hover_xy):
                raise ValueError(f'Unreachable or obstructed marking point: {target.name} at {target.xy}')
            candidates.append(Point(target.name, *hover_xy, 0., 'dot', 1))
            surfaces[target.name] = self.ground(target.xy)
        self.input_route_distance = route_cost(candidates, self.home, self.planner)
        ordered = candidates
        if route_order == '2opt':
            proposed = route(candidates, self.home, self.planner, '2opt')
            if route_cost(proposed, self.home, self.planner) < self.input_route_distance:
                ordered = proposed
        self.visit_order = [p.point_id for p in ordered]
        legs = []
        for point in ordered:
            target = by_name[point.point_id]
            path = self.planner.path(origin, point.xy)
            if path is None:
                raise ValueError(f'No clear route to marking point: {target.name} at {target.xy}')
            legs.append((target, path, surfaces[target.name]))
            origin = point.xy
        home_path = self.planner.path(origin, self.home)
        if home_path is None:
            raise ValueError('No clear return to the home pad')
        self.cruise_z = max(surface['position'][2] for _, _, surface in legs) + self.cruise_height
        self.cruise_z = max(self.cruise_z, self.home_ground['position'][2] + self.cruise_height)
        self.actions = [('takeoff', (*self.home, self.cruise_z), None)]
        for target, path, surface in legs:
            self.actions.extend(('transit', (*p,self.cruise_z), None) for p in path[1:-1])
            self.actions.append(('hover', (*path[-1],self.cruise_z), target))
            altitude = surface['position'][2] + self.nozzle_height - tip_offset[2]
            self.actions.append(('lower', (*path[-1],altitude), target))
            self.actions.append(('spray', (*path[-1],altitude), (target,surface)))
            self.actions.append(('climb', (*path[-1],self.cruise_z), target))
        self.actions.extend(self.return_actions(home_path))
        travel = sum(math.dist(a,b) for _, path, _ in legs for a,b in zip(path,path[1:]))
        travel += sum(math.dist(a,b) for a,b in zip(home_path,home_path[1:]))
        self.planned_route_distance = travel
        self.budget = 100 + travel/1.5 + 10*len(self.actions)
        self.index = 0
        self.started = self.stable = 0.
        self.spray_ticks = 0
        self.phase_log = []
        self.recoveries = []
        self.retried = set()
        self.abort_reason = None
        self.deadline = None
        self.hits = []
        self.emitted = self.dropped_ticks = 0
        self.done = False
        self.returned_home = False
        self.preview = UsdGeom.Points.Define(stage, '/World/PaintInFlight')
        self.preview.CreateDisplayColorAttr([(1., .18, .015)])
        self.preview.CreateWidthsAttr([.013])
        self.preview.SetWidthsInterpolation('constant')

    def raycast(self, origin, direction, distance):
        hit = self.query.raycast_closest(origin,direction,distance)
        if not hit['hit']:
            return None
        if not str(hit['collision']).startswith(self.airframe_path):
            return hit

        # The nozzle is mounted inside articulated sprayer geometry. Keep the
        # nearest real obstruction while excluding the spraying aircraft itself.
        nearest = None

        def collect(candidate):
            nonlocal nearest
            if (not str(candidate.collision).startswith(self.airframe_path) and
                    (nearest is None or candidate.distance < nearest['distance'])):
                nearest = {'collision':str(candidate.collision), 'distance':candidate.distance,
                           'position':tuple(candidate.position), 'normal':tuple(candidate.normal)}
            return True

        self.query.raycast_all(origin,direction,distance,collect)
        return nearest

    def ground(self, xy):
        hit = self.raycast((*xy,20.),(0.,0.,-1.),25.)
        if hit is None or hit['normal'][2] < .90:
            raise ValueError(f'No near-level collision surface beneath {xy}')
        return hit

    def return_actions(self, path):
        return [('transit', (*xy, self.cruise_z), None) for xy in path[1:]] + [
            ('land', (*self.home, self.home_ground['position'][2]+.23), None)]

    def phase_record(self, elapsed, outcome):
        state, _, payload = self.actions[self.index]
        target = payload[0] if state == 'spray' else payload
        return {'phase': state, 'point_id': target.name if target is not None else None,
                'start_s': self.started, 'end_s': elapsed,
                'duration_s': elapsed-self.started, 'outcome': outcome}

    def phases(self, elapsed):
        outcome = 'complete' if self.done else 'interrupted'
        return self.phase_log + [self.phase_record(elapsed, outcome)]

    def advance(self, elapsed, outcome='complete'):
        self.phase_log.append(self.phase_record(elapsed, outcome))
        self.index += 1
        self.started, self.stable = elapsed, 0.
        self.deadline = None
        self.hits = []
        self.droplets = []
        self.spray_ticks = self.emitted = self.dropped_ticks = 0

    def recover(self, position, elapsed):
        state, goal, payload = self.actions[self.index]
        message = f'Marking flight timed out in {state} at target {goal}'
        if state not in ('hover','lower','spray') or self.abort_reason:
            raise RuntimeError(message)
        target = payload[0] if state == 'spray' else payload
        here = tuple(position[:2])
        retry_path = (self.planner.path(here, goal[:2])
                      if state in ('hover','lower') and target.name not in self.retried else None)
        restart = [('recover_climb', (*here, max(self.cruise_z, position[2])), target)]
        if retry_path is not None:
            self.retried.add(target.name)
            restart.extend(('transit', (*xy, self.cruise_z), None) for xy in retry_path[1:-1])
            if state == 'lower':
                restart.append(('hover', (*goal[:2], self.cruise_z), target))
            remainder = self.actions[self.index:]
            action = 'retry'
        else:
            path = self.planner.path(here, self.home)
            if path is None:
                raise RuntimeError(f'{message}; no safe route home')
            if state == 'spray':
                # Keep impacts already measured before stopping the spray.
                self.finish_mark(target, payload[1])
                self.preview.GetPointsAttr().Set([])
            self.abort_reason = message
            remainder = self.return_actions(path)
            action = 'return_home'
        self.recoveries.append({'time_s': elapsed, 'phase': state, 'point_id': target.name, 'action': action})
        self.advance(elapsed, 'timeout')
        self.actions[self.index:] = restart + remainder
        return self.actions[self.index][1]

    def step(self, position, quaternion, velocity, elapsed, dt, wind=None,
             estimated_position=None, estimated_velocity=None, spray_available=None):
        if not self.flight_limits.free(position[:2]):
            raise RuntimeError(f'X650 left its clear flight corridor at {position.tolist()}')
        state, goal, payload = self.actions[self.index]
        rotation = rotation_from_wxyz(quaternion)
        observed_position = position if estimated_position is None else estimated_position
        observed_velocity = velocity if estimated_velocity is None else estimated_velocity
        speed = np.linalg.norm(observed_velocity)
        if self.deadline is None:
            self.deadline = self.started + 25 + np.linalg.norm(position-goal)/1.5
        if elapsed > self.deadline:
            return self.recover(position, elapsed)
        if state == 'land':
            grounded = .25 <= position[2] - self.home_ground['position'][2] <= .29
            settled = grounded and math.dist(position[:2],self.home) < .14 and np.linalg.norm(velocity) < .13
            self.stable = self.stable + dt if settled else 0.
            if self.stable >= .35:
                self.done = self.returned_home = True
        elif state == 'spray':
            target, surface = payload
            nozzle = position + rotation @ self.tip_offset
            observed_nozzle = observed_position + rotation @ self.tip_offset
            aligned = (math.dist(observed_nozzle[:2],target.xy) < .10 and
                       abs(observed_nozzle[2] - surface['position'][2] - self.nozzle_height) < .08
                       and speed < .15 and rotation[2,2] > .997)
            spent = self.spray_ticks >= math.ceil(self.max_spray_time/dt)
            quota = 6*math.ceil(self.spray_time/dt)
            if aligned and self.emitted < quota and not spent:
                self.spray_ticks += 1
                if spray_available is None or spray_available():
                    for _ in range(6):
                        spread = self.rng.normal(0,.62,2)
                        self.droplets.append((nozzle.copy(), velocity + rotation @ np.r_[spread,-5.0]))
                    self.emitted += 6
                else:
                    self.dropped_ticks += 1
            self.integrate(dt, surface, wind)
            if (self.emitted >= quota or spent) and not self.droplets:
                self.finish_mark(target, surface)
                self.advance(elapsed)
        else:
            tight = state in ('hover','lower')
            settled = (math.dist(observed_position,goal) < (.055 if tight else .22)
                       and speed < (.12 if tight else .25) and rotation[2,2] > .996)
            self.stable = self.stable + dt if settled else 0.
            if self.stable >= (.45 if tight else .12):
                self.advance(elapsed)
        return goal

    def integrate(self, dt, surface, wind):
        remaining = []
        for previous, velocity in self.droplets:
            relative_velocity = velocity if wind is None else velocity - wind
            new_velocity = velocity + (self.gravity - .8 * relative_velocity) * dt
            end = previous + .5*(new_velocity + velocity)*dt
            delta = end - previous
            distance = np.linalg.norm(delta)
            hit = self.raycast(tuple(previous),tuple(delta/distance),float(distance))
            if hit is not None:
                if hit['collision'] == surface['collision'] and hit['normal'][2] > .90:
                    self.hits.append(tuple(hit['position']))
            elif end[2] > surface['position'][2] - .5:
                remaining.append((end,new_velocity))
        self.droplets = remaining
        self.preview.GetPointsAttr().Set([tuple(p) for p,_ in remaining])

    def finish_mark(self, target, surface):
        from pxr import UsdGeom

        points = self.hits
        centroid = np.mean(points,axis=0).tolist() if points else None
        accuracy = math.dist(centroid[:2],target.xy) if centroid else None
        inside = sum(math.dist(p[:2],target.xy) <= self.tolerance for p in points)
        success = len(points) >= 30 and inside >= .75*len(points) and accuracy <= .10
        if points:
            dots = UsdGeom.Points.Define(self.stage,f'/World/PaintMarks/Mark_{len(self.records)+1:04d}')
            dots.GetPrim().SetDisplayName(target.name)
            # Offset the spots above the render surface to avoid z-fighting with painted yard lines.
            dots.CreatePointsAttr([(x,y,z+.011) for x,y,z in points])
            dots.CreateWidthsAttr([.029])
            dots.SetWidthsInterpolation('constant')
            dots.CreateDisplayColorAttr([(1., .20, .015)])
        self.records.append({'emitted_droplets': self.emitted, 'dropout_ticks': self.dropped_ticks, 'spray_ticks': self.spray_ticks,
                             'point_id':target.name, 'requested_xy_m':target.xy, 'status':'marked' if success else 'missed',
                             'surface':str(surface['collision']), 'hits':len(points), 'hits_in_tolerance':inside,
                             'centroid_m':centroid, 'error_m':accuracy})
        print(f'Paint {target.name}: {self.records[-1]}',flush=True)

    def save_marks(self, output, source):
        from pxr import Sdf

        layer = Sdf.Layer.CreateNew(str(output))
        layer.subLayerPaths = [os.path.relpath(source,output.parent)]
        layer.defaultPrim = 'World'
        layer.startTimeCode = self.stage.GetStartTimeCode()
        layer.endTimeCode = self.stage.GetEndTimeCode()
        layer.timeCodesPerSecond = self.stage.GetTimeCodesPerSecond()
        layer.framesPerSecond = self.stage.GetFramesPerSecond()
        for field, value in [('upAxis','Z'), ('metersPerUnit',1.0)]:
            layer.pseudoRoot.SetInfo(field,value)
        path = Sdf.Path('/World/PaintMarks')
        authored = self.stage.GetEditTarget().GetLayer()
        if authored.GetPrimAtPath(path):
            Sdf.CreatePrimInLayer(layer,path.GetParentPath())
            Sdf.CopySpec(authored,path,layer,path)
        layer.Save()
