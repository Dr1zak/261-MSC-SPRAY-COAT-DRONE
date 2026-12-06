"""Isaac-side paint actuation and persistent scene evidence."""
import hashlib
import json
import math
import os
import random

from pxr import Gf, Sdf, Usd, UsdGeom

from construction_sim_bridge.deposition import SprayActuatorModel, SprayParameters


class ScenePaint:
    def __init__(self, stage, parameters, scenario, seed, sigma, stream, scene_path):
        self.stage = stage
        if not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1) or \
                UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
            raise ValueError('mark evidence requires a Z-up scene in meters')
        self.actuator = SprayActuatorModel(SprayParameters(**parameters))
        self.failure = random.Random(seed+20003)
        self.noise = random.Random(seed+10001)
        self.sigma = sigma
        self.failure_probability = float(scenario.get('failure_probability', 0))
        self.stream = stream
        self.scene_path = scene_path
        self.finished = {}
        self.failed_attempts = {}
        self.pending = None
        self.ground = .1 if scenario.get('environment') == 'construction_site' else 0.0
        self.surfaces = []
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        for name in ('Roads/South', 'Roads/East', 'Roads/North', 'Landing/Pad'):
            prim = stage.GetPrimAtPath('/World/Construction/'+name)
            if prim:
                self.surfaces.append(cache.ComputeWorldBound(prim).ComputeAlignedRange())

    def ground_at(self, x, y):
        return max([self.ground] + [
            box.GetMax()[2] for box in self.surfaces if
            box.GetMin()[0] <= x <= box.GetMax()[0] and box.GetMin()[1] <= y <= box.GetMax()[1]
        ])

    @staticmethod
    def reply(sock, address, attempt, result):
        try:
            sock.sendto(json.dumps({**result, 'type':'mark_ack', 'attempt_id':attempt}).encode(), address)
        except (OSError, TypeError):
            # The client may have timed out. Keep the result for its retry.
            pass

    def clear(self):
        if self.pending is None:
            self.stage.RemovePrim('/World/Deposits')
            self.finished.clear()
            self.failed_attempts.clear()

    def save_scene(self):
        if self.scene_path:
            temporary = self.scene_path.with_name('scene.tmp'+self.scene_path.suffix)
            if not self.stage.GetRootLayer().Export(str(temporary)):
                raise RuntimeError('could not export persistent paint scene evidence')
            os.replace(temporary, self.scene_path)

    def request(self, message, address, sock, now, position, velocity, quat, landed):
        mission, revision, point, attempt = (message[key] for key in
                                             ('mission_id','plan_revision','point_id','attempt_id'))
        if not all(isinstance(value, str) and value for value in (mission, revision, point, attempt)):
            return False
        key = (mission, revision, point)
        if key in self.finished:
            self.reply(sock, address, attempt, self.finished[key])
            return False
        if (key, attempt) in self.failed_attempts:
            self.reply(sock, address, attempt, self.failed_attempts[key, attempt])
            return False
        if self.pending is not None and self.pending['key'] == key:
            self.pending['replies'].append((address, attempt))
            return False
        reason = None
        if landed or self.pending is not None:
            reason = 'paint actuator busy or landed'
        elif self.failure.random() < self.failure_probability:
            reason = 'injected deposition failure'
        else:
            try:
                deposit = self.actuator.deposit(attempt, position, velocity, quat,
                                                ground_z_m=self.ground_at(*position[:2]))
            except ValueError as exc:
                reason = str(exc)
        if reason:
            result = {'success':False, 'reason':reason}
            self.failed_attempts[key, attempt] = result
            self.reply(sock, address, attempt, result)
            return False
        delay = max(self.actuator.parameters.pulse_s,
                    self.actuator.parameters.open_delay_s + deposit['fall_time_s'])
        self.pending = {'key':key, 'source_attempt_id':attempt, 'command_time_s':now,
                        'deposit_at_s':now+delay, 'replies':[(address,attempt)], 'deposit':deposit}
        return True

    def update(self, sock, now, step):
        if self.pending is None or now+1e-8 < self.pending['deposit_at_s']:
            return
        pending = self.pending
        mission, revision, point = pending['key']
        deposit = pending['deposit']
        x, y = [value+self.noise.gauss(0, self.sigma) for value in deposit['actual_m'][:2]]
        path = '/World/Deposits/Mark_' + hashlib.sha256(
            json.dumps(pending['key']).encode()).hexdigest()[:24]
        marker = UsdGeom.Sphere.Define(self.stage, path)
        marker.CreateRadiusAttr(1.0)
        radius = deposit['footprint_radius_m']
        transform = UsdGeom.XformCommonAPI(marker)
        transform.SetTranslate((x,y,self.ground_at(x,y)+.003))
        transform.SetScale((radius,radius,.003))
        marker.CreateDisplayColorAttr([Gf.Vec3f(.9,.2,.05)])
        for attribute, value in [('runId',mission), ('planRevision',revision), ('targetId',point),
                                 ('attemptId',pending['source_attempt_id']), ('frame','site')]:
            marker.GetPrim().CreateAttribute('mark:'+attribute, Sdf.ValueTypeNames.String,
                                             custom=True).Set(value)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        bounds = cache.ComputeWorldBound(marker.GetPrim()).ComputeAlignedRange()
        centroid = (bounds.GetMin()+bounds.GetMax())*.5
        result = {'success':True, 'reason':'persistent scene mark created', 'run_id':mission,
                  'point_id':point, 'plan_revision':revision,
                  'source_attempt_id':pending['source_attempt_id'], 'prim_path':path,
                  'frame':'site', 'units':'m', 'actual_position_m':list(centroid),
                  'simulation_time_s':now, 'physics_step':step,
                  'command_time_s':pending['command_time_s'],
                  'footprint_radius_m':radius, 'volume_ml':deposit['volume_ml'],
                  'fall_time_s':deposit['fall_time_s']}
        self.save_scene()
        if self.stream:
            self.stream.write(json.dumps(result)+'\n')
        self.finished[pending['key']] = result
        self.pending = None
        for address, attempt in pending['replies']:
            self.reply(sock, address, attempt, result)
        print(f'X650 deposit {point} at {list(centroid)}', flush=True)
