#!/usr/bin/env python3
"""Force-driven X650 Isaac runtime controlled by the local ROS adapter.

Isaac Python exchanges Unix datagram packets with construction_sim_bridge;
the ROS nodes use host Jazzy's Python. No flight hardware is driven.
"""
import argparse
import csv
import json
import math
import os
import socket
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--workspace', type=Path, required=True)
parser.add_argument('--scenario', default='construction_site')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--duration', type=float, default=3600.0)
parser.add_argument('--telemetry-csv', type=Path)
parser.add_argument('--deposits-jsonl', type=Path)
parser.add_argument('--camera-dir', type=Path)
parser.add_argument('--mission-id')
parser.add_argument('--seed', type=int)
parser.add_argument('--start-xy', nargs=2, type=float)
parser.add_argument('--deposition-sigma', type=float)
parser.add_argument('--scene-evidence', type=Path)
parser.add_argument('--command-socket', default='/tmp/kfupm_x650_command.sock')
parser.add_argument('--state-socket', default='/tmp/kfupm_x650_state.sock')
args, _ = parser.parse_known_args()
root = args.workspace.resolve()
scene = root / f'assets/generated/x650_site_{args.scenario}.usd'
if not scene.is_file():
    raise SystemExit('Build the X650 construction site first')

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless,
                     'renderer': 'RealTimePathTracing' if args.camera_dir or not args.headless else 'MinimalRendering',
                     'disable_viewport_updates': args.headless and not args.camera_dir})
Path(args.command_socket).unlink(missing_ok=True)
sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
telemetry_stream = None
try:
    import numpy as np
    import omni.usd
    import yaml
    import isaacsim.core.experimental.utils.app as app_utils
    from isaacsim.core.experimental.prims import RigidPrim
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.utils.viewports import set_camera_view
    from flight_dynamics import FlightController, ThrustCurve, rotation_from_wxyz, urdf_mass_kg
    from battery_model import BatteryModel
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    config = yaml.safe_load((root/'config/x650_flight.yaml').read_text())
    scenario = yaml.safe_load((root/'config/scenarios'/f'{args.scenario}.yaml').read_text())
    obstacles = tuple(tuple(map(float, item)) for item in scenario.get('obstacles', []))
    bounds = tuple(map(float, scenario['bounds']))
    home = np.asarray(scenario['home'], dtype=float)
    start_xy = args.start_xy if args.start_xy else home
    sys.path.insert(0, str(root/'src/construction_sim_bridge'))
    from isaac_marking import ScenePaint
    seed = scenario['seed'] if args.seed is None else args.seed
    sigma = scenario.get('deposition_sigma', 0.0) if args.deposition_sigma is None else args.deposition_sigma
    if not math.isfinite(sigma) or sigma < 0:
        raise ValueError('deposition sigma must be finite and nonnegative')
    mass = urdf_mass_kg(root/config['model_urdf'])
    curve = ThrustCurve(root/config['thrust_curve_csv'], config['max_continuous_throttle'])
    if not omni.usd.get_context().open_stage(str(scene)):
        raise RuntimeError(f'Could not open {scene}')
    for _ in range(10):
        app.update()
    stage = omni.usd.get_context().get_stage()
    if args.start_xy is not None:
        robot = UsdGeom.Xformable(stage.GetPrimAtPath('/World/X650'))
        translate = next(op for op in robot.GetOrderedXformOps() if op.GetOpName() == 'xformOp:translate')
        translate.Set(Gf.Vec3d(*start_xy, .431))
    base_path = config['robot_base_path']
    base = stage.GetPrimAtPath(base_path)
    if not base:
        raise RuntimeError(f'X650 rigid body missing: {base_path}')
    base_mat = UsdGeom.Xformable(base).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    joints = {prim.GetName(): prim for prim in stage.Traverse()
              if prim.GetName() in ('can_trigger','nozzle_yaw') and
              prim.IsA(UsdPhysics.RevoluteJoint)}
    if set(joints) != {'can_trigger','nozzle_yaw'}:
        raise RuntimeError(f'Missing sprayer joints: {set(joints)}')
    trigger_drive = UsdPhysics.DriveAPI.Get(joints['can_trigger'], 'angular')
    yaw_drive = UsdPhysics.DriveAPI.Get(joints['nozzle_yaw'], 'angular')
    for drive in (trigger_drive, yaw_drive):
        drive.CreateStiffnessAttr(0.5)
        drive.CreateDampingAttr(0.05)
        drive.CreateMaxForceAttr(1.0)
        drive.CreateTargetPositionAttr(0.0)
    weighted_com = Gf.Vec3d(0,0,0)
    imported_mass = 0.0
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith(base_path) or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        api = UsdPhysics.MassAPI(prim)
        link_mass = float(api.GetMassAttr().Get())
        local_com = Gf.Vec3d(*api.GetCenterOfMassAttr().Get())
        weighted_com += UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(
            Usd.TimeCode.Default()).Transform(local_com) * link_mass
        imported_mass += link_mass
    if abs(imported_mass-mass) > .01:
        raise RuntimeError(f'Imported mass {imported_mass:.3f} kg differs from URDF {mass:.3f} kg')
    com = np.asarray(base_mat.GetInverse().Transform(weighted_com/imported_mass))
    controller = FlightController(config, mass, com, curve)
    battery_config = yaml.safe_load((root/'config/x650_battery_model.yaml').read_text())
    avionics_current = float(battery_config.pop('avionics_current_a'))
    solenoid_current = float(battery_config.pop('solenoid_active_current_a'))
    battery = BatteryModel(**battery_config)
    SimulationManager.set_physics_dt(1/60)
    body = RigidPrim(base_path)
    if not args.headless:
        set_camera_view(eye=(-2,-2,3), target=(2,2,1), camera_prim_path='/OmniverseKit_Persp')
    sock.bind(args.command_socket)
    sock.setblocking(False)
    state_address = args.state_socket
    target = np.array((*start_xy,.8))
    landing_requested = False
    landing_stable_steps = 0
    landed = False
    deposit_stream = None
    if args.deposits_jsonl:
        args.deposits_jsonl.parent.mkdir(parents=True, exist_ok=True)
        deposit_stream = args.deposits_jsonl.open('w', buffering=1)
    paint = ScenePaint(stage, yaml.safe_load((root/'config/spray_model.yaml').read_text()),
                       scenario, seed, sigma, deposit_stream, args.scene_evidence)
    paint.save_scene()
    camera_capture = None
    camera_path = None
    if args.camera_dir:
        try:
            import omni.replicator.core as rep
            from omni.replicator.core.functional import write_image
            args.camera_dir.mkdir(parents=True, exist_ok=True)
            camera_path = args.camera_dir / f'{args.mission_id or "x650"}.png'
            view_camera = rep.functional.create.camera(position=(25,-22,30),
                                                       look_at=(25,25,0),
                                                       parent='/World',name='OperatorCamera')
            render_product = rep.create.render_product(view_camera, (640,360))
            rgb_annotator = rep.AnnotatorRegistry.get_annotator('rgb')
            rgb_annotator.attach(render_product)
            camera_capture = (rep, view_camera, rgb_annotator, write_image)
            print('Isaac camera capture enabled', flush=True)
        except Exception as exc:
            print(f'Isaac camera capture unavailable: {exc}', flush=True)
    actual_distance_m = 0.0
    prior_position = None
    trigger_release_step = 0
    app_utils.play()
    app.update()
    print(f'ROS-controlled X650 ready; mass={mass:.3f} kg; '
          f'command={args.command_socket}; state={state_address}', flush=True)
    if args.telemetry_csv:
        args.telemetry_csv.parent.mkdir(parents=True, exist_ok=True)
        telemetry_stream = args.telemetry_csv.open('w', newline='', buffering=1)
        telemetry = csv.writer(telemetry_stream)
        telemetry.writerow(['sim_time_s','x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s',
                            'target_x_m','target_y_m','target_z_m','throttle_mean',
                            'throttle_max','battery_v','battery_current_a','battery_soc',
                            'actual_distance_m','landed'])
    start = time.monotonic()
    step = 0
    while app.is_running() and (args.duration <= 0 or time.monotonic()-start < args.duration):
        positions, orientations = body.get_world_poses()
        velocities, angular_velocities = body.get_velocities()
        position = positions.numpy()[0].astype(float)
        if prior_position is not None:
            actual_distance_m += float(np.linalg.norm(position-prior_position))
        prior_position = position.copy()
        quat = orientations.numpy()[0].astype(float)
        velocity = velocities.numpy()[0].astype(float)
        angular = angular_velocities.numpy()[0].astype(float)
        sim_now = float(SimulationManager.get_simulation_time())
        paint.update(sock, sim_now, step)
        for _ in range(20):
            try:
                packet, address = sock.recvfrom(1024)
            except BlockingIOError:
                break
            try:
                message = json.loads(packet)
                kind = message.get('type')
                if kind == 'target':
                    candidate = np.asarray(message['xyz'], dtype=float)
                if (kind == 'target' and not landed and candidate.shape == (3,)
                        and np.all(np.isfinite(candidate)) and
                        bounds[0]+.7 < candidate[0] < bounds[1]-.7 and
                        bounds[2]+.7 < candidate[1] < bounds[3]-.7 and
                        .30 <= candidate[2] <= 5.5 and
                        not any(a-.7 < candidate[0] < b+.7 and
                                c-.7 < candidate[1] < d+.7 for a,b,c,d in obstacles)):
                    target = candidate
                    landing_requested = candidate[2] < .5
                elif kind == 'mark':
                    if paint.request(message, address, sock, sim_now, position, velocity, quat, landed):
                        trigger_drive.GetTargetPositionAttr().Set(-10.0)
                        trigger_release_step = step + math.ceil(paint.actuator.parameters.pulse_s*60)
                elif kind == 'clear_deposits':
                    paint.clear()
            except (KeyError, ValueError, TypeError, json.JSONDecodeError):
                continue
        if not np.all(np.isfinite(position)) or not (0 < position[2] < 15):
            raise RuntimeError(f'X650 flight unstable at {position}')
        if not (bounds[0]+.5 < position[0] < bounds[1]-.5 and
                bounds[2]+.5 < position[1] < bounds[3]-.5):
            raise RuntimeError(f'X650 left site boundary at {position}')
        if any(a-.7 < position[0] < b+.7 and c-.7 < position[1] < d+.7
               for a,b,c,d in obstacles):
            raise RuntimeError(f'X650 entered a structure footprint at {position}')
        if trigger_release_step and step >= trigger_release_step:
            trigger_drive.GetTargetPositionAttr().Set(0.0)
            trigger_release_step = 0
        tilt_cos = float(rotation_from_wxyz(quat)[2,2])
        if (landing_requested and not landed and position[2] < .45 and
                abs(velocity[2]) < .08 and np.linalg.norm(velocity[:2]) < .12 and
                np.linalg.norm(position[:2]-home) < .3 and tilt_cos > .985):
            landing_stable_steps += 1
            if landing_stable_steps >= 60:
                landed = True
                controller.motors[:] = 0
                print(f'X650 landed at {position.tolist()}; motors disarmed', flush=True)
        else:
            landing_stable_steps = 0
        if step % 3 == 0:
            state = {'type':'state', 'xyz':position.tolist(),
                     'velocity':velocity.tolist(), 'quaternion_wxyz':quat.tolist(),
                     'simulation_time_s': float(SimulationManager.get_simulation_time()),
                     'landed':landed, 'motor_throttle':controller.motors.tolist(),
                     'estimated_motor_current_a':float(sum(curve.current_a(controller.motors))),
                     'battery_voltage_v':battery.voltage_v,
                     'battery_current_a':battery.current_a,
                     'battery_soc':battery.soc,
                     'battery_capacity_ah':battery.capacity_ah,
                     'battery_reserve_reached':battery.reserve_reached}
            state['actual_distance_m'] = actual_distance_m
            try:
                sock.sendto(json.dumps(state).encode(), state_address)
            except FileNotFoundError:
                pass  # ROS adapter may still be starting
        if not landed:
            forces = controller.command(position, quat, velocity, angular, target, 1/60,
                                        max_horizontal_speed=config['route_speed_m_s'])
            for force, location, spin, throttle in zip(forces, controller.rotor_positions,
                                                        controller.spin, controller.motors):
                body.apply_forces_and_torques_at_pos(
                    forces=[[0.,0.,float(force)]],
                    torques=[[0.,0.,float(spin*curve.reaction_torque(throttle))]],
                    positions=[location.tolist()], local_frame=True)
        battery.step(float(sum(curve.current_a(controller.motors)))+avionics_current+
                     (solenoid_current if trigger_release_step else 0.0),
                     1/60)
        if telemetry_stream and step % 6 == 0:
            telemetry.writerow([float(SimulationManager.get_simulation_time()),
                                *position.tolist(), *velocity.tolist(),
                                *target.tolist(),float(np.mean(controller.motors)),
                                float(np.max(controller.motors)),battery.voltage_v,
                                battery.current_a,battery.soc,actual_distance_m,int(landed)])
        if not args.headless and step % 12 == 0:
            set_camera_view(eye=tuple(position+(-4,-6,4)), target=tuple(position),
                            camera_prim_path='/OmniverseKit_Persp')
        app.update()
        if camera_capture and step % 120 == 0 and step > 0:
            try:
                rep, view_camera, annotator, write_image = camera_capture
                rep.functional.modify.pose(
                    view_camera,
                    position_value=(float(position[0]-7),float(position[1]-9),
                                    float(position[2]+6)),
                    look_at_value=tuple(float(value) for value in position),
                    look_at_up_axis=(0,0,1))
                rep.orchestrator.step(rt_subframes=4, delta_time=0.0,
                                      pause_timeline=False)
                image = annotator.get_data()
                if image is not None and getattr(image,'size',0):
                    temporary = camera_path.with_name(camera_path.stem + '.tmp.png')
                    write_image(path=str(temporary), data=image)
                    os.replace(temporary, camera_path)
            except Exception as exc:
                print(f'Isaac camera capture stopped: {exc}', flush=True)
                camera_capture = None
        if step % 600 == 0:
            print(f'X650 ROS flight t={step/60:.1f}s position={position.tolist()} '
                  f'target={target.tolist()}', flush=True)
        step += 1
finally:
    if 'deposit_stream' in locals() and deposit_stream:
        deposit_stream.close()
    if telemetry_stream:
        telemetry_stream.close()
    sock.close()
    Path(args.command_socket).unlink(missing_ok=True)
    app.close()
