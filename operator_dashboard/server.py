"""Local HTTP operator console backed by the ROS/Isaac mission launcher."""
import argparse
import csv
import errno
import json
import math
import mimetypes
import os
import re
import secrets
import signal
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

import yaml

from scripts.site_environment import site_objects

ROOT = Path(__file__).resolve().parents[1]
STATIC = Path(__file__).resolve().parent/'static'
ROUTES = ('original','nearest','2opt')
EVENT_PATTERN = re.compile(r'(marking:|failed:|landed|"success"|ROS-controlled X650 ready|ERROR|timeout|canceled|command not found|did not become ready|Traceback|Exception)',re.I)
PROGRESS_PATTERN = re.compile(r'(\d+) completed')


def scenario_catalog(root=ROOT):
    catalog = []
    for path in sorted((root/'config/scenarios').glob('*.yaml')):
        if not re.fullmatch(r'[a-z0-9_]+',path.stem):
            continue
        config = yaml.safe_load(path.read_text())
        layout = root/config['layout']
        with layout.open(newline='') as stream:
            targets = [{'id':row['point_id'],'x':float(row['x_m']),
                        'y':float(row['y_m'])} for row in csv.DictReader(stream)]
        geometry_path = root/'assets/generated'/f'x650_site_{path.stem}_geometry.json'
        geometry = []
        if 'site_objects' in config:
            geometry = site_objects(config)
        elif geometry_path.is_file():
            try:
                geometry = json.loads(geometry_path.read_text()).get('objects', [])
            except (OSError, ValueError):
                pass
        catalog.append({'id':path.stem,
                        'label':path.stem.replace('ros_','').replace('_',' ').title(),
                        'target_count':len(targets), 'targets':targets,
                        'bounds':config['bounds'], 'home':config['home'],
                        'obstacles':config.get('obstacles',[]),
                        'geometry':geometry,
                        'surface_color':config.get('site_surface'),
                        'default_route_method':config.get('default_route_method',
                                                          'original' if path.stem=='construction_site' else '2opt'),
                        'route_description':config.get('route_description'),
                        'seed':int(config.get('seed',1)),
                        'failure_probability':float(config.get('failure_probability',0)),
                        'deposition_sigma':float(config.get('deposition_sigma',0)),
                        'has_localization_fault':bool(config.get('localization')),
                        'is_construction_scene':config.get('environment')=='construction_site'})
    return catalog


def deposit_events(path):
    if not path.is_file():
        return []
    events = []
    with path.open(errors='replace') as stream:
        for line in stream:
            try:
                item = json.loads(line)
                if (isinstance(item.get('point_id'), str) and
                        len(item.get('actual_position_m', [])) >= 2 and
                        math.isfinite(float(item.get('simulation_time_s')))):
                    events.append(item)
            except (ValueError, TypeError, KeyError):
                continue
    return events[-250:]


def report_deposits(report):
    events = []
    for record in report.get('records', []):
        for attempt in record.get('attempts', []):
            position = attempt.get('actual_position_m')
            if position and len(position) >= 2:
                events.append({'point_id':record['point_id'],
                               'actual_position_m':position,
                               'target_m':record.get('target_m'),
                               'simulation_time_s':attempt.get('sim_time_s'),
                               'footprint_radius_m':attempt.get('footprint_radius_m'),
                               'error_m':attempt.get('error_m'),
                               'volume_ml':attempt.get('volume_ml'),
                               'verified':bool(attempt.get('success'))})
    return sorted(events, key=lambda item: item['simulation_time_s'] or 0)


def telemetry_replay(path, limit=20000):
    samples = []
    with path.open(newline='') as stream:
        for row in csv.DictReader(stream):
            try:
                sample = [float(row[key]) for key in
                          ('sim_time_s','x_m','y_m','z_m','vx_m_s','vy_m_s','vz_m_s',
                           'battery_v','battery_current_a','battery_soc',
                           'actual_distance_m','throttle_mean')]
                if all(math.isfinite(value) for value in sample):
                    samples.append(sample)
            except (KeyError, ValueError):
                continue
            if len(samples) >= limit:
                break
    return samples


class TelemetryReader:
    """Read only appended CSV rows while keeping a bounded flight trail."""
    def __init__(self):
        self.path = None
        self.stream = None
        self.header = None
        self.last = None
        self.track = []
        self.count = 0

    def snapshot(self, path):
        if path != self.path:
            if self.stream:
                self.stream.close()
            self.path, self.stream = path, None
            self.header, self.last, self.track, self.count = None, None, [], 0
        if not path or not path.is_file():
            return None
        if self.stream is None:
            self.stream = path.open(newline='')
        if path.stat().st_size < self.stream.tell():
            self.stream.close()
            self.stream = path.open(newline='')
            self.header, self.last, self.track, self.count = None, None, [], 0
        if self.header is None:
            line = self.stream.readline()
            if not line.endswith('\n'):
                self.stream.seek(0)
                return None
            self.header = next(csv.reader([line]))
        while True:
            start = self.stream.tell()
            line = self.stream.readline()
            if not line:
                break
            if not line.endswith('\n'):
                self.stream.seek(start)
                break
            try:
                row = next(csv.DictReader([line], fieldnames=self.header))
                x, y = float(row['x_m']), float(row['y_m'])
                self.last = row
                self.track.append([x,y])
                self.count += 1
                if len(self.track) > 1800:
                    self.track = self.track[::2]
            except (ValueError, KeyError, csv.Error):
                continue
        if not self.last:
            return None
        row = self.last
        try:
            stride = max(1, len(self.track)//180)
            trail = self.track[::stride]
            if trail[-1] != self.track[-1]:
                trail.append(self.track[-1])
            return {'simulation_time_s':float(row['sim_time_s']),
                    'position_m':[float(row[key]) for key in ('x_m','y_m','z_m')],
                    'velocity_m_s':[float(row[key]) for key in ('vx_m_s','vy_m_s','vz_m_s')],
                    'throttle_mean':float(row['throttle_mean']),
                    'battery_v':float(row['battery_v']),
                    'battery_current_a':float(row['battery_current_a']),
                    'battery_soc':float(row['battery_soc']),
                    'actual_distance_m':float(row['actual_distance_m']),
                    'landed':row['landed']=='1', 'track':trail,
                    'sample_count':self.count}
        except (KeyError, ValueError):
            return None


def recent_lines(path, limit=80):
    if not path or not path.is_file():
        return []
    with path.open(errors='replace') as stream:
        return list(deque(stream, maxlen=limit))


def telemetry_snapshot(path):
    if not path or not path.is_file():
        return None
    try:
        with path.open(newline='') as stream:
            rows = list(csv.DictReader(stream))
    except (OSError, csv.Error):
        return None
    if not rows:
        return None
    last = rows[-1]
    try:
        stride = max(1,len(rows)//180)
        track = [[float(row['x_m']),float(row['y_m'])] for row in rows[::stride]]
        if track[-1] != [float(last['x_m']),float(last['y_m'])]:
            track.append([float(last['x_m']),float(last['y_m'])])
        return {'simulation_time_s':float(last['sim_time_s']),
                'position_m':[float(last[key]) for key in ('x_m','y_m','z_m')],
                'velocity_m_s':[float(last[key]) for key in ('vx_m_s','vy_m_s','vz_m_s')],
                'target_m':[float(last[key]) for key in
                            ('target_x_m','target_y_m','target_z_m')],
                'throttle_mean':float(last['throttle_mean']),
                'throttle_max':float(last['throttle_max']),
                'battery_v':float(last['battery_v']),
                'battery_current_a':float(last['battery_current_a']),
                'battery_soc':float(last['battery_soc']),
                'actual_distance_m':float(last['actual_distance_m']),
                'landed':last['landed']=='1', 'track':track,
                'sample_count':len(rows)}
    except (KeyError, ValueError):
        return None


class RunManager:
    def __init__(self, root=ROOT, launcher=None):
        self.root = Path(root)
        self.launcher = Path(launcher or self.root/'scripts/run_ros_mission.sh')
        self.lock = threading.RLock()
        self.current = None
        self.catalog = scenario_catalog(self.root)
        self.scenarios = {item['id']:item for item in self.catalog}
        self.telemetry_reader = TelemetryReader()

    def _report(self, mission_id):
        candidates = list((self.root/'reports/ros_missions').glob(f'{mission_id}_*.json'))
        if not candidates:
            return None,None
        path = max(candidates,key=lambda p:p.stat().st_mtime_ns)
        try:
            return path,json.loads(path.read_text())
        except (OSError,ValueError):
            return None,None

    def _telemetry_path(self, mission_id):
        candidates = list((self.root/'reports/telemetry').glob(f'{mission_id}_*.csv'))
        return max(candidates,key=lambda p:p.stat().st_mtime_ns) if candidates else None

    def start(self, payload):
        scenario = payload.get('scenario')
        method = payload.get('route_method')
        if method is None and isinstance(scenario,str) and scenario in self.scenarios:
            method = self.scenarios[scenario]['default_route_method']
        seed = payload.get('seed',1)
        headless = payload.get('headless',True)
        camera = payload.get('camera',False)
        if (not isinstance(scenario,str) or scenario not in self.scenarios or
                not isinstance(method,str) or method not in ROUTES):
            raise ValueError('Choose a valid scenario and route method')
        if isinstance(seed,bool) or not isinstance(seed,int) or not 1 <= seed <= 1_000_000:
            raise ValueError('Seed must be an integer between 1 and 1,000,000')
        if not isinstance(headless,bool):
            raise ValueError('Headless must be true or false')
        if not isinstance(camera,bool):
            raise ValueError('Camera must be true or false')
        if not self.launcher.is_file():
            raise ValueError('ROS/Isaac launcher is unavailable')
        if not (self.root/'install/construction_mission/lib/construction_mission/mission-server').exists():
            raise ValueError('ROS packages are not built; run ./scripts/build.sh')
        with self.lock:
            if self.current and self.current['process'].poll() is None:
                raise RuntimeError('A simulation is already running')
            mission_id = f'operator_{scenario}_{int(time.time()*1000)}'
            log_dir = self.root/'reports/operator_runs'
            log_dir.mkdir(parents=True,exist_ok=True)
            log_path = log_dir/f'{mission_id}.log'
            log_file = log_path.open('w',buffering=1)
            command = [str(self.launcher),'--scenario',scenario,
                       '--route-method',method,'--seed',str(seed),
                       '--mission-id',mission_id]
            if headless:
                command.append('--headless')
            if camera:
                command.append('--camera')
            if scenario=='ros_cancellation':
                command += ['--cancel-after-s','10']
            try:
                process = subprocess.Popen(command,cwd=self.root,stdin=subprocess.DEVNULL,
                                           stdout=log_file,stderr=subprocess.STDOUT,
                                           start_new_session=True)
            except Exception:
                log_file.close()
                raise
            self.current = {'process':process,'log_file':log_file,'log_path':log_path,
                            'mission_id':mission_id,'scenario':scenario,
                            'route_method':method,'seed':seed,'headless':headless,
                            'camera':camera,
                            'started_at':time.time(),'stop_requested':False,
                            'cancel_requested':False}
            return mission_id

    def cancel(self):
        with self.lock:
            run = self.current
            if not run or run['process'].poll() is not None:
                raise RuntimeError('No active mission to cancel')
            if run['cancel_requested']:
                return {'accepted':True,'reason':'already requested'}
        command = ('source /opt/ros/jazzy/setup.bash && '
                   'source install/setup.bash && python3 scripts/cancel_ros_mission.py')
        result = subprocess.run(['bash','-c',command],cwd=self.root,
                                capture_output=True,text=True,timeout=15)
        try:
            response = json.loads(result.stdout.strip().splitlines()[-1])
        except (ValueError,IndexError):
            response = {'accepted':False,'reason':(result.stderr or result.stdout).strip()[-300:]}
        if response.get('accepted'):
            with self.lock:
                if self.current is run:
                    run['cancel_requested'] = True
        return response

    def stop(self):
        with self.lock:
            run = self.current
            if not run or run['process'].poll() is not None:
                raise RuntimeError('No active simulation to stop')
            run['stop_requested'] = True
            try:
                os.killpg(run['process'].pid,signal.SIGTERM)
            except ProcessLookupError:
                pass
            return run['mission_id']

    def status(self):
        with self.lock:
            run = self.current
            if not run:
                return {'state':'idle','active':False,'run':None,'telemetry':None,
                        'events':[],'report':None}
            return_code = run['process'].poll()
            if return_code is not None and not run['log_file'].closed:
                run['log_file'].close()
            path,report = self._report(run['mission_id'])
            telemetry_path = self._telemetry_path(run['mission_id'])
            telemetry = self.telemetry_reader.snapshot(telemetry_path)
            deposits = deposit_events(self.root/'reports/operator_deposits'/
                                      f'{run["mission_id"]}.jsonl')
            lines = recent_lines(run['log_path'],120)
            events = [line.strip() for line in lines if EVENT_PATTERN.search(line)][-12:]
            marked_ids = re.findall(r'marking:\s+([A-Za-z0-9_-]+)\s+\d+ completed',
                                    ''.join(lines))
            progress = 0
            for line in lines:
                match = PROGRESS_PATTERN.search(line)
                if match:
                    progress = max(progress,int(match.group(1)))
            if report:
                progress = report.get('completed',progress)
                marked_ids = [row['point_id'] for row in report.get('records',[])
                              if row.get('status')=='completed']
                deposits = report_deposits(report)
            camera_path = self.root/'reports/operator_camera'/f'{run["mission_id"]}.png'
            camera_stamp = camera_path.stat().st_mtime_ns if camera_path.is_file() else None
            if return_code is None:
                state = ('stopping' if run['stop_requested'] else
                         'returning' if run['cancel_requested'] else
                         'flying' if telemetry else 'starting')
            else:
                state = ('stopped' if run['stop_requested'] else
                         'finished' if report else 'error')
            diagnostic = None
            if state=='error':
                tail = [line.strip() for line in lines if line.strip()]
                diagnostic = tail[-1][-300:] if tail else f'Launcher exited with code {return_code}'
                events = tail[-8:]
            return {'state':state,'active':return_code is None,
                    'run':{'mission_id':run['mission_id'],'scenario':run['scenario'],
                           'route_method':run['route_method'],'seed':run['seed'],
                           'headless':run['headless'],'started_at':run['started_at'],
                           'camera':run['camera'],
                           'exit_code':return_code,'progress':progress,
                           'target_count':self.scenarios[run['scenario']]['target_count'],
                           'cancel_requested':run['cancel_requested']},
                    'telemetry':telemetry,'events':events,'marked_ids':marked_ids,
                    'deposits':deposits,'camera_stamp':camera_stamp,
                    'error':diagnostic,
                    'report':{'file':path.name,'terminal_reason':report['terminal_reason'],
                              'completed':report['completed'],'failed':report['failed'],
                              'blocked':len(report['blocked']),
                              'landed':report['landed'],
                              'duration_s':report['duration_s']}
                    if report and path else None}

    def reports(self, limit=12):
        items = []
        for path in sorted((self.root/'reports/ros_missions').glob('*.json'),
                           key=lambda p:p.stat().st_mtime_ns,reverse=True):
            try:
                report = json.loads(path.read_text())
                if 'mission_id' not in report:
                    continue
                items.append({'file':path.name,'mission_id':report['mission_id'],
                              'scenario':report.get('scenario'),
                              'terminal_reason':report.get('terminal_reason'),
                              'completed':report.get('completed',0),
                              'total':len(report.get('records',[])),
                              'landed':report.get('landed',False),
                              'duration_s':report.get('duration_s')})
            except (OSError,ValueError,KeyError):
                continue
            if len(items)>=limit:
                break
        return items

    def replay(self, name):
        path = self.root/'reports/ros_missions'/name
        report = json.loads(path.read_text())
        telemetry_name = report.get('telemetry_csv')
        telemetry_path = Path(telemetry_name) if telemetry_name else None
        allowed = (self.root/'reports/telemetry').resolve()
        if (not telemetry_path or not telemetry_path.is_file() or
                not telemetry_path.resolve().is_relative_to(allowed)):
            candidates = list(allowed.glob(f'{report["mission_id"]}_*.csv'))
            telemetry_path = max(candidates,key=lambda p:p.stat().st_mtime_ns) if candidates else None
        if not telemetry_path:
            raise FileNotFoundError('Telemetry for this report is unavailable')
        return {'report':report,'samples':telemetry_replay(telemetry_path),
                'deposits':report_deposits(report)}

    def shutdown(self):
        with self.lock:
            if self.current and self.current['process'].poll() is None:
                try:
                    os.killpg(self.current['process'].pid,signal.SIGTERM)
                except ProcessLookupError:
                    pass
            if self.current and not self.current['log_file'].closed:
                self.current['log_file'].close()


def make_handler(manager, token):
    class Handler(BaseHTTPRequestHandler):
        def respond(self, status, data):
            body = json.dumps(data,allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type','application/json; charset=utf-8')
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.end_headers()
            self.wfile.write(body)

        def static(self, path):
            files = {'/':STATIC/'index.html','/assets/style.css':STATIC/'style.css',
                     '/assets/app.js':STATIC/'app.js','/favicon.svg':STATIC/'favicon.svg'}
            file = files.get(path)
            if not file or not file.is_file():
                self.respond(404,{'error':'Not found'})
                return
            body = file.read_bytes()
            if path=='/':
                body = body.replace(b'__OPERATOR_TOKEN__',token.encode())
            mime = mimetypes.guess_type(file.name)[0] or 'application/octet-stream'
            self.send_response(200)
            self.send_header('Content-Type',mime+'; charset=utf-8' if mime.startswith('text/') else mime)
            self.send_header('Content-Length',str(len(body)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',
                             "default-src 'self'; script-src 'self'; style-src 'self'; "
                             "img-src 'self' data:; connect-src 'self'; object-src 'none'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlsplit(self.path).path
            if path in ('/','/assets/style.css','/assets/app.js','/favicon.svg'):
                self.static(path)
            elif path=='/api/events':
                self.send_response(200)
                self.send_header('Content-Type','text/event-stream; charset=utf-8')
                self.send_header('Cache-Control','no-cache, no-transform')
                self.send_header('Connection','keep-alive')
                self.send_header('X-Content-Type-Options','nosniff')
                self.end_headers()
                previous = None
                heartbeat = time.monotonic()
                try:
                    while True:
                        payload = json.dumps(manager.status(),allow_nan=False,separators=(',',':'))
                        now = time.monotonic()
                        if payload != previous:
                            self.wfile.write(f'event: status\ndata: {payload}\n\n'.encode())
                            previous = payload
                            heartbeat = now
                            self.wfile.flush()
                        elif now-heartbeat >= 12:
                            self.wfile.write(b': keepalive\n\n')
                            self.wfile.flush()
                            heartbeat = now
                        time.sleep(.25)
                except (BrokenPipeError,ConnectionResetError,OSError):
                    pass
            elif path=='/api/scenarios':
                self.respond(200,{'scenarios':manager.catalog,'routes':ROUTES})
            elif path=='/api/status':
                self.respond(200,manager.status())
            elif path=='/api/reports':
                self.respond(200,{'reports':manager.reports()})
            elif path.startswith('/api/replay/'):
                name = unquote(path.rsplit('/',1)[-1])
                if not re.fullmatch(r'[A-Za-z0-9_-]+\.json',name):
                    self.respond(400,{'error':'Invalid report name'})
                    return
                try:
                    self.respond(200,manager.replay(name))
                except FileNotFoundError:
                    self.respond(404,{'error':'Replay telemetry not found'})
                except (OSError, ValueError, KeyError):
                    self.respond(500,{'error':'Could not load replay'})
            elif path=='/api/camera/latest.png':
                with manager.lock:
                    run = manager.current
                    camera = (manager.root/'reports/operator_camera'/
                              f'{run["mission_id"]}.png') if run else None
                if not camera or not camera.is_file():
                    self.respond(404,{'error':'Isaac camera frame unavailable'})
                    return
                body = camera.read_bytes()
                self.send_response(200)
                self.send_header('Content-Type','image/png')
                self.send_header('Content-Length',str(len(body)))
                self.send_header('Cache-Control','no-store')
                self.end_headers()
                self.wfile.write(body)
            elif path.startswith('/api/reports/'):
                name = unquote(path.rsplit('/',1)[-1])
                if not re.fullmatch(r'[A-Za-z0-9_-]+\.json',name):
                    self.respond(400,{'error':'Invalid report name'})
                    return
                report_path = manager.root/'reports/ros_missions'/name
                if not report_path.is_file():
                    self.respond(404,{'error':'Report not found'})
                    return
                try:
                    self.respond(200,json.loads(report_path.read_text()))
                except (OSError,ValueError):
                    self.respond(500,{'error':'Could not read report'})
            else:
                self.respond(404,{'error':'Not found'})

        def do_POST(self):
            if self.headers.get('X-Operator-Token')!=token:
                self.respond(403,{'error':'Invalid operator token'})
                return
            origin = self.headers.get('Origin')
            if origin and origin not in (f'http://{self.headers.get("Host")}',
                                         f'https://{self.headers.get("Host")}'):
                self.respond(403,{'error':'Cross-origin operation refused'})
                return
            try:
                size = int(self.headers.get('Content-Length','0'))
                if not 0 <= size <= 4096:
                    raise ValueError('Request body too large')
                payload = json.loads(self.rfile.read(size) or b'{}')
                if not isinstance(payload,dict):
                    raise ValueError('Request body must be an object')
            except (ValueError,TypeError):
                self.respond(400,{'error':'Invalid JSON request'})
                return
            path = urlsplit(self.path).path
            try:
                if path=='/api/start':
                    mission_id = manager.start(payload)
                    self.respond(202,{'mission_id':mission_id,'state':'starting'})
                elif path=='/api/cancel':
                    result = manager.cancel()
                    self.respond(202 if result.get('accepted') else 409,result)
                elif path=='/api/stop':
                    mission_id = manager.stop()
                    self.respond(202,{'mission_id':mission_id,'state':'stopping'})
                else:
                    self.respond(404,{'error':'Not found'})
            except ValueError as exc:
                self.respond(400,{'error':str(exc)})
            except RuntimeError as exc:
                self.respond(409,{'error':str(exc)})
            except subprocess.TimeoutExpired:
                self.respond(504,{'error':'ROS cancellation timed out'})

        def log_message(self, format, *args):
            if not self.path.startswith(('/api/status','/api/events')):
                super().log_message(format,*args)

    return Handler


def main():
    parser = argparse.ArgumentParser(description='Local X650 simulation operator dashboard')
    parser.add_argument('--port',type=int,default=8765)
    args = parser.parse_args()
    manager = RunManager()
    token = secrets.token_urlsafe(32)
    try:
        server = ThreadingHTTPServer(('127.0.0.1',args.port),make_handler(manager,token))
    except OSError as exc:
        if exc.errno==errno.EADDRINUSE:
            raise SystemExit(f'Port {args.port} is already in use. Open '
                             f'http://127.0.0.1:{args.port} or choose --port {args.port+1}.')
        if exc.errno==errno.EPERM:
            raise SystemExit('Local socket access was denied. Run the dashboard '
                             'from a normal terminal outside the coding sandbox.')
        raise
    server.daemon_threads = True
    print(f'Operator dashboard: http://127.0.0.1:{args.port}',flush=True)
    try:
        server.serve_forever(poll_interval=.5)
    except KeyboardInterrupt:
        pass
    finally:
        manager.shutdown()
        server.server_close()


if __name__=='__main__':
    main()
