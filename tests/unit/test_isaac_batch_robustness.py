import json
import shutil
import subprocess
import tempfile
import textwrap
import time
import unittest
from pathlib import Path


RUNNER = Path(__file__).resolve().parents[2] / 'scripts/run_isaac_experiments.py'


class ExperimentBatchTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        (self.root / 'scripts').mkdir()
        self.runner = self.root / 'scripts' / RUNNER.name
        shutil.copyfile(RUNNER, self.runner)
        (self.root / 'config/scenarios').mkdir(parents=True)
        (self.root / 'config/scenarios/test.yaml').touch()
        (self.root / 'reports/ros_missions').mkdir(parents=True)
        self.output = self.root / 'batch.json'

    def launcher(self, code):
        path = self.root / 'scripts/run_ros_mission.sh'
        path.write_text('#!/usr/bin/python3\n' + textwrap.dedent(code))
        path.chmod(0o755)
        return path

    def command(self, *args):
        return ['/usr/bin/python3', str(self.runner), '--scenarios', 'test',
                '--output', str(self.output), *args]

    def test_timeout_kills_descendant_and_continues(self):
        self.launcher('''
            import pathlib, subprocess, sys, time
            seed = sys.argv[sys.argv.index('--seed') + 1]
            if seed == '1':
                subprocess.Popen([sys.executable, '-c', 'import signal, time; from pathlib import Path; '
                                  'signal.signal(signal.SIGTERM, signal.SIG_IGN); '
                                  'time.sleep(1.5); Path("escaped").touch()'])
                time.sleep(10)
            pathlib.Path('next-trial').touch()
        ''')
        result = subprocess.run(self.command('--timeout-s', '0.4', '--seeds', '1', '2'),
                                capture_output=True, text=True, timeout=5)
        self.assertTrue(self.output.exists(), result.stderr)
        errors = json.loads(self.output.read_text())['errors']
        self.assertEqual(result.returncode, 1)
        self.assertIn('timed out', errors[0]['reason'])
        self.assertEqual(errors[1]['reason'], 'mission report missing')
        self.assertTrue((self.root / 'next-trial').exists())
        time.sleep(1.5)
        self.assertFalse((self.root / 'escaped').exists())

    def test_invalid_reports_do_not_poison_later_results(self):
        self.launcher('''
            import json, sys
            from pathlib import Path
            mission = sys.argv[sys.argv.index('--mission-id') + 1]
            seed = int(sys.argv[sys.argv.index('--seed') + 1])
            report = dict(mission_id=mission, scenario='test', seed=seed, route_method='2opt',
                          backend='fixture', terminal_reason='cancelled', records=[], completed=0,
                          failed=0, blocked=[], success_rate=None, returned_home=True, landed=True,
                          duration_s=1.0, planned_route_m=2.0, actual_traveled_m=1.0,
                          metrics=dict(mean_m=None, rmse_m=None, p95_m=None, max_m=None),
                          battery_soc_final=.8, configuration_sha256='fixture')
            if seed == 3:
                report['duration_s'] = 'not numeric'
            if seed == 4:
                report['scenario'] = []
            data = {1: '{', 2: '{}'}
            Path(f'reports/ros_missions/{mission}_fixture.json').write_text(
                data.get(seed, json.dumps(report)))
            sys.exit(1)
        ''')
        result = subprocess.run(self.command('--seeds', '1', '2', '3', '4', '5'),
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 1)
        self.assertTrue(self.output.exists(), result.stderr)
        batch = json.loads(self.output.read_text())
        self.assertEqual(len(batch['errors']), 4)
        self.assertTrue(all('invalid mission report' in error['reason'] for error in batch['errors']))
        self.assertEqual([row['seed'] for row in batch['trials']], [5])
        self.assertEqual(batch['trials'][0]['process_exit_code'], 1)
        self.assertEqual(batch['summary'][0]['n'], 1)
        self.assertTrue(self.output.with_suffix('.csv').exists())

    def test_duplicate_trial_arguments_have_distinct_ids_and_logs(self):
        self.launcher('pass')
        subprocess.run(self.command('--seeds', '1', '1'), capture_output=True, timeout=5)
        errors = json.loads(self.output.read_text())['errors']
        self.assertEqual(len(errors), 2)
        self.assertNotEqual(errors[0]['mission_id'], errors[1]['mission_id'])
        self.assertNotEqual(errors[0]['log'], errors[1]['log'])

    def test_combined_log_is_written_while_launcher_runs(self):
        self.launcher('''
            import sys, time
            from pathlib import Path
            print('first stdout', flush=True)
            print('then stderr', file=sys.stderr, flush=True)
            print('last stdout', flush=True)
            for _ in range(100):
                if Path('allow-exit').exists():
                    break
                time.sleep(.01)
        ''')
        with subprocess.Popen(self.command(), stdout=subprocess.DEVNULL) as proc:
            expected = 'first stdout\nthen stderr\nlast stdout\n'
            deadline = time.monotonic() + 0.8
            try:
                while time.monotonic() < deadline:
                    if any(log.read_text() == expected for log in self.root.glob('*.log')):
                        break
                    time.sleep(.01)
                else:
                    self.fail('combined output not streamed in write order')
                self.assertIsNone(proc.poll())
            finally:
                (self.root / 'allow-exit').touch()

    def test_missing_launcher_is_recorded_for_each_trial(self):
        result = subprocess.run(self.command('--seeds', '1', '2'), capture_output=True, timeout=5)
        self.assertTrue(self.output.exists(), result.stderr.decode())
        errors = json.loads(self.output.read_text())['errors']
        self.assertEqual(result.returncode, 1)
        self.assertEqual(len(errors), 2)
        self.assertTrue(all('could not run launcher' in row['reason'] for row in errors))
