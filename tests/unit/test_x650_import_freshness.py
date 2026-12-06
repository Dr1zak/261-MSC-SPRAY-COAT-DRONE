import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('x650_asset_freshness', ROOT / 'scripts/x650_asset_freshness.py')
freshness = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(freshness)


class X650ImportFreshnessTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.scripts = self.root / 'scripts'
        self.scripts.mkdir()
        for name in ('run_isaac_scene.sh', 'run_isaac_site.py', 'x650_asset_freshness.py',
                     'convert_x650_model.sh'):
            shutil.copy2(ROOT / 'scripts' / name, self.scripts)
        self.isaac = self.root / 'isaac'
        self.isaac.mkdir()
        self.version = self.isaac / 'VERSION'
        self.version.write_text('6.0.0-test\n')
        self.urdf = self.root / 'x650_mount/urdf/x650_sprayer.urdf'
        self.urdf.parent.mkdir(parents=True)
        self.mesh = self.root / 'x650_mount/meshes/sprayer.stl'
        self.mesh.parent.mkdir()
        self.mesh.write_bytes(b'mesh')
        self.urdf.write_text('<robot><link><collision><geometry><mesh filename="../meshes/sprayer.stl"/></geometry></collision></link></robot>')
        self.usd = self.root / 'assets/generated/isaac_6_0_x650/model/robot.usd'
        self.usd.parent.mkdir(parents=True)
        self.usd.write_bytes(b'USD fixture')
        self.manifest = self.root / 'assets/generated/x650_asset_manifest.json'
        self.python = self.isaac / 'python.sh'
        self.python.write_text(f'#!/bin/sh\nexec "{sys.executable}" "$@"\n')
        self.python.chmod(0o755)
        (self.scripts / 'isaacsim.py').write_text(
            'from pathlib import Path\n'
            'def SimulationApp(settings):\n'
            '    Path("isaac-started").touch()\n'
            '    Path("assets/generated/x650_site_baseline.usd").write_text("scene")\n'
            '    raise SystemExit(0)\n')

    def launch(self):
        return subprocess.run(['bash', self.scripts / 'run_isaac_scene.sh'], cwd=self.root,
                              env={**os.environ, 'ISAAC_SIM_ROOT': str(self.isaac)},
                              capture_output=True, text=True)

    def assert_blocked(self):
        result = self.launch()
        self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('./scripts/convert_x650_model.sh', result.stderr)
        self.assertFalse((self.root / 'isaac-started').exists())

    def test_legacy_manifest_is_blocked_before_isaac_starts(self):
        self.manifest.write_text(json.dumps({'usd_path': str(self.usd.relative_to(self.root))}))
        self.assert_blocked()

    def test_conversion_must_publish_a_new_manifest(self):
        self.manifest.write_text(json.dumps({'usd_path': str(self.usd.relative_to(self.root))}))
        (self.scripts / 'build_x650_model.py').write_text('')
        self.python.write_text('#!/bin/sh\nexit 0\n')
        result = subprocess.run(['bash', self.scripts / 'convert_x650_model.sh'], cwd=self.root,
                                env={**os.environ, 'ISAAC_SIM_ROOT': str(self.isaac)},
                                capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('did not publish a new manifest', result.stderr)

    def publish(self):
        record = freshness.import_inputs(self.root, self.isaac)
        record.update(usd_path=str(self.usd.relative_to(self.root)),
                      usd_sha256=freshness.usd_package(self.root, self.usd))
        freshness.write_manifest(self.root, record)

    def test_current_import_launches_scene(self):
        self.publish()
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue((self.root / 'isaac-started').exists())

    def test_failed_manifest_write_preserves_previous_manifest(self):
        self.publish()
        previous = self.manifest.read_bytes()
        with self.assertRaises(TypeError):
            freshness.write_manifest(self.root, {'invalid': object()})
        self.assertEqual(self.manifest.read_bytes(), previous)

    def test_missing_manifest_auto_converts(self):
        self.publish()
        self.manifest.rename(self.root / 'import-result.json')
        converter = self.scripts / 'convert_x650_model.sh'
        converter.write_text('#!/bin/sh\nmv import-result.json assets/generated/x650_asset_manifest.json\n')
        result = self.launch()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue((self.root / 'isaac-started').exists())

    def test_empty_manifest_is_not_a_first_run(self):
        self.manifest.touch()
        self.assert_blocked()

    def test_changed_collision_mesh_is_blocked(self):
        self.publish()
        self.mesh.write_bytes(b'new!')
        self.assert_blocked()

    def test_changed_urdf_is_blocked(self):
        self.publish()
        self.urdf.write_text(self.urdf.read_text() + '\n')
        self.assert_blocked()

    def test_changed_isaac_version_is_blocked(self):
        self.publish()
        self.version.write_text('6.0.1-test\n')
        self.assert_blocked()

    def test_changed_import_settings_are_blocked(self):
        self.publish()
        record = json.loads(self.manifest.read_text())
        record['import_settings']['merge_mesh'] = True
        freshness.write_manifest(self.root, record)
        self.assert_blocked()

    def test_missing_usd_is_blocked(self):
        self.publish()
        self.usd.unlink()
        self.assert_blocked()

    def test_changed_usd_is_blocked(self):
        self.publish()
        self.usd.write_bytes(b'corrupt USD')
        self.assert_blocked()

    def test_missing_usd_payload_is_blocked(self):
        payload = self.usd.with_name('geometry.usdc')
        payload.write_bytes(b'payload fixture')
        self.publish()
        payload.unlink()
        self.assert_blocked()
