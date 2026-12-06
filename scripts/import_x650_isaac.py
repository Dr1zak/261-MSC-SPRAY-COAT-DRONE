#!/usr/bin/env python3
"""Import the X650 CAD-frame sprayer URDF into Isaac Sim 6.0 USD."""
import argparse
from pathlib import Path
import tempfile

from x650_asset_freshness import (IMPORT_SETTINGS, OUTPUT_DIR, URDF, import_inputs,
                                  usd_package, write_manifest)

parser = argparse.ArgumentParser()
parser.add_argument('--workspace', type=Path, required=True)
parser.add_argument('--isaac-root', type=Path, required=True)
args, _ = parser.parse_known_args()
root = args.workspace.resolve()
inputs = import_inputs(root, args.isaac_root)
mesh = 'x650_mount/meshes/x650_frame.stl'

from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'renderer': 'MinimalRendering',
                     'disable_viewport_updates': True})
try:
    import omni.kit.app
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from pxr import Usd

    manager = omni.kit.app.get_app().get_extension_manager()
    for name in ('isaacsim.asset.importer.urdf', 'isaacsim.robot.schema',
                 'omni.scene.optimizer.core'):
        manager.set_extension_enabled_immediate(name, True)
    app.update()
    output_dir = root / OUTPUT_DIR
    output_dir.mkdir(parents=True, exist_ok=True)
    # Never overwrite USD files still referenced by a previously published manifest.
    build_dir = tempfile.mkdtemp(prefix='import_', dir=output_dir)
    config = URDFImporterConfig(
        urdf_path=str(root / URDF), usd_path=build_dir, **IMPORT_SETTINGS,
    )
    usd_path = Path(URDFImporter(config).import_urdf())
    stage = Usd.Stage.Open(str(usd_path)) if usd_path.is_file() else None
    if not stage or not stage.GetDefaultPrim():
        raise RuntimeError(f'X650 USD import invalid: {usd_path}')
    names = {prim.GetName() for prim in stage.Traverse()}
    required = {'base_link','battery_6s','rail_mount','sprayer_body',
                'nozzle_head','trigger_crank','spray_tip'}
    if not required <= names or 'landing_risers' in names:
        raise RuntimeError(f'X650 USD link mismatch; missing={sorted(required-names)}')
    if import_inputs(root, args.isaac_root) != inputs:
        raise RuntimeError('X650 import inputs changed during conversion; rebuild again')
    write_manifest(root, {
        **inputs,
        'usd_path': str(usd_path.relative_to(root)),
        'usd_sha256': usd_package(root, usd_path),
        'default_prim': stage.GetDefaultPrim().GetPath().pathString,
        'frame_mesh': mesh,
        'frame_mesh_sha256': inputs['mesh_sha256'].get(mesh),
        'source_step': 'assets/source/x650-frame-2025-0825.stp',
    })
    print(f'Imported X650 USD: {usd_path}', flush=True)
finally:
    app.close()
