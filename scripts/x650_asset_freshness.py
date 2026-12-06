#!/usr/bin/env python3
"""Record and check the inputs and USD package of an X650 import without Isaac."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

MANIFEST = Path('assets/generated/x650_asset_manifest.json')
OUTPUT_DIR = Path('assets/generated/isaac_6_0_x650')
URDF = Path('x650_mount/urdf/x650_sprayer.urdf')
IMPORT_SETTINGS = dict(robot_type='Aerial', merge_fixed_joints=False, merge_mesh=False,
                       fix_base=False, collision_from_visuals=False, allow_self_collision=False)


def sha256(path):
    if not path.is_file() or not path.stat().st_size:
        raise ValueError(f'missing or empty asset: {path}')
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def import_inputs(root, isaac_root):
    version = (isaac_root / 'VERSION').read_text().strip()
    if not version.startswith('6.0.'):
        raise ValueError(f'expected Isaac Sim 6.0 family, got {version}')
    urdf = root / URDF
    data = urdf.read_bytes()
    meshes = {}
    for mesh in ET.fromstring(data).iter('mesh'):
        path = (urdf.parent / mesh.attrib['filename']).resolve()
        name = str(path.relative_to(root))
        if name not in meshes:
            meshes[name] = sha256(path)
    return dict(version=version, urdf_path=str(URDF),
                urdf_sha256=hashlib.sha256(data).hexdigest(), mesh_sha256=meshes,
                import_settings=IMPORT_SETTINGS.copy())


def usd_package(root, usd):
    if not usd.resolve().is_relative_to(root / OUTPUT_DIR) or usd.suffix not in {'.usd', '.usda', '.usdc'}:
        raise ValueError(f'not an X650 import USD: {usd}')
    files = {str(usd.relative_to(root)): sha256(usd)}
    for path in sorted(usd.parent.rglob('*')):
        if path.is_file():
            name = str(path.relative_to(root))
            if name not in files:
                files[name] = sha256(path)
    return files


def write_manifest(root, record):
    output = root / MANIFEST
    with tempfile.NamedTemporaryFile(mode='w', dir=output.parent, delete=False) as stream:
        temporary = Path(stream.name)
        try:
            json.dump(record, stream, indent=2, sort_keys=True)
            stream.write('\n')
            stream.close()
            os.replace(temporary, output)
        finally:
            temporary.unlink(missing_ok=True)


def checked_manifest(root, isaac_root):
    try:
        record = json.loads((root / MANIFEST).read_text())
        for field, expected in import_inputs(root, isaac_root).items():
            if record[field] != expected:
                raise ValueError(f'{field} changed')
        usd = root / record['usd_path']
        if record['usd_sha256'] != usd_package(root, usd):
            raise ValueError('imported USD package changed')
        return record
    except (OSError, ValueError, TypeError, KeyError, ET.ParseError) as error:
        raise SystemExit(f'X650 import missing, stale or invalid ({error}). '
                         'Rebuild with ./scripts/convert_x650_model.sh') from None


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path.cwd())
    parser.add_argument('--isaac-root', type=Path, required=True)
    args = parser.parse_args()
    record = checked_manifest(args.workspace.resolve(), args.isaac_root)
    print(f"Verified X650 USD: {record['usd_path']}")
