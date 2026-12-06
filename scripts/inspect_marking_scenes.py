"""Reopen trial USD evidence and independently measure its persistent marks."""
import argparse
import json
import math
from pathlib import Path

from isaacsim import SimulationApp


def inspect(path):
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(path))
    if not stage:
        raise ValueError('cannot open stage')
    if (not math.isclose(UsdGeom.GetStageMetersPerUnit(stage), 1) or
            UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z):
        raise ValueError('expected a Z-up stage in meters')
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    marks = []
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith('/World/Deposits/') or not prim.IsA(UsdGeom.Gprim):
            continue
        attributes = {key: prim.GetAttribute('mark:'+key).Get() if
                      prim.HasAttribute('mark:'+key) else None for key in
                      ('runId', 'planRevision', 'targetId', 'attemptId', 'frame')}
        bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        marks.append({'prim_path': str(prim.GetPath()), **attributes,
                      'centroid_m': list((bounds.GetMin()+bounds.GetMax())*.5)})
    return marks


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    args, _ = parser.parse_known_args()
    app = SimulationApp({'headless': True, 'renderer': 'MinimalRendering',
                         'disable_viewport_updates': True})
    try:
        results = {}
        for path in sorted(args.directory.glob('*/scene.usd')):
            try:
                results[path.parent.name] = {'marks': inspect(path)}
            except Exception as exc:
                results[path.parent.name] = {'error': str(exc)}
        (args.directory/'scene_inspection.json').write_text(json.dumps(results, indent=2)+'\n')
    finally:
        app.close()


if __name__ == '__main__':
    main()
