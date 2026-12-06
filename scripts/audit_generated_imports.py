#!/usr/bin/env python3
"""List generated Isaac import directories with no recorded reference; never delete."""
import argparse
import re
from pathlib import Path


IMPORT_ROOTS = ('isaac_6_0_x500_v6', 'isaac_6_0_x650')
TEXT_SUFFIXES = {'.json', '.jsonl', '.csv', '.yaml', '.yml', '.txt', '.log', '.md'}
USD_SUFFIXES = {'.usd', '.usda', '.usdc', '.usdz'}
REFERENCE = re.compile(r'(?:' + '|'.join(IMPORT_ROOTS) + r')/[^/"\s@]+')


def unused_imports(root):
    generated = root / 'assets/generated'
    candidates = {str(path.relative_to(generated)): path for name in IMPORT_ROOTS
                  for path in (generated / name).glob('*')
                  if path.is_dir() and not path.is_symlink()}
    if not candidates:
        return []
    retained = set()
    for parent in (generated, root / 'reports'):
        for file in parent.rglob('*'):
            if not file.is_file():
                continue
            suffix = file.suffix.lower()
            if suffix in TEXT_SUFFIXES:
                with file.open(encoding='utf-8', errors='replace') as stream:
                    for line in stream:
                        retained.update(REFERENCE.findall(line))
            elif suffix in USD_SUFFIXES:
                from pxr import Sdf

                layer = Sdf.Layer.FindOrOpen(str(file))
                if layer is None:
                    raise ValueError(f'Cannot inspect USD dependencies: {file}')
                for asset in layer.GetCompositionAssetDependencies():
                    retained.update(REFERENCE.findall(asset))
    return sorted(set(candidates.values()) - {candidates[key] for key in retained & candidates.keys()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, default=Path(__file__).resolve().parents[1])
    args = parser.parse_args()
    try:
        paths = unused_imports(args.workspace.resolve())
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        parser.exit(2, f'No cleanup candidates reported: {exc}\n')
    print('Dry run only; review references outside this workspace before removing anything.')
    for path in paths:
        print(path.relative_to(args.workspace.resolve()))
    print(f'{len(paths)} candidate(s); nothing removed.')


if __name__ == '__main__':
    main()
