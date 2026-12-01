"""Check label masks, unchanged BEV bytes, and dated experiment split rules."""
import argparse
import csv
import hashlib
import json
import zipfile
from contextlib import nullcontext
from pathlib import Path

import cv2
import numpy as np

DISTS = [1., 1.25, 1.5, 1.75, 2., 2.25, 2.5]


def load_rows(path):
    with path.open(newline='', encoding='utf-8-sig') as stream:
        return list(csv.DictReader(stream))


def verify(root, source_zip=None):
    root = Path(root)
    summary = json.loads((root / 'summary.json').read_text(encoding='utf-8'))
    if summary['version'] != 'week13-1.00-2.50-v2' or summary['waypoint_dists_m'] != DISTS:
        raise ValueError('Wrong label version or waypoint distances')
    counts = {}
    with zipfile.ZipFile(source_zip) if source_zip else nullcontext() as original:
        for folder in ('all_valid', 'dataset', 'partial'):
            name = 'labels_with_valid_mask.csv' if folder == 'partial' else 'labels.csv'
            rows = load_rows(root / folder / name)
            counts[folder] = len(rows)
            seen = set()
            for row in rows:
                key = row['bag'], int(row['frame'])
                if key in seen:
                    raise ValueError(f'Duplicate row: {key}')
                seen.add(key)
                data = (root / folder / 'bev' / f'{key[0]}_{key[1]:06d}.png').read_bytes()
                image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
                if image is None or image.shape != (380, 300, 3):
                    raise ValueError(f'Wrong BEV shape: {key}')
                if original is not None:
                    source = original.read(f'output/{key[0]}/bev/{key[1]:06d}.png')
                    if hashlib.sha256(data).digest() != hashlib.sha256(source).digest():
                        raise ValueError(f'BEV differs from provided ZIP: {key}')
                valid_n = 0
                for i in range(1, 8):
                    valid = row.get(f'valid_{i}', '1')
                    if valid not in ('0', '1'):
                        raise ValueError(f'Invalid mask: {key}')
                    if valid == '1':
                        xy = [float(row[f'x{i}']), float(row[f'y{i}'])]
                        if not np.isfinite(xy).all() or xy[0] <= 0:
                            raise ValueError(f'Invalid target: {key}')
                        valid_n += 1
                    elif row[f'x{i}'] or row[f'y{i}']:
                        raise ValueError(f'Unobserved target must be empty: {key}')
                if valid_n == 0 or (folder == 'partial' and valid_n == 7):
                    raise ValueError(f'Wrong target count: {key}')
    selected = load_rows(root / 'dataset/labels.csv')
    if any(row['bag'] != '1124_2058' for row in selected):
        raise ValueError('Unexpected bag in dated training selection')
    split = json.loads((root / 'dataset/splits.json').read_text(encoding='utf-8'))
    if set(split['train']) & set(split['val']):
        raise ValueError('Training/validation overlap')
    print(json.dumps(dict(verified=True, counts=counts,
                          checked_source_hashes=source_zip is not None,
                          human_reviewed=summary['human_reviewed'],
                          training_ready=summary['training_ready']), ensure_ascii=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True)
    parser.add_argument('--source-zip')
    args = parser.parse_args()
    verify(args.root, args.source_zip)
