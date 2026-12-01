"""Build the offline review page after relabel_week13.py; no local server needed."""
import argparse
import csv
import json
from pathlib import Path


def run(root):
    root = Path(root)
    rows = json.loads((root / 'review_index.json').read_text(encoding='utf-8'))
    with (root / 'frame_audit.csv').open(newline='', encoding='utf-8-sig') as stream:
        audit = {(row['bag'], int(row['frame'])): row for row in csv.DictReader(stream)}
    for row in rows:
        record = audit[(row['bag'], row['frame'])]
        row['selected'] = record['selected_for_dataset'] == '1'
        row['static_failed'] = record['static_2cm_pass'] == '0'
    template = Path(__file__).with_name('review_template.html').read_text(encoding='utf-8')
    data = json.dumps(rows, ensure_ascii=False).replace('</', '<\\/')
    (root / 'review.html').write_text(template.replace('__DATA__', data), encoding='utf-8')
    print(f'Review page: {root / "review.html"}; automatic proposals, not human-approved labels.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True)
    run(parser.parse_args().root)
