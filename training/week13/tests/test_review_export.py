import csv
import json
from types import SimpleNamespace

import pytest

from export_week13_review import VERSION, run


def write_rows(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def test_old_coordinate_version_cannot_reuse_approval(tmp_path):
    decisions = tmp_path / 'old.csv'
    write_rows(decisions, [dict(version='old', bag='1124_2058', frame=0, decision='approve')])
    out = tmp_path / 'export'
    with pytest.raises(ValueError, match='version mismatch'):
        run(SimpleNamespace(root=tmp_path, decisions=decisions, out=out))
    assert not out.exists()


def test_approved_calibration_frames_are_not_added_to_training(tmp_path):
    selected = dict(bag='1124_2058', frame='0', t='0')
    calibration = dict(bag='1124_2123', frame='0', t='0')
    write_rows(tmp_path / 'all_valid/labels.csv', [selected, calibration])
    write_rows(tmp_path / 'dataset/labels.csv', [selected])
    image = tmp_path / 'dataset/bev/1124_2058_000000.png'
    image.parent.mkdir()
    image.write_bytes(b'fixture')
    (tmp_path / 'dataset/splits.json').write_text(json.dumps(dict(
        train=[image.name], val=[], calibration=['1124_2123_000000.png'])), encoding='utf-8')
    (tmp_path / 'summary.json').write_text('{}', encoding='utf-8')
    decisions = tmp_path / 'review.csv'
    write_rows(decisions, [dict(version=VERSION, bag=r['bag'], frame=0, decision='approve')
                           for r in [selected, calibration]])
    out = tmp_path / 'export'
    run(SimpleNamespace(root=tmp_path, decisions=decisions, out=out))
    assert [p.name for p in (out / 'bev').iterdir()] == [image.name]
    assert json.loads((out / 'metadata.json').read_text())['review_approved_outside_selection'] == 1
