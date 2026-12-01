"""Export approved, document-selected samples only. Old review CSVs are rejected."""
from pathlib import Path
import argparse,csv,json,shutil

VERSION='week13-1.00-2.50-v2'


def run(a):
    root=Path(a.root)
    with Path(a.decisions).open(newline='',encoding='utf-8-sig') as f:decisions=list(csv.DictReader(f))
    if not decisions or any(r.get('version')!=VERSION for r in decisions):
        raise ValueError('Review version mismatch. Use review.html from the week13 v2 package, not the old 0.5-2.0m review.')
    approved={(r['bag'],int(r['frame'])) for r in decisions if r['decision']=='approve'}
    if not approved:raise ValueError('No approved samples')
    with (root/'all_valid/labels.csv').open(newline='',encoding='utf-8') as f:all_rows=list(csv.DictReader(f))
    all_keys={(r['bag'],int(r['frame'])) for r in all_rows}
    if approved-all_keys:raise ValueError('Only complete 7-point proposals may be approved')
    with (root/'dataset/labels.csv').open(newline='',encoding='utf-8') as f:rows=list(csv.DictReader(f))
    filtered=[r for r in rows if (r['bag'],int(r['frame'])) in approved]
    if not filtered:raise ValueError('No approved samples in the document-selected dataset windows')
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False);(out/'bev').mkdir()
    for r in filtered:
        name=f"{r['bag']}_{int(r['frame']):06d}.png"
        shutil.copy2(root/'dataset/bev'/name,out/'bev'/name)
    with (out/'labels.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(filtered)
    chosen={f"{r['bag']}_{int(r['frame']):06d}.png" for r in filtered}
    splits=json.loads((root/'dataset/splits.json').read_text(encoding='utf-8'))
    for split in ('train','val'):splits[split]=[x for x in splits[split] if x in chosen]
    splits['calibration']=[]
    (out/'splits.json').write_text(json.dumps(splits,indent=2),encoding='utf-8')
    info=json.loads((root/'summary.json').read_text(encoding='utf-8'))
    info.update(review_approved_selected=len(filtered),review_approved_outside_selection=len(approved)-len(filtered),
                train_n=len(splits['train']),val_n=len(splits['val']),training_ready=False)
    (out/'metadata.json').write_text(json.dumps(info,indent=2),encoding='utf-8')
    print(f'Exported {len(filtered)} approved selected-window samples; {len(approved)-len(filtered)} approvals outside dataset windows were not added.')
    print('Review does not resolve missing validation data or the static calibration check.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',required=True);p.add_argument('--decisions',required=True);p.add_argument('--out',required=True)
    run(p.parse_args())
