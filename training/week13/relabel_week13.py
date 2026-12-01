"""Week13 relabeling: reuse provided BEV PNGs, 1.00..2.50m, single-line fallback.
python relabel_week13.py --output-zip PATH --raw-zip PATH --out PATH
"""
from pathlib import Path
import sys
import argparse,csv,hashlib,io,json,shutil,zipfile
from collections import Counter
from dataclasses import asdict,replace
import cv2,numpy as np,yaml
from label_geometry.lane import LaneParams,lane_mask,lane_waypoints
from label_geometry.camera import ground_to_grid,camera_pose,scale_intrinsics

VERSION='week13-1.00-2.50-v2'
DISTS=[1.,1.25,1.5,1.75,2.,2.25,2.5]
HEADER=['bag','frame','t',*[f'{axis}{i}' for i in range(1,8) for axis in ('x','y')],'num_lines']


def dump(path,obj):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


def csv_write(path,rows,columns,bom=False):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='',encoding='utf-8-sig' if bom else 'utf-8') as stream:
        w=csv.DictWriter(stream,fieldnames=columns);w.writeheader();w.writerows(rows)


def decode(data):return cv2.imdecode(np.frombuffer(data,np.uint8),cv2.IMREAD_COLOR)


def save_jpg(path,img):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_bytes(cv2.imencode('.jpg',img,[cv2.IMWRITE_JPEG_QUALITY,80])[1].tobytes())


def image_points(wp,K,D,p):
    if not len(wp):return np.zeros((0,2))
    R,t=camera_pose(p.cam_pitch_deg,p.cam_height_m,p.cam_x_m)
    rv,_=cv2.Rodrigues(R)
    return cv2.projectPoints(np.column_stack([wp,np.zeros(len(wp))]),rv,t,K,D)[0].reshape(-1,2)


def run(a):
    out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    full_rows=[];partial_rows=[];audit=[];review=[];stats={};checks=[];source_configs={}
    folder_names=['1124_2055','1124_2058','1124_2123','1124_2124']
    with zipfile.ZipFile(a.output_zip) as z,zipfile.ZipFile(a.raw_zip) as rawzip:
        for bag in folder_names:
            conf=yaml.safe_load(rawzip.read(f'{bag}/config/safe.yaml'))['lane_detector']['ros__parameters']
            p=replace(LaneParams(**conf),cam_pitch_deg=6.45,cam_height_m=.221,lane_width_m=1.25,
                      waypoint_dists_m=DISTS)
            ost=yaml.safe_load(rawzip.read(f'{bag}/config/ost.yaml'))
            Kfull=np.asarray(ost['camera_matrix']['data']).reshape(3,3)
            K=scale_intrinsics(Kfull,(ost['image_width'],ost['image_height']),(480,300))
            D=np.asarray(ost['distortion_coefficients']['data'])
            source_configs[bag]=dict(lane_params=asdict(p),ost=ost)
            records=list(csv.DictReader(io.StringIO(z.read(f'output/{bag}/frames.csv').decode('utf-8-sig'))))
            count=Counter();seen={}
            for r in records:
                frame=int(r['frame']);sec=float(r['t_s']);name=f'{frame:06d}.png';key=f'{bag}_{frame:06d}.png'
                bev_bytes=z.read(f'output/{bag}/bev/{name}')
                bev=decode(bev_bytes)
                raw=decode(z.read(f'output/{bag}/raw/{name}'))
                if bev.shape!=(380,300,3):raise ValueError('Wrong provided BEV size')
                mask=lane_mask(bev,p)
                xs,ys,valid,n=lane_waypoints(mask,p)
                wp=np.column_stack([xs,ys]) if valid else np.zeros((0,2))
                complete=bool(valid and len(wp)==7 and np.isfinite(wp).all() and np.all(wp[:,0]>0))
                found=7 if complete else 0
                if not complete and n:
                    for k in range(6,0,-1):
                        x,y,ok,nn=lane_waypoints(mask,replace(p,waypoint_dists_m=DISTS[:k]))
                        if ok:
                            wp=np.column_stack([x,y]);found=k;n=nn;break
                coords={f'{axis}{i}':float(wp[i-1,j]) if i<=found else ''
                        for i in range(1,8) for j,axis in enumerate(('x','y'))}
                label=dict(bag=bag,frame=frame,t=r['t_s'],**coords,num_lines=n)
                if complete:
                    full_rows.append(label)
                    dest=out/'all_valid/bev'/key;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(bev_bytes)
                    status='auto_7pt_two_lines' if n==2 else 'auto_7pt_one_line_inferred'
                elif found:
                    partial=dict(**label,**{f'valid_{i}':int(i<=found) for i in range(1,8)})
                    partial_rows.append(partial)
                    dest=out/'partial/bev'/key;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(bev_bytes)
                    status='partial_two_lines' if n==2 else 'partial_one_line_inferred'
                else:
                    status='no_lane' if not n else 'insufficient_geometry_or_support'
                count[status]+=1;count['total']+=1
                fingerprint=hashlib.sha256(bev_bytes).hexdigest()
                duplicate=seen.get(fingerprint,'');seen.setdefault(fingerprint,key)
                if bag=='1124_2058':
                    role='train' if 9<=sec<=30 else ('stationary_candidate' if sec<9 else 'outside_window')
                elif bag=='1124_2124':role='val' if 6<=sec<=20 else 'outside_window'
                elif bag=='1124_2123':role='calibration' if sec<=14 else 'calibration_bag_holdout'
                else:role='exclude_no_lane_bag'
                check_pass=''
                if bag=='1124_2123' and sec<=14:
                    errors=np.abs(wp[:,1]) if found else np.array([])
                    check_pass=int(complete and np.max(errors)<=.02)
                    checks.append(dict(frame=frame,t=sec,complete=int(complete),**coords,
                                       max_abs_y_m=float(errors.max()) if len(errors) else '',pass_all_2cm=check_pass))
                audit.append(dict(version=VERSION,bag=bag,frame=frame,t=sec,stamp_ns=r['stamp_ns'],
                    num_lines=n,valid_waypoints=found,complete_7pt=int(complete),status=status,role=role,
                    source_bev_sha256=fingerprint,duplicate_of=duplicate,static_2cm_pass=check_pass,
                    review_status='unreviewed'))
                view=bev.copy();raw_view=raw.copy()
                if found:
                    uv=ground_to_grid(wp,p.bev_x_range_m,p.bev_y_range_m,p.bev_res_m)
                    pix=image_points(wp,K,D,p)
                    color=(0,255,0) if complete else (0,200,255)
                    for j,(pt,rpt) in enumerate(zip(uv,pix)):
                        if np.isfinite(pt).all():cv2.circle(view,tuple(np.rint(pt).astype(int)),3,color,-1)
                        if np.isfinite(rpt).all() and 0<=rpt[0]<480 and 0<=rpt[1]<300:
                            q=tuple(np.rint(rpt).astype(int));cv2.circle(raw_view,q,3,color,-1)
                            cv2.putText(raw_view,str(j+1),q,cv2.FONT_HERSHEY_SIMPLEX,.32,color,1)
                panel=np.zeros((430,860,3),np.uint8)
                panel[35:335,:480]=raw_view;panel[35:415,490:790]=view
                cv2.putText(panel,f'{bag}/{frame:06d} {role} | {n} line(s)',(7,20),cv2.FONT_HERSHEY_SIMPLEX,.48,(255,255,255),1)
                cv2.putText(panel,f'{found}/7 targets: 1.00,1.25,1.50,1.75,2.00,2.25,2.50m',(7,365),cv2.FONT_HERSHEY_SIMPLEX,.43,(255,255,255),1)
                cv2.putText(panel,status,(7,390),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
                preview=f'preview/{bag}/{frame:06d}.jpg';save_jpg(out/preview,panel)
                review.append(dict(id=f'{bag}/{frame:06d}',bag=bag,frame=frame,t=sec,status=status,n=found,
                                   num_lines=n,role=role,preview=preview,complete=complete,decision='pending'))
            stats[bag]=dict(count);print(bag,dict(count),flush=True)
    # Keep at most three stationary training frames, not hundreds of duplicates.
    stationary=[r for r in full_rows if r['bag']=='1124_2058' and float(r['t'])<9]
    keep=set()
    for target in (0.,3.,6.):
        if stationary:
            chosen=min(stationary,key=lambda r:abs(float(r['t'])-target))
            keep.add((chosen['bag'],chosen['frame']))
    selected=[];splits={'train':[],'val':[],'calibration':[]}
    by_audit={(r['bag'],r['frame']):r for r in audit}
    for r in full_rows:
        key=(r['bag'],r['frame']);role=by_audit[key]['role']
        use=role in ('train','val') or key in keep
        if use:
            selected.append(r)
            split='train' if key in keep else role
            image=f"{r['bag']}_{r['frame']:06d}.png"
            dst=out/'dataset/bev'/image;dst.parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(out/'all_valid/bev'/image,dst)
            splits[split].append(image)
        if role=='calibration':splits['calibration'].append(f"{r['bag']}_{r['frame']:06d}.png")
        by_audit[key]['selected_for_dataset']=int(use)
    for r in audit:r.setdefault('selected_for_dataset',0)
    csv_write(out/'all_valid/labels.csv',full_rows,HEADER)
    csv_write(out/'dataset/labels.csv',selected,HEADER)
    csv_write(out/'partial/labels_with_valid_mask.csv',partial_rows,[*HEADER,*[f'valid_{i}' for i in range(1,8)]])
    csv_write(out/'frame_audit.csv',audit,list(audit[0]),True)
    csv_write(out/'calibration/static_2123_check.csv',checks,list(checks[0]),True)
    static_complete=[r for r in checks if r['complete']]
    static_report=dict(total=len(checks),complete=len(static_complete),pass_2cm=sum(r['pass_all_2cm'] for r in checks),
                       max_abs_y_m=max((r['max_abs_y_m'] for r in static_complete),default=None),
                       requirement_passed=bool(len(checks) and all(r['pass_all_2cm'] for r in checks)))
    dump(out/'calibration/static_2123_report.json',static_report)
    dump(out/'calibration/source_profiles.json',source_configs)
    profile={'lane_detector':{'ros__parameters':{'cam_pitch_deg':6.45,'cam_height_m':.221,'lane_width_m':1.25,
                                               'waypoint_dists_m':DISTS}},
             'lane_follow':{'ros__parameters':{'lookahead_m':1.5}}}
    (out/'calibration/week13_practice_profile.yaml').write_text(yaml.safe_dump(profile),encoding='utf-8')
    dump(out/'dataset/splits.json',dict(version=VERSION,**splits))
    summary=dict(version=VERSION,waypoint_dists_m=DISTS,lane_width_m=1.25,pitch_deg=6.45,height_m=.221,
        bev_source='provided output ZIP BEV PNG bytes, unchanged',total_frames=len(audit),
        all_complete=len(full_rows),complete_one_line=sum(r['num_lines']==1 for r in full_rows),
        partial=len(partial_rows),dataset_selected=len(selected),train_n=len(splits['train']),val_n=len(splits['val']),
        stationary_training_kept=len(keep),static_check=static_report,bags=stats,
        human_reviewed=0,training_ready=False,
        blockers=['Static y +/-2cm check not fully passed','Validation count may be zero; do not random-split adjacent frames',
                  'Camera height/mount measurement pending per team TODO'])
    dump(out/'summary.json',summary);dump(out/'review_index.json',review)
    print(json.dumps(summary,ensure_ascii=False,indent=2),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output-zip',required=True);p.add_argument('--raw-zip',required=True);p.add_argument('--out',required=True)
    run(p.parse_args())
