"""Extract BEV and provisional 7-point labels from the five December recordings."""
import argparse
import csv
from dataclasses import replace
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
import yaml

ROOT = Path(__file__).resolve().parents[1]

from label_geometry.camera import bev_maps, scale_intrinsics, ground_to_grid
from label_geometry.lane import LaneParams, lane_mask, lane_waypoints

BAGS = ['1201_2021', '1201_2022', '1201_2023', '1201_2024', '1201_2025']
DISTS = [1., 1.25, 1.5, 1.75, 2., 2.25, 2.5]
FIELDS = ['bag', 'frame', 't', 'stamp_ns', 'image', 'num_lines', 'valid_points',
          'status', 'startup_3s', 'duplicate_of', 'review_status',
          *[f'{a}{i}' for i in range(1, 8) for a in ('x','y')], *[f'valid_{i}' for i in range(1, 8)]]


def decode(msg):
    codes = dict(bayer_rggb8=cv2.COLOR_BayerBG2BGR, bayer_bggr8=cv2.COLOR_BayerRG2BGR,
                 bayer_gbrg8=cv2.COLOR_BayerGR2BGR, bayer_grbg8=cv2.COLOR_BayerGB2BGR,
                 mono8=cv2.COLOR_GRAY2BGR, rgb8=cv2.COLOR_RGB2BGR)
    enc = msg.encoding.lower()
    planar = enc in ('bgr8','rgb8')
    raw = np.asarray(msg.data, dtype=np.uint8).reshape(msg.height,msg.step)
    img = np.ascontiguousarray(raw[:, :msg.width * (3 if planar else 1)])
    if planar:
        img = img.reshape(msg.height,msg.width,3)
    return img if enc == 'bgr8' else cv2.cvtColor(img,codes[enc])


def write_image(path, image):
    ok, data = cv2.imencode(path.suffix, image)
    if not ok:
        raise ValueError(f'Could not encode {path}')
    path.write_bytes(data.tobytes())


def write_csv(path, rows):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)


def make_panel(raw, bev, mask, xy, p, title):
    view = bev.copy()
    for u,v in np.rint(ground_to_grid(xy,p.bev_x_range_m,p.bev_y_range_m,p.bev_res_m)-.5).astype(int):
        cv2.circle(view,(u,v),3,(0,255,0) if len(xy)==7 else (0,220,255),-1)
    panel = np.zeros((412,1080,3), np.uint8)
    panel[30:330,:480] = cv2.resize(raw,(480,300))
    panel[30:410,480:780] = view
    panel[30:410,780:] = cv2.cvtColor(mask,cv2.COLOR_GRAY2BGR)
    cv2.putText(panel,title,(7,21),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),1,cv2.LINE_AA)
    return panel


def run(args):
    cv2.setNumThreads(2)
    root, out = Path(args.root), Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    for name in ('bev', 'preview', 'calibration'):
        (out/name).mkdir()
    all_rows, reports, sheets = [], {}, []
    for name in BAGS:
        bag = root/name
        config = yaml.safe_load((bag/'config/safe.yaml').read_text(encoding='utf-8'))
        p = LaneParams(**config['lane_detector']['ros__parameters'])
        p = replace(p, waypoint_dists_m=DISTS, lane_width_m=args.width or p.lane_width_m)
        ost = yaml.safe_load((bag/'config/ost.yaml').read_text(encoding='utf-8'))
        K0 = np.array(ost['camera_matrix']['data']).reshape(3,3)
        D = np.array(ost['distortion_coefficients']['data'])
        meta = yaml.safe_load((bag/'metadata.yaml').read_text(encoding='utf-8'))['rosbag2_bagfile_information']
        (out/'calibration'/f'{name}.json').write_text(json.dumps(dict(parameters=p.__dict__, ost=ost),indent=2))
        rows, visuals, seen = [], [], {}
        size = None
        timestamps = []
        next_bucket = 0
        with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
            connections = [c for c in reader.connections if c.topic == '/flir_camera/image_raw']
            if not connections:
                raise ValueError(f'No image topic in {name}')
            caminfo = None
            for c,_,payload in reader.messages(connections=[c for c in reader.connections if c.topic == '/flir_camera/camera_info']):
                info = reader.deserialize(payload,c.msgtype)
                caminfo = dict(width=info.width,height=info.height,k=list(info.k),d=list(info.d))
                break
            for i,(c,stamp,payload) in enumerate(reader.messages(connections=connections)):
                timestamps.append(stamp)
                t = (stamp-timestamps[0])/1e9
                sample_rate = 0.5 if args.inspect else 10.
                bucket = int(t * sample_rate + 1e-9)
                if bucket < next_bucket:
                    continue
                next_bucket = bucket + 1
                msg = reader.deserialize(payload,c.msgtype)
                raw = decode(msg)
                current = (msg.width,msg.height)
                if size is None:
                    size = current
                    K = scale_intrinsics(K0,(ost['image_width'],ost['image_height']), size)
                    maps = bev_maps(K,D,size,p.cam_pitch_deg,p.cam_height_m,p.cam_x_m,
                                    p.bev_x_range_m,p.bev_y_range_m,p.bev_res_m)
                if current != size:
                    raise ValueError(f'Image size changed in {name}')
                bev = cv2.remap(raw,*maps,cv2.INTER_LINEAR)
                mask = lane_mask(bev,p)
                x,y,valid,n = lane_waypoints(mask,p)
                if not valid and n:
                    for k in range(6,0,-1):
                        x,y,valid,n = lane_waypoints(mask,replace(p,waypoint_dists_m=DISTS[:k]))
                        if valid:
                            break
                xy = np.column_stack([x,y]) if valid else np.empty((0,2))
                k = len(xy)
                key = f'{name}_{i:06d}'
                digest = hashlib.sha256(bev.tobytes()).hexdigest()
                duplicate = seen.get(digest,'')
                seen.setdefault(digest,key)
                status = ('no_lane' if not n else 'insufficient_support') if not k else (
                    ('full' if k==7 else 'partial') + ('_two_lines' if n==2 else '_one_line_inferred'))
                image = f'bev/{key}.png' if k else ''
                if k and not args.inspect:
                    write_image(out/image,bev)
                row = dict(bag=name,frame=i,t=round(t,6),stamp_ns=stamp,image=image,num_lines=n,
                           valid_points=k,status=status,startup_3s=int(t<3),duplicate_of=duplicate,
                           review_status='unreviewed')
                for j in range(7):
                    row.update({f'x{j+1}': float(xy[j,0]) if j<k else '',
                                f'y{j+1}': float(xy[j,1]) if j<k else '', f'valid_{j+1}':int(j<k)})
                rows.append(row)
                title = f'{name} {t:.2f}s | {k}/7 | {status}'
                panel = make_panel(raw,bev,mask,xy,p,title)
                write_image(out/'preview'/f'{key}.jpg',panel)
                visuals.append((row,out/'preview'/f'{key}.jpg'))
        all_rows.extend(rows)
        gaps = np.diff(timestamps)/1e9
        duration = (timestamps[-1]-timestamps[0])/1e9
        reports[name] = dict(images=len(timestamps), duration_s=round(duration,3),
            image_hz=round((len(timestamps)-1)/duration,2), max_gap_s=round(float(gaps.max()),3),
            resolution=list(size), encoding=msg.encoding, camera_info=caminfo, sampled=len(rows),
            full_two=sum(r['status']=='full_two_lines' for r in rows),
            full_one=sum(r['status']=='full_one_line_inferred' for r in rows),
            partial=sum(0<r['valid_points']<7 for r in rows), rejected=sum(not r['valid_points'] for r in rows),
            sampled_startup=sum(r['startup_3s'] for r in rows), width_m=p.lane_width_m)
        print(name,json.dumps(reports[name]),flush=True)
        choices = [visuals[j] for j in np.linspace(0,len(visuals)-1,5,dtype=int)]
        sheets.extend(cv2.resize(cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),1),
                                 (540,206)) for _,path in choices)
    sheet = np.vstack([np.hstack(sheets[i:i+5]) for i in range(0,len(sheets),5)])
    write_image(out/'contact.jpg',sheet)
    write_csv(out/'frame_audit.csv',all_rows)
    if not args.inspect:
        write_csv(out/'labels.csv',[r for r in all_rows if r['valid_points']==7])
        write_csv(out/'labels_partial.csv',[r for r in all_rows if 0<r['valid_points']<7])
    summary = dict(version='1201-7point-provisional-v1',waypoint_dists_m=DISTS,bags=reports,
                   training_ready=False,width_source='explicit measured width' if args.width else 'temporary recorded safe.yaml',
                   calibration_source='recorded safe.yaml and example ost.yaml')
    (out/'summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True)
    parser.add_argument('--out',required=True)
    parser.add_argument('--width',type=float)
    parser.add_argument('--inspect',action='store_true')
    run(parser.parse_args())
