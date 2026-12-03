"""Measure tape-centre spacing (m) in BEV frames where both lines are detected.

Usage: python measure_lane_width_1201.py <relabel output folder with code/ and calibration/>
The 12/01 run gave median 1.17 m (p10 1.03, p90 1.25) over 126 frames.
"""
import sys,csv,json
from pathlib import Path
import numpy as np,cv2
D=Path(sys.argv[1]); sys.path.insert(0,str(D/'code'))
from label_geometry.lane import LaneParams,lane_mask
from label_geometry.camera import grid_to_ground
cal=json.loads((D/'calibration/1201_2022.json').read_text())['parameters']
p=LaneParams(**cal)
grid=(p.bev_x_range_m,p.bev_y_range_m,p.bev_res_m)
rows=[r for r in csv.DictReader(open(D/'frame_audit.csv',encoding='utf-8-sig')) if r['image'] and r['num_lines']=='2']
out=[]
for r in rows:
    m=lane_mask(cv2.imdecode(np.fromfile(str(D/r["image"]),np.uint8),1),p)
    n,lab,st,_=cv2.connectedComponentsWithStats((m>0).astype(np.uint8))
    comps=[grid_to_ground(*np.nonzero(lab==k),*grid) for k in range(1,n) if st[k,cv2.CC_STAT_AREA]>=p.min_pixels]
    comps=[c for c in comps if np.ptp(c[:,0])>=0.5]
    L=[c for c in comps if np.median(c[:,1])>0]; R=[c for c in comps if np.median(c[:,1])<0]
    if not L or not R: continue
    l=np.vstack(L); rr=np.vstack(R)
    lo=max(l[:,0].min(),rr[:,0].min()); hi=min(l[:,0].max(),rr[:,0].max())
    if hi-lo<0.3: continue
    fl=np.polyfit(l[:,0],l[:,1],1); fr=np.polyfit(rr[:,0],rr[:,1],1)
    xs=np.linspace(lo,hi,10); gap=(np.polyval(fl,xs)-np.polyval(fr,xs))*np.cos(np.arctan((fl[0]+fr[0])/2))
    out.append((r['bag'],r['frame'],float(np.median(gap)),lo,hi,(fl[0]-fr[0])))
g=np.array([o[2] for o in out])
print('n',len(g),'median',np.median(g),'p10',np.percentile(g,10),'p90',np.percentile(g,90))
for b in sorted({o[0] for o in out}):
    gg=np.array([o[2] for o in out if o[0]==b]); print(b,len(gg),np.round(np.median(gg),3),np.round(np.percentile(gg,[10,90]),3))
print('slope-diff median (parallelism)',np.median([o[5] for o in out]))
