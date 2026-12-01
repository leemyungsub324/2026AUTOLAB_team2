"""Offline prediction on an already generated 300x380 BGR BEV image."""
import argparse,json
from pathlib import Path
import cv2,numpy as np,onnxruntime as ort

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model-dir',required=True)
    p.add_argument('--bev',required=True)
    p.add_argument('--output-json',required=True)
    a=p.parse_args();folder=Path(a.model_dir)
    meta=json.loads((folder/'meta.json').read_text(encoding='utf-8'))
    image=cv2.imdecode(np.frombuffer(Path(a.bev).read_bytes(),np.uint8),cv2.IMREAD_COLOR)
    if image is None or image.shape!=(380,300,3):
        p.error('BEV must already be generated with the matching IPM profile, shape 380x300 BGR. Do not resize a raw camera image.')
    session=ort.InferenceSession(str(folder/'model.onnx'),providers=['CPUExecutionProvider'])
    tensor=np.ascontiguousarray(image.transpose(2,0,1)[None],dtype=np.float32)/255.
    result=session.run(None,{'bev':tensor})[0]
    if result.shape!=(1,14) or not np.isfinite(result).all():raise ValueError('Invalid model output')
    xy=result.reshape(7,2)*meta['norm_m']
    document=dict(experimental=True,coordinate_frame='x forward / y left, metres',
        waypoint_dists_m=meta['waypoint_dists_m'],waypoints_xy_m=xy.tolist(),
        note='Offline prediction only. No ROS command or vehicle control is issued.')
    Path(a.output_json).write_text(json.dumps(document,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(document,ensure_ascii=False))

if __name__=='__main__':main()
