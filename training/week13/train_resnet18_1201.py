"""12/01 recordings: train ResNet-18 7-waypoint model on human-reviewed labels.

Input: the folder made by relabel_1201.py (labels.csv, labels_partial.csv, bev/)
plus a review CSV (bag,frame,decision) where decision is approved/rejected.
Only approved rows are used. Splits are whole bags, never neighbouring frames:
train = 1201_2021/2022/2023, validation (epoch selection) = 1201_2024,
test = 1201_2025 (used only once, after training).

Scores are against reviewed automatic labels, not measured ground truth.
"""
import argparse,csv,json,math,random,time
from pathlib import Path
import cv2,numpy as np,torch
from torch import nn
from torch.utils.data import Dataset,DataLoader
import train_resnet18_week13 as base
from train_resnet18_masked_v2 import target_mask,reflect,masked_loss,self_check

TRAIN_BAGS=('1201_2021','1201_2022','1201_2023');VAL_BAGS=('1201_2024',);TEST_BAGS=('1201_2025',)
THRESHOLDS_M=(.05,.10,.15)


def load_rows(root,decisions):
    ok={(r['bag'],r['frame']) for r in base.load_csv(decisions) if r['decision']=='approved'}
    rows=[r for name in ('labels.csv','labels_partial.csv') for r in base.load_csv(root/name)
          if (r['bag'],r['frame']) in ok]
    if len(rows)!=len(ok):raise ValueError('Review CSV names frames missing from the label folder')
    return rows


def read_bev(root,row):
    path=root/row['image']
    image=cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),cv2.IMREAD_COLOR)
    if image is None or image.shape!=(380,300,3):raise ValueError(f'Missing/wrong image: {path}')
    return image


class Images(Dataset):
    def __init__(self,root,rows,aug=False):
        self.rows=rows;self.aug=aug;self.images=[read_bev(root,r) for r in rows]
    def __len__(self):return len(self.rows)
    def __getitem__(self,i):
        row=self.rows[i];image=self.images[i].copy();xy,mask=target_mask(row)
        if self.aug:
            if np.random.rand()<.5:image,xy=reflect(image,xy)
            visible=np.any(image!=0,axis=2)
            x=image.astype(np.float32)/255.
            x=np.clip(x*np.random.uniform(.65,1.35)+np.random.uniform(-.10,.10),0,1)
            x=np.power(x,np.random.uniform(.7,1.5))
            image=np.where(visible[:,:,None],x*255,0).astype(np.uint8)
        return (torch.from_numpy(np.ascontiguousarray(image.transpose(2,0,1))).float()/255.,
                torch.from_numpy(xy),torch.from_numpy(mask),float(1. if int(row['num_lines'])==2 else .35))


@torch.no_grad()
def predict(net,ds):
    net.eval();return np.concatenate([net(x).numpy().reshape(-1,7,2) for x,_,_,_ in DataLoader(ds,batch_size=16)])


def score(pred,rows):
    """Errors over observed points only; accuracy = share of points/frames inside a tolerance."""
    ys,masks=zip(*(target_mask(r) for r in rows));true=np.asarray(ys);mask=np.asarray(masks)
    err=np.linalg.norm(pred-true,axis=2);lat=np.abs(pred[:,:,1]-true[:,:,1])
    frame_max=np.where(mask,err,0).max(1)
    out=dict(n_frames=len(rows),n_points=int(mask.sum()),
             mean_point_error_m=float(err[mask].mean()),median_point_error_m=float(np.median(err[mask])),
             mean_lateral_error_m=float(lat[mask].mean()),
             lateral_1p5m_mae_m=float(lat[:,2][mask[:,2]].mean()) if mask[:,2].any() else None,
             per_distance_lateral_mae_m=[float(lat[:,j][mask[:,j]].mean()) if mask[:,j].any() else None for j in range(7)],
             valid_counts_per_distance=mask.sum(0).tolist())
    for t in THRESHOLDS_M:
        cm=int(round(t*100))
        out[f'points_within_{cm}cm_pct']=float(100*(err[mask]<=t).mean())
        out[f'lateral_within_{cm}cm_pct']=float(100*(lat[mask]<=t).mean())
        out[f'frames_all_points_within_{cm}cm_pct']=float(100*(frame_max<=t).mean())
    return out


def straight_baseline(rows):
    return np.tile(np.column_stack([base.DISTS,np.zeros(7)])[None].astype(np.float32),(len(rows),1,1))


def run(a):
    self_check();torch.set_num_threads(a.threads);torch.set_num_interop_threads(1)
    random.seed(a.seed);np.random.seed(a.seed);torch.manual_seed(a.seed)
    root=Path(a.data_root);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    rows=load_rows(root,Path(a.decisions))
    split={n:[r for r in rows if r['bag'] in bags] for n,bags in
           (('train',TRAIN_BAGS),('validation',VAL_BAGS),('test',TEST_BAGS))}
    hashes={n:{base.digest(root/r['image']) for r in rs} for n,rs in split.items()}
    assert not(hashes['train']&hashes['validation'] or hashes['train']&hashes['test'] or hashes['validation']&hashes['test'])
    for n,rs in split.items():
        with (out/f'{n}_split.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.DictWriter(f,fieldnames=list(rs[0]));w.writeheader();w.writerows(rs)
    train,val,test=split['train'],split['validation'],split['test']
    ds=Images(root,train,True);ve=Images(root,val);te=Images(root,test)
    net=base.WaypointResNet18()
    official=torch.load(a.pretrained,map_location='cpu',weights_only=True)
    net.backbone.load_state_dict({k:v for k,v in official.items() if not k.startswith('fc.')},strict=True)
    means=np.zeros((7,2),np.float32)
    for j in range(7):means[j,0]=np.mean([target_mask(r)[0][j,0] for r in train if target_mask(r)[1][j]])
    with torch.no_grad():net.head[-1].bias.copy_(torch.from_numpy(means.ravel()));nn.init.normal_(net.head[-1].weight,std=1e-3)
    net.backbone.requires_grad_(False)
    opt=torch.optim.AdamW([{'params':net.head.parameters(),'lr':5e-4},
                           {'params':net.backbone.layer4.parameters(),'lr':5e-5}],weight_decay=1e-4)
    config=dict(architecture='ResNet18 spatial head (same as v2)',seed=a.seed,epochs=a.epochs,
        unfreeze_layer4_epoch=a.unfreeze,label_version='1201-7point-reviewed-w1.17',lane_width_m=1.17,
        train_bags=TRAIN_BAGS,validation_bags=VAL_BAGS,test_bags=TEST_BAGS,
        n_train=len(train),n_validation=len(val),n_test=len(test),
        n_train_complete=sum(r['valid_points']=='7' for r in train),
        validation='1201_2024, selects best epoch',test='1201_2025, evaluated once after training',
        qualified_for_vehicle=False,waypoint_dists_m=base.DISTS,device='cpu',input_color='BGR',input_shape=[1,3,380,300])
    base.dump(out/'config.json',config);print(json.dumps(config),flush=True)
    loader=DataLoader(ds,batch_size=8,shuffle=True,num_workers=0)
    history=[];best=math.inf;stale=0;start=time.time()
    for epoch in range(1,a.epochs+1):
        if epoch==a.unfreeze:net.backbone.layer4.requires_grad_(True);stale=0
        factor=.15+.85*(1+math.cos(math.pi*(epoch-1)/max(a.epochs-1,1)))/2
        opt.param_groups[0]['lr']=5e-4*factor;opt.param_groups[1]['lr']=5e-5*factor
        net.train();net.backbone.eval();total=0.
        for x,y,mask,confidence in loader:
            pred=net(x).reshape(-1,7,2);loss=masked_loss(pred,y,mask,confidence.float())
            assert torch.isfinite(loss)
            opt.zero_grad();loss.backward();nn.utils.clip_grad_norm_(net.parameters(),5.);opt.step()
            total+=float(loss.detach())*len(x)
        s=score(predict(net,ve),val);current=s['mean_point_error_m']
        history.append(dict(epoch=epoch,train_loss=total/len(ds),validation=s,elapsed_s=time.time()-start))
        base.dump(out/'history.json',history)
        if current<best:
            best=current;stale=0
            torch.save(dict(state_dict=net.state_dict(),epoch=epoch,config=config,val_metrics=s),out/'best.pt')
        else:stale+=1
        print(json.dumps(dict(epoch=epoch,loss=round(total/len(ds),4),val_cm=round(current*100,2),
              val_pts10=round(s['points_within_10cm_pct'],1),elapsed_s=round(time.time()-start))),flush=True)
        if epoch>=a.min_epochs and stale>=a.patience:break
    saved=torch.load(out/'best.pt',map_location='cpu',weights_only=True);net.load_state_dict(saved['state_dict']);net.eval()
    result=dict(best_epoch=saved['epoch'],completed_epochs=len(history),elapsed_s=time.time()-start,
        train=score(predict(net,Images(root,train)),train),validation=score(predict(net,ve),val),
        test=score(predict(net,te),test),
        straight_baseline=dict(validation=score(straight_baseline(val),val),test=score(straight_baseline(test),test)),
        qualified_for_vehicle=False,reference='reviewed automatic labels (lane width 1.17 m), not measured ground truth')
    if a.compare:
        old=base.WaypointResNet18();old.load_state_dict(torch.load(a.compare,map_location='cpu',weights_only=True)['state_dict']);old.eval()
        result['previous_model']=dict(path=str(a.compare),validation=score(predict(old,ve),val),test=score(predict(old,te),test))
    for name,rs,d in (('validation',val,ve),('test',test,te)):
        pred=predict(net,d)
        with (out/f'{name}_predictions.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f);w.writerow(['bag','frame','t',*[f'{a}{i}_pred' for i in range(1,8) for a in 'xy']])
            for r,p_ in zip(rs,pred):w.writerow([r['bag'],r['frame'],r['t'],*np.round(p_.ravel(),4)])
    model=out/'model';model.mkdir()
    dummy=ve[0][0][None]
    torch.onnx.export(net,dummy,str(model/'model.onnx'),opset_version=17,dynamo=False,input_names=['bev'],output_names=['waypoints'])
    import onnx,onnxruntime as ort
    onnx.checker.check_model(str(model/'model.onnx'))
    session=ort.InferenceSession(str(model/'model.onnx'),providers=['CPUExecutionProvider'])
    parity=[]
    for i in range(len(te)):
        x=te[i][0][None]
        with torch.no_grad():expected=net(x).numpy()
        actual=session.run(None,{'bev':x.numpy()})[0]
        np.testing.assert_allclose(actual,expected,atol=2e-4,rtol=2e-3);parity.append(float(abs(actual-expected).max()))
    result['onnx_parity_max_abs']=max(parity)
    base.dump(model/'meta.json',dict(bev_size=[300,380],waypoint_dists_m=base.DISTS,norm_m=1.,experimental=True,
        qualified_for_vehicle=False,label_version=config['label_version'],pitch_deg=6.45,height_m=.221,cam_x_m=.236,
        lane_width_m=1.17,model_sha256=base.digest(model/'model.onnx')))
    base.dump(out/'metrics.json',result);print('FINISHED '+json.dumps(dict(best_epoch=result['best_epoch'],test=result['test'])),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data-root',required=True);p.add_argument('--decisions',required=True)
    p.add_argument('--pretrained',required=True);p.add_argument('--out',required=True)
    p.add_argument('--compare',help='optional earlier best.pt to score on the same validation/test')
    p.add_argument('--epochs',type=int,default=40);p.add_argument('--unfreeze',type=int,default=5)
    p.add_argument('--min-epochs',type=int,default=12);p.add_argument('--patience',type=int,default=8)
    p.add_argument('--seed',type=int,default=1);p.add_argument('--threads',type=int,default=8)
    run(p.parse_args())
