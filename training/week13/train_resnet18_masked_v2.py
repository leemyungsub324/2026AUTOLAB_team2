"""Second experimental run: partial targets + exact BEV lateral reflection.

Train bag remains 2058. Validation/test images never enter training.
The 2124 evaluation has already been inspected in v1; it is NOT a fresh test.
"""
import argparse,csv,json,math,random,time
from pathlib import Path
import cv2,numpy as np,torch
from torch import nn
from torch.utils.data import Dataset,DataLoader
import train_resnet18_week13 as base

def target_mask(row):
    if any(row.get(f'valid_{i}','1') not in ('0','1') for i in range(1,8)):
        raise ValueError('Target validity must be 0 or 1')
    mask=np.array([row.get(f'valid_{i}','1')=='1' for i in range(1,8)])
    xy=np.zeros((7,2),np.float32)
    for j in np.flatnonzero(mask):xy[j]=float(row[f'x{j+1}']),float(row[f'y{j+1}'])
    assert np.isfinite(xy).all() and mask.any()
    return xy,mask

def reflect(image,xy):
    # camera.grid_to_ground uses pixel centres: y=1.5-(u+0.5)*0.01.
    # Therefore y -> -y is exactly u -> 299-u for a 300-column grid.
    image=image[:,::-1].copy()
    xy=xy.copy();xy[:,1]*=-1
    return image,xy

def masked_loss(pred,truth,mask,confidence):
    if not mask.any():
        raise ValueError('Batch has no observed targets')
    element=nn.functional.smooth_l1_loss(pred,truth,beta=.05,reduction='none')
    weights=mask[:,:,None].expand_as(element)*confidence[:,None,None]*torch.tensor([1.,2.],device=pred.device)
    return (element[mask]*weights[mask]).sum()/weights[mask].sum()

def self_check():
    p=torch.zeros(1,7,2);y=p.clone();y[0,0]=torch.tensor([.1,.2])
    mask=torch.zeros(1,7,dtype=torch.bool);mask[0,0]=True;c=torch.ones(1)
    a=masked_loss(p,y,mask,c)
    p[:,1:]=10000
    assert torch.allclose(a,masked_loss(p,y,mask,c))
    assert abs(float(a)-(.075+2*.175)/3)<1e-6
    image=np.zeros((380,300,3),np.uint8);image[200,120]=255
    xy=np.array([[1.995,.295]],np.float32)
    mirrored,points=reflect(image,xy)
    assert mirrored[200,179,0]==255 and abs(points[0,1]+.295)<1e-6
    # Check against the actual pixel-centre grid convention, including edges.
    for u in [0,120,149,150,299]:
        old_y=1.5-(u+.5)*.01
        new_y=1.5-((299-u)+.5)*.01
        assert abs(new_y+old_y)<1e-12
    back,recovered=reflect(mirrored,points)
    assert np.array_equal(image,back) and np.allclose(recovered,xy)

class Images(Dataset):
    def __init__(self,root,rows,aug=False):
        self.rows=rows;self.aug=aug
        self.images=[base.load_image(root,r,'valid_1' in r)[0] for r in rows]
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
    net.eval();return np.concatenate([net(x).numpy().reshape(-1,7,2) for x,_,_,_ in DataLoader(ds,batch_size=8)])

def partial_metrics(pred,rows):
    ys,masks=zip(*(target_mask(r) for r in rows));true=np.asarray(ys);mask=np.asarray(masks)
    error=np.linalg.norm(pred-true,axis=2);lat=abs(pred[:,:,1]-true[:,:,1])
    return dict(n=len(rows),valid_points=int(mask.sum()),mean_point_error_m=float(error[mask].mean()),
                mean_lateral_error_m=float(lat[mask].mean()),valid_counts_per_distance=mask.sum(0).tolist(),
                lateral_1p5m_mae_m=float(lat[:,2][mask[:,2]].mean()))

def run(a):
    self_check();torch.set_num_threads(4);torch.set_num_interop_threads(1)
    random.seed(1);np.random.seed(1);torch.manual_seed(1)
    root=Path(a.data_root);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    _,full,val,test=base.load_records(root)
    partial=[r for r in base.load_csv(root/'partial/labels_with_valid_mask.csv')
             if r['bag']=='1124_2058' and 9<=float(r['t'])<=30]
    train=full+partial
    hashes=[]
    for rows in (train,val,test):
        hashes.append({base.digest(base.load_image(root,r,'valid_1' in r)[1]) for r in rows})
    assert not(hashes[0]&hashes[1] or hashes[0]&hashes[2] or hashes[1]&hashes[2])
    assert {r['bag'] for r in train}=={'1124_2058'}
    # Uniform field names preserve each observed/unobserved target explicitly.
    for name,rows in [('training_split',train),('validation_split',val),('partial_test_split',test)]:
        normalized=[dict(r,**{f'valid_{i}':r.get(f'valid_{i}','1') for i in range(1,8)}) for r in rows]
        fields=list(dict.fromkeys(k for r in normalized for k in r))
        with (out/f'{name}.csv').open('w',newline='',encoding='utf-8-sig') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(normalized)
    ds=Images(root,train,True);ve=Images(root,val);te=Images(root,test)
    gt=np.stack([base.targets(r) for r in val])
    net=base.WaypointResNet18()
    official=torch.load(a.pretrained,map_location='cpu',weights_only=True)
    net.backbone.load_state_dict({k:v for k,v in official.items() if not k.startswith('fc.')},strict=True)
    assert base.digest(Path(a.pretrained))=='f37072fd47e89c5e827621c5baffa7500819f7896bbacec160b1a16c560e07ec'
    # Symmetric augmentation has zero mean y; x mean is taken only from training labels.
    means=np.zeros((7,2),np.float32)
    for j in range(7):means[j,0]=np.mean([target_mask(r)[0][j,0] for r in train if target_mask(r)[1][j]])
    with torch.no_grad():net.head[-1].bias.copy_(torch.from_numpy(means.ravel()));nn.init.normal_(net.head[-1].weight,std=1e-3)
    net.backbone.requires_grad_(False)
    opt=torch.optim.AdamW([{'params':net.head.parameters(),'lr':5e-4},
                           {'params':net.backbone.layer4.parameters(),'lr':5e-5}],weight_decay=1e-4)
    config=dict(architecture='ResNet18 spatial head',seed=1,epochs=a.epochs,n_train=len(train),n_train_complete=len(full),
        n_train_partial=len(partial),n_validation=len(val),n_partial_evaluation=len(test),
        changes=['masked partial-target loss','single-line label confidence weight 0.35',
                 'exact BEV reflection with y-sign inversion','stronger brightness/contrast/gamma'],
        validation='same 2123 15-23s proxy used in v1; selected best epoch',
        evaluation='2124 6-20s inspected previously; not a fresh independent test',
        label_version='week13-1.00-2.50-v2',qualified_for_vehicle=False,
        waypoint_dists_m=base.DISTS,device='cpu',input_color='BGR',input_shape=[1,3,380,300])
    base.dump(out/'config.json',config);print(json.dumps(config),flush=True)
    loader=DataLoader(ds,batch_size=8,shuffle=True,num_workers=0)
    history=[];best=math.inf;stale=0;start=time.time()
    for epoch in range(1,a.epochs+1):
        if epoch==7:net.backbone.layer4.requires_grad_(True);stale=0
        factor=.15+.85*(1+math.cos(math.pi*(epoch-1)/max(a.epochs-1,1)))/2
        opt.param_groups[0]['lr']=5e-4*factor;opt.param_groups[1]['lr']=5e-5*factor
        net.train();net.backbone.eval();total=0.
        for x,y,mask,confidence in loader:
            pred=net(x).reshape(-1,7,2);loss=masked_loss(pred,y,mask,confidence.float())
            assert torch.isfinite(loss)
            opt.zero_grad();loss.backward();nn.utils.clip_grad_norm_(net.parameters(),5.);opt.step()
            total+=float(loss.detach())*len(x)
        score=base.metrics(predict(net,ve),gt);current=score['mean_point_error_m']
        rec=dict(epoch=epoch,train_loss=total/len(ds),validation=score,elapsed_s=time.time()-start)
        history.append(rec);base.dump(out/'history.json',history)
        if current<best:
            best=current;stale=0
            torch.save(dict(state_dict=net.state_dict(),epoch=epoch,config=config,val_metrics=score),out/'best.pt')
        else:stale+=1
        print(json.dumps(dict(epoch=epoch,val_cm=current*100,elapsed_s=round(time.time()-start))),flush=True)
        if epoch>=14 and stale>=8:break
    saved=torch.load(out/'best.pt',map_location='cpu',weights_only=True);net.load_state_dict(saved['state_dict']);net.eval()
    pv=predict(net,ve);pt=predict(net,te)
    result=dict(best_epoch=saved['epoch'],completed_epochs=len(history),elapsed_s=time.time()-start,
        proxy_validation=base.metrics(pv,gt),partial_evaluation=partial_metrics(pt,test),
        train=partial_metrics(predict(net,Images(root,train)),train),
        qualified_for_vehicle=False,reference='automatic unreviewed labels, not independent real ground truth')
    base.save_predictions(out,root,val,pv,gt,'proxy_validation')
    ys,masks=zip(*(target_mask(r) for r in test))
    base.save_predictions(out,root,test,pt,np.asarray(ys),'partial_holdout',np.asarray(masks))
    model=out/'model';model.mkdir()
    dummy=ve[0][0][None]
    torch.onnx.export(net,dummy,str(model/'model.onnx'),opset_version=17,dynamo=False,input_names=['bev'],output_names=['waypoints'])
    import onnx,onnxruntime as ort
    onnx.checker.check_model(str(model/'model.onnx'))
    options=ort.SessionOptions();options.intra_op_num_threads=4
    session=ort.InferenceSession(str(model/'model.onnx'),sess_options=options,providers=['CPUExecutionProvider'])
    parity=[]
    for i in range(len(ve)):
        x=ve[i][0][None]
        with torch.no_grad():expected=net(x).numpy()
        actual=session.run(None,{'bev':x.numpy()})[0]
        assert actual.shape==(1,14) and np.isfinite(actual).all()
        np.testing.assert_allclose(actual,expected,atol=2e-4,rtol=2e-3)
        parity.append(float(abs(actual-expected).max()))
    result['onnx_parity_max_abs']=max(parity)
    base.dump(model/'meta.json',dict(bev_size=[300,380],waypoint_dists_m=base.DISTS,norm_m=1.,
        experimental=True,qualified_for_vehicle=False,label_version=config['label_version'],
        pitch_deg=6.45,height_m=.221,cam_x_m=.236,lane_width_m=1.25,model_sha256=base.digest(model/'model.onnx')))
    base.dump(out/'metrics.json',result);print('FINISHED '+json.dumps(result),flush=True)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data-root',required=True);parser.add_argument('--pretrained',required=True)
    parser.add_argument('--out',required=True);parser.add_argument('--epochs',type=int,default=24)
    args=parser.parse_args()
    if args.epochs<1:parser.error('--epochs must be positive')
    run(args)
