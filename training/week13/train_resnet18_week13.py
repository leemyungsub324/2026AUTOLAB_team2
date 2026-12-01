"""Experimental PyTorch ResNet-18 7-waypoint training on Week13 automatic labels.

Not a validated driving model. Use --help for paths; official ImageNet weights required.
"""
import argparse,csv,hashlib,json,math,os,random,time,zipfile
from pathlib import Path
import cv2,numpy as np
import torch
from torch import nn
from torch.utils.data import Dataset,DataLoader

DISTS=[1.,1.25,1.5,1.75,2.,2.25,2.5]


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def dump(path,obj):
    Path(path).parent.mkdir(parents=True,exist_ok=True)
    Path(path).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')


class BasicBlock(nn.Module):
    expansion=1
    def __init__(self,cin,cout,stride=1):
        super().__init__()
        self.conv1=nn.Conv2d(cin,cout,3,stride,1,bias=False)
        self.bn1=nn.BatchNorm2d(cout)
        self.relu=nn.ReLU(inplace=True)
        self.conv2=nn.Conv2d(cout,cout,3,1,1,bias=False)
        self.bn2=nn.BatchNorm2d(cout)
        self.downsample=nn.Sequential(nn.Conv2d(cin,cout,1,stride,bias=False),nn.BatchNorm2d(cout)) if stride!=1 or cin!=cout else None
        self.stride=stride
    def forward(self,x):
        identity=x
        out=self.relu(self.bn1(self.conv1(x)))
        out=self.bn2(self.conv2(out))
        if self.downsample is not None:identity=self.downsample(x)
        return self.relu(out+identity)


class ResNet18Backbone(nn.Module):
    """Standard ImageNet ResNet-18 topology, without average pooling/classifier."""
    def __init__(self):
        super().__init__()
        self.conv1=nn.Conv2d(3,64,7,2,3,bias=False);self.bn1=nn.BatchNorm2d(64)
        self.relu=nn.ReLU(inplace=True);self.maxpool=nn.MaxPool2d(3,2,1)
        self.layer1=nn.Sequential(BasicBlock(64,64),BasicBlock(64,64))
        self.layer2=nn.Sequential(BasicBlock(64,128,2),BasicBlock(128,128))
        self.layer3=nn.Sequential(BasicBlock(128,256,2),BasicBlock(256,256))
        self.layer4=nn.Sequential(BasicBlock(256,512,2),BasicBlock(512,512))
    def forward(self,x):
        x=self.maxpool(self.relu(self.bn1(self.conv1(x))))
        return self.layer4(self.layer3(self.layer2(self.layer1(x))))


class WaypointResNet18(nn.Module):
    def __init__(self):
        super().__init__()
        self.backbone=ResNet18Backbone()
        self.register_buffer('mean_rgb',torch.tensor([.485,.456,.406]).view(1,3,1,1))
        self.register_buffer('std_rgb',torch.tensor([.229,.224,.225]).view(1,3,1,1))
        self.head=nn.Sequential(nn.Conv2d(512,32,1,bias=False),nn.BatchNorm2d(32),nn.ReLU(inplace=True),
            nn.Flatten(),nn.Linear(32*12*10,256),nn.ReLU(inplace=True),nn.Dropout(.1),nn.Linear(256,14))
    def forward(self,bgr):
        rgb=bgr[:,[2,1,0],:,:]
        return self.head(self.backbone((rgb-self.mean_rgb)/self.std_rgb))


def load_csv(path):
    with Path(path).open(newline='',encoding='utf-8-sig') as f:return list(csv.DictReader(f))


def targets(row):return np.asarray([[float(row[f'x{i}']),float(row[f'y{i}'])] for i in range(1,8)],np.float32)


def load_records(root):
    summary=json.loads((root/'summary.json').read_text(encoding='utf-8'))
    if summary['version']!='week13-1.00-2.50-v2' or summary['waypoint_dists_m']!=DISTS:
        raise ValueError('Wrong label version/distance range')
    train=load_csv(root/'dataset/labels.csv')
    val=[r for r in load_csv(root/'all_valid/labels.csv') if r['bag']=='1124_2123' and 15<=float(r['t'])<=23]
    test=[r for r in load_csv(root/'partial/labels_with_valid_mask.csv') if r['bag']=='1124_2124' and 6<=float(r['t'])<=20]
    if len(train)<8 or len(val)<4:raise ValueError('Not enough separate-bag training/validation frames')
    assert {r['bag'] for r in train}=={'1124_2058'}
    assert {r['bag'] for r in val}=={'1124_2123'}
    assert {r['bag'] for r in test}=={'1124_2124'}
    return summary,train,val,test


def load_image(root,row,partial=False):
    name=f"{row['bag']}_{int(row['frame']):06d}.png"
    path=root/('partial' if partial else 'all_valid')/'bev'/name
    image=cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),cv2.IMREAD_COLOR)
    if image is None or image.shape!=(380,300,3):raise ValueError(f'Missing/wrong image: {path}')
    return image,path


class Images(Dataset):
    def __init__(self,root,records,augment):
        self.records=records;self.augment=augment
        self.images=[load_image(root,r)[0] for r in records]
    def __len__(self):return len(self.records)
    def __getitem__(self,i):
        image=self.images[i].copy()
        if self.augment:
            seen=np.any(image!=0,axis=2)
            alpha=np.random.uniform(.85,1.15);beta=np.random.uniform(-.08,.08)*255
            altered=np.clip(image.astype(np.float32)*alpha+beta,0,255)/255.
            altered=np.power(altered,np.random.uniform(.85,1.15))*255
            image=np.where(seen[:,:,None],altered,image).astype(np.uint8)
        tensor=torch.from_numpy(np.ascontiguousarray(image.transpose(2,0,1))).float()/255.
        return tensor,torch.from_numpy(targets(self.records[i]).ravel())


@torch.no_grad()
def predict_dataset(net,ds,device):
    net.eval();out=[]
    for x,_ in DataLoader(ds,batch_size=8,num_workers=0):out.append(net(x.to(device)).cpu().numpy().reshape(-1,7,2))
    return np.concatenate(out)


def metrics(pred,true):
    diff=pred-true;dist=np.linalg.norm(diff,axis=2);lat=np.abs(diff[:,:,1])
    return dict(n=int(len(pred)),mean_point_error_m=float(dist.mean()),max_point_error_m=float(dist.max()),
        mean_lateral_error_m=float(lat.mean()),lateral_1p5m_mae_m=float(lat[:,2].mean()),
        lateral_1p5m_p95_m=float(np.percentile(lat[:,2],95)),
        per_distance_lateral_mae_m=lat.mean(axis=0).tolist(),per_distance_point_error_m=dist.mean(axis=0).tolist())


def write_split(path,records,root,partial=False):
    rows=[]
    for r in records:
        _,image=load_image(root,r,partial)
        rows.append(dict(**r,image_sha256=digest(image)))
    with path.open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def main(a):
    torch.set_num_threads(a.threads);torch.set_num_interop_threads(1)
    random.seed(a.seed);np.random.seed(a.seed);torch.manual_seed(a.seed)
    root=Path(a.data_root);out=Path(a.out);out.mkdir(parents=True,exist_ok=False)
    summary,tr,va,partial_test=load_records(root)
    write_split(out/'training_split.csv',tr,root)
    write_split(out/'validation_split.csv',va,root)
    if partial_test:write_split(out/'partial_test_split.csv',partial_test,root,True)
    tr_hash={digest(load_image(root,r)[1]) for r in tr};va_hash={digest(load_image(root,r)[1]) for r in va}
    if tr_hash&va_hash:raise ValueError('Identical training/validation image detected')
    tr_ds=Images(root,tr,True);tr_eval=Images(root,tr,False);val_ds=Images(root,va,False)
    ytr=np.stack([targets(r) for r in tr]);yva=np.stack([targets(r) for r in va])
    constant=ytr.mean(axis=0)
    baselines=dict(training_mean_waypoints=constant.tolist(),constant_train_mean_validation=metrics(np.broadcast_to(constant,yva.shape),yva),
                   straight_ahead_validation=metrics(np.broadcast_to(np.column_stack([DISTS,np.zeros(7)]),yva.shape),yva))
    dump(out/'baselines.json',baselines)
    net=WaypointResNet18()
    weight_path=Path(a.pretrained)
    if not digest(weight_path).startswith('f37072fd'):raise ValueError('Wrong official pretrained checkpoint hash')
    state=torch.load(weight_path,map_location='cpu',weights_only=True)
    state={k:v for k,v in state.items() if not k.startswith('fc.')}
    net.backbone.load_state_dict(state,strict=True)
    with torch.no_grad():
        net.head[-1].bias.copy_(torch.from_numpy(constant.ravel()))
        nn.init.normal_(net.head[-1].weight,std=1e-3)
    backbone_parameters=sum(p.numel() for p in net.backbone.parameters())
    assert backbone_parameters==11176512
    net.backbone.requires_grad_(False)
    device='cuda' if torch.cuda.is_available() else 'cpu';net.to(device)
    optimizer=torch.optim.AdamW([{'params':net.head.parameters(),'lr':1e-3},
                                 {'params':net.backbone.layer4.parameters(),'lr':1e-4}],weight_decay=1e-4)
    loader=DataLoader(tr_ds,batch_size=8,shuffle=True,num_workers=0)
    criterion=nn.SmoothL1Loss(beta=.05,reduction='none')
    coordinate_weights=torch.tensor([1.,2.]*7,device=device)
    history=[];best=float('inf');best_epoch=0;stale=0;t0=time.time()
    config=dict(architecture='ImageNet ResNet18 backbone + spatial 14-coordinate head',pretrained_sha256=digest(weight_path),
        epochs=a.epochs,warmup_epochs=a.warmup,seed=a.seed,batch_size=8,device=device,threads=a.threads,
        input_shape=[1,3,380,300],input_color='BGR',input_range=[0.,1.],waypoint_dists_m=DISTS,norm_m=1.,
        n_train=len(tr),n_validation=len(va),n_partial_test=len(partial_test),
        split_note='Train 2058 documented window + 3 stationary. Proxy validation 2123 driving 15-23s, excluding its stationary calibration frames. Partial-only test 2124 6-20s.',
        labels='automatic, not fully human reviewed',label_version=summary['version'],training_ready_source=summary['training_ready'],
        head_initialization='training-mean waypoint bias; no validation labels used')
    dump(out/'config.json',config)
    print(json.dumps(dict(start=True,**config),ensure_ascii=False),flush=True)
    for epoch in range(1,a.epochs+1):
        if epoch==a.warmup+1:
            net.backbone.layer4.requires_grad_(True);stale=0
        phase='head' if epoch<=a.warmup else 'layer4_and_head'
        if phase!='head':
            progress=(epoch-a.warmup-1)/max(1,a.epochs-a.warmup-1)
            factor=.1+.9*(1+math.cos(math.pi*progress))/2
            optimizer.param_groups[0]['lr']=3e-4*factor
            optimizer.param_groups[1]['lr']=1e-4*factor
        net.train();net.backbone.eval()  # keep pretrained BatchNorm stats on this small dataset
        total=0.
        for x,y in loader:
            x=x.to(device);y=y.to(device)
            pred=net(x)
            loss=(criterion(pred,y)*coordinate_weights).mean()
            if not torch.isfinite(loss):raise ValueError('Nonfinite loss')
            optimizer.zero_grad();loss.backward();torch.nn.utils.clip_grad_norm_(net.parameters(),5.);optimizer.step()
            total+=loss.item()*len(x)
        pv=predict_dataset(net,val_ds,device);score=metrics(pv,yva)
        rec=dict(epoch=epoch,phase=phase,train_loss=total/len(tr),**{f'val_{k}':v for k,v in score.items() if k!='n'},elapsed_s=time.time()-t0)
        history.append(rec)
        current=score['mean_point_error_m']
        if current<best:
            best=current;best_epoch=epoch;stale=0
            torch.save(dict(state_dict=net.state_dict(),config=config,epoch=epoch,val_metrics=score),out/'best.pt')
        else:stale+=1
        dump(out/'history.json',history)
        print(json.dumps(dict(epoch=epoch,phase=phase,train_loss=rec['train_loss'],val_point_cm=current*100,
                              val_y_1p5_cm=score['lateral_1p5m_mae_m']*100,best_epoch=best_epoch,elapsed_s=round(time.time()-t0,1))),flush=True)
        if epoch>a.warmup+8 and stale>=10:
            print('Early stopping',flush=True);break
    best_checkpoint=torch.load(out/'best.pt',map_location='cpu',weights_only=True)
    net=WaypointResNet18().eval();net.load_state_dict(best_checkpoint['state_dict'])
    pred_train=predict_dataset(net,tr_eval,'cpu');pred_val=predict_dataset(net,val_ds,'cpu')
    final=dict(best_epoch=best_epoch,completed_epochs=len(history),training_seconds=time.time()-t0,
        train=metrics(pred_train,ytr),proxy_validation=metrics(pred_val,yva),baselines=baselines,
        label_reference='automatic pseudo-labels; errors are not independently measured real driving errors',
        qualified_for_vehicle=False,limitations=['64 training images and related adjacent frames',
            'Original designated validation clip 2124 has no complete 7-point targets',
            '2123 driving is a substitute/proxy validation bag, not a final test set',
            'Static calibration +/-2cm criterion not fully passed','No Jetson timing/TensorRT/closed-loop driving test'])
    bundle=out/'model';bundle.mkdir()
    dummy=val_ds[0][0][None]
    torch.onnx.export(net,dummy,str(bundle/'model.onnx'),input_names=['bev'],output_names=['waypoints'],
                      opset_version=17,dynamo=False)
    import onnx,onnxruntime as ort
    onnx.checker.check_model(str(bundle/'model.onnx'))
    opts=ort.SessionOptions();opts.intra_op_num_threads=a.threads
    session=ort.InferenceSession(str(bundle/'model.onnx'),sess_options=opts,providers=['CPUExecutionProvider'])
    parity=[];times=[]
    for i in range(len(val_ds)):
        x=val_ds[i][0][None]
        with torch.no_grad():expected=net(x).numpy()
        start=time.perf_counter();actual=session.run(None,{'bev':x.numpy()})[0];times.append((time.perf_counter()-start)*1000)
        if actual.shape!=(1,14):raise ValueError('Wrong ONNX output shape')
        np.testing.assert_allclose(actual,expected,rtol=2e-3,atol=2e-4)
        parity.append(float(np.max(np.abs(actual-expected))))
    final['onnx_parity_max_abs']=max(parity)
    final['local_cpu_inference_ms']=dict(median=float(np.median(times[1:])),p95=float(np.percentile(times[1:],95)),
                                        note='This Windows CPU only, model inference excluding ROS/camera/IPM; not Jetson performance')
    dump(bundle/'meta.json',dict(bev_size=[300,380],waypoint_dists_m=DISTS,norm_m=1.,architecture='resnet18_waypoint_spatial',
        pitch_deg=6.45,height_m=.221,lane_width_m=1.25,cam_x_m=.236,model_sha256=digest(bundle/'model.onnx'),
        experimental=True,qualified_for_vehicle=False,label_version=summary['version']))
    partial_result=[];partial_pred=[];partial_gt=[];partial_masks=[]
    for row in partial_test:
        image,_=load_image(root,row,True)
        x=np.ascontiguousarray(image.transpose(2,0,1)[None],dtype=np.float32)/255.
        pred=session.run(None,{'bev':x})[0].reshape(7,2)
        mask=np.asarray([row[f'valid_{i}']=='1' for i in range(1,8)])
        truth=np.zeros((7,2),float)
        for j in np.flatnonzero(mask):truth[j]=[float(row[f'x{j+1}']),float(row[f'y{j+1}'])]
        partial_pred.append(pred);partial_gt.append(truth);partial_masks.append(mask)
    if partial_test:
        pp=np.asarray(partial_pred);gt=np.asarray(partial_gt);mask=np.asarray(partial_masks)
        err=np.linalg.norm(pp-gt,axis=2);lat=np.abs(pp[:,:,1]-gt[:,:,1])
        final['partial_holdout_2124']=dict(n=len(partial_test),valid_points=int(mask.sum()),
            mean_point_error_m=float(err[mask].mean()),mean_lateral_error_m=float(lat[mask].mean()),
            valid_counts_per_distance=mask.sum(axis=0).tolist(),
            lateral_1p5m_mae_m=float(lat[:,2][mask[:,2]].mean()) if mask[:,2].any() else None,
            note='Masked error only on available automatic single/two-line inferred targets. Unobserved far targets are not evaluated.')
    dump(out/'metrics.json',final)
    save_predictions(out,root,va,pred_val,yva,'proxy_validation')
    if partial_test:save_predictions(out,root,partial_test,np.asarray(partial_pred),np.asarray(partial_gt),'partial_holdout',np.asarray(partial_masks))
    with (out/'validation_predictions.csv').open('w',newline='',encoding='utf-8-sig') as f:
        header=['bag','frame','t',*[f'{kind}_{axis}{i}' for i in range(1,8) for kind in ('pred','label') for axis in ('x','y')]]
        writer=csv.DictWriter(f,fieldnames=header);writer.writeheader()
        for r,pred,true in zip(va,pred_val,yva):
            writer.writerow(dict(bag=r['bag'],frame=r['frame'],t=r['t'],**{
                f'{kind}_{axis}{i}':float((pred if kind=='pred' else true)[i-1,j])
                for i in range(1,8) for kind in ('pred','label') for j,axis in enumerate(('x','y'))}))
    print('FINISHED '+json.dumps(final,ensure_ascii=False),flush=True)


def save_predictions(out,root,rows,predictions,truths,folder,masks=None):
    path=out/'prediction_previews'/folder;path.mkdir(parents=True)
    for idx,(r,pred,true) in enumerate(zip(rows,predictions,truths)):
        image,_=load_image(root,r,folder=='partial_holdout');view=image.copy()
        mask=np.ones(7,bool) if masks is None else masks[idx]
        for points,color in ((true[mask],(0,255,0)),(pred,(255,0,255))):
            uv=np.column_stack([(1.5-points[:,1])/.01,(4.-points[:,0])/.01])
            for u,v in np.rint(uv).astype(int):
                if 0<=u<300 and 0<=v<380:cv2.circle(view,(u,v),3,color,-1)
        cv2.putText(view,'GREEN=auto label, MAGENTA=model',(4,18),cv2.FONT_HERSHEY_SIMPLEX,.32,(255,255,255),1)
        (path/f"{r['bag']}_{int(r['frame']):06d}.png").write_bytes(cv2.imencode('.png',view)[1].tobytes())


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data-root',required=True);p.add_argument('--pretrained',required=True);p.add_argument('--out',required=True)
    p.add_argument('--epochs',type=int,default=36);p.add_argument('--warmup',type=int,default=10)
    p.add_argument('--threads',type=int,default=4);p.add_argument('--seed',type=int,default=0)
    a=p.parse_args()
    if a.epochs<1 or a.warmup<0 or a.threads<1:p.error('Invalid epochs/warmup/threads')
    main(a)
