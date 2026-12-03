"""12/01 recordings: U-Net (ResNet-18 encoder) 7-waypoint heatmap model.

Same reviewed labels, bag splits and metrics as train_resnet18_1201.py, so the two
models are directly comparable. Each waypoint gets one heatmap at 1/4 BEV resolution
(95 x 75 cells, 4 cm); a spatial soft-argmax turns it into metres. The ONNX output is
the same [1,14] = [x1,y1,...,x7,y7] as the ResNet regressor, so it is a drop-in.

Heatmaps cannot point outside the BEV, so label points outside x 0.2..4.0 m /
y -1.5..1.5 m are masked out of the loss (counted in config.json). None of the
validation/test points are outside.
"""
import argparse,csv,json,math,random,time
from pathlib import Path
import numpy as np,torch
from torch import nn
from torch.nn import functional as F
from torch.utils.data import DataLoader
import train_resnet18_week13 as base
from train_resnet18_masked_v2 import self_check
from train_resnet18_1201 import load_rows,Images,score,straight_baseline,TRAIN_BAGS,VAL_BAGS,TEST_BAGS

H,W,RES,X_MAX,Y_MAX=380,300,.01,4.0,1.5
X_MIN,Y_MIN=.2,-1.5
OUT_H,OUT_W=95,75


class Up(nn.Module):
    def __init__(self,cin,cskip,cout):
        super().__init__()
        self.conv=nn.Sequential(nn.Conv2d(cin+cskip,cout,3,1,1,bias=False),nn.BatchNorm2d(cout),nn.ReLU(inplace=True),
                                nn.Conv2d(cout,cout,3,1,1,bias=False),nn.BatchNorm2d(cout),nn.ReLU(inplace=True))
    def forward(self,x,skip):
        x=F.interpolate(x,size=skip.shape[-2:],mode='bilinear',align_corners=False)
        return self.conv(torch.cat([x,skip],1))


class WaypointUNet(nn.Module):
    """ResNet-18 encoder, U-Net decoder to 1/4 resolution, 7 heatmaps, soft-argmax in metres."""
    def __init__(self):
        super().__init__()
        self.backbone=base.ResNet18Backbone()
        self.register_buffer('mean_rgb',torch.tensor([.485,.456,.406]).view(1,3,1,1))
        self.register_buffer('std_rgb',torch.tensor([.229,.224,.225]).view(1,3,1,1))
        self.up3=Up(512,256,256);self.up2=Up(256,128,128);self.up1=Up(128,64,64)
        self.head=nn.Conv2d(64,7,1)
        # Ground coordinates of each output cell centre (full-res pixel-centre convention).
        rows=(torch.arange(OUT_H,dtype=torch.float32)+.5)*(H/OUT_H)-.5
        cols=(torch.arange(OUT_W,dtype=torch.float32)+.5)*(W/OUT_W)-.5
        self.register_buffer('gx',(X_MAX-(rows+.5)*RES).view(1,1,OUT_H,1).expand(1,1,OUT_H,OUT_W).reshape(1,1,-1).clone())
        self.register_buffer('gy',(Y_MAX-(cols+.5)*RES).view(1,1,1,OUT_W).expand(1,1,OUT_H,OUT_W).reshape(1,1,-1).clone())
    def heatmaps(self,bgr):
        b=self.backbone;x=(bgr[:,[2,1,0]]-self.mean_rgb)/self.std_rgb
        c1=b.relu(b.bn1(b.conv1(x)))
        s4=b.layer1(b.maxpool(c1));s8=b.layer2(s4);s16=b.layer3(s8);s32=b.layer4(s16)
        return self.head(self.up1(self.up2(self.up3(s32,s16),s8),s4))
    def forward(self,bgr):
        logits=self.heatmaps(bgr).flatten(2)
        p=torch.softmax(logits,dim=2)
        xy=torch.stack([(p*self.gx).sum(2),(p*self.gy).sum(2)],dim=2)
        return xy.reshape(-1,14)


def inside(xy):
    return (xy[...,0]>=X_MIN)&(xy[...,0]<=X_MAX)&(xy[...,1]>=Y_MIN)&(xy[...,1]<=Y_MAX)


def heatmap_ce(logits,xy,mask,sigma_cells=1.5):
    """Cross-entropy to a Gaussian target around each observed label; keeps heatmaps peaked."""
    rows=(X_MAX-xy[...,0])/RES-.5;cols=(Y_MAX-xy[...,1])/RES-.5
    r=(rows+.5)/(H/OUT_H)-.5;c=(cols+.5)/(W/OUT_W)-.5
    gr=torch.arange(OUT_H,dtype=torch.float32).view(1,1,OUT_H,1);gc=torch.arange(OUT_W,dtype=torch.float32).view(1,1,1,OUT_W)
    t=torch.exp(-((gr-r[...,None,None])**2+(gc-c[...,None,None])**2)/(2*sigma_cells**2)).flatten(2)
    t=t/t.sum(2,keepdim=True).clamp_min(1e-12)
    ce=-(t*torch.log_softmax(logits.flatten(2),dim=2)).sum(2)
    return ce[mask].mean()


def coord_loss(pred,truth,mask,confidence):
    element=F.smooth_l1_loss(pred,truth,beta=.05,reduction='none')
    weights=mask[:,:,None].expand_as(element)*confidence[:,None,None]*torch.tensor([1.,2.])
    return (element[mask]*weights[mask]).sum()/weights[mask].sum()


@torch.no_grad()
def predict(net,ds):
    net.eval();return np.concatenate([net(x).numpy().reshape(-1,7,2) for x,_,_,_ in DataLoader(ds,batch_size=16)])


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
    outside=sum(int((~inside(ds[i][1])&ds[i][2]).sum()) for i in range(len(ds)))  # ds[i] may reflect; y-sign symmetric range
    for name,d in (('validation',ve),('test',te)):
        assert all(bool(inside(d[i][1])[d[i][2]].all()) for i in range(len(d))),f'{name} has points outside BEV'
    net=WaypointUNet()
    official=torch.load(a.pretrained,map_location='cpu',weights_only=True)
    net.backbone.load_state_dict({k:v for k,v in official.items() if not k.startswith('fc.')},strict=True)
    net.backbone.requires_grad_(False)
    decoder=[p for n,p in net.named_parameters() if not n.startswith('backbone.')]
    opt=torch.optim.AdamW([{'params':decoder,'lr':1e-3},
                           {'params':list(net.backbone.layer3.parameters())+list(net.backbone.layer4.parameters()),'lr':1e-4}],weight_decay=1e-4)
    config=dict(architecture='U-Net decoder on ResNet-18 encoder, 7 heatmaps 95x75 + soft-argmax',seed=a.seed,
        epochs=a.epochs,unfreeze_epoch=a.unfreeze,heatmap_ce_weight=a.hm_weight,
        label_version='1201-7point-reviewed-w1.17',lane_width_m=1.17,
        train_bags=TRAIN_BAGS,validation_bags=VAL_BAGS,test_bags=TEST_BAGS,
        n_train=len(train),n_validation=len(val),n_test=len(test),
        train_points_outside_bev_masked=outside,
        validation='1201_2024, selects best epoch',test='1201_2025, evaluated once after training',
        qualified_for_vehicle=False,waypoint_dists_m=base.DISTS,device='cpu',input_color='BGR',input_shape=[1,3,380,300])
    base.dump(out/'config.json',config);print(json.dumps(config),flush=True)
    loader=DataLoader(ds,batch_size=8,shuffle=True,num_workers=0)
    history=[];best=math.inf;stale=0;start=time.time()
    for epoch in range(1,a.epochs+1):
        if epoch==a.unfreeze:
            net.backbone.layer3.requires_grad_(True);net.backbone.layer4.requires_grad_(True);stale=0
        factor=.1+.9*(1+math.cos(math.pi*(epoch-1)/max(a.epochs-1,1)))/2
        opt.param_groups[0]['lr']=1e-3*factor;opt.param_groups[1]['lr']=1e-4*factor
        net.train();net.backbone.eval();total=0.
        for x,y,mask,confidence in loader:
            mask=mask&inside(y)
            if not mask.any():continue
            logits=net.heatmaps(x)
            p=torch.softmax(logits.flatten(2),dim=2)
            pred=torch.stack([(p*net.gx).sum(2),(p*net.gy).sum(2)],dim=2)
            loss=coord_loss(pred,y,mask,confidence.float())+a.hm_weight*heatmap_ce(logits,y,mask)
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
    for name,rs,d in (('validation',val,ve),('test',test,te)):
        pred=predict(net,d)
        with (out/f'{name}_predictions.csv').open('w',newline='',encoding='utf-8-sig') as f:
            w=csv.writer(f);w.writerow(['bag','frame','t',*[f'{a_}{i}_pred' for i in range(1,8) for a_ in 'xy']])
            for r,p_ in zip(rs,pred):w.writerow([r['bag'],r['frame'],r['t'],*np.round(p_.ravel(),4)])
    model=out/'model';model.mkdir()
    torch.onnx.export(net,ve[0][0][None],str(model/'model.onnx'),opset_version=17,dynamo=False,input_names=['bev'],output_names=['waypoints'])
    import onnx,onnxruntime as ort
    onnx.checker.check_model(str(model/'model.onnx'))
    session=ort.InferenceSession(str(model/'model.onnx'),providers=['CPUExecutionProvider'])
    parity=[]
    for i in range(len(te)):
        x=te[i][0][None]
        with torch.no_grad():expected=net(x).numpy()
        actual=session.run(None,{'bev':x.numpy()})[0]
        assert actual.shape==(1,14)
        np.testing.assert_allclose(actual,expected,atol=2e-4,rtol=2e-3);parity.append(float(abs(actual-expected).max()))
    result['onnx_parity_max_abs']=max(parity)
    base.dump(model/'meta.json',dict(bev_size=[300,380],waypoint_dists_m=base.DISTS,norm_m=1.,experimental=True,
        architecture='unet_heatmap_softargmax',qualified_for_vehicle=False,label_version=config['label_version'],
        pitch_deg=6.45,height_m=.221,cam_x_m=.236,lane_width_m=1.17,model_sha256=base.digest(model/'model.onnx')))
    base.dump(out/'metrics.json',result);print('FINISHED '+json.dumps(dict(best_epoch=result['best_epoch'],test_pts10=result['test']['points_within_10cm_pct'])),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data-root',required=True);p.add_argument('--decisions',required=True)
    p.add_argument('--pretrained',required=True);p.add_argument('--out',required=True)
    p.add_argument('--epochs',type=int,default=40);p.add_argument('--unfreeze',type=int,default=6)
    p.add_argument('--min-epochs',type=int,default=15);p.add_argument('--patience',type=int,default=10)
    p.add_argument('--hm-weight',type=float,default=.01)
    p.add_argument('--seed',type=int,default=1);p.add_argument('--threads',type=int,default=8)
    run(p.parse_args())
