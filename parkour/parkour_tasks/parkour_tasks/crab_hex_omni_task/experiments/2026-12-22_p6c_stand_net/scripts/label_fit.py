"""Offline, on the memory test's four recordings (3,840 teacher-driven robots, wandering height): the same network and
input, trained on (A) the pilot's kind of label, the 35/s duty cut at full power, or (B) the rod error in mm. Both are
scored on 480 robots neither saw. Also with fewer robots, and with or without the memory test's input noise and weight
decay (the pilot had neither). Motor numbers: the bands' centres.

  label_fit.py 0.15 0.048 0.075 0.075 0.85 RECORDINGS_DIR OUT.json   (v_max hip and knee, m/s; dead bands; duty cap)
"""
import glob, json, sys, time, torch
dev='cuda'; R=sys.argv[6]
P=[torch.load(f,map_location='cpu') for f in sorted(glob.glob(R+'/b900*/rec.pt'))]
T=max(p['frame'].shape[0] for p in P); dt=P[0]['dt']
pad=lambda x: torch.cat([x,x[-1:].expand(T-x.shape[0],*x.shape[1:])]) if x.shape[0]<T else x
cat=lambda k: torch.cat([pad(p[k]) for p in P],1)
F=torch.nan_to_num(cat('frame').float()); act=cat('active').clone(); c=0
for p in P:
    n=p['frame'].shape[1]; act[p['frame'].shape[0]:,c:c+n]=False; c+=n
keep=[i for i in range(100) if not (12<=i<18 or 48<=i<54 or 84<=i<90)]
hx=list(range(0,6))+list(range(36,42))+list(range(18,24))+list(range(54,60))+[93,94,98,99]
mm=cat('label').float().to(dev); hl=cat('h_lim').to(dev); ht=cat('h_true').to(dev); lifted=cat('lifted').to(dev); act=act.to(dev)
tr=torch.cat([p['t_ramp'] for p in P]).to(dev); lt=torch.cat([p['lift_t'] for p in P]).to(dev)
F=F.to(dev); N=F.shape[1]
g=torch.Generator(device=dev); g.manual_seed(5)
cur=F[...,keep]; sd=cur.reshape(-1,cur.shape[-1])[::97]; cur=((cur-sd.mean(0))/(sd.std(0)+.001)).clamp(-6,6).half()
hf=F[...,hx]; s2=hf.reshape(-1,hf.shape[-1])[::97]; hf=((hf-s2.mean(0))/(s2.std(0)+.001)).clamp(-6,6); del F
cmd=(hl-.63)/.04; H=torch.cat([hf,cmd[...,None]],-1).half()
LAGS=torch.tensor(list(range(1,11))+[40*i for i in range(1,51)],device=dev)
VH,VK,D0H,D0K,CAP=[float(x) for x in sys.argv[1:6]]
v=torch.tensor([VH]*6+[VK]*6,device=dev); d0=torch.tensor([D0H]*6+[D0K]*6,device=dev)
def duty(e_mm,gain): 
    s=gain*e_mm.abs()/1000/v
    return torch.sign(e_mm)*(d0+s*(1-d0)).clamp(max=CAP)
def build(b):
    t,n=b[:,0],b[:,1]; tt=(t[:,None]-LAGS[None]).clamp_min(0)
    return torch.cat([cur[t,n].float(),cmd[t,n][:,None],H[tt,n[:,None]].reshape(len(t),-1).float()],1)
NT=480; idx=act.nonzero(); ite=idx[idx[:,1]>=N-NT]; iva=idx[(idx[:,1]>=N-2*NT)&(idx[:,1]<N-NT)]
iva=iva[torch.randperm(len(iva),generator=g,device=dev)[:60000]]; ite=ite[torch.randperm(len(ite),generator=g,device=dev)[:200000]]
def lab(b,kind): 
    y=mm[b[:,0],b[:,1]]
    return duty(y,35.) if kind=='duty35' else duty(y,10.) if kind=='duty10' else y.clamp(-25,25)/5
print('share of labels at full power, 35/s and 10/s:',float((duty(mm[ite[:,0],ite[:,1]],35.).abs()>=CAP-1e-4).float().mean()),float((duty(mm[ite[:,0],ite[:,1]],10.).abs()>=CAP-1e-4).float().mean()),'|error| mm p50',float(mm[ite[:,0],ite[:,1]].abs().median()),flush=True)
def scores(net,kind):
    with torch.no_grad():
        Pq=torch.cat([net(build(ite[i:i+65536])) for i in range(0,len(ite),65536)])
    e=mm[ite[:,0],ite[:,1]]; big=e.abs()>2
    y=lab(ite,kind)
    r2=float(1-((Pq-y)**2).mean()/(y**2).mean())
    m=e.clamp(-25,25); co=lambda a,b: float(torch.corrcoef(torch.stack([a.reshape(-1).float(),b.reshape(-1).float()]))[0,1])
    q=e.abs()
    return {'r2_own_label':round(r2,3),'right_way_over_2mm':round(float((torch.sign(Pq)==torch.sign(e))[big].float().mean()),3),
            'corr_with_mm':round(co(Pq,m),3)}
res=[]
def fit(kind,nrob,steps,reg,seed=0):
    itr=idx[idx[:,1]<nrob]; torch.manual_seed(seed); t0=time.time(); dim=build(itr[:2]).shape[1]
    net=torch.nn.Sequential(torch.nn.Linear(dim,512),torch.nn.ELU(),torch.nn.Linear(512,256),torch.nn.ELU(),torch.nn.Linear(256,128),torch.nn.ELU(),torch.nn.Linear(128,12)).to(dev)
    op=torch.optim.AdamW(net.parameters(),5e-4 if reg else 3e-4,weight_decay=.01 if reg else 0.); sc=torch.optim.lr_scheduler.CosineAnnealingLR(op,steps); best=None; trl=0.
    for k in range(steps):
        b=itr[torch.randint(0,len(itr),(8192,),device=dev)]; x=build(b)
        if reg: x=x+.03*torch.randn_like(x)
        l=((net(x)-lab(b,kind))**2).mean(); op.zero_grad(); l.backward(); op.step(); sc.step()
        if k>=steps-200: trl+=float(l)/200
        if (k+1)%250==0:
            with torch.no_grad(): va=float(((net(build(iva))-lab(iva,kind))**2).mean())
            if best is None or va<best[0]: best=(va,k+1,{a:q.clone() for a,q in net.state_dict().items()})
    last=scores(net,kind); y0=float((lab(ite,kind)**2).mean()); net.load_state_dict(best[2]); bs=scores(net,kind)
    o={'label':kind,'robots':nrob,'steps':steps,'reg':reg,'seed':seed,'train_loss_over_zero':round(trl/y0,3),'last':last,'best_step':best[1],'best':bs,'s':round(time.time()-t0)}
    res.append(o); print(json.dumps(o),flush=True); json.dump(res,open(sys.argv[7],'w'),indent=1)
for kind in ('duty35','duty10','mm'):
    fit(kind,2880,10000,False)          # as the pilot learned: long, nothing against overfitting
    fit(kind,2880,2500,True)            # as the memory test learned
for n in (360,720,1440):
    for kind in ('duty35','mm'): fit(kind,n,2500,True)
