"""Evaluate fused PMOI output against nuScenes GT at the 2 Hz keyframes (ego frame)."""
import sys, os, json, numpy as np
sys.path.insert(0,os.path.dirname(__file__))
from nusc import *
from scipy.optimize import linear_sum_assignment
s=Scene(); ann_by_tok={a['token']:a for v in s.ann.values() for a in v}
def gt_ego(smp_tok,Te,rmax=50):
    Ti=np.linalg.inv(Te); out=[]
    for a in s.ann[smp_tok]:
        c=a['category']
        if c.startswith('movable') or c.startswith('static') or c.startswith('animal'): continue
        if a['num_lidar_pts']+a['num_radar_pts']<1: continue
        p=(Ti@np.r_[a['translation'],1])[:2]
        if np.hypot(*p)>rmax: continue
        # GT velocity from neighbouring annotations (global), rotated to ego frame
        nb=[ann_by_tok.get(a['prev']),ann_by_tok.get(a['next'])]
        v=None
        tm={x['token']:x['timestamp'] for x in s.samples}
        if nb[0] and nb[1] and nb[0]['sample_token'] in tm and nb[1]['sample_token'] in tm:
            dt=(tm[nb[1]['sample_token']]-tm[nb[0]['sample_token']])*1e-6
            v=Ti[:2,:2]@((np.array(nb[1]['translation'][:2])-nb[0]['translation'][:2])/dt)
        out.append({'id':a['instance_token'],'p':p,'v':v,'cat':c,'ped':c.startswith('human')})
    return out
def evaluate(msgs,thr=2.0):
    lid={d['token']:d for d in s.ch['LIDAR_TOP']}
    TP=FP=FN=0; perr=[]; verr=[]; idsw=0; last={}
    mov_tp=mov_n=0; mvTP=mvFP=0
    for m in msgs:
        if not m['_sample_token']: continue
        Te=lid[m['_lidar_token']]['T_e2g']; G=gt_ego(m['_sample_token'],Te)
        O=m['objects']; P=np.array([o['Position – object level {x, y, z}'][:2] for o in O]).reshape(-1,2)
        O=[o for o,p in zip(O,P) if np.hypot(*p)<=52]; P=np.array([o['Position – object level {x, y, z}'][:2] for o in O]).reshape(-1,2)
        D=np.array([[np.hypot(*(g['p']-p)) for p in P] for g in G]).reshape(len(G),len(P))
        r,c=linear_sum_assignment(np.where(D<thr,D,1e3)) if D.size else ([],[])
        mt=[(i,j) for i,j in zip(r,c) if D[i,j]<thr]
        TP+=len(mt); FN+=len(G)-len(mt); FP+=len(P)-len(mt)
        for i,j in mt:
            perr.append(D[i,j]); g=G[i]; o=O[j]
            if g['v'] is not None: verr.append(np.hypot(*(np.array(o['Velocity {x, y, z} – object level'][:2])-g['v'])))
            if g['id'] in last and last[g['id']]!=o['Object ID']: idsw+=1
            last[g['id']]=o['Object ID']
        # moving-object view: GT with |v|>1 m/s vs reported objects with Movement status MS_Moving
        Gm=[i for i,g in enumerate(G) if g['v'] is not None and np.hypot(*g['v'])>1.0]; Om=[j for j,o in enumerate(O) if o['Movement status']=='MS_Moving']
        Dm=D[np.ix_(Gm,Om)] if len(Gm) and len(Om) else np.zeros((len(Gm),len(Om)))
        if Dm.size:
            r2,c2=linear_sum_assignment(np.where(Dm<thr,Dm,1e3)); k=sum(Dm[i,j]<thr for i,j in zip(r2,c2))
        else: k=0
        mvTP+=k; mvFP+=len(Om)-k
        for i,g in enumerate(G):
            if g['v'] is not None and np.hypot(*g['v'])>1.0:
                mov_n+=1; mov_tp+=any(ii==i for ii,_ in mt)
    n=TP+FN
    return {'keyframes':sum(1 for m in msgs if m['_sample_token']),'GT':n,'TP':TP,'FP':FP,'FN':FN,
            'recall':round(TP/max(n,1),3),'precision':round(TP/max(TP+FP,1),3),
            'MOTA':round(1-(FN+FP+idsw)/max(n,1),3),'ID_switches':idsw,
            'pos_err_mean_m':round(float(np.mean(perr)),3) if perr else None,
            'vel_err_mean_mps':round(float(np.mean(verr)),3) if verr else None,
            'moving_GT':mov_n,'moving_recall':round(mov_tp/max(mov_n,1),3),'moving_precision':round(mvTP/max(mvTP+mvFP,1),3)}
if __name__=='__main__':
    out=os.environ.get('FUSION_OUT','out'); res={}
    for tag in ['L','LR','LRC']:
        res[tag]=evaluate(json.load(open(f'{out}/pmoi_fused_{tag}.json'))); print(tag,res[tag])
    json.dump(res,open(out+'/metrics.json','w'),indent=1)
