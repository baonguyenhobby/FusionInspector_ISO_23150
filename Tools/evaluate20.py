"""Evaluate 50 ms-cycle PMOI at the tick nearest to each 2 Hz keyframe (GT shifted by GT velocity × Δt)."""
import sys, os, json, numpy as np
sys.path.insert(0,os.path.dirname(__file__))
import evaluate as E
def evaluate20(msgs):
    ts=np.array([m['header']['Time stamp – prediction'] for m in msgs]); sel=[]
    for smp in E.s.samples:
        tk=smp['timestamp']*1e-6; i=int(np.argmin(abs(ts-tk))); m=dict(msgs[i]); dt=ts[i]-tk
        m['_sample_token']=smp['token']; m['_dt']=dt; sel.append(m)
    orig=E.gt_ego; lid_T={}
    def gt_shift(tok,Te,rmax=50):
        g=orig(tok,Te,rmax+2)
        for x in g:
            if x['v'] is not None: x['p']=x['p']+x['v']*cur['dt']
        return [x for x in g if np.hypot(*x['p'])<=rmax]
    cur={}
    E.gt_ego=gt_shift
    # evaluate() looks up the pose via _lidar_token; feed the tick pose instead
    class Lid(dict):
        def __getitem__(self,k): return {'T_e2g':np.array(k)}
    import types
    res=None
    try:
        TP=FP=FN=0
        out=[]
        for m in sel:
            cur['dt']=m['_dt']; m2=dict(m); m2['_lidar_token']=m['_sample_token']
            out.append(m2)
        # monkeypatch lid table inside evaluate via s.ch replacement
        saved=E.s.ch['LIDAR_TOP']
        E.s.ch['LIDAR_TOP']=[{'token':m['_sample_token'],'T_e2g':np.array(m['_T_e2g'])} for m in sel]
        accum=[]
        for m in out:
            cur['dt']=m['_dt']; accum.append(E.evaluate([m]))
        E.s.ch['LIDAR_TOP']=saved
        keys=['GT','TP','FP','FN']; tot={k:sum(a[k] for a in accum) for k in keys}
        # ID switches / errors need the full sequence: rerun on all with dt per frame
        E.s.ch['LIDAR_TOP']=[{'token':m['_sample_token'],'T_e2g':np.array(m['_T_e2g'])} for m in sel]
        dts=iter([m['_dt'] for m in out])
        def gt_seq(tok,Te,rmax=50):
            cur['dt']=next(dts); return gt_shift(tok,Te,rmax)
        E.gt_ego=gt_seq; res=E.evaluate(out); E.s.ch['LIDAR_TOP']=saved
    finally: E.gt_ego=orig
    return res
if __name__=='__main__':
    res={}
    for tag in ['L','LR','LRC']:
        res[tag]=evaluate20(json.load(open(os.path.join(os.environ.get('FUSION_OUT','out'),f'pmoi20_{tag}.json')))); print(tag,res[tag])
    json.dump(res,open(os.path.join(os.environ.get('FUSION_OUT','out'),'metrics20.json'),'w'),indent=1,default=float)
