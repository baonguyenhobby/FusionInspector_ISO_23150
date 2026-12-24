"""BEV mode run: BEVFusion keyframe objects + radar RDI, 50 ms cycles. Writes pmoi20_BEV.json / refs20_BEV.json."""
import sys, os, json, pickle, time, numpy as np
sys.path.insert(0,os.path.dirname(__file__))
from nusc import *; from fusion import Track; from fusion_bev import FusionBEV, bev_to_ego; from mapprior import MapPrior
OUT=os.environ.get('FUSION_OUT','out'); CYC=0.05
BEVJ=os.environ.get('BEV_RESULTS','bevfusion_results_nusc.json')
s=Scene(); C=pickle.load(open(OUT+'/sensor_cache20.pkl','rb')); RES=json.load(open(BEVJ))['results']
lid={d['sample_token']:d for d in s.ch['LIDAR_TOP'] if d['is_key_frame']}
BEV=[]
for smp in s.samples:
    d=lid[smp['token']]; objs=bev_to_ego(RES.get(smp['token'],[]),d['T_e2g'])
    BEV.append((d['timestamp']*1e-6,'BEVFUSION',{'token':'bev_'+smp['token'],'sample_token':smp['token'],'T_e2g':d['T_e2g'],'timestamp':d['timestamp']},objs,None))
E=sorted([r for r in C if r[1].startswith('RADAR')]+BEV,key=lambda r:r[0])
from run20 import pose_at, T0
def run(assoc=0.15,birth=0.3,radar=True,tag='BEV',save=True):
    Track._next=1; F=FusionBEV(mp:=MapPrior(),assoc,birth,radar); msgs=[]; k=0; tlast=None; arrivals=[]; refs={}; tick=T0
    for t,ch,d,a,b in E+[(1e18,None,None,None,None)]:
        while tick<t and tick<=C[-1][0]+CYC+1e-9:
            k+=1; Te=pose_at(tick); F.manage(tick,Te[:2,3])
            saved=[(tr.x.copy(),tr.P.copy(),tr.t) for tr in F.tracks]
            F._predict(tick); m=F.pmoi(tick,k,Te,tlast if tlast else tick)
            for tr,(x,P,tt) in zip(F.tracks,saved): tr.x,tr.P,tr.t=x,P,tt
            m['header']['Number of valid serving sensors']=6; m['_arrivals']=arrivals; arrivals=[]; m['_T_e2g']=Te.tolist(); msgs.append(m); tick=round(tick+CYC,6)
        if ch is None: break
        arrivals.append((ch,d['token']))
        if ch.startswith('RADAR'): F.radar(t,b,d['T_e2g'],d['T_s2e'])
        else: F.bev(t,a,d['T_e2g']); tlast=t
        refs[d['token']]=list(F.last_ref)
    if save:
        json.dump(msgs,open(f'{OUT}/pmoi20_{tag}.json','w')); json.dump(refs,open(f'{OUT}/refs20_{tag}.json','w'))
        pickle.dump(BEV,open(f'{OUT}/bev_events.pkl','wb'))
    return msgs
if __name__=='__main__':
    from evaluate20 import evaluate20
    if len(sys.argv)>1 and sys.argv[1]=='sweep':
        for radar in (True,False):
            for a,bt in [(0.1,0.25),(0.15,0.3),(0.2,0.35),(0.25,0.4),(0.3,0.45)]:
                r=evaluate20(run(a,bt,radar,save=False)); csi=r['TP']/(r['TP']+r['FP']+r['FN'])
                print('radar' if radar else 'norad',a,bt,r['recall'],r['precision'],round(csi,3),r['pos_err_mean_m'],r['vel_err_mean_mps'],r['ID_switches'])
    else:
        t=time.time(); m=run(); r=evaluate20(m); print(round(time.time()-t,1),'s',r, 'CSI',round(r['TP']/(r['TP']+r['FP']+r['FN']),3))
