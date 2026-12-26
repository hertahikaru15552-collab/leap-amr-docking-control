from common import *
from collections import Counter
groups=['A','B','C05','C15','Cneg','C0']
masks=['P','D','F','DF','L','DL','FL','DFL']
labels=['A','B','C ×0.5','C ×1.5','C ×−1','C ×0']
def agg(rows):
    ss=[]
    for g in groups:
        for mask in range(8):
            z=[t for t in rows if t['group']==g and int(t['mask'])==mask]
            assert len(z)==len(set(t['case'] for t in z))==30
            ok=[t for t in z if int(t['pass'])]
            row=dict(group=g,mask=mask,arm=masks[mask],n=len(z),passed=len(ok),failed=len(z)-len(ok),rate=len(ok)/len(z))
            for k in ['position_mm','yaw_deg','elapsed_s','peak_coupling_deg','rebound_deg','max_yaw_deg','iae_deg_s','tv_w','tv_xy']:
                vals=col(z,k)
                row[k]=float(np.median(vals));row[k+'_max']=float(max(vals))
            row['geometry']=sum(int(t['geometry']) for t in z)
            row['geometry_rate']=row['geometry']/len(z)
            row['success_s']=float(np.median(col(ok,'elapsed_s'))) if ok else None
            row['failures']=dict(Counter(t['reason'] for t in z if not int(t['pass'])))
            ss.append(row)
    return ss
def compare(rows):
    rng=np.random.default_rng(1910)
    stats=[];paired=[]
    for g in groups:
        a,b=[sorted([t for t in rows if t['group']==g and int(t['mask'])==i],key=lambda z:z['case']) for i in (0,7)]
        for p,q in zip(a,b):
            assert (p['case'],p['seed'])==(q['case'],q['seed'])
            paired.append(dict(group=g,case=p['case'],seed=p['seed'],base=p['reason'],full=q['reason'],**{
                'delta_'+k:float(q[k])-float(p[k]) for k in list(p)[7:16]}))
        # Cluster bootstrap across 10 seed routes in A. C reuses B within each scenario.
        blocks=10 if g=='A' else 30
        idx=rng.integers(0,blocks,(5000,blocks))
        for k in ['peak_coupling_deg','position_mm','yaw_deg','rebound_deg','tv_w','tv_xy','iae_deg_s','elapsed_s']:
            diff=col(b,k)-col(a,k)
            boot=np.median(diff.reshape(blocks,-1)[idx].reshape(5000,30),axis=1)
            lo,hi=np.percentile(boot,[2.5,97.5])
            stats.append(dict(group=g,metric=k,median_delta=np.median(diff),p025=lo,p975=hi,wins=sum(diff<0),ties=sum(diff==0),losses=sum(diff>0)))
    write(D/'paired.csv',paired);write(D/'paired_intervals.csv',stats)
def calibration():
    r=read(D/'steps.csv'); t=read(D/'replay.csv')
    assert len(r)==len(t)==24
    out=[]
    for i,(a,b) in enumerate(zip(r,t)):
        assert int(b['row'])==i
        near(float(a['duration_s'])*1e3,b['duration_ms'],.501)
        out.append(dict(**a,**{'sim_'+k:v for k,v in b.items() if k!='row'},
            delay_error_ms=float(b['onset_ms'])-float(a['onset_ms']),yaw_error_deg=float(b['ground_deg'])-float(a['scan_deg'])))
    write(D/'calibration.csv',out)
    med=lambda x:float(np.median(x));mae=lambda x:float(np.mean(abs(x)))
    s={}
    for i,group in enumerate(['forward','left','ccw','repeat']):
        z=out[6*i:6*i+6];s[group]=dict(ms=med(col(z,'onset_ms')),fit_ms=med(col(z,'sim_onset_ms')),mae_ms=mae(col(z,'delay_error_ms')),
            signed_yaw=float(sum(col(z,'scan_deg'))),model_yaw=float(sum(col(z,'sim_ground_deg'))),mae_deg=mae(col(z,'yaw_error_deg')),
            wheel_area_error_pct=100*mae(col(z,'sim_wheel_area')/col(z,'area')-1))
    z=out[12:18];s.update(loss=float(100*(1-sum(col(z,'scan_deg'))/sum(col(z,'odom_deg')))),fit_loss=float(100*(1-sum(col(z,'sim_ground_deg'))/sum(col(z,'sim_odom_deg')))),
        delay_mae=mae(col(out[:18],'delay_error_ms')),delay_max=float(max(abs(col(out[:18],'delay_error_ms')))),
        left_cross_mae=mae(col(out[18:],'sim_firstfit_deg')-col(out[18:],'scan_deg')),left_cross_sum=float(sum(col(out[18:],'sim_firstfit_deg'))))
    save(D/'calibration_summary.json',s);print(s)
if __name__=='__main__':
    calibration()
    z=read(D/'trials.csv')
    ss=agg(z);compare(z)
    write(D/'ablation.csv',ss);save(D/'summary.json',ss)
    write(Q/'raw_imu_summary.csv',agg(read(Q/'raw_imu_trials.csv')))
    write(D/'failures.csv',[t for t in z if not int(t['pass'])])
    for r in ss:
        if r['group'] in ['A','B'] or r['mask'] in (0,7):
            print(r['group'],r['arm'],r['passed'],*(round(r[k],3) for k in ('position_mm','yaw_deg','peak_coupling_deg','peak_coupling_deg_max','rebound_deg','success_s','tv_w','tv_xy')))