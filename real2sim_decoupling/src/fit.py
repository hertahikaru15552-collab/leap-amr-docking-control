from common import D, col, np, read, save

def fit(rows):
    # Two-slope wheel response with physical origin. Calibrate against integral, not last sample.
    model={}
    for name,knee in [('forward',.05),('left',.03),('ccw',.22)]:
        s=[q for q in rows[:18] if q['axis']==name]; u=col(s,'level');v=col(s,'vbar')
        if name=='ccw':
            lo=float(u[:4]@v[:4]/(u[:4]@u[:4]));cap=float(np.mean(v[4:]))
            pred=np.minimum(lo*u,cap)
            a=col(s,'odom_deg'); b=col(s,'scan_deg')
            loss=1-b/a
            floor=max(0,float(1-sum(b[:4])/sum(a[:4])))
            x=np.maximum(0.,u-.22)
            slope=float(x@(loss-floor)/(x@x))
            model['rotation']=dict(gain=lo,cap=cap,loss0=floor,lossSlope=slope,observed_loss=1-sum(b)/sum(a))
        else:
            A=np.c_[np.minimum(u,knee),np.maximum(0,u-knee)]
            g=np.linalg.lstsq(A,v,rcond=None)[0]
            pred=A@g
            model[name]=dict(knee=knee,low=float(g[0]),high=float(g[1]))
        # Estimate time constant from rise, then transport term matching group median by inverting threshold crossing.
        scale=np.clip(u/(.10 if name=="ccw" else .030),.5,1.)
        factors=-np.log1p(-col(s,'threshold')/pred)
        tau=float(np.median((col(s,'t63_s')-.001*col(s,'onset_ms'))/((1-factors)*scale)))
        wait=round(float(np.median(col(s,'onset_ms'))-np.median(np.ceil(1000*tau*scale*factors))))
        model[name if name!='ccw' else 'rotation'].update(delay_ms=wait,tau_s=tau)
    def lateral(ss):
        y=col(ss,'level');a=np.minimum(y/.015,1);b=np.maximum(0,np.minimum((y-.015)/.015,(.075-y)/.045))
        g=np.linalg.lstsq(np.c_[a,b],-np.radians(col(ss,'scan_deg'))/col(ss,'duration_s'),rcond=None)[0]
        return dict(background=float(g[0]),peak=float(g[1]))
    model['coupling']=lateral(rows[6:12]+rows[18:])
    model['train_only']=lateral(rows[6:12])
    save(D/'model.json',model)
    vals=[]
    for k in ['forward','left','rotation','coupling','train_only']:
        vals.extend(v for name,v in model[k].items() if name!='observed_loss')
    (D/'model.txt').write_text(' '.join(map(str,vals))+'\n')
    with (D/'steps.txt').open('w') as f:
        for i,r in enumerate(rows):print(i,['forward','left','ccw'].index(r['axis']),r['level'],r['duration_s'],r['threshold'],file=f)
    print(model)

if __name__ == "__main__":
    fit(read(D / "steps.csv"))
