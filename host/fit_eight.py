"""Estimate a small repetitive feed correction. Never writes to the device."""
import sys,json
from score_draw import read,Path,np
def learn(ids,gain=.085):
    samples=[]
    for id in ids:
        m,r=read(Path('results')/('draw-'+id+'-take.json'))
        assert m['stage']=='eight' and m['draw_profile']['r']==82 and not m.get('abort')
        r=r[np.isfinite(r).all(axis=1)]
        a=(r[:,1]-2)/m['draw_profile']['period']
        e=np.clip(r[:,4:]-r[:,2:4],-12,12)
        K=np.exp(-.5*((a[None,:]-np.arange(17)[:,None]/16-.029)/.036)**2)
        K/=K.sum(1)[:,None]
        samples.append(K@e)
    err=np.median(samples,axis=0)
    axes=np.array([[-.22,.976],[-.962,-.275]])
    delta=np.clip(gain*err@axes.T,-.75,.75)
    delta[[0,16]]=0
    return delta
if __name__=='__main__':
    print(json.dumps(learn(sys.argv[1:]).round(3).tolist()))
