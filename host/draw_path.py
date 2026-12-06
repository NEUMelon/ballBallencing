"""Single-stroke playback in calibrated board mm. No per-route parameters."""
import numpy as np

START, TAIL, DT = 2., 4., .02

def norm(v):
    return np.linalg.norm(v,axis=-1)

def interp(x,t,p):
    return np.stack([np.interp(x,t,c) for c in p.T],axis=-1)

def stroke(points, speed):
    s=np.r_[0,np.cumsum(norm(np.diff(points,axis=0)))]
    if s[-1]<1e-5:
        return points[:1].copy()
    u=np.linspace(0,s[-1],max(3,int(np.ceil(s[-1]))+1))
    p=interp(u,s,points)
    # Look both ways over 10 mm. Use the full vector change, including U-turns.
    d=10.
    incoming=p-interp(u-d,s,points)
    outgoing=interp(u+d,s,points)-p
    unit=lambda a:a/np.maximum(1e-6,norm(a))[:,None]
    curvature=norm(unit(incoming)-unit(outgoing))/d
    v=np.minimum(speed,np.sqrt(32/np.maximum(.001,curvature)))
    v[0]=v[-1]=0
    # Constrain both approach and departure acceleration.
    for arr in (v,v[::-1]):
        for j in range(1,len(v)):
            arr[j]=min(arr[j],np.sqrt(arr[j-1]**2+2*35*u[1]))
    t=np.r_[0,np.cumsum(2*np.diff(u)/(v[1:]+v[:-1]))]
    # Smooth in time with a positive kernel. Stationary padding retains endpoints.
    # Verify the acceleration cap even for a noisy freehand stroke or hairpin.
    for sigma in (.17,.21,.26,.32,.39,.49,.60):
        k=int(np.ceil(3*sigma/DT))
        w=np.exp(-.5*(np.arange(-k,k+1)*DT/sigma)**2)
        w/=w.sum()
        h=np.arange(-2*k,int(np.ceil(t[-1]/DT))+2*k+1)*DT
        q=np.column_stack([np.convolve(c,w,'valid') for c in interp(h,t,p).T])
        if norm(np.diff(q,n=2,axis=0)).max()/DT**2<=52:
            return q
    raise ValueError("折返太密，请把线画疏一些")

class Plan:
    def __init__(self,points,speed=35.):
        a=np.asarray(points,dtype=float)
        if a.ndim!=2 or a.shape[1]!=2 or not 2<=len(a)<=600 or not np.isfinite(a).all():
            raise ValueError("请在板上拖出一条线")
        if norm(a).max()>88.001 or not 20<=speed<=39.:
            raise ValueError("超出板心 88 mm 或速度范围")
        a=a[np.r_[True,norm(np.diff(a,axis=0))>1e-6]]
        self.raw=a
        length=norm(np.diff(a,axis=0)).sum()
        if not 25<=length<=850:
            raise ValueError("路线总长须在 25 到 850 mm 之间")
        home=np.zeros(2)
        before=stroke(np.array([home,a[0]]),speed)
        self.guide=stroke(a,speed)
        after=stroke(np.array([a[-1],home]),speed)
        self.p=np.vstack([before[:-1],self.guide,after[1:]])
        self.start=START+(len(before)-1)*DT
        self.end=self.start+(len(self.guide)-1)*DT
        self.period=(len(self.p)-1)*DT
        if self.period>65:
            raise ValueError("路线太复杂，请分段画")

    def at(self,t):
        x=max(0.,min((t-START)/DT,len(self.p)-1))
        j=min(int(x),len(self.p)-2)
        return self.p[j]+(x-j)*(self.p[j+1]-self.p[j])

    def meta(self):
        return dict(points_mm=self.raw.tolist(),start=self.start,end=self.end,
                    period=self.period,dt=DT,version=1)

class Clock:
    def __init__(self):
        self.u=self.wall=0.
        self.rate=1.

    def step(self,wall,ball,c,plan):
        if c.get("stage")=="eight" and ball is not None:
            import eight_path
            return eight_path.Clock.step(self,wall,ball,c)
        dt=min(.12,max(0.,wall-self.wall))
        self.wall=wall
        if ball is None:
            return
        want=1.
        if START<=self.u<START+plan.period:
            t=self.u+dt*self.rate
            delta=plan.at(t)-ball
            if c.get('signed'):
                v=(plan.at(t+.08)-plan.at(t-.08))/.16
                # Fade tangent projection at rest. Never step across a branch.
                axis=v/max(6.,norm(v))
                lag=axis@delta
                off=norm(delta-lag*axis)
                delay=.030*max(0.,lag-3.)+.015*max(0.,off-10.)
                want=max(.64,1.-c['govern']*delay)
            else:
                want=max(.53,1.-c['govern']*.026*max(0.,norm(delta)-6))
        rate=self.rate+float(np.clip(want-self.rate,-.5*dt,.35*dt))
        self.u+=dt*(self.rate+rate)/2
        self.rate=rate

def example(name):
    if name=='line':
        return [[-54,-35],[54,35],[-54,-35]]
    if name=='arch':
        return [[-67,22],[-56,-6],[-46,-21],[-32,-33],[-14,-38],
                [4,-34],[17,-22],[26,-3],[31,18],[43,29],[66,25]]
    if name=='spiral':
        t=np.linspace(0,2.6*np.pi,66)
        r=71-5.9*t
        return np.stack([r*np.cos(t),.83*r*np.sin(t)],axis=1).tolist()
    if name=='wave':
        return [[-66,13],[-59,0],[-51,-19],[-44,-27],[-30,-30],[-20,-24],[-9,-12],
                [4,10],[17,26],[32,33],[41,31],[54,17],[65,-6]]
    if name=='roof':
        return [[-59,34],[-58,-5],[-4,-51],[53,-9],[54,40],[-59,34]]
    if name=='leaf':
        return [[20,57],[0,49],[-42,19],[-54,-10],[-48,-28],[-32,-38],
                [37,-55],[31,-34],[43,9],[40,31],[20,57],[-16,-5]]
    raise ValueError(name)
