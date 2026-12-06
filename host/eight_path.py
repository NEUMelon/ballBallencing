"""Symmetric figure eight. Table indices are proportional to arc length."""
import numpy as np

START = 2.
RAMP = 1.55
TAIL = 4.

def build():
    # Integrate a smoothstep in curvature, then keep constant curvature
    # around the tip. Find the departure angle that places the tip on y=0.
    u=(np.arange(500)+.5)/500
    blend=.53
    z=np.minimum(u/blend,1.)
    turn=(blend*(z**3-.5*z**4)+np.maximum(u-blend,0))/(1-blend/2)
    lo,hi=-np.pi/2,0.
    for _ in range(50):
        a=(hi+lo)/2
        heading=a+(np.pi/2-a)*turn
        if np.sin(heading).sum()>0: hi=a
        else: lo=a
    quarter=np.vstack(([0,0],np.cumsum(np.column_stack((np.cos(heading),np.sin(heading))),axis=0)))
    quarter/=float(quarter[-1,0])
    quarter[-1,1]=0
    right=np.vstack((quarter,quarter[-2::-1]*[1,-1]))
    return np.vstack((right,right[1:]*[-1,1]))

SHAPE=build()
LENGTH=np.linalg.norm(np.diff(SHAPE,axis=0),axis=1).sum()
HEIGHT=np.ptp(SHAPE[:,1])

def pending_velocity(pose,vel,ball,planned_accel,tau):
    # Least-squares estimate from seven rolling trials at a 150 ms lag.
    x,y=pose
    vx,vy=vel
    px,py=ball
    a=np.array([-6*x-41.33*y-.63*vx-.21*vy+.52*px-.21*py+.9,
                34.9*x-8.67*y+.15*vx-.3*vy-.02*px+.34*py-5.59])
    return np.clip(tau*(a-planned_accel),-25.,25.)

def speed_limit(c):
    # On the large path only, allow smooth rolling below the 45 mm/s
    # approach limit. Existing servo and independent edge guards remain.
    return 40. if c.get('rolling') and c['r']==82 else 33.

def path(elapsed, r, period, flip=False, *, ramp_s=RAMP):
    t=min(max(elapsed-START,0.),period)
    # Raised cosine speed ramps. Position, velocity and acceleration are
    # continuous at the crossing, start, finish and both ramp boundaries.
    x=min(t,period-t)
    distance=(x-ramp_s*np.sin(np.pi*x/ramp_s)/np.pi)/2 if x<ramp_s else x-ramp_s/2
    s=distance/(period-ramp_s)
    k=(s if t<=period/2 else 1-s)*(len(SHAPE)-1)
    i=min(int(k),len(SHAPE)-2)
    pos=r*((1-(k-i))*SHAPE[i]+(k-i)*SHAPE[i+1])
    if flip: pos[0]*=-1
    return pos


class Clock:
    """Advance a bounded path clock using signed lag and lateral error."""
    def __init__(self):
        self.u=self.wall=0.
        self.rate=1.

    def step(self,wall,ball,c):
        dt=max(0.,wall-self.wall)
        self.wall=wall
        strength=c.get('govern',0.)
        if not strength:
            self.u=wall
            return
        r,T=c['r'],c['period']
        trial=self.u+dt*self.rate
        frac=1.
        if START<trial<START+T and ball is not None:
            flip=c.get('flip',False)
            ramp=c.get('ramp_s',RAMP)
            v=(path(trial+.05,r,T,flip,ramp_s=ramp)-path(trial-.05,r,T,flip,ramp_s=ramp))*10
            axis=v/max(1.,np.linalg.norm(v))
            error=path(trial,r,T,flip,ramp_s=ramp)-ball
            lag=error@axis
            side=abs(error[0]*axis[1]-error[1]*axis[0])
            if c.get("rolling"):
                frac=max(.78,1-strength*(.025*max(0.,lag-5.)+.023*max(0.,side-6.)))
            else:
                frac=max(.54,1-strength*(.041*max(0.,lag-2.)+.034*max(0.,side-4.)))
        # Slew limit to avoid feeding sharp accelerations to the servos.
        slew=.35 if c.get("rolling") else .85
        rate=self.rate+np.clip(frac-self.rate,-slew*dt,slew*dt)
        self.u+=dt*(self.rate+rate)/2
        self.rate=float(rate)
