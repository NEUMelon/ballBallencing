"""Device-free end-to-end test. Decode actual outgoing packets with a rough plant."""
import sys, struct, json
from unittest.mock import patch,Mock
from contextlib import ExitStack
from pathlib import Path
import numpy as np
import run, film
from draw_path import *
sys.path[:0]=[str(Path(__file__).with_name(name)) for name in ('B', 'shared')]
import seniorx52_demo as ui

class Var:
    def __init__(self,value):self.v=value
    def get(self):return self.v
    def set(self,v):self.v=v

def build(self):
    self.root.console=self
    self.start_button=Mock()

def geometry():
    line=Plan([[0,0],[78,0]],32)
    for gap in (12.,-12.):
        c=Clock()
        c.u=(line.start+line.end)/2
        c.step(.05,line.at(c.u+.05)+[gap,0],dict(signed=True,govern=1.),line)
        assert (c.rate==1.) if gap>0 else (.96<c.rate<1.)
        t=c.u
        c.step(.1,None,dict(signed=True,govern=1.),line)
        assert c.u==t
    for a in ([],[[1,1]]*3,[[0,0],[100,0]],[[0,0],[np.nan,0]]):
        try:Plan(a)
        except ValueError:continue
        raise AssertionError(a)
    rng=np.random.default_rng(404)
    for a in ([[0,0],[65,0],[0,0]], [[0,0],[45,20],[45,20],[-30,30]],
              *rng.uniform(-49,49,(60,7,2))):
        p=Plan(a)
        assert norm(p.p).max()<=88.001
        assert norm(np.diff(p.p,axis=0)).max()/DT<=35.01
        assert norm(np.diff(p.p,n=2,axis=0)).max()/DT**2<=52.01
        assert norm(p.at(p.start)-a[0])<.001 and norm(p.at(p.end)-a[-1])<.001
        assert norm(p.at(0))+norm(p.at(150))<.001

def simulate(w,name,lag,gain):
    a=w.console
    a.link=Mock(port="SIM")
    run.STAGE=name
    dt=.05
    x=np.array([-10.,-5.])
    v=np.zeros(2)
    hist=[np.zeros(2)]*(lag+2)
    frame=np.zeros((48,64,3),np.uint8)
    rng=np.random.default_rng(42)
    def send(packet=None):
        if packet is None:q=np.zeros(2)
        else:
            unpack=lambda offset,n:np.array(struct.unpack_from('<'+str(n)+'f',packet,offset+2))
            pos,vel=unpack(4,2),unpack(12,2)
            kp,_,kd,py,dy,beta=unpack(56,6)
            q=(pos-unpack(48,2))*[kp,py]-vel*[kd,dy]-a.level
            assert np.max(abs(q))<=6.001
            q=(1-beta)*q+beta*hist[-1]
        hist.append(q)
        a.angles=tuple(q+a.level)
        return True
    a.send=send
    a.save_result=lambda reason:None
    start=run.monotonic()
    with patch.object(ui,'track',side_effect=lambda *args,**kw:(ui.CENTER+x+rng.normal(0,.13,2),None)),patch.object(run,'monotonic',lambda:now):
        for k in range(2000):
            now=start+k*dt
            a.last_reply_at=now
            a.process(now,frame)
            if k==4:a.start()
            if name=='click' and k in (40,220,480):
                if k<480:
                    from types import SimpleNamespace
                    goal=np.array({40:[70,54],220:[-65,-65]}[k])
                    a.display_rect=(13,21,1280,960)
                    px=ui.camera_to_board([ui.CENTER+goal],np.linalg.inv(a.warp))[0]
                    xpix,ypix=px/a.frame_size*[1280,960]+[13,21]
                    a.click(SimpleNamespace(x=xpix,y=ypix))
                    assert np.allclose(a.plan.p[-1],goal,atol=.01)
                    assert not a.aim([82.,0.])
                else:
                    assert a.aim([0,0],finish=True)
                w.after.call_args.args[-1]()
                import os
                from pathlib import Path
                sample=json.loads((Path(os.environ['TEMP'])/'plate4.json').read_text())
                assert sample['arrived'] is False and sample['clicks']==len(a.plan.events)
            a.tick()
            if k>6:
                assert a.active, a.status.get()
                if not a.filming:break
            # Local response previously estimated from rolling logs. It omits
            # backlash, roughness, static friction and position-dependent delay.
            acc=(gain*np.array([[-6.,-41.33],[34.9,-8.67]])@hist[-lag-1]+
                 np.array([[-.63,-.21],[.15,-.30]])@v+
                 np.array([[.52,-.21],[-.02,.34]])@x+[.9,-5.59])
            x+=dt*v+.5*dt**2*acc
            v+=dt*acc
        else:raise AssertionError("timeout")
        assert len(a.rows[-1])==len(ui.CSV_FIELDS)
        assert not a.session["record"]
        rows=np.array([[r[0],r[-2],*r[2:6]] for r in a.rows])
        use=(rows[:,1]>=a.plan.start)&(rows[:,1]<=a.plan.end)
        sync=norm(rows[use,2:4]-rows[use,4:6])
        result=dict(route=name,lag_s=round(dt*lag,2),gain=gain,total_s=rows[-1,0],
                    sync_median=float(np.median(sync)),sync95=float(np.percentile(sync,95)),
                    home_max=float(norm(rows[rows[:,0]>=rows[-1,0]-2,2:4]).max()))
        from score_draw import measures
        result.update(measures(rows,a.session['stroke']))
        assert not a.session.get("abort")
        a.last_seen-=.4
        a.tick()
        assert not a.active
        return result

def trial(name,lag,gain):
    w=Mock()
    out=[]
    w.mainloop=lambda:out.append(simulate(w,name,lag,gain))
    fields=ui.CSV_FIELDS
    with ExitStack() as stack:
        import tempfile,os
        scratch=stack.enter_context(tempfile.TemporaryDirectory())
        stack.enter_context(patch.dict(os.environ,{'TEMP':scratch}))
        for obj,k,v in [(ui.tk,'Tk',lambda:w),(ui,'Camera',Mock),(ui.tk,'StringVar',Var),
            (ui.tk,'DoubleVar',Var),(ui.Demo,'connect',lambda self:False),
            (ui.Demo,'build_ui',build),(ui.Demo,'tick',lambda self:None),
            (ui.Demo,'display',lambda *args:None),(film,'snapshot',lambda *args,**kw:None),
            (ui.cv2,'warpPerspective',lambda frame,*args:frame),
            (sys,'argv',['run','B','--draw-once','--precise'])]:
            stack.enter_context(patch.object(obj,k,v))
        run.main()
    ui.CSV_FIELDS=fields
    return out[0]

if __name__=='__main__':
    import routes
    hist=[]
    for i in range(10):
        assert np.allclose(ui.settling_trim(hist,i*.05,(-16.,-11.),0,0,0),0)
    trim=ui.settling_trim(hist,.5,(-10.,-17.),1,5,0)
    assert trim[0]<0<trim[1] and np.abs(trim).max()<=.85
    assert not ui.settling_trim(hist,.55,(-10.,-17.),23,5,0).any() and not hist
    assert not ui.settling_trim(hist,.6,(-10.,-17.),5,5,10).any()
    assert routes.hazard(np.array([96,0]),np.array([85,0]))
    for n in routes.names:print(trial(n,3,1))
