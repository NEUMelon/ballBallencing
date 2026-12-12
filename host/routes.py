from pathlib import Path
import json
import numpy as np
from draw_path import Plan,DT,START,norm
import eight_path

PLAN_RADIUS = 84.

def config(name):
    path = Path(__file__).with_name(name+'.json')
    if name == 'point-calibration' and not path.is_file():
        path = path.with_name('point-calibration.example.json')
    return json.loads(path.read_text('utf-8-sig'))


def save_calibration(**changes):
    path = Path(__file__).with_name('point-calibration.json')
    updated = config('point-calibration')
    updated.update(changes)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(updated, indent=2) + '\n', encoding='utf-8')
    temporary.replace(path)


names={'point':'定点','circle':'圆','eight':'八字','u':'手绘 U','hold':'板心静止'}
names['click']='点选定点'

class ClickPlan(Plan):
    def __init__(self):
        self.start=self.end=self.period=0.
        self.raw=self.p=self.guide=np.zeros((2,2))
        self.events=[]
        self.finish=False
    def at(self,t):
        return super().at(t-self.start+START)
    def move(self,elapsed,goal):
        goal=np.asarray(goal,float)
        if (goal.shape!=(2,) or not np.isfinite(goal).all() or abs(goal).max()>80
                or elapsed<self.end or self.finish): return False
        origin=self.p[-1]
        length=norm(goal-origin)
        # Raised-cosine velocity ramps with a constant-speed middle.
        ramp=min(1.25,max(.10,np.sqrt(length/27.)))
        T=max(2*ramp,length/36.+ramp)
        T=float(np.ceil(T/DT)*DT)
        t=np.arange(round(T/DT)+1)*DT
        def ramp_area(z):return z*.5-ramp*np.sin(np.pi*z/ramp)/(2*np.pi)
        s=np.where(t<ramp,ramp_area(t),np.where(t>T-ramp,T-ramp-ramp_area(T-t),t-ramp/2))
        self.p=origin+(goal-origin)*np.clip(s[:,None]/(T-ramp),0.,1.)
        self.guide=self.p
        self.raw=np.vstack((self.raw,goal))
        self.start=elapsed
        self.end=elapsed+T
        self.period=self.end-START
        self.events.append([self.start,self.end,*goal.tolist()])
        return True

def build(name,stroke=None):
    c=config('draw')
    if name=='click':
        c,_=build('point')
        c.update(stage='click',govern=0,lead=.08,normal=0)
        return c,ClickPlan()
    if name=='u':
        plan=Plan(config('u77') if stroke is None else stroke,c['speed'])
        c['live_stroke']=stroke is not None
    else:
        plan=Plan.__new__(Plan)
        if name=='hold':
            plan.p=np.zeros((1001,2))
            plan.start,plan.end=START,START+20.
            c.update(govern=0)
        elif name=='point':
            cfg=config('profile')
            c.update({k:cfg[k] for k in ('p','d','i','fit','mix')})
            c.update(normal=0,govern=0,filter=.22,relax=0)
            pts=np.array([[0,0],*cfg['goals']])
            legs=[]
            for i,(a,b) in enumerate(zip(pts,pts[1:])):
                f=np.linspace(0,1,271 if i==1 else 181)[1:,None]
                legs.append(a+(b-a)*f**3*(10-15*f+6*f**2))
                if i<2:legs.append(np.tile(b,(255,1)))
            c['dwell_ends']=[10.7,21.2,28.8]
            plan.p=np.vstack((np.zeros((1,2)),*legs))
            plan.start=START
            plan.end=START+DT*(len(plan.p)-1)
        elif name=='circle':
            c.update(config('circle'))
            c.update(normal=0,govern=0,lead=0,filter=.22)
            T=c['period']
            lap=T+.68
            t=np.arange(round((9+lap)/DT)+1)*DT
            u=np.clip(np.minimum(t/5,(9+lap-t)/4),0,1)
            r=c['r']*u**3*(10-15*u+6*u**2)
            a=(t-5)*2*np.pi/T
            plan.p=r[:,None]*np.stack([np.cos(a),np.sin(a)],axis=-1)
            plan.start,plan.end=START+5,START+5+lap
        elif name=='eight':
            c.update(config('eight'))
            if 'trim_knots' in c:
                a=np.asarray(c['trim_knots'],float)
                if a.shape!=(17,2) or not np.isfinite(a).all() or abs(a).max()>.85 or abs(a[[0,-1]]).max()>0:
                    raise ValueError("八字补偿参数越界")
            T=c['period']
            ramp=c.get('ramp_s',eight_path.RAMP)
            if not 0 < ramp < T/2:
                raise ValueError("八字起步和收尾时间超出范围")
            plan.p=np.stack([eight_path.path(START+j*DT,c['r'],T,ramp_s=ramp) for j in range(round(T/DT)+1)])
            plan.start,plan.end=START,START+T
        else:raise ValueError(name)
        plan.period=(len(plan.p)-1)*DT
        plan.guide=plan.p[round((plan.start-START)/DT):1+round((plan.end-START)/DT)]
        plan.raw=plan.guide
    if (not np.isfinite(plan.p).all() or norm(plan.p).max()>PLAN_RADIUS or
        norm(np.diff(plan.p,axis=0)).max()/DT>40.1 or
        norm(np.diff(plan.p,n=2,axis=0)).max()/DT**2>56 or
        norm(plan.p[[0,-1]]).max()>.01):
        raise ValueError("路线超出联测限制")
    override=config('tuning').get(name,{})
    c.update({k:v for k,v in override.items() if k in ('offset','map','feed','accel','normal','relax')})
    c['stage']=name
    c['hold_revision']='rest2'
    c['settling_trim_revision']=1
    return c,plan

def load_demo_profile(controller_module, stage, stroke):
    """生成目标路线，校验参数后再更新 B 版跟踪控制器。"""
    c,plan=build(stage, stroke)
    # 在应用图片坐标、补偿和速度设置前拦下越界参数。
    bounds=dict(speed=(20,39),p=(2,4.5),d=(.85,1.6),i=(0,.042),
                feed=(.6,1.65),accel=(0,1.6),mix=(0,1),fit=(.055,.12))
    offset=controller_module.np.array(c['offset'])
    matrix=controller_module.np.array(c['map'])
    if not (0<=c.get("normal",0)<=.1 and 0<=c.get("govern",0)<=1.6 and 0<=c.get("couple",.55)<=1 and
            0<=c.get("relax",0)<=.6 and all(lo<=c[k]<=hi for k,(lo,hi) in bounds.items()) and
            c.get('rolling') is True and isinstance(c.get('signed',False),bool)
            and 0<=c.get('coast',.12)<=.22
            and 0<=c.get("lead",0)<=.16 and .10<=c.get("filter",.22)<=.48
            and 0<=c.get("predict",0)<=.23 and isinstance(c.get("flip",False),bool)
            and offset.shape==(2,) and matrix.shape==(2,2)
            and abs(offset).max()<=2 and abs(matrix).max()<=1.35):
        raise ValueError("invalid draw profile")

    # 轨迹负责给出随时间变化的准星，反馈控制仍在 B 版模块。
    controller_module.DRAW_PERIOD=0 if plan is None else plan.period
    controller_module.POINT_P_SCALE,controller_module.POINT_D_SCALE,controller_module.POINT_I_RATE=c["p"],c["d"],c["i"]
    controller_module.DRAW_LEVEL_OFFSET,controller_module.DRAW_TILT_MAP=offset,matrix
    controller_module.FEED,controller_module.ACCEL,controller_module.FIT_SPAN=c["feed"],c["accel"],c["fit"]
    controller_module.POINT_AXES=controller_module.np.linalg.inv((1-c['mix'])*controller_module.point_response+c['mix']*controller_module.np.array([[-7.7,-32.46],[35.77,-5.8]]))
    controller_module.POINT_AXES/=controller_module.np.linalg.norm(controller_module.POINT_AXES,axis=1,keepdims=True)
    controller_module.DRAW_CFG=c
    return plan


def hazard(pos,vel):
    return (np.max(abs(pos))>=103 or np.max(abs(pos+.25*vel))>=114)
