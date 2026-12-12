import os,time,json
from pathlib import Path
import routes

def attach(controller_module,cls,root,scope):
    a=cls(root)
    a.path=[]
    panel=getattr(a,'defense_panel',None)
    root.title('球台 · F7 点选定点 · F6 自动演示 · Esc 停止')
    pid=os.getpid()
    tmp=Path(os.environ['TEMP'])
    req=tmp/('plate4_go'+str(pid))
    out=tmp/'plate4.json'
    started=time.time()
    previous=a.corners.copy()
    stable=None
    a.pending_demo=None
    pending_until=0.
    chain=[]
    deadline=0.
    check_right=False
    def trigger(event=None):
        if a.active and scope['STAGE']=='click' and a.filming:
            req.write_text('continue')
            return
        if not chain and not a.point_armed and (not a.active or
                (not a.filming and not (a.session or {}).get('abort'))):
            req.write_text('all')
    root.bind("<F6>",trigger)
    def clicks(event=None):
        if not chain and not a.point_armed and not (a.active and a.filming):
            if panel is not None:
                panel.select_mode('click')
            req.write_text('click')
    root.bind('<F7>',clicks)

    def preset_point(target):
        if scope['STAGE']!='click' or not a.active or not a.filming or a.picking is not None:
            a.status.set('放球到板心，先启动点选定点（F7）')
            return
        a.aim(target)

    if panel is not None:
        panel.bind_actions(lambda mode:req.write_text('choose '+mode),preset_point,scope)
    elif hasattr(a,'view'):
        controller_module.ttk.Button(a.start_button.master,text='点选定点 · F7',command=clicks).grid(row=24,columnspan=2,sticky='ew')
        controller_module.ttk.Button(a.start_button.master,text='右上',command=lambda:preset_point([55,-51])).grid(row=25,column=0,sticky='ew')
        controller_module.ttk.Button(a.start_button.master,text='回板心',command=lambda:preset_point([0,0])).grid(row=25,column=1,sticky='ew')
        controller_module.ttk.Button(a.start_button.master,text='连续演示 / 接着走圆 · F6',command=trigger).grid(row=26,columnspan=2,sticky='ew')
    def tick():
        nonlocal previous,stable,deadline,check_right,pending_until
        now=time.monotonic()
        valid=a.ball is not None and now-a.last_seen<.15
        pos=a.ball-controller_module.CENTER if valid else None
        ready=(valid and a.link and now-a.last_reply_at<.2 and now-a.last_velocity_at<.15
               and a.picking is None and not a.point_armed and a.level==tuple(controller_module.DEFAULT_LEVEL)
               and controller_module.np.linalg.norm(pos)<(9 if a.active else 20)
               and controller_module.np.linalg.norm(a.velocity)<(15 if a.active and chain else 9))
        stable=(stable or now) if ready else None
        if a.picking is None and not controller_module.np.array_equal(a.corners,previous):
            try:
                routes.save_calibration(corners_normalized=a.corners.tolist())
            except OSError as error:
                a.status.set(f'四角已更新，保存失败 · {error.strerror or error}')
            previous=a.corners.copy()
        if chain and (not (a.active or a.point_armed) or now>deadline
                      or (a.session or {}).get('abort') or a.picking is not None):
            chain.clear()
        name=None
        if req.exists():
            fresh=req.stat().st_mtime>max(started,time.time()-2)
            if fresh:name=req.read_text().strip()
            req.unlink()
        if name:
            a.pending_demo=None
        elif a.pending_demo:
            if now>=pending_until or a.active or a.point_armed or a.picking is not None or not a.link or now-a.last_reply_at>.5:
                a.pending_demo=None
                a.status.set('待启动已取消，可重新点击启动')
            elif ready:
                name=a.pending_demo
                a.pending_demo=None
        manual=bool(panel is not None and name and name.startswith('choose '))
        if manual:
            name=name[7:]
            if name not in ('click','circle','eight','u'):
                name=None
            elif a.active and a.filming and scope['STAGE']!='click':
                a.status.set('当前轨迹仍在运行，回到板心后可启动下一项')
                name=None
            elif name=='u':
                try:
                    drawn=panel.stroke()
                    routes.build('u',drawn)
                except (ValueError,KeyError,OSError) as error:
                    a.status.set(str(error))
                    name=None
                else:
                    scope['STROKE']=drawn
                    a.redrawn=False
        if name and a.active and scope['STAGE']=='click' and a.filming:
            if name=='continue' and a.aim([0,0],finish=True):
                chain[:]=['circle','eight','u']
                check_right=True
                deadline=now+65
            elif manual and name!='click' and a.aim([0,0],finish=True):
                chain[:]=[name]
                check_right=False
                deadline=now+65
            elif name.startswith('aim '):
                try:a.aim([float(v) for v in name.split()[1:]])
                except ValueError:pass
            name=None
        if chain and a.active and not a.filming:
            name=chain[0]
            if check_right and name=='eight' and (any(not row[8] for row in a.rows)
                    or sum(row[2]>46 and -40<row[3]<5 for row in a.rows)<5):
                chain.clear()
                name=None
                a.status.set('右侧识别未通过，保持中心')
        if name:
            if ((name=='all' or name in routes.names) and stable and (manual and not a.active or now-stable>=(.28 if chain else .45))
                    and controller_module.np.linalg.norm(a.velocity)<9):
                if name in ('all','click'):
                    drawn=controller_module.np.asarray(a.path)-controller_module.CENTER if getattr(a,'redrawn',False) and len(a.path)>1 else None
                    try:routes.build('u',drawn)
                    except (ValueError,KeyError,OSError):
                        a.status.set('笔迹超出联测限制，请在板心附近重画')
                        root.after(100,tick)
                        return
                    scope['STROKE']=drawn
                if name=='all':
                    chain[:]=['point','circle','eight','u']
                    check_right=True
                    name=chain[0]
                if not a.active:
                    scope['STAGE']=name
                    a.start()
                elif a.active and not a.filming and not a.session.get('abort'):
                    old=scope['STAGE']
                    scope['STAGE']=name
                    if not a.retake():
                        scope['STAGE']=old
                        chain.clear()
                if chain and name==chain[0]:
                    chain.pop(0)
                    deadline=now+65
                    stable=None
            elif manual and not a.active and not a.point_armed and a.link and now-a.last_reply_at<.5:
                a.pending_demo='choose '+name
                pending_until=now+15
                a.status.set('等待起步（15 秒）· 球在板心低速且反馈有效时启动，Esc 取消')
            elif manual or name in ('all','click'):
                a.status.set('请等球在板心低速稳定，确认有人接球再启动')
        data=dict(pid=pid,stamp=time.time(),stage=scope['STAGE'],active=a.active,
                  right=getattr(a,"right_frames",0),right_best=getattr(a,"right_best",0),
                  armed=a.point_armed,run=a.active and getattr(a,'filming',False),bright=controller_module.RECOVERED,
                  rest=a.active and getattr(a,'rest',None) is not None,
                  queue=chain,
                  target=(a.goal-controller_module.CENTER).round(1).tolist(),
                  clicks=len(getattr(getattr(a,'plan',None),'events',[])),
                  arrived=bool(a.active and scope['STAGE']=='click' and a.path_clock.u>=a.plan.end),
                  abort=(a.session or {}).get('abort'),pose=a.angles,port=getattr(a.link,'port',None),
                  age=round(now-a.last_reply_at,2),camera=round(now-a.last_frame,2),
                  pos=pos.round(1).tolist() if valid else None,vel=a.velocity.round(1).tolist(),
                  stable=round(now-stable,2) if stable else 0,status=a.status.get(),
                  picking=a.picking is not None,corners=a.corners.tolist())
        try:
            fp=out.with_suffix('.tmp')
            fp.write_text(json.dumps(data,default=lambda x:x.item()),'utf8')
            fp.replace(out)
        except OSError:pass
        finally:root.after(100,tick)
    root.after(100,tick)
    return a
