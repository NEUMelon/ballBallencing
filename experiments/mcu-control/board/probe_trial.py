"""Live supervised RAM trial. Camera positions only; no control angles on PC."""
from probe_link import *
import cv2,json,csv
from datetime import datetime
sys.path[:0]=[str(ROOT/'shared'),str(ROOT/'B')]
import seniorx52_demo as ui
from collections import deque
ui_dir=Path(os.environ['TEMP'])
request=ui_dir/f'plate_probe_{os.getpid()}'
statusfile=ui_dir/'plate_probe_state.json'
def main():
    cfg=config('point-calibration')
    assert cfg['level']==[-16,-10.5]
    corners=np.float32(cfg['corners_normalized'])
    local=HERE/'trial-corners.json'
    if local.exists():corners=np.float32(json.loads(local.read_text('utf8')))
    tracks=[(k,path(name)) for k,name in enumerate(NAMES)]
    targets=np.vstack([p for _,p in tracks])*.1
    win='STM32 RAM | Esc stop | C corners TL TR BR BL'
    cv2.namedWindow(win)
    collecting=None
    def click(event,x,y,flags,unused):
        nonlocal collecting,corners
        if collecting is None or event!=cv2.EVENT_LBUTTONDOWN:return
        collecting.append([x/960,y/540])
        if len(collecting)==4:
            pts=np.float32(collecting)
            if cv2.isContourConvex(pts) and cv2.contourArea(pts,True)>.1:
                corners=pts
                local.write_text(json.dumps(pts.tolist()))
            collecting=None
    cv2.setMouseCallback(win,click)
    camera=ui.Camera();stamp0=seen=report=0.;old=None;active=False
    recent=deque();ink=[];key0=-1;off_since=None;tag=datetime.now().strftime('%Y%m%d-%H%M%S')
    def pub(**kw):
        try:
            tmp=statusfile.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(pid=os.getpid(),stamp=time.time(),**kw)))
            tmp.replace(statusfile)
        except OSError:pass
    with Probe() as b, (HERE/f'ball-{tag}.csv').open('x',newline='') as f:
        r=b.status()
        if r[3]&16 or r[7:10]!=[1382,1323,17]:raise RuntimeError('level required')
        n=b.load(tracks)
        w=csv.writer(f);w.writerow('t pos_x pos_y stage phase_ms goal_x goal_y pwm_x pwm_y vx vy released'.split())
        prev=time.monotonic();info='Idle - verify corners'
        try:
            while True:
                key=cv2.waitKey(2)
                if key==27 or cv2.getWindowProperty(win,cv2.WND_PROP_VISIBLE)<1:break
                if key==99 and not active:collecting=[];recent.clear();old=None
                cap=camera.latest
                now=time.monotonic()
                if active and now-seen>.14:
                    age=now-cap[0] if cap else float('inf')
                    raise RuntimeError(f'ball timeout {now-seen:.3f}s, newest camera frame {age:.3f}s old, previous processed frame {now-stamp0:.3f}s old')
                if not cap or cap[0]<=stamp0:
                    if now-prev>12:raise RuntimeError(camera.message)
                    continue
                stamp,frame=cap;stamp0=prev=stamp
                if now-stamp>.10:continue
                coords=corners*np.float32(frame.shape[1::-1])
                H=cv2.getPerspectiveTransform(coords,ui.BOARD_CORNERS)
                warped=cv2.warpPerspective(frame,H,(300,300))
                ball,_=ui.track(warped,old if stamp-seen<.15 else None,False,recover_white=True)
                verb=''
                if request.exists():
                    if time.time()-request.stat().st_mtime<1:verb=request.read_text().strip()
                    request.unlink()
                if verb=='stop':break
                pos=None;ready=False
                if ball is not None and time.monotonic()-stamp<.105:
                    pos=ball-ui.CENTER
                    if stamp-seen>.12:recent.clear()
                    old,seen=ball,stamp
                    recent.append((stamp,pos))
                    while recent and stamp-recent[0][0]>.68:recent.popleft()
                    ready=bool(collecting is None and stamp-recent[0][0]>=.43 and
                        np.linalg.norm(pos)<12 and np.linalg.norm(np.ptp([z for _,z in recent],axis=0))<3.)
                    cmd=b''
                    if verb=='arm' and not active and ready:
                        (HERE/f'ball-{tag}.json').write_text(json.dumps(corners.tolist()))
                        cmd=packet(4,n,0x4250,1);n+=1;active=True;t0=stamp
                    if active:
                        cmd+=packet(5,n,*np.rint(10*pos));n+=1
                        if verb=='go' and ready and np.linalg.norm(pos)<9 and not r[12]:
                            cmd+=packet(7,n,0x4250);n+=1
                        b.send(cmd)
                else:recent.clear()
                if active or now-report>.12:r=b.status()
                stage=r[3]>>8
                if active and not r[3]&16:raise RuntimeError('chip stopped '+str(r))
                if active and r[10]-r[11]>140:raise RuntimeError('no fresh position on chip')
                phase=r[6] if active else 0
                i=min(len(targets)-1,phase//80)
                goal=(targets[i]+(phase%80)/80*(targets[min(i+1,len(targets)-1)]-targets[i])
                      if active else np.zeros(2))
                vel=[(j-4294967296 if j>=2147483648 else j)*.1 for j in r[13:15]]
                if active and pos is not None:
                    w.writerow((stamp-t0,*pos,stage,phase,*goal,*r[7:9],*vel,r[12]))
                    error=np.linalg.norm(goal-pos)
                    if error<32:off_since=None
                    elif off_since is None:off_since=stamp
                    if error>43 or (off_since is not None and stamp-off_since>.35):
                        raise RuntimeError(f'tracking error {error:.1f} mm; check both axes')
                    if key0!=stage:ink.clear();key0=stage
                    if len(ink)<1200:ink.append(ball.copy())
                done=bool(active and phase>=(len(targets)-1)*80)
                info=('Center hold' if done or not r[12] else NAMES[stage]) if active else 'Idle - verify corners'
                if now-report>.12:
                    report=now;f.flush()
                    pub(active=active,ready=ready,pos=None if pos is None else pos.round(1).tolist(),
                        pwm=r[7:10],vel=vel,phase=phase,stage=info,done=done,tag=tag)
                view=cv2.resize(frame,(960,540))
                inv=cv2.getPerspectiveTransform(ui.BOARD_CORNERS,corners*np.float32([960,540]))
                def pts(q):return np.int32(cv2.perspectiveTransform(np.float32(q).reshape(1,-1,2),inv)[0])
                cv2.polylines(view,[pts(ui.BOARD_CORNERS)],True,(255,200,30),1)
                if active and r[12]:cv2.polylines(view,[pts(tracks[stage][1]*.1+150)],False,(210,190,80),2)
                if len(ink)>1:cv2.polylines(view,[pts(ink)],False,(50,245,110),2)
                cv2.drawMarker(view,tuple(pts(goal+150)[0]),(0,180,255),markerSize=20,thickness=2)
                if pos is not None:cv2.circle(view,tuple(pts(ball)[0]),12,(80,255,120),2)
                cv2.putText(view,info if collecting is None else 'Click TL TR BR BL '+str(len(collecting)),(10,28),0,.75,(80,255,160),2)
                cv2.imshow(win,view)
                if not active and now-getattr(main,'pic',0)>2:
                    main.pic=now;cv2.imencode('.jpg',view)[1].tofile('camera-check.jpg')
        except Exception as exc:
            import winsound
            winsound.MessageBeep(winsound.MB_ICONHAND)
            pub(active=False,error=str(exc),stopped=True)
            raise
        finally:
            try:
                b.send(packet(0,0))
                time.sleep(.04);pub(active=False,stopped=True,pwm=b.status()[7:10])
            finally:camera.stop.set();cv2.destroyAllWindows()
if __name__=='__main__':main()
