"""RAM trial client. Default: offline. --port reads C1 status before sending.
--live additionally requires a local space press while feedback is stable.
"""
from wire import *
import argparse,json,time,csv
from datetime import datetime
def status(data):
    while len(data)>=22:
        try:r=unpack(data[:22])
        except ValueError:del data[:1];continue
        del data[:22]
        yield r
def plan(args):
    stroke=json.loads(args.stroke.read_text('utf-8-sig')) if args.stroke else None
    names=NAMES if args.task=='all' else [args.task]
    if args.task=='hold':return [(0,np.zeros((250,2),dtype=int))]
    return [(NAMES.index(n),path(n,stroke if n=='u' else None)) for n in names]
def main(args):
    tracks=plan(args);frames=upload(tracks);total=sum(len(p) for k,p in tracks)
    if not args.port:
        print(f'Offline. {total} targets. No camera or serial link opened.')
        return
    import serial,cv2
    sys.path[:0]=[str(ROOT/'B'),str(ROOT/'shared')]
    import seniorx52_demo as ui
    cfg=config('point-calibration')
    if list(cfg['level'])!=[-16,-10.5]:raise ValueError('Level changed. Rebuild before use.')
    xy=np.array(cfg['corners_normalized'],np.float32)
    # A clean boot is required. Never connect to an already-driven trial.
    link=serial.Serial(baudrate=115200,timeout=0,write_timeout=.12)
    link.rts=link.dtr=False
    link.port=args.port
    buf=bytearray()
    def read():
        buf.extend(link.read_all());return list(status(buf))
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            for r in read():
                if predicate(r):return r
            time.sleep(.003)
        raise TimeoutError('Trial firmware not ready')
    with link:
        wait(lambda r:r[0]==1 and r[3]==0 and r[6:8]==(1382,1323),2)
        log=[];cam=None
        try:
            for j in range(0,len(frames),16):
                link.write(b''.join(frames[j:j+16]));time.sleep(.019)
                read()
            seq=len(frames)
            report=wait(lambda r:r[0]==129 and r[1]==seq and r[2]==total,1)
            cam=ui.Camera();last=time.monotonic();old=None;stable=[];run=False
            sent_at=None;stamp0=0.;seen=0.;opened=False
            print('LIVE' if args.live else 'SHADOW: NO PWM',' Space starts, Esc stops. Spotter required.')
            while True:
                now=time.monotonic()
                for r in read():
                    if r[8]!=report[8]:last=now
                    report=r
                    if run and now-sent_at>.12 and (not (r[0]&16) or bool(r[0]&32)!=args.live):
                        raise RuntimeError('MCU stopped: '+str(r))
                if now-last>.18:raise TimeoutError('status stale')
                if run and now-seen>.14:raise TimeoutError('ball missing')
                key=cv2.waitKey(2)
                if key==27 or (opened and cv2.getWindowProperty('RAM trial',cv2.WND_PROP_VISIBLE)<1):break
                if key==32 and not run and stable and now-seen<.08 and stable[-1][0]-stable[0][0]>=.45:
                    if np.linalg.norm(np.ptp([z for _,z in stable],axis=0))<3:
                        link.write(packet(4,seq,0x4250,args.live)+packet(5,seq+1,*np.rint(stable[-1][1]*10)))
                        seq+=2;run=True;sent_at=now
                capture=cam.latest
                if not capture or capture[0]<=stamp0:continue
                stamp0,frame=capture
                if time.monotonic()-stamp0>.095:continue
                matrix=cv2.getPerspectiveTransform(xy*np.float32(frame.shape[1::-1]),ui.BOARD_CORNERS)
                warped=cv2.warpPerspective(frame,matrix,(300,300))
                ball,_=ui.track(warped,old if stamp0-seen<.15 else None,False,recover_white=True)
                if ball is not None and time.monotonic()-stamp0<.10:
                    p=ball-ui.CENTER
                    if stamp0-seen>.12 or np.linalg.norm(p)>12:stable=[]
                    if np.linalg.norm(p)<=12:
                        stable=[(t,z) for t,z in stable if stamp0-t<.65]+[(stamp0,p)]
                    old,seen=ball,stamp0
                    if run:
                        link.write(packet(5,seq,*np.rint(10*p)));seq+=1
                        log.append((stamp0-sent_at,*p,*report))
                else:stable=[]
                k=report[0]>>8
                if k>=len(tracks):raise RuntimeError('stage mismatch')
                idx=report[3]/8-sum(len(t) for _,t in tracks[:k])
                line=np.int32(tracks[k][1]/10+150)
                cv2.polylines(warped,[line],False,(190,175,128),1)
                cv2.drawMarker(warped,tuple(line[int(np.clip(idx,0,len(line)-1))]),(0,200,255),markerSize=12)
                cv2.putText(warped,('LIVE' if args.live else 'NO PWM')+(' - active' if run else ' - Space to start'),(6,18),0,.47,(80,255,255))
                cv2.imshow('RAM trial',cv2.resize(warped,(600,600)));opened=True
        finally:
            try:link.write(packet(0,0))
            finally:
                if cam:cam.stop.set()
                cv2.destroyAllWindows()
                if log:
                    name=datetime.now().strftime('trial-%Y%m%d-%H%M%S-%f.csv')
                    with (HERE/name).open('x',newline='') as f:
                        w=csv.writer(f)
                        w.writerow('sec ball_x ball_y flags next_seq count phase_10ms sx_mdeg sy_mdeg pulse1 pulse2 tick16'.split())
                        w.writerows(log)
if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--task',choices=['hold','all']+NAMES,default='hold')
    ap.add_argument('--live',action='store_true')
    ap.add_argument('--stroke',type=Path)
    main(ap.parse_args())
