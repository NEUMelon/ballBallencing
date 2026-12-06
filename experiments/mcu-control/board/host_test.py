"""Both ends, in memory. Fake USB, clock and camera. Never opens a port."""
from emulate import *
from types import SimpleNamespace
from unittest.mock import patch
from contextlib import ExitStack
import bench, tempfile,cv2,serial,json
sys.path[:0]=[str(ROOT/'B'),str(ROOT/'shared')]
import seniorx52_demo as ui

class Link:
    def __init__(self):self.b=Board();self.stream=bytearray();self.received=0;self.arm_at=None
    def __enter__(self):return self
    def __exit__(self,*exc):pass
    def tick(self,b=b'',dt=0):
        prev=self.b.get(sym['report_at'])
        self.b.feed(b,dt)
        if self.b.get(sym['report_at'])!=prev:
            self.stream.append(self.b.get(usart+4)&255)
            for _ in range(21):
                self.b.feed()
                self.stream.append(self.b.get(usart+4)&255)
    def write(self,data):
        for i in range(0,len(data),12):
            self.tick(data[i:i+12])
            if data[i+2]==5:
                assert not self.b.code()
                self.received+=1
                if self.arm_at is None:self.arm_at=self.b.t
    def read_all(self):
        v=bytes(self.stream)
        self.stream.clear()
        return v
    def sleep(self,s):self.tick(dt=round(s*1000))
    def monotonic(self):return 100+self.b.t*.001

def trial(live,lose):
    l=Link()
    class Cam:
        def __init__(self):
            self.stop=SimpleNamespace(set=lambda:None)
            p=np.zeros((300,300,3),np.uint8)
            cv2.circle(p,(152,149),19,(255,255,255),-1)
            cfg=config('point-calibration')
            corners=np.float32(cfg['corners_normalized'])*np.float32([800,450])
            self.image=cv2.warpPerspective(p,cv2.getPerspectiveTransform(ui.BOARD_CORNERS,corners),(800,450))
        @property
        def latest(self):
            if lose and l.received>=14:return None
            return 100+(l.b.t//40)*.04,self.image
    def key(_):
        l.sleep(.005)
        if l.b.t>5000:raise AssertionError('host timeout')
        return 32 if not l.received else (27 if l.received>=18 else -1)
    with ExitStack() as s:
        td=Path(s.enter_context(tempfile.TemporaryDirectory()))
        for obj,k,v in [(serial,'Serial',lambda **kw:l),(ui,'Camera',Cam),(bench,'time',l),
                        (bench,'HERE',td),(bench,'config',lambda name:{**config(name),'level':[-16,-10.5]}),(cv2,'waitKey',key),(cv2,'imshow',lambda *a:None),
                        (cv2,'getWindowProperty',lambda *a:1),(cv2,'destroyAllWindows',lambda:None)]:
            s.enter_context(patch.object(obj,k,v))
        try:bench.main(SimpleNamespace(task='all',port='virtual',live=live,stroke=None))
        except TimeoutError as e:
            if not lose or 'ball missing' not in str(e):raise
        else:assert not lose
        assert l.received>=14 and bool(l.b.enabled())==live
        assert l.b.code()==1 and l.b.pulse()==(1382,1323)
        assert len(list(td.glob('*.csv')))==1
    return f'模拟输出 {live}  模拟丢帧 {lose}  接收球位 {l.received} 帧，停止与日志检查通过。'
if __name__=='__main__':
    lines=['相机图像、按键、串口和寄存器均在内存中模拟。无设备连接。']
    for cfg in [(False,False),(True,False),(True,True)]:lines.append(trial(*cfg))
    (HERE/'链路测试.txt').write_text('\n'.join(lines),'utf-8-sig')
    print(*lines,sep='\n')
