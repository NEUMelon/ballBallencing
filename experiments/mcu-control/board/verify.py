from emulate import *
from collections import deque
import csv,json,hashlib
lines=['STM32F103C8 内存试验版的离线验收。运行的是 ram.bin 的 ARM 指令，寄存器和球台由电脑模拟。未连接真板。','SHA256 '+hashlib.sha256(rom).hexdigest()]
def note(s):
    lines.append(s);print(s,flush=True)
def faults():
    small=[(0,np.zeros((15,2),int))]
    def start():
        b=Board();b.load(small);b.start(38,4,True);b.feed(dt=10)
        assert b.pulse()!=(1382,1323)
        return b
    b=Board();b.load(small);b.start()
    b.feed(dt=22)
    tx=[b.get(usart+4)&255]
    for i in range(21):
        b.feed();tx.append(b.get(usart+4)&255)
    assert unpack(bytes(tx))[0]&0x30==0x10 and not b.enabled()
    b=start()
    for j in range(15):b.feed(dt=10)
    b.stopped(3)
    for i in range(12):
        b=start()
        p=bytearray(packet(5,b.n,38,4));p[i]^=1
        b.feed(p);b.stopped(6)
    for op,x,y,f in [(5,1030,0,5),(5,300,0,2),(0,0,0,1),(3,0,0,8),(4,0x4250,1,8)]:
        b=start();b.send(op,x,y,30);b.stopped(f)
    b=start();b.feed(packet(5,b.n-1));b.stopped(7)
    b=start();b.feed(b'BP');b.feed(dt=18);b.stopped(6)
    b=start();b.put(usart,136);b.feed();b.stopped(6)
    b=start();b.feed(dt=35);b.stopped(6)
    b=Board();b.load(small);b.send(4,0x4250,1);b.send(5,201);b.stopped(9);assert not b.enabled()
    b=Board();b.send(1,100);b.send(2);b.send(3);b.send(3,840);b.stopped(8)
    b=Board();b.send(1,100);b.send(2);b.send(4,0x4250,1);b.stopped(8)
    b=start()
    for i in range(48):b.fn('systick')
    b.u.emu_start(sym['systick']|1,0x20000080,count=200)
    assert b.pulse()==(1382,1323) and b.u.reg_read(UC_ARM_REG_PC)!=0x20000080
    note('通过启动、默认无PWM、状态回包、CRC逐字节破坏、半包、重复序号、路线不全、非法起点、越界、跳点、超时、主循环超时、急停和未重新装载不能重启。')
def replay(id):
    fp=DATA/('draw-'+id+'-take.json')
    m=json.loads(fp.read_text('utf8'))
    name=m['stage'];k=0 if name=='click' else NAMES.index(name)
    with fp.with_suffix('.csv').open(encoding='utf-8-sig') as f:
        a=np.array([[float(r[t]) for t in 'time_s path_time_s ball_x_mm ball_y_mm target_x_mm target_y_mm'.split()] for r in csv.DictReader(f)])
    grid=np.arange(0,a[-1,1]+.08,.08)
    p=np.rint(10*np.stack([np.interp(grid,a[:,1],z) for z in a[:,4:].T],axis=1)).astype(int)
    b=Board();b.load([(k,p)]);b.start(*np.rint(a[0,2:4]*10),True)
    ts=np.rint((a[:,0]-a[0,0])*1000).astype(int);i=1;angles=[]
    for t in range(10,ts[-1]+11,10):
        b.feed(dt=10)
        while i<len(a) and ts[i]<=t:
            b.send(5,*np.rint(a[i,2:4]*10));i+=1
        b.check()
        angles.append(b.pulse())
    assert b.code()==0 and i==len(a) and b.fn('clock_ms')>1000*m['stroke']['end']
    assert np.max(abs(np.diff(angles,axis=0)))<=6
    b.send(0);b.stopped(1)
    note(f'固定输入回放 {name} {id} {len(a)}帧。脉宽范围 {np.min(angles,0)} 至 {np.max(angles,0)} 微秒。')
def gate_test():
    b=Board();b.load([(i,np.zeros((15,2),int)) for i in range(2)])
    b.start(98,0,True)
    for i in range(250):
        if i%5==4:b.send(5,98+int(5*np.sin(i/10)),0,dt=10)
        else:b.feed(dt=10)
        assert not b.get(sym['current']) and not b.code()
    for i in range(150):
        if i%5==4:b.send(5,max(0,98-2*i),0,dt=10)
        else:b.feed(dt=10)
    assert b.get(sym['current'])==1 and not b.code()
    note('回中距离不合格时持续控球且不切段。降速回中后自动接入下一段。')
def closed(delay,gain,friction,play=0.,stress=False,seed=None):
    shapes=[None]*4
    if seed:
        z=np.linspace(-1,1,72)
        shapes[3]=np.stack([60*z,31*np.sin(np.pi*z)],axis=1)
    tracks=[(i,path(n,shapes[i])) for i,n in enumerate(NAMES)]
    b=Board();b.load(tracks)
    p=np.array([7.,-4.]);v=np.zeros(2)
    hist=deque([np.zeros(2)]*delay);rng=np.random.default_rng(seed or 931)
    b.start(70,-40,True)
    ends=np.cumsum([len(a)*80 for k,a in tracks])
    plans=[build(n,shapes[i])[1] for i,n in enumerate(NAMES)];errors=[[] for _ in NAMES];radius=0
    a1=gain*np.array([[-6.,-41.33],[34.9,-8.67]])
    a2=np.array([[-.63,-.21],[.15,-.30]])
    a3=np.array([[.52,-.21],[-.02,.34]])
    act=np.zeros(2);next_frame=4
    for i in range(16000):
        if i==next_frame:
            b.send(5,*np.rint(10*(p+rng.normal(0,.13,2))),dt=10)
            next_frame+=int(rng.choice([3,4,5,5,5,6,8,10])) if seed else 5
        else:b.feed(dt=10)
        b.check()
        k=b.get(sym['current'])
        t=b.fn('clock_ms')-(ends[k-1] if k else 0)
        q=plans[k]
        if q.start<=t*.001<=q.end:errors[k].append(np.linalg.norm(p-q.at(t*.001)))
        if i%2==0:applied=(np.array(b.pulse())-[1382,1323])*.09
        act=np.clip(act,applied-play,applied+play)
        hist.append(act)
        a=a1@(hist.popleft()-[.55,.15])+a2@v+a3@p-friction*np.tanh(v/2.)
        p+=.01*v+.00005*a;v+=.01*a
        radius=max(radius,abs(p).max())
        if i%10==0 and b.code():
            if not stress:raise AssertionError((i,b.code(),p))
            b.stopped(b.code())
            note(f'压力测试 {delay*10}ms，单边回差 {play}°。第 {i*.01:.1f}秒保护停控。')
            return
        if k==3 and t*.001>q.period+5.8:break
    else:
        if not stress:raise AssertionError(('no finish',k,p,v))
        note(f'压力测试 {delay*10}ms，单边回差 {play}°。160秒未完成，停留于 {NAMES[k]}。')
        return
    assert radius<103 and np.linalg.norm(p)<12
    note(f'四项连跑模拟 {delay*10}ms，增益 {gain}，阻力 {friction}mm/s²，单边回差 {play}°，{i*.01:.1f}秒。各项球距同帧准星P95(mm) '+str([round(float(np.percentile(z,95)),1) for z in errors])+f'，末点离板心 {np.linalg.norm(p):.1f}mm。')
if __name__=='__main__':
    faults();gate_test()
    for id in '273c2bf9 dcc62b27 5ec71e94 4cab6e23 79b4e8ac 7802c026 6c7bc538 719e236e'.split():replay(id)
    note('闭环近似模型含50ms视觉采样、20ms舵机脉冲更新和球位噪声。阻力和回差为假设参数，未建模真实卡滞。按定点、圆、大八字和U形顺序。')
    for arg in [(10,1,0),(15,1.1,0),(12,.95,8),(12,1,8,.22,True),(18,1.15,10,.45,True)]:closed(*arg)
    note('以下三轮保持参数，手绘换成未调过的正弦曲线。视觉帧间间隔随机30至100ms，种子1、2、3。')
    for seed in range(1,4):closed(15,1.05,8,.25,True,seed)
    (HERE/'验收记录.txt').write_text('\n'.join(lines),'utf-8-sig')
