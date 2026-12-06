"""Never opens hardware. Run the linked Cortex-M3 binary, not a Python substitute."""
import sys,csv,json
from pathlib import Path
import numpy as np
here=Path(__file__).resolve().parent
DATA=here.parents[1]/'data'/'replay'
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS
from unicorn.arm_const import *
u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
u.mem_map(0x08000000,65536)
u.mem_map(0x20000000,20480)
ret=0x0800fff0
with (here/'shadow.elf').open('rb') as f:
    elf=ELFFile(f)
    for s in elf.iter_sections():
        if s['sh_flags']&2 and s['sh_size'] and s['sh_type']!='SHT_NOBITS':
            u.mem_write(s['sh_addr'],s.data())
    sym={k.name:k['st_value'] for k in elf.get_section_by_name('.symtab').iter_symbols()}
def call(name,*args):
    for index,a in enumerate(args):
        u.reg_write(UC_ARM_REG_R0+index,int(a)&0xffffffff)
    u.reg_write(UC_ARM_REG_SP,0x20005000)
    u.reg_write(UC_ARM_REG_LR,ret|1)
    u.emu_start(sym[name]|1,ret,count=65000)
    assert u.reg_read(UC_ARM_REG_PC)==ret and u.reg_read(UC_ARM_REG_SP)==0x20005000
    return (u.reg_read(UC_ARM_REG_R0)+2**31)%2**32-2**31

def zero(ms=0):
    call("clear_route")
    for _ in range(2):assert call("append",0,0)
    assert call("arm",0,ms,0,0)
def check(code):
    assert call("state")==code
    assert call("servo",0)==call("servo",1)==0
    call("observe",250,0,0)
    call("step",250)
    assert call("state")==code
def faults():
    zero()
    for t in range(10,161,10):
        call("observe",0,0,0)
        call("step",t)
    check(3)
    zero();call('step',41);check(4)
    zero();call('observe',40,1030,0);check(5)
    zero();call('observe',40,800,0);check(2)
    zero(0xfffffff0);call('step',4);assert call('state')==0
    call('clear_route')
    assert not call('append',999,0)
    assert not call('arm',0,0,0,0)
    assert call('append',0,0) and not call('append',19,0)
    assert not call('arm',0,0,0,0)

def run(f):
    m=json.loads(f.read_text('utf8'))
    with f.with_suffix('.csv').open(encoding='utf-8-sig') as inp:
        a=np.array([[float(row[k]) for k in 'time_s path_time_s ball_x_mm ball_y_mm target_x_mm target_y_mm servo_x_deg servo_y_deg'.split()] for row in csv.DictReader(inp)])
    call('clear_route')
    grid=np.arange(0,a[-1,1]+.04,.04)
    path=np.array([np.interp(grid,a[:,1],z) for z in a[:,4:6].T]).T
    for p in np.rint(path*10):assert call('append',*p)
    kind={'click':0,'circle':1,'eight':2,'u':3}[m['stage']]
    obs=np.rint(a[:,2:4]*10).astype(int)
    ts=np.rint(1000*(a[:,0]-a[0,0])).astype(int)
    assert call('arm',kind,0,*obs[0])
    i=1;cmd=[]
    for t in range(0,int(ts[-1])+11,10):
        while i<len(a) and ts[i]<=t:
            call('observe',ts[i],*obs[i]);i+=1
        call('step',t)
        assert call('state')==0,(f,t,call('state'))
        cmd.append([call('servo',0),call('servo',1)])
    cmd=np.array(cmd)*.001
    assert abs(cmd).max()<=6 and abs(np.diff(cmd,axis=0)).max()<.452
    assert call('clock_ms')*.001>m['stroke']['end'],(f,call('clock_ms'),m['stroke']['end'])
    delta=cmd[ts//10]+m['level']-a[:,6:8]
    return f"{m['stage']} {m['file']}  {len(a)} 帧  {len(cmd)} 次控制  最大相对角 {abs(cmd).max():.2f}°  与实机反馈逐轴差值 RMS {np.sqrt(np.mean(delta**2)):.2f}°"

if __name__=='__main__':
    faults()
    lines=['Cortex-M3 指令回放 · 固定实测输入的开环检查，不能推算实物闭环精度。轨迹由目标日志按路径时钟重采样，单片机内核计算跟速、目标插值、测速、反馈及舵角限幅。没有连接串口或输出 PWM。',
           '超时、重复时间戳、长时间未调度、越界、位置跳变、时间计数回绕、非法路线及故障后不自动重启测试通过。']
    for id in sys.argv[1:]:
        lines.append(run(DATA/('draw-'+id+'-take.json')))
    print('\n'.join(lines))
    if len(sys.argv)>1:(here/'回放记录.txt').write_text('\n'.join(lines),'utf-8-sig')
