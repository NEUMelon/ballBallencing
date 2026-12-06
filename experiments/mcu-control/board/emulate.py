"""Cortex-M3 execution of ram.bin. Register values simulated, no physical I/O."""
from wire import *
from elftools.elf.elffile import ELFFile
from unicorn import Uc,UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS,UC_HOOK_MEM_READ
from unicorn.arm_const import *
base=0x20000400
with (HERE/'ram.elf').open('rb') as f:
    elf=ELFFile(f)
    sym={s.name:s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}
rom=(HERE/'ram.bin').read_bytes()
assert len(rom)<0x4400 and sym['Image$$RW$$ZI$$Limit']<=0x20004800
assert struct.unpack_from('<II',rom)==(0x20005000,sym['reset']|1)
assert struct.unpack_from('<I',rom,60)[0]==sym['systick']|1
tim=0x40000000
dma=0x4002006c
usart=0x40004400
class Board:
    def __init__(self):
        self.u=u=Uc(UC_ARCH_ARM,UC_MODE_THUMB|UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M3)
        for addr,size in [(0x20000000,20480),(tim,0x23000),(0xe000e000,4096)]:
            u.mem_map(addr,size)
        u.mem_write(0x20000000,b'\xa5'*20480)
        u.mem_write(base,rom)
        def clocks(u,access,addr,size,v,arg):
            a=self.get(addr)
            self.put(addr, (a&~0x2000002)|((a&0x1000001)<<1) if addr==0x40021000 else (a&~12)|((a&3)<<2))
        hook=u.hook_add(UC_HOOK_MEM_READ,clocks,begin=0x40021000,end=0x40021004)
        u.reg_write(UC_ARM_REG_SP,0x20005000)
        u.emu_start(sym['reset']|1,sym['poll_once']&~1,count=100000)
        assert u.reg_read(UC_ARM_REG_PC)==sym['poll_once']&~1
        u.hook_del(hook)
        assert self.get(0xe000ed08)==base and self.get(0xe000e014)==63999
        assert self.get(0x40010800)&65535==0x8aaa and self.get(usart+8)==278
        assert self.get(tim+0x28)==63 and self.get(tim+0x2c)==19999
        assert self.get(dma+4)==512 and self.get(dma+8)==usart+4
        self.buf=self.get(dma+12)
        self.n=self.head=self.t=0
        self.put(usart,128)
        assert not self.enabled() and self.pulse()==(1382,1323) and self.code()==1
    def get(self,a):
        return int.from_bytes(self.u.mem_read(a,4),'little')
    def put(self,a,x):
        self.u.mem_write(a,struct.pack('<I',int(x)&0xffffffff))
    def fn(self,name,arg=0):
        u=self.u;exit=0x20000080
        u.reg_write(UC_ARM_REG_R0,arg)
        u.reg_write(UC_ARM_REG_SP,0x20004fe0)
        u.reg_write(UC_ARM_REG_LR,exit|1)
        u.emu_start(sym[name]|1,exit,count=60000)
        assert u.reg_read(UC_ARM_REG_PC)==exit and u.reg_read(UC_ARM_REG_SP)==0x20004fe0
        return (u.reg_read(UC_ARM_REG_R0)+2**31)%2**32-2**31
    def code(self):return self.fn('state')
    def enabled(self):return self.get(tim+0x20)
    def pulse(self):return self.get(tim+0x34),self.get(tim+0x38)
    def feed(self,b=b'',dt=0):
        self.t+=dt
        self.put(sym['ticks'],self.t)
        for c in b:
            self.u.mem_write(self.buf+self.head,bytes([c]))
            self.head=(self.head+1)%512
        self.put(dma+4,512-self.head)
        self.fn('poll_once')
    def send(self,op,x=0,y=0,dt=0):
        self.feed(packet(op,self.n,x,y),dt);self.n+=1
    def load(self,paths):
        frames=upload(paths)
        for b in frames:self.feed(b,2)
        self.n=len(frames)
        assert self.code()==1 and not self.enabled()
    def start(self,x=0,y=0,live=False):
        self.send(4,0x4250,live)
        self.send(5,x,y,2)
        assert self.code()==0 and bool(self.enabled())==bool(live)
    def check(self):
        a,b=self.pulse()
        assert 1315<=a<=1449 and 1256<=b<=1390
        assert self.get(0x20004800)==0xa5a5a5a5
    def stopped(self,c):
        assert self.code()==c and self.pulse()==(1382,1323),(self.code(),self.pulse())
        self.send(5,0,0,1)
        assert self.code()!=0 and self.pulse()==(1382,1323)
