"""Attach only. Data writes limited to the SRAM mailbox of probe.bin."""
from wire import *
import os,time
from pyocd.core.helpers import ConnectHelper
base=0x20000000
class Probe:
    def __enter__(self):
        s=ConnectHelper.session_with_chosen_probe(unique_id='37FF71064E573436DDB11543',blocking=False,
          options={'no_config':True,'auto_unlock':False,'connect_mode':'attach','target_override':'cortex_m',
                   'frequency':480000,'resume_on_disconnect':False,'cache.enable_memory':False})
        if s is None:raise OSError('probe missing')
        self.s=s;s.open();self.ap=s.target.selected_core.ap
        image=(HERE/'probe.bin').read_bytes()
        if bytes(self.ap.read_memory_block8(base+1024,len(image)))!=image:
            s.close();raise RuntimeError('trial image mismatch')
        return self
    def __exit__(self,*exc):self.s.close()
    def status(self,short=False):
        if self.ap.read32(0xe000ed08)!=base+1024:raise RuntimeError('chip reset')
        st=self.ap.read_memory_block32(base,2 if short else 21)
        if st[0]!=0xb4110004:raise RuntimeError('wrong application')
        return st
    def send(self,buf):
        assert len(buf)<=384 and len(buf)%12==0
        if self.status(short=True)[1]:raise RuntimeError('busy')
        self.ap.write_memory_block8(base+128,list(buf))
        self.ap.write32(base+4,len(buf))
        self.s.target.flush()
    def load(self,tracks):
        if self.status()[3]&16:raise RuntimeError('active')
        frames=upload(tracks)
        for i in range(0,len(frames),32):
            self.send(b''.join(frames[i:i+32]))
            time.sleep(.004)
            r=self.status()
            if r[1] or r[4]!=min(i+32,len(frames)) or not r[3]&128:raise RuntimeError(r)
        return len(frames)
if __name__=='__main__':
    with Probe() as p:
        print(p.status());time.sleep(.1);print(p.status())
