"""Physical replay only with servos unpowered. No Flash writes."""
from wire import *
import os, csv, subprocess as sp, tempfile, hashlib, json, time, argparse
cli=Path(os.environ['LOCALAPPDATA'])/'stm32cube/bundles/programmer/2.23.0/bin/STM32_Programmer_CLI.exe'
sn='37FF71064E573436DDB11543'
def run(folder,mode,*args):
    proc=sp.run([str(cli),'-c','port=SWD','mode='+mode,'freq=400','sn='+sn,*args],cwd=folder,capture_output=True,timeout=24)
    if proc.returncode or b'Error:' in proc.stdout:raise RuntimeError(proc.stdout[-400:])
    return proc.stdout
def replay(k,id,tmp):
    fp=DATA/('draw-'+id+'-take.json')
    meta=json.loads(fp.read_text('utf8'))
    with fp.with_suffix('.csv').open(encoding='utf-8-sig') as f:
        a=np.array([[float(r[t]) for t in 'time_s path_time_s ball_x_mm ball_y_mm target_x_mm target_y_mm'.split()] for r in csv.DictReader(f)])
    grid=np.arange(0,a[-1,1]+.08,.08)
    path=np.rint(10*np.stack([np.interp(grid,a[:,1],z) for z in a[:,4:].T],axis=1)).astype('<i2')
    points=np.rint(np.c_[(a[:,0]-a[0,0])*1000,a[:,2:4]*10]).astype('<i2')
    raw=path.tobytes()+points.tobytes()
    data=struct.pack('<4H',k,len(path),len(a),binascii.crc_hqx(raw,65535))+raw
    code=(HERE/'chip.bin').read_bytes()
    assert len(code)<0x2c00 and len(data)<=0x1800 and len(path)<=400
    assert struct.unpack_from('<I',code)[0]==0x20005000 and 0x20000400<struct.unpack_from('<I',code,4)[0]<0x20003000
    (tmp/'trace.bin').write_bytes(code.ljust(0x2c00,b'\0')+data)
    print('starting',id,flush=True)
    msg=run(tmp,'NORMAL','-halt','-w','trace.bin','0x20000400','-v','-g','0x20000400')
    assert b'verified successfully' in msg
    time.sleep(a[-1,0]+.85)
    run(tmp,'HOTPLUG','-u','0x20000000','64','status'+id+'.bin')
    r=struct.unpack('<16I',(tmp/('status'+id+'.bin')).read_bytes())
    print(id,r,flush=True)
    with (HERE/'真板回放.txt').open('a',encoding='utf8') as f:
        f.write(f'{meta["stage"]} {id} {r}\n')
    assert r[0]==0xb4110003 and r[1]==k and r[2]==len(a) and r[3]>100
    assert 0<r[4]<640000 and r[5]<=12 and r[10]==0
    assert r[11]==3 and 150<r[12]<=165 and r[13]>1000*meta['stroke']['end'] and r[14:]==(1382,1323)
if __name__=='__main__':
    if sys.argv[1:]!=['--motors-disconnected']:raise SystemExit('Requires servos disconnected.')
    with tempfile.TemporaryDirectory() as folder:
        tmp=Path(folder)
        run(tmp,'HOTPLUG','-u','0x08000000','65536','flash.bin')
        assert hashlib.sha256((tmp/'flash.bin').read_bytes()).hexdigest()=='86fdc8f26119ba638a4714eee2b497ef4342f3dfd05a4d6539bf7521772b9427'
        with (HERE/'真板回放.txt').open('a',encoding='utf8') as f:
            f.write('STM32F103 内存专用回放。输入是实测日志，芯片按时间戳实时计算并写入定时器，输出通道始终禁用。未测实物闭环或脉冲波形。\n代码SHA256 '+hashlib.sha256((HERE/'chip.bin').read_bytes()).hexdigest()+'\n')
            f.write('完成码 模式 帧数 控制次数 最长计算周期数(64MHz) 最大更新间隔ms X最小/最大 Y最小/最大 通道使能并集 故障码(3为超时) 最后有效球位至故障ms 路线时间ms 最终X/最终Y微秒\n')
        for k,id in enumerate('273c2bf9 dcc62b27 5ec71e94 4cab6e23'.split()):replay(k,id,tmp)
