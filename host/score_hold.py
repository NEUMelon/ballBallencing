from pathlib import Path
import csv,json
import numpy as np

lines=['板心保持对照 · 相机估计，未平滑。旧版手绘回中与新版静止起步的初始条件不同。范围为最大减最小，P95 为第95百分位。']
def score(path,lo,hi,tag):
    fields='ball_x_mm ball_y_mm servo_x_deg servo_y_deg velocity_x_mm_s velocity_y_mm_s'.split()
    with path.open(encoding='utf-8-sig') as f:
        rs=[r for r in csv.DictReader(f) if lo<=float(r['time_s'])<=hi]
    a=np.array([[float(r[k] or 'nan') for k in fields] for r in rs])
    if len(rs)<10 or float(rs[-1]['time_s'])<hi-.15:return
    ok=np.isfinite(a).all(axis=1)
    a=a[ok]
    if len(a)==0:return
    p=a[:,:2]
    d=np.linalg.norm(p,axis=1)
    fmt=lambda v:' / '.join(f'{x:.2f}' for x in v)
    lines.extend([f'{tag} {path.stem} 第{lo}至{hi}秒 有效帧 {len(a)}/{len(rs)}',
        '球心范围 X / Y (mm) '+fmt(np.ptp(p,axis=0))+'   舵角范围 X / Y (°) '+fmt(np.ptp(a[:,2:4],axis=0)),
        '中心距离 中位数 / P95 (mm) '+fmt(np.percentile(d,[50,95]))+'   速度 P95 (mm/s) '+fmt([np.percentile(np.linalg.norm(a[:,4:],axis=1),95)])])
root=Path('results')
score(root/'draw-9ebccca9.csv',27,81,'大八字后持续保持，随后反馈超时')
for i in range(32,113,20):
    score(root/'draw-abcac0c3.csv',i,i+20,'原手绘回中')
for f in sorted(root.glob('*take.json'),key=lambda f:f.stat().st_mtime):
    m=json.loads(f.read_text('utf8'))
    if m['stage']=='hold':
        score(f.with_suffix('.csv'),5,25,m['draw_profile'].get('hold_revision','')+' 板心试验')
        full=f.with_name(m['file']+'.csv')
        if full.exists():
            for i in range(25,126,20):score(full,i,i+20,'持续保持')
    if m['stage']=='u' and m['draw_profile'].get('hold_revision')=='rest2':
        full=f.with_name(m['file']+'.csv')
        if full.exists():
            with f.with_suffix('.csv').open(encoding='utf-8-sig') as inp:
                start=int(np.ceil(float(list(csv.DictReader(inp))[-1]['time_s'])))
            for i in range(start,start+100,10):score(full,i,i+10,'rest2 手绘回中')
print('\n'.join(lines))
Path('板心对照.txt').write_text('\n'.join(lines),encoding='utf-8-sig')
