"""Compare returned servo setpoints; no external shaft sensor is installed."""
import numpy as np
from pathlib import Path
import json,csv
def motion(f):
    m=json.loads(f.read_text('utf8'))
    if m['stage']!='eight' or m.get('abort'):return
    with f.with_suffix('.csv').open(encoding='utf-8-sig') as h:
        keys='time_s servo_x_deg servo_y_deg ball_x_mm ball_y_mm'.split()
        a=np.array([[float(r[k]) for k in keys] for r in csv.DictReader(h)
            if all(r[k] for k in keys) and 2<float(r['path_time_s'])<2+m['draw_profile']['period']])
    t=np.arange(a[0,0],a[-1,0],.04)
    v=np.array([np.interp(t,a[:,0],col) for col in a.T[1:]]).T
    d=v[3:-3]-sum(v[j:j+len(v)-6] for j in range(7))/7
    vals=[np.sqrt((d[:,:2]**2).sum(1).mean()), np.sqrt((d[:,2:]**2).sum(1).mean()),
          np.linalg.norm(np.diff(v[:,:2],axis=0),axis=1).mean()/.04,
          np.max(np.diff(a[:,0]))]
    return m['file']+' '+ ' '.join('%.3f'%i for i in vals)
if __name__=='__main__':
    out=['走线段按40毫秒插值，用原值减前后各120毫秒的移动平均。含真实加速度和测量噪声。角度为板端回报值。','轮次 舵角短时波动RMS(度) 球位短时波动RMS(mm) 舵角总变化率(度/s) 最大采样间隔(s)']
    for f in sorted(Path('results').glob('*take.json'),key=lambda f:f.stat().st_mtime):
        v=motion(f)
        if v:out.append(v)
    Path('抖动对照.txt').write_text('\n'.join(out),'utf-8-sig')
    print('\n'.join(out[-12:]))
