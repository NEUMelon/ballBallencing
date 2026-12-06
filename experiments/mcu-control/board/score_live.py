"""Live log comparison in the calibrated plane. No serial/probe required."""
from wire import *
import csv
rows=['长度单位为毫米。准星误差按球位送达后从小板读出的路线时间估算，未补偿相机延迟。圆按半径误差，八字和手绘按到最近参考点的距离评分，排除入场和回中。']
for f in sorted((REPO/'data'/'mcu-control').glob('ball-*.csv')) + sorted(HERE.glob('ball-*.csv')):
    with f.open() as h:
        z=list(csv.reader(h))[1:]
    if not z:continue
    a=np.asarray(z,float)
    rows.append(f.name)
    def score(label,mask,dist=None):
        x=a[mask]
        if len(x)<5:return
        d=np.linalg.norm(x[:,1:3]-x[:,5:7],axis=1)
        y=' '.join(f'{q:.1f}' for q in np.percentile(d,[50,95]))
        text=f'{label} {len(x)}帧 {np.ptp(x[:,0]):.1f}秒 准星误差中位数、P95 {y}mm'
        if dist is not None:
            v=dist(x[:,1:3])
            text+=' 偏线中位数、P95 '+' '.join(f'{q:.1f}' for q in np.percentile(v,[50,95]))+'mm'
        rows.append(text)
    score('初始保持',a[:,11]==0)
    start=0.
    for k,name in enumerate(NAMES):
        plan=build(name)[1]
        u=a[:,4]*.001-start
        mask=(a[:,3]==k)&(a[:,11]>0)&(u>=plan.start)&(u<=plan.end)
        dist=None
        if name=='circle':dist=lambda p:abs(np.linalg.norm(p,axis=1)-55)
        if k>=2:
            pts=np.asarray(plan.guide)
            dist=lambda p:np.linalg.norm(p[:,None,:]-pts[None,:,:],axis=2).min(axis=1)
        score(name+(' 未完成' if np.max(u)<plan.end else ''),mask,dist)
        if name=='point':
            for at in (10.7,21.2):
                score(f'定点{at}秒前两秒',mask & (u>=at-2) & (u<=at))
        start+=len(path(name))*.08
    ended=a[:,4]>=round(1000*(start-.08))
    score('最后保持',ended)
    if ended.any() and (a[:,11]>0).any():
        duration=a[ended,0][0]-a[a[:,11]>0,0][0]
        rows.append(f'已走完预设四段，从放行到路线结束约 {duration:.1f} 秒')
    elif np.max(u)>=plan.end:
        rows.append('四段有效路线已走过，未完成最后回中保持计时')
    else:
        rows.append('未走完四项')
    if len(a)>1:
        gaps=np.diff(a[:,0])*1000
        rows.append(f'有效球位帧间隔中位数 {np.median(gaps):.1f} ms，最大 {gaps.max():.1f} ms')
print('\n'.join(rows))
(HERE/'真球测试.txt').write_text('\n'.join(rows),'utf-8-sig')
