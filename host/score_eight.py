from score_draw import *
def metric(f):
    m,r=read(f);c=m['draw_profile'];T=c['period']
    if c['r']!=82 or m.get('abort'):return
    line=np.array(m['stroke']['points_mm'])
    s=measures(r,m['stroke'])
    q=r[(r[:,1]>=2)&(r[:,1]<=2+T)&np.isfinite(r).all(axis=1)]
    t,u,x,y,g,h=q.T
    d=norm(q[:,None,2:4]-line[None,:,:]).min(1)
    values=[s['ink50'],s['ink95'],s['ink_max'],s['sync95'],s['coverage95'],
       np.percentile(d[u<2+T/2],95),np.percentile(d[u>=2+T/2],95),
       min(np.hypot(x,y)[abs(u-2-T/2)<.65]),min(x),max(x)]
    grid=np.arange(t[0]+1.,t[-1]-1.,.05)
    p=np.stack([np.interp(grid,t,k) for k in (x,y)],-1)
    speed=norm(p[5:]-p[:-5])/.25
    values.extend([np.std(speed),sum(speed<6)*.05,m.get('bright_frames',0),s['missing']])
    parts=np.minimum(7,((u-2)/T*8).astype(int))
    mean=np.array([np.mean(q[parts==j,2:4]-q[parts==j,4:6],axis=0) for j in range(8)])
    return m['file']+' '+' '.join(f'{v:.2f}' for v in values)+'\n  '+str(np.round(mean,1).tolist())
if __name__=='__main__':
    lines=['宽164毫米大八字。单位为毫米、秒。穿心取中途过板心前后0.65秒内最近距离。速度统计排除两端各1秒，按0.25秒位移计。低速阈值6毫米每秒。次行为路径时钟8等段的平均位置差，球心减准星。',
           '轮次 偏线50 95 最大 准星95 漏走95 右圈95 左圈95 穿心 最左 最右 速度标准差 低速秒数 亮区补检帧数 丢点']
    for f in sorted(Path('results').glob('*take.json'),key=lambda x:x.stat().st_mtime):
        if json.loads(f.read_text('utf-8-sig'))['stage']=='eight':
            v=metric(f)
            if v:lines.append(v)
    print('\n'.join(lines))
    Path('八字迭代.txt').write_text('\n'.join(lines),'utf-8-sig')
