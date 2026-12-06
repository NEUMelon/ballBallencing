from score_draw import read, Path, np, norm

def score(f):
    m,r=read(f)
    c=m["draw_profile"]
    mask=(r[:,1]>=7)&(r[:,1]<=m['stroke']['end'])
    misses=(~np.isfinite(r[mask,2])).sum()
    a=r[mask & np.isfinite(r[:,2])]
    t,u,x,y,g,h=a.T
    p=a[:,2:4]
    R=norm(p)
    ang=np.unwrap(np.arctan2(y,x))
    err=R-c['r']
    model=np.linalg.lstsq(np.c_[g,h,np.ones(len(g))],p,rcond=None)[0]
    phase=np.angle((x+1j*y)/(g+1j*h),deg=True)
    grid=np.arange(t[0],t[-1],.05)
    path=np.column_stack([np.interp(grid,t,z) for z in (x,y)])
    speed=norm(path[5:]-path[:-5])/.25
    seg=np.floor(np.mod(ang,2*np.pi)*4/np.pi)
    sector=[np.median(err[seg==j]) if (seg==j).any() else np.nan for j in range(8)]
    values=[np.degrees(ang[-1]-ang[0]),np.median(R),*np.percentile(abs(err),[50,95]),max(abs(err)),
            np.percentile(norm(p-a[:,4:]),95),*model[-1],np.median(phase),np.std(speed),sum(speed<6)*.05,misses]
    return (m["file"]+" "+" ".join(f"{v:.2f}" for v in values)+"\n  "+str(np.round(sector,1))+
            "  "+str(np.round(model[:2].flatten(),3)))

if __name__=='__main__':
    import argparse, json
    parser = argparse.ArgumentParser(description='Score a recorded circle or summarize the local results.')
    parser.add_argument('recording', nargs='?', type=Path, help='paired recording JSON')
    args = parser.parse_args()
    if args.recording:
        print(score(args.recording))
        raise SystemExit(0)
    lines=['稳态圆周段。按相机坐标，角度单位为度，距离为毫米。圆心为按目标相位拟合一阶谐波的常数项。速度按0.25秒位移计算，低于6毫米每秒计作低速。负相位表示落后。',
           '日志 转角 半径中位数 径向绝对误差中位数 P95 最大值 准星距离P95 圆心X Y 相位中位数 速度标准差 低速秒数 漏点',
           '次行分别是从右向顺时针八个扇区的有符号半径误差中位数，和实际位置相对目标坐标的拟合矩阵。']
    for f in sorted(Path('results').glob('*take.json'),key=lambda f:f.stat().st_mtime):
        m=json.loads(f.read_text('utf-8-sig'))
        if m['stage']=='circle' and not m.get('abort'):lines.append(score(f))
    Path('走圆迭代.txt').write_text('\n'.join(lines),'utf-8-sig')
    print('\n'.join(lines))
