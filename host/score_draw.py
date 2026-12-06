"""Score a single stroke, excluding travel to the first point and return home."""
from pathlib import Path
import csv,json
from draw_path import norm,interp,np,example

def measures(rows,meta):
    raw=np.array(meta['points_mm'])
    s=np.r_[0,np.cumsum(norm(np.diff(raw,axis=0)))]
    ref=interp(np.linspace(0,s[-1],int(np.ceil(s[-1]))+1),s,raw)
    mask=(rows[:,1]>=meta['start'])&(rows[:,1]<=meta['end'])
    trace=rows[mask&np.isfinite(rows).all(axis=1)]
    if len(trace)<2:raise ValueError("no stroke samples")
    t,u,x,y,gx,gy=trace.T
    p,g=trace[:,2:4],trace[:,4:6]
    dist=lambda a,b: norm(a[:,None,:]-b[None,:,:])
    d=dist(p,ref)
    # Check both directions. A ball that cuts off a corner leaves uncovered ink.
    # Geometric nearest-point distances alone cannot detect wrong branch order.
    p95=lambda x:float(np.percentile(x,95))
    miss=mask.sum()-len(trace)
    return dict(total_s=float(rows[-1,0]),stroke_s=float(t[-1]-t[0]),sync95=p95(norm(p-g)),
                ink50=float(np.median(d.min(1))),ink_max=float(d.min(1).max()),
                ink95=p95(d.min(1)),coverage95=p95(d.min(0)),
                cut_max=float(dist(g,ref).min(0).max()),
                home_max=float(np.nanmax(norm(rows[rows[:,0]>=rows[-1,0]-2,2:4]))),
                missing=int(miss),gap_s=float(np.diff(t).max()))

def read(file):
    m=json.loads(file.read_text('utf-8-sig'))
    fields=['time_s','path_time_s','ball_x_mm','ball_y_mm','target_x_mm','target_y_mm']
    with file.with_suffix('.csv').open(encoding='utf-8-sig') as f:
        rows=np.array([[float(r[k] or 'nan') for k in fields] for r in csv.DictReader(f)])
    return m,rows

def report():
    lines=["手绘测试记录 · 单位 mm、秒",
           "默认参数见 draw.json，按相机标定坐标估计距离。有效范围是距板心 88 mm 内，鼠标越界点投回边界，记录的是接收的笔迹。贴边、密集图案或细小字迹不适用。",
           "到起点、跟线、回中分段。只在跟线阶段统计误差。准星95取同帧球心到目标距离的第95百分位。偏线95取球心到原笔迹最近距离的第95百分位。漏走95反向计算笔迹上各点到实测球心的距离。笔迹采样间距不超过1 mm。",
           "规划缺口取笔迹到记录准星的最大最近距离，包括帧间采样误差。最近距离不能区分交叉支路，须结合准星误差和时序。回中误差取末2秒最大偏差。",
           "离线模拟使用旧走球日志估计的近似动力学，未建模卡滞、间隙等。延迟和增益配对变化。模拟配置和结果见 simulation.json，现场配置以各轮 JSON 为准。",
           "波浪线 wave 与屋顶折线 roof 用于调参，螺旋线 spiral 作模拟验证，叶形线 leaf 作现场验证。三条现场样例为预先给出的离散坐标，经与手绘相同的规划器执行。鼠标事件和坐标转换另作离线测试。",
           "第一阶段初始组使用模拟选出的参数。第二组提高纠偏力度并调整速度等，第三组调整板面倾角补偿。以偏线95和漏走95在两条调参路线上的综合表现选第二组，首次叶形线和U形线验证时不再调参。第二阶段见跟速对照，U形线已参与评估。样本量小，不能将改善归因于某一个参数。",
           "使用手绘演示.cmd。核对板面四角、水平角和球的位置，在灰圈内拖画一笔，手离开连杆后启动。跟线完成后保持板心，可重画并在球稳住时按 F5。收球后会回平，Esc 停止。测试时人在旁看护。",
           "离线模拟 · 无摄像头或串口数据"]
    cols='total_s sync95 ink95 coverage95 cut_max home_max missing gap_s'.split()
    header="路线   总时长  准星95  偏线95  漏走95  规划缺口  回中误差  丢点数  最大帧间隔"
    fmt=lambda s:"  ".join(f"{s[k]:.2f}" for k in cols)
    lines.append("延迟  增益   "+header)
    for s in json.loads(Path('simulation.json').read_text())['trials']:
        lines.append(f"{s['lag_s']}  {s['gain']}  {s['route']}  "+fmt(s))
    files=sorted(Path('results').glob('draw-*-take.json'),key=lambda f:f.stat().st_mtime)
    lines+=["","现场实测 · 只列完整轮次",header if files else "暂无完整实测。"]
    for file in files:
        m,r=read(file)
        meta=m['stroke']
        name=next((n for n in ['wave','roof','leaf','line','arch'] if meta['points_mm']==example(n)),'mouse')
        current=m['draw_profile']==json.loads(Path('draw.json').read_text('utf-8-sig'))
        s=measures(r,meta)
        lines.append(m['file']+" "+name+"  "+fmt(s)+("  当前默认" if current else ""))
        if name=='mouse':
            lines.append(f"    鼠标输入 {len(meta['points_mm'])} 点，跟线 {s['stroke_s']:.2f} 秒，偏线中位数 {s['ink50']:.2f} mm，最大 {s['ink_max']:.2f} mm。")
    Path('手绘实验记录.txt').write_text('\n'.join(lines),encoding='utf-8-sig')

if __name__=='__main__':report()
