from score_draw import *
from routes import names
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
fig,axs=plt.subplots(2,2,figsize=(10,8.8))
fig.subplots_adjust(left=.06,right=.96,top=.88,bottom=.09,hspace=.28,wspace=.18)
lines=['四项联测 · 每次使用同一控制台，单次结束保持板心，回中低速后才能接下一项。',
       '联测共用手绘控制循环和限幅。定点采用缓入和停留。初版每点6秒，间距110毫米的版本每点5.1秒。圆和八字沿用原路线并移植主要控制参数。默认手绘复用此前鼠标画出的77点U形线。',
       '坐标为相机四角透视标定值，单位毫米。偏线取到原线的最近距离，准星距离取同帧球心和目标的距离。交叉处须结合两者解释。',
       '距离板边按300 mm方板估计，取球心到最近边的距离，不含球半径和标定误差。统计仅限完整日志的时段。']
lines.extend(['本次首轮八字 draw-a5e6aca1 未完成。4.984秒最后有效位置 (+72.6,-20.0)；从5.015秒起连续7个采样未识别到球。控制板已收到回平角度，现场反馈球滚出。丢失之后的路线未知。该轮不纳入完整轮次统计。',
              '半径55毫米的走圆用绝对径向偏差复核。此前三轮中位数为2.6、2.6、2.3毫米，本轮为6.0毫米。四角坐标相同，联测控制循环和现场条件有差别，无法仅凭此推断镜头移动的影响。'])
lines.append('第一组定点和圆在重标前完成。随后用宽108毫米的小八字检查内圈，再跑手绘U。小八字不能代替正式的164毫米大八字。新旧标定在板心换算差约0.38毫米，在原丢失点约1.26毫米。图中每项仅显示最后一次完整实测。')
from datetime import datetime
lines.append('第二次连跑在手绘段 draw-21e1377c 为调整镜头而中断，未记作完成。之后控制台水平角为 X −16°、Y −10.5°，读取到的四角坐标未变。调整水平角、相机与控制参数同时发生，前后比较不构成单变量对照。')
lines.append('点选实测由自动脚本调用与鼠标相同的目标处理函数。鼠标坐标换算另做离线测试。draw-e5c9696d 状态序列化失败后由现场收球，未计为完整轮。draw-53206983 自动脚本读文件冲突导致首点停留过长，随后恢复。后续轮次加了重试。')
lines.append('点选接走圆版本在恒定半径段多行进约25度再回中，为实测角度滞后预留余量。段间时间包含等待板心稳住，同次演示以外还包括人工等待。')
import sys
selected=set(sys.argv[1:])
if selected:
    lines.append('本次出图限定为同次连跑的四段，覆盖上文默认出图规则。后续单项记录仍列在下方。')
lines.append('后续又重选四角。draw-9ebccca9 完成八字后，在板心保持期间发生反馈超时，具体来源未记录。新版本记录停机前球位、相机帧和串口回报的更新时间差。settling_trim_revision=1 表示新增了到点时的短时舵角补偿。')
prev=None
for ax,k in zip(axs.ravel(),names):
    ax.axis('off')
    ax.text(.5,.5,names[k]+' · 暂无完整实测',ha='center',transform=ax.transAxes)
for f in sorted(Path('results').glob('*take.json'),key=lambda f:f.stat().st_mtime):
    m,r=read(f)
    k=m['stage']
    if k=='hold':continue
    title=names[k] if k!='eight' else f"八字 · 宽 {2*m['draw_profile']['r']} 毫米"
    if m['draw_profile'].get('live_stroke'):title='现场手绘'
    if m.get('abort'):
        lines.append(m['file']+' 中止 '+str(m['abort']))
        continue
    meta=m['stroke']
    s=measures(r,meta)
    t,u,x,y,gx,gy=r.T
    sel=(u>=meta['start'])&(u<=meta['end'])
    start=datetime.fromisoformat(m['started_local']).timestamp()
    lines.append(f"\n{title}  {m['file']}  {s['total_s']:.1f}秒  最近板边 {150-np.nanmax(abs(r[:,2:4])):.1f} mm  全段丢点 {sum(~np.isfinite(x))}")
    if 'carry_deg' in m and prev:
        lines.append(f"保持控制切换，距上一段记录结束约 {start-prev:.1f} 秒")
    prev=start+t[-1]
    if k=='circle':
        err=abs(np.hypot(x[sel],y[sel])-55.)
        lines.append(f"径向绝对偏差中位数 {np.nanmedian(err):.1f} mm")
    if k=='point':
        for stop,end in zip(['右上','左上','板心'],m['draw_profile'].get('dwell_ends',[11.6,21.2,28.8])):
            i=(u>=end-3)&(u<=end)
            d=norm(r[i,2:4]-r[i,4:6])
            lines.append(f"{stop} 末3秒目标误差  中位数 {np.median(d):.1f}  P95 {np.percentile(d,95):.1f}")
    else:
        lines.append(f"跟线偏差中位数 {s['ink50']:.1f}  P95 {s['ink95']:.1f}  准星距离P95 {s['sync95']:.1f}")
    if selected and m['file'][5:] not in selected:continue
    ax=axs.ravel()[0 if k=='click' else list(names).index(k)]
    ax.clear()
    ax.set_axis_on()
    ax.plot(*np.array(meta['points_mm']).T,'--',lw=1.7,color='#697788',label='计划路线 / 手绘笔迹')
    xx=x[sel].copy()
    xx[np.r_[False,np.diff(t[sel])>.13]]=np.nan
    ax.plot(xx,y[sel],lw=1.8,color='#008274',label='实测球心')
    if k=='point':
        pts=np.array([[gx[j],gy[j]] for j in [np.argmin(abs(u-s)) for s in (9,19,28)]])
        lines.append('停点坐标 (mm) '+str(np.round(pts).astype(int).tolist()))
        ax.scatter(*pts.T,s=32,c='#bd6728',zorder=3)
    if k=='click':
        events=m['clicks']
        for j,(_,end,px,py) in enumerate(events):
            stop=events[j+1][0] if j+1<len(events) else u[-1]
            i=(u>=max(end,stop-2.))&(u<=stop)
            if np.any(i):
                d=norm(r[i,2:4]-[px,py])
                lines.append(f'点选 ({px:.1f}, {py:.1f}) 末段偏差中位数 {np.nanmedian(d):.1f} mm  P95 {np.nanpercentile(d,95):.1f}')
            ax.scatter([px],[py],s=32,c='#bd6728',zorder=3)
    ax.set(xlim=(-108,108),ylim=(98,-98),aspect='equal',xticks=range(-100,101,20),yticks=range(-80,81,20))
    ax.set_title(title+f"  ·  {s['total_s']:.1f} 秒",loc='left')
    ax.grid(color='#e5ecf0')
    ax.tick_params(length=0,labelbottom=False,labelleft=False)
    for e in ax.spines.values():e.set_visible(False)
fig.legend(*axs[0,0].get_legend_handles_labels(),loc='upper right',ncol=2,frameon=False,bbox_to_anchor=(.96,.985))
fig.text(.06,.945,'球台四项联测',fontsize=17,weight='bold',color='#183548')
fig.text(.06,.035,'每格 20 毫米。图中保留实际折角，仅显示任务段。时长包含起步和回中。',color='#455868')
fig.savefig('联测轨迹.png',dpi=115)
Path('联测记录.txt').write_text('\n'.join(lines),encoding='utf-8-sig')
