from wire import *
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
plt.rcParams.update({"font.family":"Microsoft YaHei","axes.unicode_minus":False})
f=HERE/sys.argv[1]
a=np.loadtxt(f,delimiter=",",skiprows=1)
fig,axes=plt.subplots(1,4,figsize=(12.8,3.7))
fig.subplots_adjust(top=.77,bottom=.09,left=.044,right=.99,wspace=.19)
offset=0
for k,ax in enumerate(axes):
    name=NAMES[k];plan=build(name)[1]
    t=a[:,4]*.001-offset
    q=a[(a[:,3]==k)&(t>=plan.start)&(t<=plan.end)&(a[:,11]>0)]
    g=plan.guide
    ax.plot(*g.T,color="#d8780b",lw=2.2,label="目标路线")
    if len(q):ax.plot(*q[:,1:3].T,color="#087e92",lw=1.4,label="真球轨迹")
    ax.set(xlim=(-105,105),ylim=(95,-95),aspect='equal',title=['定点','圆','八字','手绘 U'][k])
    ax.set_xticks([-80,-40,0,40,80]);ax.set_yticks([-80,-40,0,40,80])
    ax.grid(color='#e6ecf1');ax.set_axisbelow(True)
    ax.tick_params(colors='#647184',labelsize=8,length=0)
    for s in ax.spines.values():s.set_color('#dce3ed')
    offset+=len(path(name))*.08
fig.text(.044,.91,'STM32 实测   ·   '+f.stem.split('-')[-1]+'    |    球台坐标（毫米），画面向下为正',size=12)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper right',ncol=2,frameon=False)
fig.savefig(f.with_suffix('.png'),dpi=135)
