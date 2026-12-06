GROUPS=[["dcc62b27","7802c026","8d382d06"],["5ec71e94","6c7bc538","bacaeadc","0b70c24d"],["4cab6e23","719e236e","36eec673"]]
CHAIN=[n for g in GROUPS for n in g[:2]]
output=['单项 solo 在保持板心状态下由指令分别起跑，连跑 chain 由相同的四项顺序自动切入。全程未断开控制。同一任务参数及路线已核对。样本少，起步球速、积分及环境不能完全相同。', '轮次 项目 方式 偏线中位数(mm) 偏线P95(mm) 准星距离P95(mm) 丢点数 舵角短时波动RMS(°) 八字穿心(mm)']
from score_draw import *
from score_eight import metric
def get(n):return read(Path("results/draw-"+n+"-take.json"))
from jitter import csv
def shake(n,m):
 with open('results/draw-'+n+'-take.csv', encoding='utf-8-sig') as h:
  rows=[r for r in csv.DictReader(h) if m['stroke']['start']<float(r['path_time_s'])<m['stroke']['end'] and r['servo_x_deg'] and r['servo_y_deg']]
 a=np.array([[float(r[k]) for k in ['time_s','servo_x_deg','servo_y_deg']] for r in rows])
 t=np.arange(a[0,0],a[-1,0],.04)
 v=np.array([np.interp(t,a[:,0],k) for k in a.T[1:]]).T
 d=v[3:-3]-sum(v[j:j+len(v)-6] for j in range(7))/7
 return round(np.sqrt((d**2).sum(1).mean()),3)
for ids in GROUPS:
 base,_=get(ids[0])
 for n in ids:
  m,r=get(n)
  assert m['draw_profile']==base['draw_profile'] and not m.get('abort') and np.allclose(m['stroke']['points_mm'],base['stroke']['points_mm'])
  s=measures(r,m['stroke'])
  key=m['stage']
  m50,m95=s['ink50'],s['ink95']
  if key=='circle':
   rr=r[(r[:,1]>=m['stroke']['start'])&(r[:,1]<=m['stroke']['end'])]
   m50,m95=np.nanpercentile(abs(norm(rr[:,2:4])-55),[50,95])
  result=[n,key,"chain" if n in CHAIN else "solo",*(round(float(v),2) for v in (m50,m95,s['sync95'],s['missing']))]
  result.append(shake(n,m))
  if key=='eight':result.append(metric(Path("results/draw-"+n+"-take.json")).split()[8])
  print(*result)
  output.append(' '.join(str(x) for x in result))

from datetime import datetime
for ids in [['273c2bf9','dcc62b27','5ec71e94','4cab6e23'],['79b4e8ac','7802c026','6c7bc538','719e236e']]:
 prev=None
 for id in ids:
  m,r=get(id)
  t=datetime.fromisoformat(m['started_local']).timestamp()
  if prev is None:first=t
  output.append(f"{id} {m['stage']} 任务 {r[-1,0]:.2f}秒 段间等待 {max(0,t-prev) if prev else 0:.2f}秒")
  prev=t+r[-1,0]
 output.append(f"连跑用时 {prev-first:.1f}秒")
Path("连跑与单项.txt").write_text("\n".join(output),"utf-8-sig")
