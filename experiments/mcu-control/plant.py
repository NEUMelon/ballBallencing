"""Offline closed-loop stress test of the ARM binary, with approximate dynamics."""
from replay import call, np, here, sys
from collections import deque
sys.path.insert(0,str(here.parents[1]/'host'))
from routes import build

def simulate(kind,delay,gain):
    name=['point','circle','eight','u'][kind]
    _,plan=build(name)
    call('clear_route')
    for t in np.arange(0,plan.period+6+.04,.04):
        assert call('append',*np.rint(plan.at(t)*10))
    p=np.array([7.,-4.])
    v=np.zeros(2)
    hist=deque([np.zeros(2)]*delay)
    rng=np.random.default_rng(42)
    assert call('arm',kind,0,*np.rint(10*p))
    error=[];extent=0.
    for t in range(0,90000,10):
        if t and t%50==0:
            call('observe',t,*np.rint(10*(p+rng.normal(0,.13,2))))
        call('step',t)
        if call('state'):return f'{name} 中止 {t} ms 代码 {call("state")}'
        phase=call('clock_ms')/1000
        if phase>=plan.period+5.9:break
        if plan.start<=phase<=plan.end:error.append(np.linalg.norm(p-plan.at(phase)))
        hist.append(.001*np.array([call('servo',0),call('servo',1)]))
        force=hist.popleft()-[.55,.15]
        a=gain*np.array([[-6.,-41.33],[34.9,-8.67]])@force
        a+=np.array([[-.63,-.21],[.15,-.30]])@v+np.array([[.52,-.21],[-.02,.34]])@p
        p+=.01*v+.00005*a
        v+=.01*a
        extent=max(extent,abs(p).max())
    else:raise ValueError('timeout')
    return f'{name} P95 {np.percentile(error,95):.1f} 最大轴向偏移 {extent:.1f} 结束距板心 {np.linalg.norm(p):.1f}'

lines=['Cortex-M3 仿真。固定点自动路线、圆、大八字和 U。近似动力学沿用 test_draw.py，假定水平补偿为 0.55、0.15 度。无舵机间隙、板面不平或静摩擦模型。每 50 毫秒观测一次，每 10 毫秒更新一次，按路径时钟统计球距准星，单位为毫米。均为模拟数据。']
for lag,gain in [(10,1),(15,1.10)]:
    lines.append(f'延迟 {10*lag} ms，增益倍率 {gain}')
    for kind in range(4):lines.append(simulate(kind,lag,gain))
print('\n'.join(lines))
(here/'闭环仿真.txt').write_text('\n'.join(lines),'utf-8-sig')
assert all('中止' not in line for line in lines)
