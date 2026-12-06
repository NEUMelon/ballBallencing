from routes import *
import cv2
m=json.loads(Path('results/draw-4bb3eccd-take.json').read_text('utf8'))
a=np.array(m["corners_normalized"])
b=np.array(config("point-calibration")["corners_normalized"])
sq=np.float32([[0,0],[299,0],[299,299],[0,299]])
H=cv2.getPerspectiveTransform(a.astype('float32'),sq)@cv2.getPerspectiveTransform(sq,b.astype('float32'))
z=np.float32([[[150,150],[223,130]]])
print('corner shifts px', ((b-a)*[1920,1080]).round(1));print("new calibration centre and loss point in old coordinates",cv2.perspectiveTransform(z,H)-150)
from score_draw import *
from routes import config
fs=[f for f in sorted(Path('../走圆复测-1204/results').glob('*take.json'),key=lambda p:p.stat().st_mtime) if json.loads(f.read_text('utf8')).get('circle_profile')==config('circle')][-3:]+[Path('results/draw-4bb3eccd-take.json')]
for f in fs:
 m=json.loads(f.read_text('utf8'))
 rows=list(csv.DictReader(f.with_suffix('.csv').open(encoding="utf-8-sig")))
 a=np.array([[float(z['ball_x_mm']),float(z['ball_y_mm'])] for z in rows if z['ball_x_mm'] and 5<=float(z.get('path_time_s',z['time_s']))-(2 if "stage" in m else 0)<=15.6])
 print(f.stem,np.percentile(abs(norm(a)-55),[50,95]).round(1),round(np.rad2deg(np.diff(np.unwrap(np.arctan2(a[:,1],a[:,0])))).sum(),1),np.max(abs(np.array(m['corners_normalized'])-config("point-calibration")["corners_normalized"])))