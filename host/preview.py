"""Live camera only. No serial connection."""
import sys,time,os
from pathlib import Path
sys.path[:0]=['B','shared']
from seniorx52_demo import Camera,cv2
c=Camera()
win="Camera preview | ESC to close"
cv2.namedWindow(win,cv2.WINDOW_NORMAL)
cv2.resizeWindow(win,1250,703)
cv2.setWindowProperty(win,cv2.WND_PROP_TOPMOST,1)
seen=0
birth=time.monotonic()
try:
    while cv2.waitKey(20)!=27 and cv2.getWindowProperty(win,cv2.WND_PROP_VISIBLE)>0:
        if c.latest and c.latest[0]!=seen:
            stamp,f=c.latest
            if not seen:print(f.shape,flush=True)
            seen=stamp
            cv2.imshow(win,f)
            if Path("capture.request").exists():
                Path("capture.request").unlink()
                cv2.imencode(".png",f)[1].tofile(str(Path(os.environ['TEMP'])/"plate-preview.png"))
        if time.monotonic()-(seen or birth)>15:raise RuntimeError(c.message)
        if time.monotonic()-birth>5:
            cv2.setWindowProperty(win,cv2.WND_PROP_TOPMOST,0)
            birth=time.monotonic()+1e5 if seen else birth
finally:
    c.stop.set()
    cv2.destroyAllWindows()
    time.sleep(.35)
