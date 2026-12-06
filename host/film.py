import queue
import csv
import json
import copy
import threading
import zipfile
import cv2
import numpy as np

# Measured local offsets relative to (-16, -11.5). Four corner / home pairs.
seeds = [(-2.45,.80),(-1.55,.55),(-2.15,.85),(-.40,.95),
         (.6,-2.10),(-1.2,-.38),(2.25,1.35),(-1.25,-.15)]
three_seeds=[(-2.15,.85),(-1.2,-.45),(-1.15,.15)]

def clip_action(n,last,elapsed,local,held,filming,duration=29):
    if not filming:
        return
    if duration>29:
        if local>=duration/(last+1) or (local>=7.5 and held>=5.2):
            return "finish" if n==last else "next"
        return
    if n==last:
        if elapsed>=29 or (elapsed>=20.2 and held>=2.15):
            return "finish"
    elif elapsed>=(16 if last==1 else (11 if n==0 else 21)) or (local>=5.5 and held>=2.35):
        return "next"

def snapshot(output,session,fields,rows,full=False):
    m=copy.deepcopy(session)
    m['end_message']='下一轮开始，未撤销控制' if full else '本轮结束，继续控制板心'
    captured=list(rows)
    def write():
        stem=output/(m["file"]+('' if full else '-take'))
        with stem.with_suffix('.csv').open('w',encoding='utf-8-sig',newline='') as f:
            w=csv.writer(f)
            w.writerow(fields)
            w.writerows(captured)
        stem.with_suffix('.json').write_text(json.dumps(m,ensure_ascii=False,indent=2),encoding='utf-8')
    threading.Thread(target=write,daemon=False).start()

class Recorder:
    def __init__(self, stem, corners):
        self.file = str(stem)+".frames.zip"
        self.corners = np.array(corners)
        self.q = queue.Queue(12)
        self.done = threading.Event()
        threading.Thread(target=self.write,daemon=False).start()

    def push(self, i, image):
        try:
            self.q.put_nowait((i,image))
        except queue.Full:
            pass  # Never block control. Export checks the frame indices.

    def finish(self):
        self.done.set()

    def write(self):
        with zipfile.ZipFile(self.file, "x") as archive:
            while not self.done.is_set() or not self.q.empty():
                try:
                    i, image = self.q.get(timeout=.25)
                except queue.Empty:
                    continue
                h,w=image.shape[:2]
                pts=self.corners*[w,h]
                x,y=np.maximum(pts.min(0).astype(int)-18,0)
                u,v=np.minimum(pts.max(0).astype(int)+19,[w,h])
                ok,jpg=cv2.imencode(".jpg", image[y:v,x:u], [cv2.IMWRITE_JPEG_QUALITY,90])
                if ok:
                    archive.writestr(f"{i}.jpg",jpg.tobytes())
