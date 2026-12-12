"""Loopback browser interface for the existing Tk-thread controller."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
from queue import Empty, Full, Queue
import secrets
from threading import Condition, Event, Thread
from time import monotonic
from types import SimpleNamespace
import webbrowser

import cv2


ASSETS = Path(__file__).with_name('web_ui')
MODES = {'click', 'circle', 'eight', 'u'}
MAX_REQUEST = 36_000
FILES = {
    '/': ('index.html', 'text/html; charset=utf-8'),
    '/console.css': ('console.css', 'text/css; charset=utf-8'),
    '/console.js': ('console.js', 'text/javascript; charset=utf-8'),
}


def number(value, minimum, maximum):
    if (type(value) not in (int, float) or not minimum <= value <= maximum
            or not math.isfinite(value)):
        raise ValueError('参数超出允许范围')
    return float(value)


def point(value):
    if not isinstance(value, list) or len(value) != 2:
        raise ValueError('无效的画面坐标')
    return number(value[0], 0, 1), number(value[1], 0, 1)


class WebConsole:
    def __init__(self):
        self.token = secrets.token_hex(24)
        self.commands = Queue(maxsize=24)
        self.frames = Queue(maxsize=1)
        self.frame_ready = Condition()
        self.stop_requested = Event()
        self.closed = Event()
        self.frame = None
        self.frame_number = 0
        self.last_frame = 0.
        self.was_drawing_ready = False
        self.state = b'{}'
        self.server = None

    def start(self, app, controller_module, scope, *, open_browser=True):
        self.app, self.controller_module, self.scope = app, controller_module, scope
        self.pages = {route: ((ASSETS / name).read_bytes(), mime) for route, (name, mime) in FILES.items()}
        page, mime = self.pages['/']
        self.pages['/'] = (page.replace(b'__SESSION_TOKEN__', self.token.encode('ascii')), mime)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), self.handler())
        self.host = f'127.0.0.1:{self.server.server_port}'
        self.url = f'http://{self.host}'
        Thread(target=self.server.serve_forever, name='plate-http', daemon=True).start()
        Thread(target=self.encode_video, name='plate-jpeg', daemon=True).start()
        self.publish()
        app.root.after(50, self.tick)
        print(f'板球网页控制台：{self.url}', flush=True)
        if open_browser:
            Thread(target=webbrowser.open, args=(self.url,), daemon=True).start()

    def close(self):
        if self.closed.is_set():
            return
        self.closed.set()
        with self.frame_ready:
            self.frame_ready.notify_all()
        if self.server is not None:
            self.server.shutdown()
            self.server.server_close()

    def submit_frame(self, frame):
        now = monotonic()
        if now-self.last_frame < 1/16 or self.closed.is_set():
            return
        self.last_frame = now
        try:
            self.frames.put_nowait(frame)
        except Full:
            pass

    def encode_video(self):
        while not self.closed.is_set():
            try:
                frame = self.frames.get(timeout=.5)
            except Empty:
                continue
            height, width = frame.shape[:2]
            if width > 1280:
                frame = cv2.resize(frame, (1280, round(height*1280/width)), interpolation=cv2.INTER_AREA)
            ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 79])
            if ok:
                with self.frame_ready:
                    self.frame = jpeg.tobytes()
                    self.frame_number += 1
                    self.frame_ready.notify_all()

    def handler(self):
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass

            def send(self, code, payload, mime='application/json; charset=utf-8'):
                self.send_response(code)
                self.send_header('Content-Type', mime)
                self.send_header('Content-Length', str(len(payload)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
                self.send_header('Content-Security-Policy', "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
                self.end_headers()
                self.wfile.write(payload)

            def reply(self, code, message):
                self.send(code, json.dumps({'message':message}, ensure_ascii=False).encode('utf-8'))

            def do_GET(self):
                if self.headers.get('Host') != owner.host:
                    self.reply(403, '仅限本机控制台')
                elif self.path in owner.pages:
                    self.send(200, *owner.pages[self.path])
                elif self.path == '/api/state':
                    self.send(200, owner.state)
                elif self.path == '/camera.mjpg':
                    self.video()
                else:
                    self.reply(404, '页面不存在')

            def do_POST(self):
                if (self.headers.get('Host') != owner.host or self.headers.get('Origin') != owner.url
                        or self.headers.get('X-Plate-Token') != owner.token):
                    self.reply(403, '请从本机控制台操作')
                    return
                if self.path != '/api/action':
                    self.reply(404, '指令不存在')
                    return
                try:
                    size = int(self.headers.get('Content-Length', '0'))
                    if not 0 < size <= MAX_REQUEST:
                        raise ValueError('指令长度无效')
                    request = json.loads(self.rfile.read(size))
                    if not isinstance(request, dict) or not isinstance(request.get('action'), str):
                        raise ValueError('指令格式无效')
                    if request['action'] == 'stop':
                        owner.stop_requested.set()
                    else:
                        owner.commands.put_nowait((monotonic(), request))
                except (ValueError, UnicodeError, RecursionError) as exc:
                    self.reply(400, str(exc))
                except Full:
                    self.reply(409, '操作过快，请稍候')
                else:
                    self.reply(202, '已收到指令')

            def video(self):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=plateframe')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
                self.end_headers()
                last = 0
                try:
                    while not owner.closed.is_set():
                        with owner.frame_ready:
                            owner.frame_ready.wait_for(
                                lambda: owner.frame_number != last or owner.closed.is_set(), timeout=1.)
                            if owner.frame_number == last:
                                continue
                            last, frame = owner.frame_number, owner.frame
                        self.wfile.write(b'--plateframe\r\nContent-Type: image/jpeg\r\n'
                                         + f'Content-Length: {len(frame)}\r\n\r\n'.encode('ascii') + frame + b'\r\n')
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass

        return Handler

    def tick(self):
        if self.closed.is_set():
            return
        if self.stop_requested.is_set():
            self.stop_requested.clear()
            while True:
                try:
                    self.commands.get_nowait()
                except Empty:
                    break
            self.app.park('网页已请求停止并回平')
        for _ in range(5):
            try:
                entered, request = self.commands.get_nowait()
            except Empty:
                break
            if monotonic()-entered < 1.:
                try:
                    self.dispatch(request)
                except (ValueError, OSError) as exc:
                    self.app.status.set(str(exc))
            if self.closed.is_set():
                return
        panel = self.app.defense_panel
        ready = panel.can_draw()
        if ready and not self.was_drawing_ready and self.scope['STAGE']!='u':
            panel.show_draft(True)
        self.was_drawing_ready = ready
        self.publish()
        self.app.root.after(90, self.tick)

    def dispatch(self, request):
        a, panel = self.app, self.app.defense_panel
        kind = request['action']
        if kind in ('select', 'start'):
            mode = request.get('mode')
            if not isinstance(mode,str) or mode not in MODES:
                raise ValueError('请选择演示模式')
            panel.select_mode(mode)
            if kind=='start':
                panel.start_selected()
        elif kind in ('right', 'center'):
            panel.preset_point([55,-51] if kind=='right' else [0,0])
        elif kind in ('point','stroke'):
            if not hasattr(a,'warp') or monotonic()-a.last_frame > .4:
                raise ValueError('请等待相机画面恢复')
            # Use the same perspective conversion and hit testing as the desktop.
            a.display_rect = (0.,0.,1.,1.)
            if kind=='point':
                x,y=point(request.get('point'))
                panel.pointer_down(SimpleNamespace(x=x,y=y))
            else:
                points=request.get('points')
                if not panel.can_draw() or not isinstance(points,list) or not 2<=len(points)<=600:
                    raise ValueError('请在手绘模式画出一条连续路线')
                path=[SimpleNamespace(x=x,y=y) for x,y in map(point,points)]
                panel.pointer_down(path[0])
                for event in path[1:-1]:
                    panel.pointer_move(event)
                panel.pointer_up(path[-1])
        elif kind=='clear':
            panel.clear_stroke()
        elif kind=='calibrate':
            if not a.active and not a.point_armed:
                panel.calibrate()
        elif kind=='level':
            x=number(request.get('x'),-32,32)
            y=number(request.get('y'),-24,24)
            if not a.active and not a.point_armed:
                a.x.set(str(x))
                a.y.set(str(y))
                panel.apply_level()
        elif kind=='gain':
            if request.get('axis')=='p':
                a.kp.set(number(request.get('value'),.25,.65))
            elif request.get('axis')=='d':
                a.kd.set(number(request.get('value'),0,.55))
        elif kind=='export':
            panel.export()
        elif kind=='exit':
            visible=a.ball is not None and monotonic()-a.last_seen<.2
            if a.active or a.point_armed or visible:
                raise ValueError('先收球，等台面停稳后再退出')
            a.close()

    def publish(self):
        a, controller_module, panel = self.app, self.controller_module, self.app.defense_panel
        now=monotonic()
        seen=a.ball is not None and now-a.last_seen<.2
        tracking=seen and now-a.last_velocity_at<.2
        run=a.active and getattr(a,'filming',False)
        stage=self.scope['STAGE']
        ball=(a.ball-controller_module.CENTER).tolist() if seen else None
        goal=(a.goal-controller_module.CENTER).tolist()
        delta=controller_module.np.linalg.norm(a.ball-a.goal) if seen else None
        linked=a.link is not None and now-a.last_reply_at<.5
        rows=a.rows[-380:]
        if rows:
            rows=[row for row in rows if rows[-1][0]-row[0]<=8.]
        stable=bool(seen and tracking and controller_module.np.linalg.norm(a.ball-controller_module.CENTER)<20
                    and controller_module.np.linalg.norm(a.velocity)<9)
        data=dict(
            camera=a.last_frame>0 and now-a.last_frame<.4, serial=linked,
            port=getattr(a.link,'port',None), active=a.active, armed=a.point_armed, run=run,
            stage=stage, selected=panel.selected, ball=ball, target=goal,
            speed=float(controller_module.np.linalg.norm(a.velocity)) if tracking else None,
            error=float(delta) if delta is not None else None,
            pose=list(a.angles) if linked and a.angles is not None else None,
            level=list(a.level), kp=a.kp.get(), kd=a.kd.get(), status=a.status.get(),
            picking=None if a.picking is None else len(a.picking), stable=stable,
            presets=bool(run and stage=='click' and a.picking is None),
            canDraw=panel.can_draw(), draft=len(panel.draft), rows=bool(rows),
            trace=[[float(row[0]),*[float(v) if v!='' and math.isfinite(v) else None for v in row[2:6]]]
                   for row in rows],
        )
        self.state=json.dumps(data,ensure_ascii=False,allow_nan=False).encode('utf-8')
