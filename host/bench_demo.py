"""组织一轮正式演示，逐帧控球由 B 版 Demo 完成。"""

from datetime import datetime
from time import monotonic
from uuid import uuid4

import routes
from film import add_control_metadata, snapshot, write_result


def create_bench_demo(controller_module, args, output, scope):
    """使用同一个控球类支持网页、桌面和键盘界面。"""

    def load_plan():
        return routes.load_demo_profile(controller_module, scope['STAGE'], scope['STROKE'])

    controller_module.CSV_FIELDS += ('path_time_s', 'path_rate')
    load_plan()

    class BenchDemo(controller_module.Demo):
        stroke_mode = True

        def build_ui(self):
            if args.defense:
                from defense_ui import Console
                self.defense_panel = Console(self, controller_module)
            else:
                super().build_ui()

        def update_plot(self):
            if args.defense:
                self.defense_panel.refresh()
            else:
                super().update_plot()

        def __init__(self, root):
            self.session = None
            super().__init__(root)
            self.kd.set(.55)
            self.tour_window = root
            root.bind("<F5>", lambda event: self.retake())
            self.mode.set(controller_module.PATH)
            self.path = list(controller_module.CENTER + routes.build(scope['STAGE'])[1].raw)
            self.goal = controller_module.CENTER.copy()
            root.title("四项联测 · 等待启动 · 板心放球 · Esc 停止")

        def aim(self, pos, finish=False):
            """点选切换准星，位置以板心为原点、单位为毫米。"""
            now = monotonic()
            if (scope['STAGE'] != 'click'
                    or not self.active
                    or self.session.get('abort')
                    or self.ball is None
                    or self.point_reacquiring
                    or now - self.last_seen > .15
                    or now - self.last_reply_at > .2
                    or not self.plan.move(self.path_clock.u, pos)):
                self.status.set('等待本段到位后再点，目标须在方框内')
                return False
            self.plan.finish = finish
            self.rest = None
            controller_module.DRAW_PERIOD = self.plan.period
            self.path = list(controller_module.CENTER + self.plan.guide[::3])
            self.session['clicks'] = self.plan.events.copy()
            self.session['stroke'] = dict(self.plan.meta(), start=0.)
            return True

        def click(self,event):
            if scope['STAGE']=='click' and self.active and self.picking is None and self.display_rect is not None:
                l,t,w,h=self.display_rect
                px=controller_module.np.array([(event.x-l)/w,(event.y-t)/h])*self.frame_size
                self.aim(controller_module.camera_to_board([px],self.warp)[0]-controller_module.CENTER)
            else:
                super().click(event)

        def retake(self):
            """球在板心稳定后存下上一轮，并在持续控球中接下一条路线。"""
            now = monotonic()
            # 开启下一条路线前，上一轮要结束与回中，视觉和串口也要有新反馈。
            if (not self.active
                    or self.filming
                    or self.session.get("abort")
                    or self.ball is None
                    or self.point_reacquiring
                    or not self.link
                    or now - self.last_seen > .15
                    or now - self.last_reply_at > .20
                    or now - self.last_velocity_at > .15
                    or controller_module.np.linalg.norm(self.ball - controller_module.CENTER) > 9
                    or controller_module.np.linalg.norm(self.velocity) > 9
                    or self.level != tuple(controller_module.DEFAULT_LEVEL)):
                return False
            try:
                if scope['STAGE'] == 'u' and self.redrawn and len(self.path) > 1:
                    scope['STROKE'] = controller_module.np.asarray(self.path) - controller_module.CENTER
                self.plan = load_plan()
            except (ValueError, KeyError, OSError, TypeError) as err:
                self.status.set(f"参数无效，仍保持原目标 · {err}")
                return False
            # 把上一轮的平衡补偿暂时带到下一轮，避免切换时舵角突变。
            carry = self.point_load_bias.copy() + self.point_trim
            snapshot(output, self.session, controller_module.CSV_FIELDS, self.rows, full=True)
            self.session = None
            self.goal = controller_module.CENTER.copy()
            self.begin_control(self.last_seen)
            self.carry_offset = controller_module.np.clip(carry - controller_module.DRAW_LEVEL_OFFSET, -3., 3.)
            self.point_load_bias.fill(0.)
            self.carry_level = True
            self.session['carry_deg'] = self.carry_offset.tolist()
            self.session['carry_fade_s'] = 3.
            return True

        def start(self):
            """先校验目标，再检查球是否在板心附近。"""
            if self.active or self.point_armed:
                return
            try:
                self.plan = load_plan()
            except (ValueError, KeyError, OSError, TypeError) as err:
                self.status.set(str(err))
                return
            if (self.mode.get() != controller_module.PATH or self.ball is None
                    or monotonic() - self.last_seen > .20
                    or controller_module.np.linalg.norm(self.ball - controller_module.CENTER) > 35):
                self.status.set("请选择手绘，把球轻放在板心附近再启动")
                return
            self.goal = controller_module.CENTER.copy()
            self.armed_at = monotonic()
            super().start()

        def display(self, frame):
            web = getattr(self, 'web_console', None)
            if web is None:
                super().display(frame)
            else:
                web.submit_frame(frame)

        def begin_control(self, now):
            """收到可用的球位后再次检查起点，建日志并接通闭环。"""
            if self.session is not None:
                self.park("请先保存上一轮")
                return
            if controller_module.np.linalg.norm(self.ball-controller_module.CENTER) > 35:
                self.park("球离开起点，请放回板心")
                return
            if controller_module.np.linalg.norm(self.velocity)>20:
                self.status.set("等球减速后起步")
                return
            self.rows.clear()
            self.session = dict(version=controller_module.DEMO_VARIANT, run_mode="draw",
                                started_local=datetime.now().astimezone().isoformat(),
                                goal_from_center=(self.goal - controller_module.CENTER).tolist(),
                                start_velocity_mm_s=float(controller_module.np.linalg.norm(self.velocity)),
                                start_position=(self.ball - controller_module.CENTER).tolist(), level=list(self.level),
                                corners_normalized=self.corners.tolist(), port=self.link.port,
                                gain_p=self.kp.get(), gain_d=self.kd.get())
            add_control_metadata(self.session, controller_module)
            self.filming=True
            self.stuck_origin=None
            self.session.update(file="draw-"+uuid4().hex[:8],record=False,draw_profile=controller_module.DRAW_CFG)
            self.path=list(controller_module.CENTER+self.plan.raw)
            self.session["stroke"] = self.plan.meta()
            self.session["stage"]=scope['STAGE']
            self.bright_start=controller_module.RECOVERED
            self.session["vision"]="local two-threshold recovery v2"
            self.session["precision_override"] = dict(
                p_scale=controller_module.POINT_P_SCALE, d_scale=controller_module.POINT_D_SCALE, integral_rate=controller_module.POINT_I_RATE,
                bias_limit_deg=4.5, smoothing=.22, lookahead_s=.035, stall_trim=False)
            self.session["velocity_fit"] = dict(min_span_s=controller_module.FIT_SPAN,max_span_s=.22,stale_stop_s=.30)
            super().begin_control(now)

        def save_result(self, reason):
            """保存本轮轨迹和停止原因。"""
            if self.session is None:
                return
            session = self.session
            if not self.rows:
                self.session = None
                return
            stem = output / session["file"]
            session["end_message"] = reason
            try:
                write_result(stem, session, controller_module.CSV_FIELDS, self.rows)
            except OSError as error:
                self.status.set(f"保存失败，请手动导出 CSV：{error}")
                return
            self.session = None
            self.status.set(f"{reason} · 已保存 {stem.name}")

        def park(self, message):
            self.pending_demo = None
            if self.active and getattr(self,'session',None):
                stamp=monotonic()
                self.session['stop_feedback']={
                    'reason':message, 'ball_age_s':stamp-self.last_seen,
                    'frame_age_s':stamp-self.last_frame,
                    'pose_age_s':stamp-self.last_reply_at,
                    'during_task':bool(getattr(self,'filming',False))}
            result = super().park(message)
            self.save_result(self.status.get())
            if hasattr(self, "tour_window"):
                self.tour_window.title(f"{controller_module.DEMO_VARIANT} · 已停止")
            return result

        def tick(self):
            """先处理相机和串口，再检查演示的启动超时和进度。"""
            if not self.active:
                self.goal = controller_module.CENTER.copy()
            super().tick()
            now = monotonic()
            if self.point_armed and now - self.armed_at > 4:
                self.park("启动超时，已回平")
            if self.active:
                self.tick_route(now)
            elif self.session is not None:
                self.save_result(self.status.get())
                self.tour_window.title(f"{controller_module.DEMO_VARIANT} · 已停止")

        def tick_route(self, now):
            """正式轨迹演示，监测反馈和进度，走完后保持板心。"""
            ball_timed_out = now - self.last_seen > .30
            serial_timed_out = now - self.last_reply_at > .45
            if ball_timed_out or serial_timed_out:
                reasons = []
                if ball_timed_out:
                    reasons.append("相机帧超时" if now - self.last_frame > .30 else "球位识别超时")
                if serial_timed_out:
                    reasons.append("串口反馈超时")
                self.park(" / ".join(reasons) + "，已停控")
                return

            if self.ball is not None:
                if self.stuck_origin is None or controller_module.np.linalg.norm(self.ball - self.stuck_origin) > 1.5:
                    self.stuck_origin = self.ball.copy()
                    self.stuck_since = now
                if now - self.stuck_since >= 3 and controller_module.np.linalg.norm(self.ball - self.goal) > 25:
                    self.park("球远离目标且无位移 · 已停止")
                    return

            # 根据准星走过的路线时间判断进度。点选模式允许继续接收目标。
            elapsed = self.path_clock.u
            if scope['STAGE'] == 'click' and not self.plan.finish and not self.session.get('abort'):
                hint = '移动中' if elapsed < self.plan.end else '点方框内任一位置'
                self.tour_window.title(f'点选定点 · {hint} · F6 回中接圆 · Esc 停止')
                return
            if elapsed >= controller_module.draw_path.START + controller_module.DRAW_PERIOD + controller_module.draw_path.TAIL and self.filming:
                self.filming = False
                self.session["bright_frames"] = controller_module.RECOVERED - self.bright_start
                snapshot(output, self.session, controller_module.CSV_FIELDS, self.rows)

            if elapsed < self.plan.start:
                self.tour_index = 0
            elif elapsed < self.plan.end:
                self.tour_index = 1
            elif elapsed < 2 + self.plan.period:
                self.tour_index = 2
            else:
                self.tour_index = 3
            stage = ("到起点", "跟线", "回中", "板心保持")[self.tour_index]
            label = '手绘' if scope['STAGE'] == 'u' else routes.names[scope['STAGE']]
            self.tour_window.title(f"联测 {label} · {stage} · 准星速率 {self.path_clock.rate:.0%} · Esc 停止")

        def close(self):
            if self.active or self.point_armed:
                self.park("关闭窗口，已回平")
            elif self.session is not None:
                self.save_result(self.status.get())
            web = getattr(self, 'web_console', None)
            if web is not None:
                web.close()
            super().close()

    return BenchDemo
