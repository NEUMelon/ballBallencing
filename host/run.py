"""Windows point-control console using one of the three tested controller snapshots."""
import argparse
import routes
STAGE="point"
STROKE=None
import csv
from datetime import datetime
import json
from pathlib import Path
import sys
from time import monotonic
from uuid import uuid4

from metrics import summarize


ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("version", choices=("A", "B", "C"), type=str.upper)
    parser.add_argument("--sample", choices=("wave","roof","leaf","line","arch"))
    timing = parser.add_mutually_exclusive_group()
    timing.add_argument("--demo", action="store_true", help="run until stopped")
    timing.add_argument("--tour", action="store_true", help="B: four quadrant visits, returning to center each time")
    timing.add_argument("--draw-once", action="store_true", help="B: follow a stroke once and return to centre")
    timing.add_argument("--left-return", action="store_true", help="B: lower left then center, 35 seconds each")
    timing.add_argument("--settled-left", action="store_true", help="B: wait for a stationary lower-left start before returning")
    timing.add_argument("--direct-left", action="store_true", help="B: place the ball at lower left, return to center at low starting speed")
    timing.add_argument("--paired-left", action="store_true", help="alternate bottom-recovery and home at a matched lower-left start")
    timing.add_argument("--upper-left-pair", action="store_true", help="alternate two upper-left tilt estimates, returning to center each time")
    timing.add_argument("--matched-upper", action="store_true", help="adjusted upper left first, then control from the same marked start")
    parser.add_argument("--resume-upper", type=Path, help="resume an upper-left pair from its completed first trial JSON")
    timing.add_argument("--seconds", type=int, choices=(35, 60), default=35, help="timed trial length")
    parser.add_argument("--check", action="store_true", help="verify imports without opening devices")
    parser.add_argument("--clip", type=int, choices=range(1,6))
    parser.add_argument("--retune", action="store_true")
    parser.add_argument("--record", action="store_true", help="opt in to saving camera frames")
    parser.add_argument("--defense", action="store_true", help="open the four-mode presentation console")
    parser.add_argument("--web", action="store_true", help="serve the presentation console in a local browser")
    trial = parser.add_mutually_exclusive_group()
    trial.add_argument("--right-once", action="store_true", help="fade approach assistance after first entering 5 mm")
    trial.add_argument("--right-gated", action="store_true", help="fade only during slow motion inside 5 mm")
    trial.add_argument("--right-brake", action="store_true", help="ordinary B with extra damping approaching lower right from above")
    trial.add_argument("--right-through", action="store_true", help="retain right-target damping past the target line while moving down")
    trial.add_argument("--x4", action="store_true", help="B only: test 4 degree X load compensation")
    trial.add_argument("--local", action="store_true", help="B only: lower-left preload and slower bias adaptation")
    trial.add_argument("--quiet", action="store_true", help="B-local with reduced stall trim near rest")
    trial.add_argument("--soft-trim", action="store_true", help="ordinary B with slower stall trim near rest")
    trial.add_argument("--center-bias", action="store_true", help="B-soft-trim with extended bias learning near the board center")
    trial.add_argument("--lower-guard", action="store_true", help="B-soft-trim with inward tilt near the lower right edge")
    trial.add_argument("--return-lead", action="store_true", help="lower guard with gradual unloading and center bias")
    trial.add_argument("--return-seed", action="store_true", help="return-lead with local preload on distant starts")
    trial.add_argument("--return-xy", action="store_true", help="return-seed with horizontal unloading in lower right")
    trial.add_argument("--return-rest", action="store_true", help="return-xy with reduced new integral effort near rest")
    trial.add_argument("--rim", action="store_true", help="return-rest with four-edge braking and quadrant compensation")
    trial.add_argument("--balance", action="store_true", help="rim with local holding-tilt estimates for the two right targets")
    trial.add_argument("--early-bottom", action="store_true", help="balance with earlier lower-edge braking")
    trial.add_argument("--bottom-recovery", action="store_true", help="early bottom braking with inward target recovery")
    trial.add_argument("--recovery-home", action="store_true", help="bottom recovery with B-home center compensation")
    trial.add_argument("--corner-hold", action="store_true", help="recovery-home with local tilt estimates for three corners")
    trial.add_argument("--tuned", action="store_true", help="corner hold with the tested upper-left correction")
    trial.add_argument("--precise", action="store_true", help="point control with shorter velocity fit and unified load correction")
    trial.add_argument("--home", action="store_true", help="balance with speed-dependent bias learning near the board center")
    trial.add_argument("--approach", action="store_true", help="B-local with gradual preload from above")
    trial.add_argument("--lateral", action="store_true", help="B-approach with lateral return assistance")
    parser.add_argument("--seed-y", type=float, help="B-lateral only: local Y preload in degrees")
    parser.add_argument("--early", action="store_true", help="add 0.20 s board-Y lookahead to --lateral --seed-y 0")
    parser.add_argument("--seed-x", type=float, help="B-lateral only: local X preload in degrees")
    parser.add_argument("--right-seed", action="store_true", help="use half the median final right-side bias with --right-through")
    args = parser.parse_args()
    if args.web:
        args.defense = True
    if args.defense and not args.draw_once:
        parser.error("--defense requires --draw-once")
    if args.draw_once and not (args.tuned or args.precise):
        parser.error("--draw-once requires --tuned or --precise")
    args.upper_left_pair = args.upper_left_pair or args.matched_upper
    if args.upper_left_pair and not args.corner_hold:
        parser.error("--upper-left-pair requires --corner-hold")
    if args.resume_upper and not args.upper_left_pair:
        parser.error("--resume-upper requires --upper-left-pair")
    if args.paired_left and not args.bottom_recovery:
        parser.error("--paired-left requires --bottom-recovery")
    args.direct_left = args.direct_left or args.paired_left
    marked_start = args.direct_left or args.matched_upper
    args.left_return = args.left_return or args.settled_left
    args.tour = args.tour or args.left_return or args.direct_left or args.upper_left_pair
    if args.tour and args.version != "B":
        parser.error("--tour requires B")
    args.corner_hold = args.corner_hold or args.tuned or args.precise
    args.recovery_home = args.recovery_home or args.corner_hold
    args.bottom_recovery = args.bottom_recovery or args.recovery_home
    args.home = args.home or args.recovery_home
    args.early_bottom = args.early_bottom or args.bottom_recovery
    args.balance = args.balance or args.home or args.early_bottom
    args.rim = args.rim or args.balance
    args.return_rest = args.return_rest or args.rim
    args.return_xy = args.return_xy or args.return_rest
    args.return_seed = args.return_seed or args.return_xy
    args.return_lead = args.return_lead or args.return_seed
    args.lower_guard = args.lower_guard or args.return_lead
    args.center_bias = args.center_bias or args.return_lead
    args.soft_trim = args.soft_trim or args.center_bias or args.lower_guard
    if args.right_seed and not args.right_through:
        parser.error("--right-seed requires --right-through")
    args.right_once = args.right_once or args.right_gated
    args.right_through = args.right_through or args.right_once
    args.right_brake = args.right_brake or args.right_through
    if args.seed_x is not None and (not args.lateral or not -3 <= args.seed_x <= 3):
        parser.error("--seed-x requires --lateral and a value within [-3, 3]")
    if args.early and (not args.lateral or args.seed_y != 0):
        parser.error("--early requires --lateral --seed-y 0")
    if args.seed_y is not None and (not args.lateral or not -1 <= args.seed_y <= 1):
        parser.error("--seed-y requires --lateral and a value within [-1, 1]")
    args.approach = args.approach or args.lateral
    args.local = args.local or args.quiet or args.approach
    if (args.x4 or args.local or args.right_brake or args.soft_trim) and args.version != "B":
        parser.error("trial options require B")
    variant = "B-local" if args.local else ("B-X4" if args.x4 else args.version)
    if args.quiet:
        variant = "B-quiet"
    if args.approach:
        variant = "B-approach"
    if args.lateral:
        variant = "B-lateral"
        if args.seed_y is not None:
            variant += f"-Y{args.seed_y:+g}"
        if args.early:
            variant += "-early"
        if args.seed_x is not None:
            variant += f"-X{args.seed_x:+g}"
    sys.path[:0] = [str(ROOT / args.version), str(ROOT / "shared")]
    import seniorx52_demo as ui
    if args.soft_trim:
        variant = "B-soft-trim"
        ui.SOFT_TRIM = True
    if args.center_bias:
        variant = "B-center-bias"
        ui.CENTER_BIAS = True
    if args.lower_guard:
        variant = "B-lower-guard"
        ui.LOWER_GUARD = True
        ui.CSV_FIELDS += ("lower_guard_deg",)
    if args.return_lead:
        variant = "B-return-lead"
        ui.RETURN_LEAD = True
    if args.return_seed:
        variant = "B-return-seed"
        ui.RETURN_SEED = True
    if args.return_xy:
        variant = "B-return-xy"
        ui.RETURN_XY = True
    if args.return_rest:
        variant = "B-return-rest"
        ui.RETURN_REST = True
    if args.rim:
        variant = "B-rim"
        ui.RIM_GUARD = True
        ui.CSV_FIELDS += ("rim_x_deg", "rim_y_deg")
    if args.balance:
        variant = "B-balance"
        ui.RIGHT_BALANCE = True
        ui.CSV_FIELDS += ("velocity_x_mm_s", "velocity_y_mm_s", "velocity_age_s")
        if not args.bottom_recovery:
            ui.CSV_FIELDS += ("sparse_fit",)
    if args.early_bottom:
        variant = "B-early-bottom"
        ui.EARLY_BOTTOM = True
    if args.bottom_recovery:
        variant = "B-bottom-recovery"
        ui.BOTTOM_RECOVERY = True
    if args.home:
        variant = "B-recovery-home-v2" if args.recovery_home else "B-home"
        ui.HOME_RETURN = True
    if args.corner_hold:
        variant = "B-corner-hold"
        ui.CORNER_HOLD = True
    if args.tuned:
        variant = "B-tuned"
        ui.CORNER_TILTS[(-1,-1)] = tuple(ui.np.asarray(ui.CORNER_TILTS[(-1,-1)]) - .75 * ui.VERTICAL_PAIR)
    if args.precise:
        variant = "B-precise"
        ui.PRECISE_POINT = True
        ui.CORNER_TILTS.update({(-1,1):(-2.70,-.45),(-1,-1):(1.,-1.30),(1,-1):(.45,1.20)})
        ui.RIGHT_EQUILIBRIUM[1] = (-2.30,1.)
        ui.HOME_TILT = ui.np.array([-.90,0.])
    if args.right_brake:
        variant = "B-right-through" if args.right_through else "B-right-brake"
        ui.RIGHT_BRAKE = True
        ui.BRAKE_THROUGH = args.right_through
        if args.right_seed or args.right_once:
            variant += "-seed"
            ui.RIGHT_SEED[:] = [-1.43, 1.06]
        if args.right_once:
            variant = "B-right-once"
            ui.RIGHT_ONCE = True
            if args.right_gated:
                variant = "B-right-gated"
                ui.RIGHT_GATED = True
            ui.CSV_FIELDS += ("approach_weight", "transient_x_deg", "transient_y_deg")
    if args.x4:
        ui.POINT_LOAD_LIMIT[0] = 4.0
    if args.local:
        ui.LOCAL_LOAD = True
        ui.QUIET_TRIM = args.quiet
        ui.APPROACH_BLEND = args.approach
        ui.LATERAL_DRIVE = args.lateral
        ui.EARLY_Y_S = .20 if args.early else 0.
        if args.seed_x is not None:
            ui.LOCAL_SEED[0] = args.seed_x
        if args.seed_y is not None:
            ui.LOCAL_SEED[1] = args.seed_y

    ui.PREVIEW_CORNERS = ui.np.float32([(397/1863, 95/1051), (1278/1863, 37/1051),
                                        (1339/1863, 922/1051), (450/1863, 975/1051)])
    if args.tour or args.rim:
        # Last measured fractions, session f29f10ab. Verify against the live board.
        ui.PREVIEW_CORNERS = ui.np.float32([
            (.207708776, .119999997), (.672376871, .019047620),
            (.726980746, .857142866), (.256959319, .940952361)])
    if args.balance:
        setup = routes.config("point-calibration")
        ui.PREVIEW_CORNERS = ui.np.float32(setup["corners_normalized"])
        ui.DEFAULT_LEVEL = tuple(setup["level"])
    if args.upper_left_pair:
        upper_mode = "matched-upper" if args.matched_upper else "upper-left-pair"
        first_version, second_version = ("B-corner-hold", "B-upper-left")
        if args.matched_upper:
            first_version, second_version = second_version, first_version
        variant = first_version
        if args.resume_upper:
            first = json.loads(args.resume_upper.read_text(encoding="utf8"))
            if (first.get("version") != first_version or first.get("run_mode") != upper_mode
                    or first.get("end_message") != "左上往返结束，已回平"):
                parser.error("expected the completed first trial of this upper-left pair")
            ui.PREVIEW_CORNERS = ui.np.float32(first["corners_normalized"])
            ui.DEFAULT_LEVEL = tuple(first["level"])
            variant = second_version
    if args.clip or args.retune:
        if not (args.precise and args.tour):
            parser.error("requires B --precise --tour")
        from film import Recorder, seeds, clip_action, snapshot, three_seeds
        if args.clip == 5:
            ui.POINT_P_SCALE = 2.20
        if args.retune:
            variant += "-bench"
    if args.check:
        print("OK", variant, ui.__file__)
        return

    output = ROOT / "results"
    output.mkdir(exist_ok=True)
    mode = "tour" if args.tour else ("demo" if args.demo else f"{args.seconds}s")
    if args.draw_once:
        mode = "draw"
    route = [(68.22, 68.16), (0, 0), (-68, 68), (0, 0), (-68, -68), (0, 0), (68, -68), (0, 0)]
    labels = ("右下", "板心", "左下", "板心", "左上", "板心", "右上", "板心")
    route_name = "手绘" if args.draw_once else "四象限往返"
    final_seconds = 60
    if args.upper_left_pair:
        mode = upper_mode
        route_name = "左上往返"
        route, labels = route[4:6], labels[4:6]
        final_seconds = 35
        pair_id = uuid4().hex[:8]
        original_tilt = ui.CORNER_TILTS[(-1,-1)]
        adjusted_tilt = tuple(ui.np.asarray(original_tilt) - .75 * ui.VERTICAL_PAIR)
        tilts = {"B-corner-hold": original_tilt, "B-upper-left": adjusted_tilt}
        ui.CORNER_TILTS[(-1,-1)] = tilts[variant]
        if args.resume_upper:
            pair_id = first["pair_id"]
        if args.matched_upper:
            reference = ui.CENTER + [-21.44, 5.35]
            start_point = ui.CENTER + first["start_position"] if args.resume_upper else reference.copy()
            start_radius, start_speed = 8., 2.
    if args.left_return:
        mode = "left-return"
        route, labels = route[2:4], labels[2:4]
        route_name = "左下往返"
        final_seconds = 35
        if args.settled_left:
            mode = "settled-left"
            route_name = "左下停稳后回中"
    if args.direct_left:
        mode = "direct-left"
        route_name = "左下直接回中"
        start_point = ui.CENTER + route[2]
        start_radius, start_speed = 25., 1.
        if args.paired_left:
            mode = "paired-left"
            route_name = "同起点回中"
            reference = ui.CENTER + [-88.5, 69.9]
            start_point = reference.copy()
            pair_id = uuid4().hex[:8]
        route, labels = route[3:4], labels[3:4]
        final_seconds = 35
    if args.clip:
        full_route, full_labels = route, labels
        i = 0 if args.clip==5 else 2*(args.clip-1)
        route, labels = route[i:i+2], labels[i:i+2]
        route_name = labels[0]+"往返短演示"
        mode = "clip"+str(args.clip)
        if args.clip == 5:
            route = [(68,68),(-45,16),(0,0)]
            labels = ("右下","左侧","板心")
            route_name = "三点演示"
    last_phase = len(route) - 1
    duration = 29

    def load_profile(points=None):
        nonlocal route,labels,three_seeds,duration
        if args.draw_once:
            c,plan=routes.build(STAGE,STROKE)
            bounds=dict(speed=(20,39),p=(2,4.5),d=(.85,1.6),i=(0,.042),
                        feed=(.6,1.65),accel=(0,1.6),mix=(0,1),fit=(.055,.12))
            offset=ui.np.array(c['offset'])
            matrix=ui.np.array(c['map'])
            if not (0<=c.get("normal",0)<=.1 and 0<=c.get("govern",0)<=1.6 and 0<=c.get("couple",.55)<=1 and
                    0<=c.get("relax",0)<=.6 and all(lo<=c[k]<=hi for k,(lo,hi) in bounds.items()) and
                    c.get('rolling') is True and isinstance(c.get('signed',False),bool)
                    and 0<=c.get('coast',.12)<=.22
                    and 0<=c.get("lead",0)<=.16 and .10<=c.get("filter",.22)<=.48
                    and 0<=c.get("predict",0)<=.23 and isinstance(c.get("flip",False),bool)
                    and offset.shape==(2,) and matrix.shape==(2,2)
                    and abs(offset).max()<=2 and abs(matrix).max()<=1.35):
                raise ValueError("invalid draw profile")

            ui.DRAW_PERIOD=0 if plan is None else plan.period
            ui.POINT_P_SCALE,ui.POINT_D_SCALE,ui.POINT_I_RATE=c["p"],c["d"],c["i"]
            ui.DRAW_LEVEL_OFFSET,ui.DRAW_TILT_MAP=offset,matrix
            ui.FEED,ui.ACCEL,ui.FIT_SPAN=c["feed"],c["accel"],c["fit"]
            ui.POINT_AXES=ui.np.linalg.inv((1-c['mix'])*ui.point_response+c['mix']*ui.np.array([[-7.7,-32.46],[35.77,-5.8]]))
            ui.POINT_AXES/=ui.np.linalg.norm(ui.POINT_AXES,axis=1,keepdims=True)
            ui.DRAW_CFG=c
            return plan
        profile = ROOT/"profile.json"
        if args.clip != 5 or not profile.exists():
            return
        c=json.loads(profile.read_text(encoding="utf-8-sig"))
        goals=ui.np.asarray(c["goals"],float)
        tilts=ui.np.asarray(c["tilts"],float)
        if not (goals.shape==tilts.shape==(3,2) and abs(goals).max()<=68
                and (goals[-1]==0).all() and abs(tilts).max()<=3.3
                and 1.8<=c["p"]<=4 and .75<=c["d"]<=1.65
                and 0<=c["i"]<=.04 and 29<=c["seconds"]<=75 and len(c['labels'])==3):
            raise ValueError("invalid profile")
        route,labels,three_seeds,duration=c["goals"],c["labels"],c["tilts"],c["seconds"]
        ui.POINT_P_SCALE,ui.POINT_D_SCALE,ui.POINT_I_RATE=c["p"],c["d"],c["i"]
        ui.POINT_MAX_ROLL_SPEED=float(ui.np.clip(c.get("speed",40),25,45))
        ui.EXTRA_SCALE=float(ui.np.clip(c.get("extra",.35),0,1))
        ui.NEAR_D=float(ui.np.clip(c.get("near_d",1),.45,1.1))
        ui.FIT_SPAN=float(ui.np.clip(c.get("fit",.085),.055,.12))
        ui.FINE_GAIN=float(ui.np.clip(c.get("fine",0),0,1.6))
        ui.AXIS_MIX=float(ui.np.clip(c.get("mix",0),0,1))
        ui.QUIET=float(ui.np.clip(c.get("quiet",0),0,.95))
        ui.ADAPT=float(ui.np.clip(c.get("adapt",0),0,1.))
        measured=ui.np.array([[-7.7,-32.46],[35.77,-5.80]])
        mat=(1-ui.AXIS_MIX)*ui.point_response+ui.AXIS_MIX*measured
        ui.POINT_AXES=ui.np.linalg.inv(mat)
        ui.POINT_AXES/=ui.np.linalg.norm(ui.POINT_AXES,axis=1,keepdims=True)
    if args.draw_once:
        from film import snapshot
        ui.CSV_FIELDS+=('path_time_s','path_rate')
        load_profile()
    if args.clip==5:
        load_profile()

    class BenchDemo(ui.Demo):
        stroke_mode = args.draw_once

        def build_ui(self):
            if args.defense:
                from defense_ui import Console
                self.defense_panel = Console(self, ui)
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
            self.goal = ui.np.array([86.7698974609375, 138.28077697753906])
            if args.local:
                self.goal = ui.LOCAL_TARGET.copy()
            if args.right_brake:
                self.goal = ui.RIGHT_TARGET.copy()
            self.kd.set(.55)
            if args.clip == 5:
                root.bind("<F5>", lambda e:self.retake())
            if args.clip and args.clip != 5:
                for k in range(1,5):
                    root.bind(f"<F{k}>", lambda e,k=k:self.choose_clip(k))
            root.title(f"定点平衡 · {variant} 版 · " + ("持续演示" if args.demo else f"{args.seconds} 秒定点测试"))
            if args.draw_once:
                self.tour_window=root
                root.bind("<F5>", lambda e:self.retake())
                self.mode.set(ui.PATH)
                self.path=list(ui.CENTER+routes.build(STAGE)[1].raw)
                if args.sample:self.path=list(ui.CENTER+ui.np.array(ui.draw_path.example(args.sample)))
                self.goal = ui.CENTER.copy()
                root.title(f"四项联测 · 等待启动 · 板心放球 · Esc 停止")
            if args.tour:
                self.goal = ui.CENTER + route[0]
                self.tour_window = root
                root.title(f"{variant} · {route_name} · 放球在板心后点击启动")
                if args.resume_upper:
                    self.kp.set(first["gain_p"])
                    self.kd.set(first["gain_d"])
                    root.title(f"左上往返 · 2/2 {variant} · 放球在板心附近后启动")
                if marked_start:
                    self.goal = start_point.copy()
                    root.title(f"{variant} · {route_name} · 放球在橙色十字，松手后点击启动")

        def set_clicked_target(self, fraction):
            if args.tour and (self.active or self.point_armed):
                return
            super().set_clicked_target(fraction)

        def aim(self, pos, finish=False):
            now=monotonic()
            if (STAGE!='click' or not self.active or self.session.get('abort') or self.ball is None
                    or self.point_reacquiring or now-self.last_seen>.15 or now-self.last_reply_at>.2
                    or not self.plan.move(self.path_clock.u,pos)):
                self.status.set('等待本段到位后再点，目标须在方框内')
                return False
            self.plan.finish=finish
            self.rest=None
            ui.DRAW_PERIOD=self.plan.period
            self.path=list(ui.CENTER+self.plan.guide[::3])
            self.session['clicks']=self.plan.events.copy()
            self.session['stroke']=dict(self.plan.meta(),start=0.)
            return True

        def click(self,event):
            if STAGE=='click' and self.active and self.picking is None and self.display_rect is not None:
                l,t,w,h=self.display_rect
                px=ui.np.array([(event.x-l)/w,(event.y-t)/h])*self.frame_size
                self.aim(ui.camera_to_board([px],self.warp)[0]-ui.CENTER)
            else:
                super().click(event)

        def choose_clip(self,k):
            nonlocal route, labels, route_name, mode
            if self.active or self.point_armed or not args.clip or args.clip==5 or k not in range(1,5):
                return
            args.clip = k
            i = 2*(k-1)
            route,labels = full_route[i:i+2], full_labels[i:i+2]
            route_name = labels[0]+"往返短演示"
            mode = "clip"+str(k)
            self.goal = ui.CENTER + route[0]
            self.tour_window.title(f"{variant} · {route_name} · 放球在板心后点击启动")

        def retake(self):
            global STROKE
            now=monotonic()
            if (not (args.draw_once or args.clip==5) or not self.active or self.filming or self.session.get("abort") or self.ball is None
                or (not args.draw_once and self.tour_index!=last_phase) or self.point_reacquiring or not self.link
                or now-self.last_seen>.15 or now-self.last_reply_at>.20
                or now-self.last_velocity_at>.15 or ui.np.linalg.norm(self.ball-ui.CENTER)>9
                or ui.np.linalg.norm(self.velocity)>9 or self.level!=tuple(ui.DEFAULT_LEVEL)):
                return False
            try:
                if STAGE=='u' and self.redrawn and len(self.path)>1:
                    STROKE=ui.np.asarray(self.path)-ui.CENTER
                self.plan=load_profile()
            except (ValueError, KeyError, OSError, TypeError) as err:
                self.status.set(f"参数无效，仍保持原目标 · {err}")
                return False
            carry=self.point_load_bias.copy()+self.point_trim
            snapshot(output,self.session,ui.CSV_FIELDS,self.rows,full=True)
            self.session=None
            self.goal=ui.CENTER.copy() if args.draw_once else ui.CENTER+route[0]
            self.begin_control(self.last_seen)
            if args.draw_once:
                self.carry_offset=ui.np.clip(carry-ui.DRAW_LEVEL_OFFSET,-3.,3.)
                self.point_load_bias.fill(0.)
                self.carry_level=True
                self.session['carry_deg']=self.carry_offset.tolist()
                self.session['carry_fade_s']=3.
            return True

        def start(self):
            if (args.clip==5 or args.draw_once) and not self.active:
                if self.point_armed:return
                try:
                    self.plan=load_profile(ui.np.asarray(self.path).reshape(-1,2)-ui.CENTER)
                except (ValueError,KeyError,OSError,TypeError) as err:
                    self.status.set(str(err))
                    return
            if args.draw_once:
                if self.active:return
                if (self.mode.get() != ui.PATH or self.ball is None
                        or monotonic() - self.last_seen > .20
                        or ui.np.linalg.norm(self.ball-ui.CENTER) > 35):
                    self.status.set("请选择手绘，把球轻放在板心附近再启动")
                    return
                self.goal = ui.CENTER.copy()
                self.armed_at = monotonic()
            elif marked_start:
                if self.mode.get() != ui.POINT:
                    self.status.set("请选择定点模式")
                    return
                if self.ball is None or monotonic() - self.last_seen > .20:
                    self.status.set("未识别到白球，请确认绿圈跟住球")
                    return
                distance = ui.np.linalg.norm(self.ball - start_point)
                if distance > start_radius:
                    self.status.set(f"球距起点 {distance:.1f} mm，请移到 {start_radius:g} mm 内")
                    return
                self.armed_at = monotonic()
            elif args.tour:
                if (self.mode.get() != ui.POINT or self.ball is None
                        or monotonic() - self.last_seen > .20
                        or ui.np.linalg.norm(self.ball - ui.CENTER) > 35):
                    self.status.set("请选择定点，把球放在板心附近再启动")
                    return
                self.goal = ui.CENTER + route[0]
                self.armed_at = monotonic()
            super().start()

        def tour_phase(self, n, now):
            if sys.platform == "win32":
                import ctypes
                ctypes.windll.kernel32.SetThreadExecutionState(3)
            if args.settled_left and n == 0:
                self.settled_since = None
                self.checked_frame = None
                self.session["settle"] = dict(radius_mm=5, speed_mm_s=1, hold_s=2,
                    earliest_s=35, timeout_s=90, fit_window_s=.45, longest_s=0)
            self.tour_index = n
            self.tour_time = now
            self.goal = ui.CENTER + route[n]
            self.setpoint = self.goal.copy()
            self.point_holding = False
            self.handoff.enabled = False
            self.point_trim.fill(0)
            self.point_load_bias[:] = ui.point_seed(self.goal, self.ball)
            if args.retune:
                table = three_seeds if args.clip==5 else (seeds[2*args.clip-2:2*args.clip] if args.clip else seeds)
                self.point_load_bias[:] = table[n]
                self.session["phase_seeds_deg"] = table
            if args.clip:
                if n == 0:
                    self.filming = True
                    self.session.update(labels=list(labels),max_duration=duration,record=args.record,
                        speed=ui.POINT_MAX_ROLL_SPEED,extra=ui.EXTRA_SCALE,near_d=ui.NEAR_D,
                        fine=ui.FINE_GAIN,axis_mix=getattr(ui,"AXIS_MIX",0),phase_rule="flex3",
                        point_axes=ui.POINT_AXES.tolist(),quiet=ui.QUIET,adapt=ui.ADAPT)
                    self.session["file"] = f"{variant}-{mode}-{uuid4().hex[:8]}"
                    if args.record:
                        self.rec = Recorder(output / self.session["file"], self.corners)
                self.near_since = self.previous = None
                self.held = 0.
                self.stuck_origin = None
            self.session.setdefault("batch_phases", []).append(dict(n=n, row=len(self.rows),
                goal=list(route[n]), modified=bool(args.return_lead)))
            label = labels[n]
            self.status.set(f"第 {n+1}/{len(route)} 段 · 正在前往{label}")
            self.tour_window.title(f"{variant} · {n+1}/{len(route)} {label} · Esc 停止")

        def display(self, frame):
            if args.clip and self.active and self.rows:
                r = self.rows[-1]
                t = r[0]
                distance = ui.np.linalg.norm(self.ball-self.goal) if self.ball is not None else float("inf")
                if self.previous is None or t-self.previous >= .20 or distance > 5:
                    self.near_since = None
                if distance <= 5 and self.near_since is None:
                    self.near_since = t
                self.previous = t
                self.held = 0. if self.near_since is None else t-self.near_since
                if self.filming:
                    self.tour_window.title(f"{labels[self.tour_index]} · 误差 {distance:.2f} mm · 圈内 {self.held:.1f} s · {t:.0f} s · Esc 停止")
                    if args.record:
                        self.rec.push(len(self.rows)-1,frame)
                else:
                    self.tour_window.title(f"本轮结束 · 板心保持中 · 误差 {distance:.1f} mm · 稳住后 F5 重测 · Esc 停止")
            web = getattr(self, 'web_console', None)
            if web is None:
                super().display(frame)
            else:
                web.submit_frame(frame)

        def begin_control(self, now):
            if self.session is not None:
                self.park("请先保存上一轮")
                return
            if args.draw_once and ui.np.linalg.norm(self.ball-ui.CENTER) > 35:
                self.park("球离开起点，请放回板心")
                return
            if args.draw_once and ui.np.linalg.norm(self.velocity)>20:
                self.status.set("等球减速后起步")
                return
            if marked_start:
                # Called on a fresh point-velocity fit. Recheck after arming.
                error = float(ui.np.linalg.norm(self.ball - start_point))
                speed = float(ui.np.linalg.norm(self.velocity))
                if (self.mode.get() != ui.POINT or now < self.armed_at
                        or now - self.armed_at >= 4 or error > start_radius or speed > start_speed):
                    self.status.set(f"等待低速起步 · 起点偏差 {error:.1f} mm · 球速 {speed:.1f} mm/s")
                    return
                self.goal = ui.CENTER + route[0]
            self.rows.clear()
            self.session = dict(version=variant, run_mode=mode,
                                started_local=datetime.now().astimezone().isoformat(),
                                goal_from_center=(self.goal - ui.CENTER).tolist(),
                                start_velocity_mm_s=float(ui.np.linalg.norm(self.velocity)),
                                start_position=(self.ball - ui.CENTER).tolist(), level=list(self.level),
                                corners_normalized=self.corners.tolist(), port=self.link.port,
                                gain_p=self.kp.get(), gain_d=self.kd.get())
            if args.right_brake:
                self.session["right_seed_xy_deg"] = ui.RIGHT_SEED.tolist()
                if args.right_once:
                    self.session["handoff"] = dict(radius_mm=5, fade_s=ui.RIGHT_FADE_S, shape="smoothstep")
                    if args.right_gated:
                        self.session["handoff"].update(speed_limit_mm_s=5, max_trend_age_s=.1)
                self.session["right_brake"] = dict(above_mm=[-45,-30,35,55] if args.right_through else [0,9,35,55], lateral_mm=[35,60],
                    target_radius_mm=10, min_down_mm_s=15, gain_deg_per_mm_s=.045, max_deg=1.6)
            if args.version == "B":
                self.session["load_limit_xy_deg"] = ui.POINT_LOAD_LIMIT.tolist()
                if args.balance and not args.bottom_recovery:
                    self.session["velocity_fit"] = dict(min_frames=4, min_span_s=.14,
                        max_span_s=.18, fallback_after_s=.25, fallback_min_frames=3,
                        fallback_max_span_s=.30, stale_stop_s=.30)
                if args.corner_hold:
                    self.session["corner_override"] = dict(
                        tilts_deg={str(k):v for k,v in ui.CORNER_TILTS.items()},
                        radius_mm=[10,25], lower_left_x_limit_deg=4,
                        pause_range_mm=[4.75,6.75], integral_multiplier=.55)
            if args.soft_trim:
                if args.early_bottom:
                    self.session["bottom_override"] = dict(
                        full_advance_clearance_mm=[ui.BOTTOM_RIM_START, ui.BOTTOM_RIM_START - 25],
                        advance_speed_mm_s=[0,20], advance_distance_mm=[45,40],
                        brake_margin_mm=ui.BOTTOM_BRAKE_MARGIN, release_inward_mm_s=25)
                if args.bottom_recovery:
                    self.session["velocity_fit"] = dict(fallback_min_frames=3,
                        min_span_s=.14, max_span_s=.30, stale_stop_s=.30)
                    self.session["bottom_override"].update(
                        pull_ramp_mm=[45,30], max_pull_deg=ui.BOTTOM_PULL_MAX,
                        resume_inward_goal_mm=25, resume_max_down_mm_s=5)
                self.session["stall_trim_scale"] = dict(minimum=.2, distance_mm=[3.5, 5], speed_mm_s=[2, 5])
            if args.return_lead:
                if args.rim:
                    if args.home:
                        self.session["home"] = dict(preload_deg=ui.HOME_TILT.tolist(),
                            radius_mm=[10,30], speed_mm_s=[4,16], moving_bias_multiplier=.15,
                            trim_error_range_mm=[6,15], near_trim_multiplier=.45)
                    if args.balance:
                        self.session["right_balance"] = dict(equilibrium=ui.RIGHT_EQUILIBRIUM,
                            radius_mm=[10,25], integral_multiplier=.55)
                    self.session["rim"] = dict(predicted_clearance_mm=[45,20], travel_cap_mm=60,
                        delay_s=ui.POINT_RESPONSE_TIME, deceleration_mm_s2=ui.POINT_BRAKING_ACCEL,
                        inward_floor_deg=3.5, unload_all_quadrants=True, rest_all_targets=True,
                        quadrant_seeds={str(k):v for k,v in ui.QUADRANT_SEEDS.items()})
                if args.return_rest:
                    self.session["return_rest"] = dict(near_mm=[4,6], slow_mm_s=[3,6],
                        center_range_mm=[35,50], lower_right_mm=[30,50])
                if args.return_xy:
                    self.session["return_x"] = dict(gain=ui.RETURN_X_GAIN, max_deg_s=1.2)
                if args.return_seed:
                    self.session["return_seed"] = dict(deg=ui.RETURN_START.tolist(), center_mm=[68,68],
                        range_mm=[10,25], min_start_distance_mm=70)
                self.session["return_lead"] = dict(gain=ui.RETURN_LEAD_GAIN, max_deg_s=1.6,
                    min_speed_mm_s=4., zone_mm=[30,50])
            if args.center_bias:
                self.session["center_bias"] = dict(min_range_mm=ui.CENTER_BIAS_RANGE_MM,
                    min_limit_deg=(ui.POINT_LOAD_LIMIT * ui.CENTER_BIAS_LIMIT_FRACTION).tolist())
            if args.lower_guard:
                self.session["lower_guard"] = dict(max_deg=ui.LOWER_GUARD_MAX,
                    right_mm=[10, 35], predicted_down_mm=[90, 115], prediction_s=.25,
                    max_prediction_mm=20, past_target_mm=12, release_speed_mm_s=25,
                    servo_direction=(-ui.VERTICAL_PAIR).tolist())
            if args.local:
                self.session["local_seed_xy_deg"] = ui.LOCAL_SEED.tolist()
                self.session["local_rate_factor"] = .25
                self.session["quiet_trim"] = args.quiet
                if args.approach:
                    self.session["approach_blend"] = dict(above_mm=[8, 35], factor=[1.0, .35])
                if args.lateral:
                    self.session["extra_vertical_lookahead_s"] = ui.EARLY_Y_S
                    self.session["lateral_assist"] = dict(range_mm=[6, 16, 45, 70], lookahead_s=.45,
                                                          gain_per_kp=.20, max_deg=1.2)
            if marked_start:
                self.session["direct_start"] = dict(point=(start_point-ui.CENTER).tolist(),
                    radius_mm=start_radius, speed_limit_mm_s=start_speed, error_mm=error,
                    velocity_xy_mm_s=self.velocity.tolist(),
                    samples=[[stamp-now, *(pos-ui.CENTER).tolist()] for stamp,pos in self.measurements])
                if args.paired_left:
                    self.session["pair_id"] = pair_id
            if args.upper_left_pair:
                self.session["pair_id"] = pair_id
            if args.draw_once:
                self.filming=True
                self.stuck_origin=None
                self.session.update(file="draw-"+uuid4().hex[:8],record=False,draw_profile=ui.DRAW_CFG)
                self.path=list(ui.CENTER+self.plan.raw)
                self.session["stroke"] = self.plan.meta()
                self.session["stage"]=STAGE
                self.bright_start=ui.RECOVERED
                self.session["vision"]="local two-threshold recovery v2"
            if args.precise:
                self.session["precision_override"] = dict(
                    p_scale=ui.POINT_P_SCALE, d_scale=ui.POINT_D_SCALE, integral_rate=ui.POINT_I_RATE,
                    bias_limit_deg=4.5, smoothing=.22, lookahead_s=.035, stall_trim=False)
                self.session["velocity_fit"] = dict(min_span_s=ui.FIT_SPAN,max_span_s=.22,stale_stop_s=.30)
            super().begin_control(now)
            if args.tour and self.active:
                self.tour_phase(0, now)

        def save_result(self, reason):
            nonlocal variant, start_point, start_radius, pair_id
            if self.session is None:
                return
            session = self.session
            if args.clip and hasattr(self,"rec"):
                self.rec.finish()
            if not self.rows:
                self.session = None
                return
            if "file" not in session:
                session["file"] = f"{variant}-{mode}-{datetime.now():%Y%m%d-%H%M%S}-{uuid4().hex[:8]}"
            stem = output / session["file"]
            session["end_message"] = reason
            try:
                with Path(str(stem) + ".csv").open("w", encoding="utf-8-sig", newline="") as out:
                    writer = csv.writer(out)
                    writer.writerow(ui.CSV_FIELDS)
                    writer.writerows(self.rows)
                session["metrics"] = summarize([dict(zip(ui.CSV_FIELDS, row)) for row in self.rows])
                Path(str(stem) + ".json").write_text(json.dumps(session, ensure_ascii=False, indent=2),
                                                      encoding="utf-8")
            except OSError as error:
                self.status.set(f"保存失败，请手动导出 CSV：{error}")
                return
            self.session = None
            self.status.set(f"{reason} · 已保存 {stem.name}")
            if args.upper_left_pair and reason == f"{route_name}结束，已回平":
                if variant == first_version:
                    variant = second_version
                    if args.matched_upper:
                        start_point = ui.CENTER + session["start_position"]
                else:
                    variant = first_version
                    if args.matched_upper:
                        start_point = reference.copy()
                    pair_id = uuid4().hex[:8]
                ui.CORNER_TILTS[(-1,-1)] = tilts[variant]
            if args.paired_left and reason == f"{route_name}结束，已回平":
                args.home = ui.HOME_RETURN = not args.home
                if args.home:
                    variant = "B-recovery-home-v2"
                    start_point = ui.CENTER + session["start_position"]
                    start_radius = 10.
                else:
                    variant = "B-bottom-recovery"
                    start_point = reference.copy()
                    start_radius = 25.
                    pair_id = uuid4().hex[:8]

        def park(self, message):
            if self.active and getattr(self,'session',None):
                stamp=monotonic()
                self.session['stop_feedback']={
                    'reason':message, 'ball_age_s':stamp-self.last_seen,
                    'frame_age_s':stamp-self.last_frame,
                    'pose_age_s':stamp-self.last_reply_at,
                    'during_task':bool(getattr(self,'filming',False))}
            result = super().park(message)
            self.save_result(self.status.get())
            if (args.tour or args.draw_once) and hasattr(self, "tour_window"):
                self.tour_window.title(f"{variant} · {route_name} · 已停止")
                if args.upper_left_pair and not args.matched_upper:
                    stage = "1/2 对照" if variant == "B-corner-hold" else "2/2 调整左上"
                    self.tour_window.title(f"{route_name} · {stage} · 放球在板心后启动")
            return result

        def wait_for_settle(self, now):
            rule = self.session["settle"]
            elapsed = now - self.tour_time
            if elapsed >= rule["timeout_s"]:
                self.park("左下等待停稳超时，已回平")
                return
            stamp = self.last_seen
            if self.ball is None or now - stamp >= .20:
                self.settled_since = None
                return
            if stamp == self.checked_frame:
                return
            if self.checked_frame is None or stamp - self.checked_frame >= .20:
                self.settled_since = None
            self.checked_frame = stamp
            recent = [(t-stamp, pos) for t, pos in self.measurements
                      if t >= self.tour_time and stamp-t <= rule["fit_window_s"]]
            if len(recent) < 4 or recent[0][0] > -.25:
                self.settled_since = None
                return
            times = ui.np.array([t for t, _ in recent])
            times -= times.mean()
            positions = ui.np.array([pos for _, pos in recent])
            speed = float(ui.np.linalg.norm(times @ positions / (times @ times)))
            error = float(ui.np.linalg.norm(self.ball - self.goal))
            if speed <= rule["speed_mm_s"] and error <= rule["radius_mm"]:
                if self.settled_since is None:
                    self.settled_since = stamp
            else:
                self.settled_since = None
            held = stamp-self.settled_since if self.settled_since is not None else 0
            rule["longest_s"] = max(held, rule["longest_s"])
            self.tour_window.title(f"左下 {elapsed:.0f}/90 秒 · 偏差 {error:.1f} mm · "
                                   f"速度 {speed:.1f} mm/s · 停稳 {held:.1f}/2 秒 · Esc 停止")
            if elapsed >= rule["earliest_s"] and held >= rule["hold_s"]:
                rule.update(switch_s=elapsed, held_s=held, error_mm=error, measured_speed_mm_s=speed)
                self.tour_phase(1, now)

        def tick(self):
            if args.draw_once and not self.active:
                self.goal = ui.CENTER.copy()
            if marked_start and not self.active:
                self.goal = start_point.copy()
            super().tick()
            now = monotonic()
            if marked_start and not self.active and not self.point_armed:
                hint = "轻放球在橙色十字附近"
                if self.mode.get() != ui.POINT:
                    hint = "请选择定点模式"
                elif self.picking is not None:
                    hint = "请完成四角标定"
                elif self.ball is not None and now-self.last_seen < .20:
                    distance = ui.np.linalg.norm(self.ball-start_point)
                    speed = ui.np.linalg.norm(self.velocity)
                    hint = "靠近十字" if distance > start_radius else (
                        "等待球停稳" if speed > start_speed else "可点击启动")
                    hint += f" · 距标记 {distance:.1f}/{start_radius:g} mm · 球速 {speed:.1f} mm/s"
                stage = ("2/2 B-home" if args.home else "1/2 原版") if args.paired_left else route_name
                if args.matched_upper:
                    stage = "1/2 调整左上" if variant == first_version else "2/2 左上对照"
                self.tour_window.title(f"{stage} · {hint}")
            if (args.tour or args.draw_once) and self.point_armed and now-self.armed_at > 4:
                self.park("启动超时，已回平")
            if args.tour and self.active:
                n = self.tour_index
                if (now-self.last_seen > .30 or now-self.last_reply_at > .45
                        or not ui.np.array_equal(self.goal, ui.CENTER + route[n])):
                    self.park("反馈中断或目标改变，已停止往返")
                elif args.clip:
                    elapsed = now-self.started
                    if self.ball is not None:
                        if self.stuck_origin is None or ui.np.linalg.norm(self.ball-self.stuck_origin)>1.5:
                            self.stuck_origin=self.ball.copy()
                            self.stuck_since=now
                        if now-self.stuck_since>=3 and ui.np.linalg.norm(self.goal-self.ball)>35:
                            self.tour_window.bell()
                            self.park("远离目标且无位移 · 已停止，请检查供电和球台")
                            return
                    action=clip_action(n,last_phase,elapsed,now-self.tour_time,self.held,self.filming,duration)
                    if action=="finish":
                        self.filming=False
                        self.session["clip_rows"]=len(self.rows)
                        if args.record:
                            self.rec.finish()
                        snapshot(output,self.session,ui.CSV_FIELDS,self.rows)
                        self.tour_window.bell()
                    elif action=="next":
                        self.tour_phase(n+1,now)
                elif args.settled_left and n == 0:
                    self.wait_for_settle(now)
                elif now-self.tour_time >= (final_seconds if n == last_phase else 35):
                    if n == last_phase:
                        self.park(f"{route_name}结束，已回平")
                    else:
                        self.tour_phase(n+1,now)
                elif n == last_phase and now-self.tour_time >= final_seconds - 10:
                    self.tour_window.title(f"{variant} · 即将停止 · 回平后请收球")
            elif args.draw_once and self.active:
                if now-self.last_seen > .30 or now-self.last_reply_at > .45:
                    reason=[]
                    if now-self.last_seen>.30:
                        reason.append("相机帧超时" if now-self.last_frame>.30 else "球位识别超时")
                    if now-self.last_reply_at>.45:reason.append("串口反馈超时")
                    self.park(" / ".join(reason)+"，已停控")
                else:
                    elapsed=now-self.started
                    if self.ball is not None:
                        if self.stuck_origin is None or ui.np.linalg.norm(self.ball-self.stuck_origin)>1.5:
                            self.stuck_origin=self.ball.copy()
                            self.stuck_since=now
                        if now-self.stuck_since>=3 and ui.np.linalg.norm(self.ball-self.goal)>25:
                            self.park("球远离目标且无位移 · 已停止")
                            return
                    elapsed=self.path_clock.u
                    if STAGE=='click' and not self.plan.finish and not self.session.get('abort'):
                        self.tour_window.title('点选定点 · '+('移动中' if elapsed<self.plan.end else '点方框内任一位置')+' · F6 回中接圆 · Esc 停止')
                        return
                    if elapsed>=ui.draw_path.START+ui.DRAW_PERIOD+ui.draw_path.TAIL and self.filming:
                        self.filming=False
                        self.session["bright_frames"]=ui.RECOVERED-self.bright_start
                        snapshot(output,self.session,ui.CSV_FIELDS,self.rows)
                    self.tour_index=0 if elapsed<self.plan.start else (1 if elapsed<self.plan.end else (2 if elapsed<2+self.plan.period else 3))
                    stage=["到起点","跟线","回中","板心保持"][self.tour_index]
                    label='手绘' if STAGE=='u' else routes.names[STAGE]
                    self.tour_window.title(f"联测 {label} · {stage} · 准星速率 {self.path_clock.rate:.0%} · Esc 停止")
            elif self.active and not args.demo and monotonic() - self.started >= args.seconds:
                self.park(f"{args.seconds} 秒结束，已回平")
            elif self.session is not None and not self.active:
                self.save_result(self.status.get())
                if (args.tour or args.draw_once) and hasattr(self,"tour_window"):
                    self.tour_window.title(f"{variant} · {route_name} · 已停止")

        def close(self):
            if self.active or self.point_armed:
                self.park("关闭窗口，已回平")
            elif self.session is not None:
                self.save_result(self.status.get())
            web = getattr(self, 'web_console', None)
            if web is not None:
                web.close()
            super().close()

    ui.cv2.setLogLevel(0)
    window = ui.tk.Tk()
    import bridge
    if not args.web:
        bridge.attach(ui,BenchDemo,window,globals())
        window.mainloop()
        return

    from web_console import WebConsole
    window.withdraw()
    web = WebConsole()
    try:
        app = bridge.attach(ui,BenchDemo,window,globals())
        app.web_console = web
        web.start(app, ui, globals())
        window.mainloop()
    finally:
        web.close()


if __name__ == "__main__":
    main()
