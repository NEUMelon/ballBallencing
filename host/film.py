"""保存演示轨迹、控制参数和误差摘要。"""

import copy
import csv
import json
import threading
from pathlib import Path

from metrics import summarize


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

def add_control_metadata(session, controller_module):
    """记录使用了哪些补偿和试验参数，以便对照后续日志。"""
    session["load_limit_xy_deg"] = controller_module.POINT_LOAD_LIMIT.tolist()
    session["corner_override"] = dict(
        tilts_deg={str(k):v for k,v in controller_module.CORNER_TILTS.items()},
        radius_mm=[10,25], lower_left_x_limit_deg=4,
        pause_range_mm=[4.75,6.75], integral_multiplier=.55)
    session["bottom_override"] = dict(
        full_advance_clearance_mm=[controller_module.BOTTOM_RIM_START, controller_module.BOTTOM_RIM_START - 25],
        advance_speed_mm_s=[0,20], advance_distance_mm=[45,40],
        brake_margin_mm=controller_module.BOTTOM_BRAKE_MARGIN, release_inward_mm_s=25)
    session["velocity_fit"] = dict(fallback_min_frames=3,
        min_span_s=.14, max_span_s=.30, stale_stop_s=.30)
    session["bottom_override"].update(
        pull_ramp_mm=[45,30], max_pull_deg=controller_module.BOTTOM_PULL_MAX,
        resume_inward_goal_mm=25, resume_max_down_mm_s=5)
    session["stall_trim_scale"] = dict(minimum=.2, distance_mm=[3.5, 5], speed_mm_s=[2, 5])
    session["home"] = dict(preload_deg=controller_module.HOME_TILT.tolist(),
        radius_mm=[10,30], speed_mm_s=[4,16], moving_bias_multiplier=.15,
        trim_error_range_mm=[6,15], near_trim_multiplier=.45)
    session["right_balance"] = dict(equilibrium=controller_module.RIGHT_EQUILIBRIUM,
        radius_mm=[10,25], integral_multiplier=.55)
    session["rim"] = dict(predicted_clearance_mm=[45,20], travel_cap_mm=60,
        delay_s=controller_module.POINT_RESPONSE_TIME, deceleration_mm_s2=controller_module.POINT_BRAKING_ACCEL,
        inward_floor_deg=3.5, unload_all_quadrants=True, rest_all_targets=True,
        quadrant_seeds={str(k):v for k,v in controller_module.QUADRANT_SEEDS.items()})
    session["return_rest"] = dict(near_mm=[4,6], slow_mm_s=[3,6],
        center_range_mm=[35,50], lower_right_mm=[30,50])
    session["return_x"] = dict(gain=controller_module.RETURN_X_GAIN, max_deg_s=1.2)
    session["return_seed"] = dict(deg=controller_module.RETURN_START.tolist(), center_mm=[68,68],
        range_mm=[10,25], min_start_distance_mm=70)
    session["return_lead"] = dict(gain=controller_module.RETURN_LEAD_GAIN, max_deg_s=1.6,
        min_speed_mm_s=4., zone_mm=[30,50])
    session["center_bias"] = dict(min_range_mm=controller_module.CENTER_BIAS_RANGE_MM,
        min_limit_deg=(controller_module.POINT_LOAD_LIMIT * controller_module.CENTER_BIAS_LIMIT_FRACTION).tolist())
    session["lower_guard"] = dict(max_deg=controller_module.LOWER_GUARD_MAX,
        right_mm=[10, 35], predicted_down_mm=[90, 115], prediction_s=.25,
        max_prediction_mm=20, past_target_mm=12, release_speed_mm_s=25,
        servo_direction=(-controller_module.VERTICAL_PAIR).tolist())


def write_result(stem, session, fields, rows):
    """保存一轮完整的轨迹记录与误差摘要。"""
    with Path(str(stem) + ".csv").open("w", encoding="utf-8-sig", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(fields)
        writer.writerows(rows)
    session["metrics"] = summarize([dict(zip(fields, row)) for row in rows])
    Path(str(stem) + ".json").write_text(
        json.dumps(session, ensure_ascii=False, indent=2), encoding="utf-8"
    )
