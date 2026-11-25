"""Python reference for the aligner contract (docs/contracts/aligner.md).

Double precision, standard library only. Function-for-function counterpart of
firmware/core/manip/aligner.c: Aligner_Reset / Aligner_Step over dict inputs.
step() returns (ok, result_dict); failures return (False, None) after clearing
the streak, matching the C side.
"""
import math

from . import arm_kin as _arm
from . import camera as _cam

VISION_CAMERA_ARM = 0
DEG = math.pi / 180.0
RAD2DEG = 180.0 / math.pi


def reset():
    """Fresh Aligner state (dict)."""
    return {"streak": 0, "last_frame_id": 0, "alignment_frame_id": 0,
            "transfer_id": 0, "last_u_px": 0.0, "last_v_px": 0.0,
            "have_last": False, "have_transfer": False}


def _obs_usable(cfg, task, obs, now_ms):
    if not obs.get("valid") or not obs.get("has_pixels") or obs.get("simulated"):
        return False
    if obs.get("camera_id") != VISION_CAMERA_ARM:
        return False
    # uint32 wrap-safe age, same as the C side
    if ((now_ms - obs.get("received_ms", 0)) & 0xFFFFFFFF) > cfg["max_age_ms"]:
        return False
    if obs.get("mode") != task["mode"] or obs.get("station") != task["station"]:
        return False
    if task["target_id"] and obs.get("target_id") != task["target_id"]:
        return False
    return True


def step(a, cfg, task, obs, arm, now_ms, model, cam_arm, geom, reach):
    """One aligner cycle. Returns (bool, AlignResult-dict or None)."""
    if not a["have_transfer"] or task["transfer_id"] != a["transfer_id"]:
        a.update(streak=0, last_frame_id=0, alignment_frame_id=0,
                 last_u_px=0.0, last_v_px=0.0, have_last=False,
                 transfer_id=task["transfer_id"], have_transfer=True)
    if not _obs_usable(cfg, task, obs, now_ms) or not arm.get("valid"):
        a["streak"] = 0
        return False, None

    actual = arm["actual"]
    theta = actual["yaw_deg"] * DEG
    height = actual["lift_mm"]
    view = {"theta_rad": theta, "height_mm": height}
    p = _cam.pixel_to_body(model, cam_arm, view, obs["u_px"], obs["v_px"],
                           task["plane_z_mm"])
    if p is None:
        a["streak"] = 0
        return False, None

    status, theta_star, slide_star, base_move = _arm.solve(geom, reach, p)

    tcp = _arm.tcp_pixel(geom, model, cam_arm, theta, height,
                         actual["slide_mm"], task["plane_z_mm"])
    if tcp is None:
        a["streak"] = 0
        return False, None
    eu = obs["u_px"] - tcp[0]
    ev = obs["v_px"] - tcp[1]
    within_tolerance = eu * eu + ev * ev <= cfg["tol_px"] ** 2
    planar_tol = task.get("planar_tol_mm", 0)
    if planar_tol > 0:
        within_tolerance = math.dist(p, _arm.tcp(geom, theta, actual["slide_mm"])) <= planar_tol

    if obs["frame_id"] != a["last_frame_id"] or not a["have_last"]:
        du = obs["u_px"] - a["last_u_px"]
        dv = obs["v_px"] - a["last_v_px"]
        jump_ok = (not a["have_last"] or
                   du * du + dv * dv <= cfg["max_step_px"] ** 2)
        good = within_tolerance and not arm.get("moving") and obs.get("stable")
        if good and jump_ok:
            a["streak"] += 1
        elif not jump_ok:
            a["streak"] = 1 if good else 0
        else:
            a["streak"] = 0
        if a["streak"] >= 1:
            a["alignment_frame_id"] = obs["frame_id"]
        a["last_frame_id"] = obs["frame_id"]
        a["last_u_px"] = obs["u_px"]
        a["last_v_px"] = obs["v_px"]
        a["have_last"] = True

    out = {
        "reach": status,
        "target": {"yaw_deg": theta_star * RAD2DEG,
                   "lift_mm": task["grip_lift_mm"],
                   "slide_mm": slide_star,
                   "gap_mm": task["gap_mm"]},
        "base_move_mm": (0.0, 0.0) if status == "OK" else base_move,
        "error_px": (eu, ev),
        "streak": a["streak"],
        "within_tolerance": within_tolerance,
        "aligned": status == "OK" and a["streak"] >= cfg["frames"],
        "target_frame_id": obs["frame_id"],
        "alignment_frame_id": a["alignment_frame_id"] if a["streak"] >= 1 else 0,
        "camera_id": obs["camera_id"],
    }
    return True, out
