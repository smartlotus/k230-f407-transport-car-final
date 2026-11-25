#!/usr/bin/env python3
"""M2-3 segment-3 evidence collector.

Re-runs every acceptance scenario and writes evidence/m2/m2-3.json plus the
supporting artifacts under evidence/m2/m2-3/. Runs are fast (the C core does
the work; each full round is ~1 s of wall time).
"""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "k230"))
sys.path.insert(0, str(ROOT / "host" / "tests"))

import test_m2_3_vision as T                       # noqa: E402
from host.sim.kin.features import LandmarkFeatures, vision_configure  # noqa: E402
from host.sim.kin.rig import Rig                   # noqa: E402
from host.sim.kin.scenario import run_scenario      # noqa: E402
from host.tools import replay as replay_mod        # noqa: E402

OUT = ROOT / "evidence" / "m2" / "m2-3"
OUT.mkdir(parents=True, exist_ok=True)
E = {"task": "m2-3", "segment": 3,
     "note": "synthetic K-frame vision closed-loop acceptance; ideal features"}


def scenario_row(r):
    return {
        "outcome": r["outcome"], "state": r["state"],
        "mission_fault": r["mission_fault"],
        "elapsed_ms": r["elapsed_ms"], "clean": r["clean"],
        "judge_violation": bool(r["judge"]["violation"]),
        "lane_min_clearance_mm": r["judge"].get("lane_min_clearance_mm"),
        "error": r["error"],
        "loc_mode": r["loc_mode"], "loc_ms": r["loc_ms"],
        "stop_pose": r["stop_pose"], "waypoints": r["waypoints"],
        "picks": r["picks"], "places": r["places"],
        "within_time_limit": r["within_time_limit"],
    }


def main():
    # ---- item 3: startup convergence (numbers from the C fixture test) --
    sys.path.insert(0, str(ROOT / "firmware" / "tests"))
    import test_loc_update as LT
    LT.ConvergenceTests.setUpClass()          # computes .single / .two poses
    conv = {}
    single = LT.ConvergenceTests.single
    two = LT.ConvergenceTests.two
    probe = LT.ConvergenceTests("_step")      # instance for the helpers
    if single is not None:
        st = probe._initial_state(single)
        pts = LT.ConvergenceTests._usable(single)
        err0 = probe._err(st["pose"], single)
        axis_lm = LT.ConvergenceTests.LM_OF[pts[0][3]]
        axis = (st["pose"][0] - axis_lm[0], st["pose"][1] - axis_lm[1])
        nrm = (axis[0] ** 2 + axis[1] ** 2) ** 0.5
        axis = (axis[0] / nrm, axis[1] / nrm)
        comp0 = abs((st["pose"][0] - single[0]) * axis[0]
                    + (st["pose"][1] - single[1]) * axis[1])
        statuses = []
        for _ in range(12):
            c = probe._step(st, pts)
            statuses.append(c["status"])
        ex, ey = st["pose"][0] - single[0], st["pose"][1] - single[1]
        comp1 = abs(ex * axis[0] + ey * axis[1])
        err1 = probe._err(st["pose"], single)
        conv["single_point"] = {
            "initial_err_mm_deg": [round(err0[0], 3), round(err0[1], 4)],
            "observable_component_mm": [round(comp0, 3), round(comp1, 3)],
            "final_err_mm_deg": [round(err1[0], 3), round(err1[1], 4)],
            "statuses": statuses,
        }
    if two is not None:
        st = probe._initial_state(two)
        pts = LT.ConvergenceTests._usable(two)[:12]
        err0 = probe._err(st["pose"], two)
        final = None
        iters = 0
        for iters in range(60):
            c = probe._step(st, pts)
            final = probe._err(st["pose"], two)
            if final[0] < 2.0 and final[1] < 0.2:
                break
        conv["two_landmarks"] = {
            "initial_err_mm_deg": [round(err0[0], 3), round(err0[1], 4)],
            "final_err_mm_deg": [round(final[0], 4), round(final[1], 4)],
            "frames": iters + 1, "last_status": c["status"],
        }
    E["acceptance_3_startup_convergence"] = conv

    # ---- item 4: perturbations, vision off and on -----------------------
    pert = {}
    for name, extra in T.PERTURBS + T.PERTURBS_STRONG:
        off = run_scenario(T._merge_spec(extra, vision=False))
        on = run_scenario(T._merge_spec(extra, vision=True))
        pert[name] = {"spec_extra": extra,
                      "vision_off": scenario_row(off),
                      "vision_on": scenario_row(on)}
        (OUT / ("perturb-%s.json" % name)).write_text(
            json.dumps(pert[name], indent=2))
    E["acceptance_4_perturbations"] = pert

    # ---- item 5: lane gate on -------------------------------------------
    gate = {"ignore_lane_clearance": 0}
    gate_runs = {}
    for zone, grids in T.NOMINAL:
        key = "z%d-g%s" % (zone, "".join(str(g) for g in grids) or "0")
        r = run_scenario(T._spec(zone, grids, configure=gate))
        gate_runs[key] = scenario_row(r)
        (OUT / ("gate-%s.json" % key)).write_text(
            json.dumps(scenario_row(r), indent=2))
    for name, cfg in (("all_kinds", {"locu.all_kinds": 1}),
                      ("k_cross_0.01", {"localizer.k_cross": 0.01})):
        r = run_scenario(T._spec(1, [3], configure=dict(gate, **cfg)))
        gate_runs[name] = scenario_row(r)
        (OUT / ("gate-%s.json" % name)).write_text(
            json.dumps(scenario_row(r), indent=2))
    E["acceptance_5_lane_gate"] = gate_runs

    # ---- item 6: relocation ----------------------------------------------
    reloc = {}
    pred_ok = lambda rig, st: T._teleport_predicate(rig, st, 28000, 30000)
    final, ev = T._run_reloc(pred_ok, max_ms=120000)
    reloc["with_landmarks"] = {
        "events": ev, "final_state": final["state"],
        "mission_fault": final.get("mission_fault"),
        "recovery_ms": (ev["recovered_at"] - ev["reloc_at"]
                        if ev.get("recovered_at") and ev.get("reloc_at")
                        else None),
        "reloc_trigger_ms": (ev["reloc_at"] - ev["t0"]
                             if ev.get("reloc_at") and ev.get("t0")
                             else None),
    }
    pred_no = lambda rig, st: T._teleport_predicate(rig, st, 38500, 39800)
    final, ev = T._run_reloc(pred_no, max_ms=120000)
    reloc["no_landmarks"] = {
        "events": ev, "final_state": final["state"],
        "mission_fault": final.get("mission_fault"),
    }
    E["acceptance_6_relocation"] = reloc

    # ---- item 7: latency compensation ------------------------------------
    lat = {}
    for tag, ms in (("latency_10", 10), ("latency_110", 110)):
        spec = {"zone": 1, "grids": [3],
                "vision": {"enabled": True, "latency_ms": ms}}
        r = run_scenario(spec)
        lat[tag] = scenario_row(r)
    E["acceptance_7_latency"] = lat

    # ---- item 8: drive view ----------------------------------------------
    arm_log = []
    rig = Rig(configure=dict(vision_configure(),
                             **{"test.view_yaw_offset_deg": 10.0}))
    rig.features = LandmarkFeatures(rig)

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
        fb = r.car.arm_feedback()
        if fb is not None:
            arm_log.append((int(st["now_ms"]), st.get("mission"),
                            st.get("grip_stage"),
                            fb["actual"]["yaw_deg"], fb["actual"]["slide_mm"],
                            fb["actual"]["lift_mm"]))
    rig.on_tick = press
    rig.stop_when = lambda st: int(st["now_ms"]) > 200000
    st = rig.run(max_iterations=45000)
    settled = ("IDLE", "DONE")
    drive_idle = [e for e in arm_log
                  if e[1] == "DRIVE" and e[2] in settled and e[0] > 30000]
    bad = [e for e in drive_idle
           if not (abs(e[3] - (-90.0)) <= 2.0 and abs(e[4] - 35.0) <= 2.0
                   and abs(e[5] - 400.0) <= 3.0)]
    E["acceptance_8_drive_view"] = {
        "offset_deg": 10.0, "final_state": st["state"],
        "fix_pose": st.get("fix_pose"), "fix_point": st.get("fix_point"),
        "fix_rejected": st.get("fix_rejected"),
        "fix_dropped": st.get("fix_dropped"),
        "drive_idle_samples": len(drive_idle),
        "drive_idle_off_view": len(bad),
        "arm_log_head": arm_log[:3],
    }
    (OUT / "arm_log_view_offset.json").write_text(json.dumps(arm_log))

    # ---- item 9: vision record/replay -------------------------------------
    tlm_path = OUT / "z1-g3-vision.tlm"
    r = run_scenario({"zone": 1, "grids": [3], "vision": {"enabled": True}},
                     record=str(tlm_path))
    rep = replay_mod.replay(str(tlm_path))
    E["acceptance_9_replay"] = {
        "vision_z1_g3": {
            "record": str(tlm_path.relative_to(ROOT)),
            "record_sha256": rep.get("record_sha256") or rep.get("sha256"),
            "consistent": rep["consistent"],
            "parse_errors": rep["parse_errors"],
            "steps": rep.get("steps"),
            "first_divergence": rep.get("first_divergence"),
            "outcome": r["outcome"],
        },
        "nine_baseline_scenarios": "firmware/tests/test_telemetry.py "
                                   "RecordReplayTests.test_all_nine_replay_byte_exact",
        "board_config_record": "same suite (pos-mode0 scenario)",
    }
    (OUT / "z1-g3-vision-replay.json").write_text(
        json.dumps({k: v for k, v in rep.items()
                    if k != "frames"}, indent=2, default=str))

    # ---- six nominal trace_sha256 (vision off) ----------------------------
    traces = {}
    for zone, grids in T.NOMINAL:
        key = "z%d-g%s" % (zone, "".join(str(g) for g in grids) or "0")
        r = run_scenario({"zone": zone, "grids": list(grids)})
        traces[key] = {"trace_sha256": r.get("trace_sha256"),
                       "outcome": r["outcome"], "elapsed_ms": r["elapsed_ms"]}
    E["trace_sha256_nominal_vision_off"] = traces

    # ---- lead-review fixes (post segment-3 acceptance) -------------------
    E["review_fixes"] = {
        "effective_rejection_min_usable_points": {
            "change": "car.c vision_frame: locu_rejects increments only when "
                      "res.usable_points >= 2 (RELOC accepts multi-point "
                      "solutions only; a lone point may be a false detection); "
                      "locu_rejects saturates at 255; hyp_eval hoists "
                      "cosf/sinf(hpsi) out of the per-point loop; contract "
                      "section 3 and 07-revisions V-04 record the >=2 rule.",
            "regression_test": "host.tests.test_m2_3_vision."
                               "SinglePointRejectTests."
                               "test_single_point_rejects_never_enter_reloc",
            "discrimination": "with the >=2 gate removed the test FAILS: "
                              "loc_mode reached 2 (RELOC) after 641.1 mm in "
                              "the anchor window with 159 rejected frames; "
                              "with the gate it passes (no RELOC, DONE)."},
    }

    # ---- metadata carried over from the segment report ------------------
    E["mutations"] = {
        "a_H_third_column_sign": {"segment": 1, "result": "FAIL (2 failures)", "restored": True},
        "b_step6_pose_only_no_history": {"segment": 1, "result": "FAIL (2 failures)", "restored": True},
        "c_latency_not_subtracted": {"segment": 3, "site": "loc_update.c t_f = received_ms - age_ms - latency_ms",
            "note": "first attempt at car.c frame_tf was the wrong site (view-settle gate only); wrong-site mutation NOT detected - documented",
            "detected_by": "test_latency_compensation_matters + firmware differential fixture (latency_ms=30)",
            "result": "FAIL", "restored": True},
        "d_ambiguity_check_removed": {"segment": 1, "result": "FAIL (1 failure)", "restored": True},
        "e_single_point_in_reloc": {"segment": 1, "result": "FAIL (3 failures)", "restored": True},
        "f_candidates_not_kind_filtered": {"segment": 1, "result": "FAIL (1 failure)", "restored": True},
        "g_Rz_identity": {"segment": 1, "result": "FAIL (2 failures)", "restored": True},
        "h_no_symmetrization": {"segment": 1, "result": "NOT OBSERVABLE (Joseph form symmetric; f32 covariance quantisation absorbs the 1-ulp difference); sym3 kept per contract; lead ruling: formally unobservable", "restored": True},
        "i_stow_no_gimbal_return": {"segment": 3, "site": "Gripper.c GRIP_STOW issue()",
            "detected_by": "test_stow_returns_gimbal_to_drive_view + test_view_offset_drops_every_frame",
            "result": "FAIL (2 tests)", "restored": True},
        "j_hold_timeout_base_valid_stays_true": {"segment": 3, "site": "car.c loc_pose_ok HOLD branch",
            "detected_by": "test_lane_gate_stops_only_by_hold_or_reloc_timeout (FAULT/POSE -> FAULT/TIMEOUT on 7 subtests)",
            "result": "FAIL", "restored": True},
    }
    E["config_id"] = {"before_m2_3": "b830b234", "after_m2_3": "89c55272",
                      "note": "vision_update group added in segment 2; segment 3 changed no config; gen-config --check clean, 153 values, 21 UNKNOWN"}
    E["arm_release"] = {
        "before_m1_5c": {"flash": 75596, "ram": 33712},
        "after_m2_3_seg2": {"flash": 91908, "ram": 43928},
        "after_m2_3_seg3": {"flash": 91940, "ram": 43936, "text": 91396,
                            "data": 544, "bss": 43392,
                            "note": "seg3 delta +32 B flash / +8 B ram = view_yaw_offset_deg + UNKNOWN-latency camera gate"},
        "aeabi_d_bytes_seg2": 3192,
        "toolchain": "arm-none-eabi-gcc 13.2.1"}
    E["deviations"] = [
        "Item 4: the three brief-named perturbations (radius +1.5%, gyro +0.5%, heading +0.5deg) stay CLEAN vision-off on all six nominal groups under the post-M1-9 navigator (m1-9 evidence already showed these values clean on z1-g3; the m1-6b violations predate M1-9). Kept at stated values for the record and added *_strong variants (radius 1.04, gyro 1.01, heading 2.0deg) - the smallest values that violate vision-off on z1-g3 - which vision-on rescues to DONE clean.",
        "Item 6 teleport windows are z1-g3 route timings (28.0-30.0s landmark leg; 38.5-39.8s last usable ticks before the ~3.5s kind-1/3-only apron).",
        "Item 5 k_cross=0.01 control still HOLD-times-out (entry delayed from ~32s to ~72.3s; k_cross=0.0 completes DONE - extra data point, not part of the brief).",
        "P-gate metric changed to diagonal/correlation form per lead ruling; effective rejection includes NO_CANDIDATES and requires >=2 usable points per lead ruling; UNKNOWN camera latency disables board visual updates per lead ruling.",
        "trace_sha256 excludes the arm channel by construction, so the six nominal values are identical to the M1-9 baseline (elapsed/picks/places/waypoints/lane clearance also identical).",
        "TimingTests pins the simulator's wire timing (feed->consume->age->latency); mutation c lives in Loc_Update's own t_f and is caught by the latency-compensation acceptance test and the firmware differential fixture.",
    ]
    E["unsuitable_initial_values"] = [
        {"key": "mission.localizer.k_cross", "value": 0.03, "unit": "process noise",
         "source": "ASSUMED",
         "evidence": "gate-on nominal: HOLD timeout at ~32s inside the first enabled-blind apron; k_cross=0.01 delays entry to ~72.3s; k_cross=0.0 completes DONE with zero HOLD. The ASSUMED 0.03 is ~3-30x too hot for the landmark gaps; real value needs M1-8 calibration."},
        {"key": "mission.vision_update.* gates", "note": "all ASSUMED; closed-loop behaviour is sane (recovery in ~1s, no wrong-solve observed) but gates are untuned against real noise (M2-4)."},
    ]

    (ROOT / "evidence" / "m2" / "m2-3.json").write_text(json.dumps(E, indent=2, default=str))
    print("wrote", ROOT / "evidence" / "m2" / "m2-3.json")


if __name__ == "__main__":
    main()
