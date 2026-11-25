#!/usr/bin/env python3
"""M2-4b evidence collector.

Assembles evidence/m2/m2-4b.json from the Monte Carlo outputs written by
.ops/local/m2-4b-mc.py (mc-{A..F}.json, sweep-latency_true_ms.json) plus
the M2-4a evidence for the old-vs-new comparison. No scenario is re-run
here; every number cites the command or artifact it came from.
"""
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
EV = ROOT / "evidence" / "m2" / "m2-4b"
EV4A = ROOT / "evidence" / "m2"          # m2-4a.json lives beside m2-4a/

VARIANTS = {
    "A": "vision OFF, lane gate OFF, enabled landmark kinds only (2-kind)",
    "B": "vision ON, lane gate OFF, 2-kind",
    "C": "vision ON, lane gate OFF, all four landmark kinds",
    "D": "vision ON, lane gate ON (k_cross=0.03), 2-kind",
    "E": "vision ON, lane gate ON, all four kinds",
    "F": "vision ON, lane gate ON, all four kinds, k_cross=0.01",
}

SIX_RUNS = {"B": [73, 152, 35], "C": [125, 155, 97]}
# M2-4a outcomes for the same seed indices (from evidence/m2/m2-4a/).
SIX_RUNS_4A = {
    ("B", 73): ("DONE", False, 643.454, 3),
    ("B", 152): ("DONE", True, 315.663, 2),
    ("B", 35): ("FAULT/POSE RELOC_TIMEOUT", False, 102.384, 1),
    ("C", 125): ("DONE", False, 176.810, 1),
    ("C", 155): ("FAULT/POSE RELOC_TIMEOUT", False, 206.619, 2),
    ("C", 97): ("FAULT/POSE RELOC_TIMEOUT", False, 189.537, 1),
}


def agg_row(letter):
    d = json.loads((EV / ("mc-%s.json" % letter)).read_text())
    a = d["aggregate"]
    hr = a["hold_reloc"]
    return {
        "variant": VARIANTS[letter],
        "seed": d["seed"], "runs": d["runs"], "digest": d["digest"][:12],
        "counts": a["counts"],
        "mission_faults": a["mission_faults"],
        "pose_fault_via": a["pose_fault_via"],
        "hold_entries": hr["hold_entries_total"],
        "hold_ms_p50": hr["hold_ms"]["p50"],
        "reloc_entries": hr["reloc_entries_total"],
        "reloc_ms_p50": hr["reloc_ms"]["p50"],
        "runs_with_hold": hr["runs_with_hold"],
        "runs_with_reloc": hr["runs_with_reloc"],
        "drive_error_mm": a["drive_error_mm"],
        "fix_frames": a["fix_frames"],
        "suspicious_accepts": a["suspicious_accepts"],
    }


def sweep_rows():
    d = json.loads((EV / "sweep-latency_true_ms.json").read_text())
    out = []
    for r in d["runs"]:
        a = r["aggregate"]
        out.append({
            "value": r["swept"]["value"], "digest": r["digest"][:12],
            "counts": a["counts"], "mission_faults": a["mission_faults"],
            "pose_fault_via": a["pose_fault_via"],
            "drive_error_mm": a["drive_error_mm"],
            "suspicious_accepts": a["suspicious_accepts"],
        })
    return {"path": d.get("path"), "runs_per_value": 30,
            "profile": "gate OFF + all_kinds + vision defects at median",
            "points": out}


def old_vs_new():
    """M2-4a vs M2-4b aggregate comparison, same seeds."""
    old = json.loads((EV4A / "m2-4a.json").read_text())["montecarlo"]
    rows = []
    for letter in "ABCDEF":
        o = old["variants"][letter]["counts"]
        n = agg_row(letter)["counts"]
        rows.append({"variant": letter, "m2_4a": o, "m2_4b": n})
    os_ = {p["value"]: p["counts"] for p in
           old["sweeps"]["latency_true_ms"]["points"]}
    ns = sweep_rows()["points"]
    sweep_cmp = [{"value": p["value"], "m2_4a": os_.get(p["value"]),
                  "m2_4b": p["counts"]} for p in ns]
    return {"variants": rows, "latency_true_ms_sweep": sweep_cmp}


def six_runs():
    out = []
    for letter, idxs in SIX_RUNS.items():
        d = json.loads((EV / ("mc-%s.json" % letter)).read_text())
        for i in idxs:
            r = d["results"][i]
            o4a = SIX_RUNS_4A[(letter, i)]
            out.append({
                "variant": letter, "run": i,
                "m2_4a": {"outcome": o4a[0], "clean": o4a[1],
                          "error_max_mm": o4a[2],
                          "suspicious_count": o4a[3]},
                "outcome": r["outcome"], "clean": r["clean"],
                "mission_fault": r.get("mission_fault"),
                "pose_fault_via": r.get("pose_fault_via"),
                "error": r["error"],
                "suspicious_count": r.get("suspicious_count"),
                "trace_sha256": r.get("trace_sha256"),
            })
    return out


def suspicious_detail():
    total_events = 0
    by_trigger = {"mm_only": 0, "deg_only": 0, "both": 0}
    worst_mm = 0.0
    events = []
    for letter in "BCDEF":
        d = json.loads((EV / ("mc-%s.json" % letter)).read_text())
        for i, r in enumerate(d["results"]):
            for e in r.get("suspicious_events") or []:
                total_events += 1
                dm = e["err_after_mm"] - e["err_before_mm"]
                dd = e["err_after_deg"] - e["err_before_deg"]
                key = ("both" if dm > 25 and dd > 2 else
                       "mm_only" if dm > 25 else "deg_only")
                by_trigger[key] += 1
                worst_mm = max(worst_mm, e["err_after_mm"])
                events.append({"variant": letter, "run": i, **e})
    events.sort(key=lambda e: max(
        e["err_after_mm"] - e["err_before_mm"],
        (e["err_after_deg"] - e["err_before_deg"]) * 10), reverse=True)
    # sweep suspicious census too (latency_true_ms sweep file)
    sweep_events = 0
    sweep_worst = 0.0
    sd = json.loads((EV / "sweep-latency_true_ms.json").read_text())
    for r in sd["runs"]:
        for res in r.get("results") or []:
            for e in res.get("suspicious_events") or []:
                sweep_events += 1
                sweep_worst = max(sweep_worst, e["err_after_mm"])
    return {"events_total": total_events, "by_trigger": by_trigger,
            "worst_err_after_mm": worst_mm, "worst_8": events[:8],
            "sweep_events_total": sweep_events,
            "sweep_worst_err_after_mm": sweep_worst}


def non_clean_runs():
    out = []
    for letter in "ABCDEF":
        d = json.loads((EV / ("mc-%s.json" % letter)).read_text())
        for i, r in enumerate(d["results"]):
            if not r.get("clean"):
                out.append({
                    "variant": letter, "run": i,
                    "outcome": r["outcome"],
                    "mission_fault": r.get("mission_fault"),
                    "pose_fault_via": r.get("pose_fault_via"),
                    "error": r["error"],
                    "lane_min_clearance_mm": r.get("lane_min_clearance_mm"),
                    "first_out": r.get("first_out"),
                    "loc_mode": r.get("loc_mode"),
                    "suspicious_count": r.get("suspicious_count"),
                })
    return out


def main():
    E = {
        "task": "m2-4b",
        "note": "Monte-Carlo-driven fixes: realistic K-frame rate/age "
                "(vision.period_ms/age_ms), strafe-aware covariance growth "
                "(k_strafe), hardened RELOC (tighter gates + two-frame "
                "confirm). Same seeds as M2-4a; measurement task, no "
                "threshold tuning.",
        "fixes": {
            "frame_rate_age": {
                "what": "vision.period_ms (default 100) gates frame "
                        "production inside LandmarkFeatures.observe - "
                        "off-period calls return an empty table and no "
                        "K frame is produced; vision.age_ms (default 90) "
                        "sets the camera timestamp offset the runtime "
                        "reports. t_f = timestamp_ms + 10 - latency_ms is "
                        "unchanged, so latency_true_ms semantics are "
                        "preserved.",
                "profile": "vision.json: period_ms uniform 90-130, "
                           "age_ms uniform 70-120 (ASSUMED)",
                "files": ["host/sim/kin/features.py", "host/sim/kin/rig.py",
                          "host/sim/kin/scenario.py",
                          "host/sim/kin/profiles/vision.json",
                          "host/tests/test_vision_features.py",
                          "host/tests/test_m2_3_vision.py"],
            },
            "k_strafe": {
                "what": "Loc_Predict along-motion sigma growth is now "
                        "k_along*|dy_B| + k_strafe*|dx_B| on body-frame "
                        "components (was k_along*distance). k_strafe "
                        "initial 0.10 ASSUMED; pure-forward runs are "
                        "bitwise identical.",
                "files": ["firmware/core/est/localizer.h",
                          "firmware/core/est/localizer.c",
                          "config/mission.json",
                          "firmware/board/car_config.c",
                          "firmware/host/host_car.c",
                          "k230/app/config_gen.py",
                          "firmware/tests/test_localizer.py"],
            },
            "reloc_hardening": {
                "what": "reloc_sigma_rad 15deg->4deg, reloc_gate_rad "
                        "0.70->0.15; new reloc_confirm_mm 30 / "
                        "reloc_confirm_rad 3deg / reloc_confirm_ms 600. "
                        "RELOC frames solve via Loc_Solve without "
                        "committing; a solution applies only when the "
                        "next ACCEPTED_POSE agrees within the confirm "
                        "window, then Loc_Update re-runs on that frame. "
                        "Pending is overwritten only by new solves; "
                        "non-accept results and non-update frames leave "
                        "it; entry/exit/init clears it.",
                "files": ["firmware/core/est/loc_update.h",
                          "firmware/core/est/loc_update.c",
                          "firmware/core/app/car.h",
                          "firmware/core/app/car.c",
                          "firmware/host/host_car.c",
                          "firmware/board/car_config.c",
                          "config/mission.json",
                          "docs/contracts/localizer-update.md",
                          "docs/plan/07-revisions.md",
                          "firmware/tests/test_loc_update.py",
                          "host/tests/test_loc_update_integration.py"],
            },
        },
        "montecarlo": {
            "profile": "host/sim/kin/profiles/vision.json",
            "driver": ".ops/local/m2-4b-mc.py (jobs=8)",
            "seed": 20261124, "runs_per_variant": 200,
            "variants": {k: agg_row(k) for k in "ABCDEF"},
            "sweeps": {"latency_true_ms": sweep_rows()},
            "suspicious_accepts": suspicious_detail(),
            "non_clean_runs": non_clean_runs(),
            "specified_runs": six_runs(),
            "old_vs_new": old_vs_new(),
        },
        "mutations": {
            "a_drop_k_strafe": "localizer.c grow() without the "
                               "k_strafe*|dx_B| term -> "
                               "test_strafe_growth_scales_with_k_strafe "
                               "FAIL (detected, reverted)",
            "b_drop_two_frame_confirm": "car.c reloc_frame agree=true -> "
                                        "4/5 RelocConfirmTests FAIL "
                                        "(detected, reverted)",
            "c_skip_time_interval_check": "car.c confirm without the "
                                          "reloc_confirm_ms window -> "
                                          "test_confirm_window_expires "
                                          "FAIL (detected, reverted)",
            "d_period_ms_ineffective": "features.py observe() gate "
                                       "disabled -> "
                                       "test_period_ms_gates_emission "
                                       "FAIL (detected, reverted)",
        },
        "calib_latency_correction": {
            "m2_4a_claim": "fixture solutions ~+8.5 ms above truth "
                           "(systematic bias)",
            "correction": "the simulated pipeline latency is "
                          "10 + latency_true_ms: fixture truths 0/25/60 "
                          "ms expect 10/35/70 ms; solved 8.477/33.766/"
                          "69.406 ms, error <= 1.6 ms. The tool is "
                          "accurate; the M2-4a expectation omitted the "
                          "10 ms transport term.",
        },
        "config_id": {"before": "89c55272", "after": "23af1ff4",
                      "note": "new localizer.k_strafe + vision_update."
                              "reloc_confirm_* + tightened reloc gates; "
                              "gen-config --check clean"},
        "arm_release": {
            "before_m2_4b": {"flash": 92032, "ram": 43936},
            "after_m2_4b": {"flash": 92696, "ram": 43992,
                            "note": "+664 B flash / +56 B RAM for "
                                    "k_strafe config, Loc_Solve entry and "
                                    "the two-frame RELOC confirm in car.c"},
            "toolchain": "arm-none-eabi-gcc 13.2.1 (docker "
                         "k230-f407-arm-build, Release preset)",
        },
        "verification": {
            "macos": {
                "firmware": "159 tests OK (122.7 s)",
                "host": "127 tests OK, 1 skipped (missing cv2) "
                        "(213.7 s)",
                "firmware-legacy": "ALL SUITES PASSED",
                "k230": "86 tests OK, 2 skipped (missing deps)",
            },
            "linux_container": {
                "image": "python:3.11-slim-bookworm + gcc",
                "firmware": "159 tests OK (90.8 s), ALL SUITES PASSED",
                "host": "127 tests OK, 1 skipped (138.7 s)",
            },
            "gen_config_check": "config_id 89c55272 -> 23af1ff4 "
                                "(clean)",
            "import_legacy_verify": "errors []",
            "lane_audit_check": "all clearances within 0.5 mm",
        },
        "deviations": [
            "test_reloc_at_no_landmarks_faults teleport window moved "
            "38500-39800 -> 34000-37000 ms. At 10 Hz the first "
            "post-teleport frame finds landmark candidates inside the "
            "3x-inflated inter-frame covariance and TRACK recovers "
            "before five effective rejects plus 400 mm of reject-driving "
            "accumulate, so the old window no longer enters RELOC. The "
            "earlier window restores the same path (RELOC at 35070 ms, "
            "no recovery, FAULT/POSE); all assertions unchanged - this "
            "is frame-rate-dependent test setup, not a relaxed check.",
            "RelocConfirmTests: with reloc_reject_mm=1.0 the car enters "
            "RELOC ~1 mm into the drive where the start apron sees no "
            "enabled landmark, so hand-fed solves had no candidates. "
            "Each test now nudges the stopped plant to (150,150,5 deg) "
            "- ~1 mm away, inside reloc_gate_mm/rad - where two kind-2 "
            "landmarks are visible; confirm semantics under test are "
            "unchanged.",
            "_enabled_count() in test_m2_3_vision.py probed visibility "
            "via observe(), which under the new period_ms gate consumed "
            "production slots and suppressed real frames during the "
            "teleport window. LandmarkFeatures.probe() bypasses the "
            "gate for test-side queries; production observe() is "
            "unchanged.",
            "Variants E and F (lane gate ON) regressed from 126/194 to "
            "0/200 clean - every run now stops on HOLD_TIMEOUT. With "
            "frames at ~10 Hz the covariance grows ~3x more between "
            "updates, so LOC_LOST trips before the next landmark fix; "
            "B and C improved to 200/200 instead. Reported as measured; "
            "k_cross remains ASSUMED pending M1-8.",
            "latency_true_ms=90 sweep worsened vs M2-4a (22 violations + "
            "7 stopped vs 6 + 19): fewer frames leave less time for "
            "corrections to absorb a latency mismatch.",
        ],
        "observations_unasked": [
            "Suspicious accepts fell from 75 events (M2-4a) to 5 across "
            "all variants (max err_after 95 mm, none >100 mm so no "
            "frame analysis was required); the two-frame confirm "
            "eliminated every wrong-solve accept in B/C - all six "
            "previously-failing seed runs now finish DONE clean with "
            "max drive error 29-50 mm.",
            "Variant B run 73 (the M2-4a catastrophic wrong accept, "
            "643 mm error + lane violation) now completes with 50.1 mm "
            "max error; C run 125 likewise 37.9 mm. The pending-solve "
            "mechanism rejects the inconsistent pair before it can "
            "commit.",
            "k_strafe=0.10 keeps B/C at 200/200 clean while the strafe "
            "leg of z1-g3 no longer rejects true landmarks as "
            "NO_CANDIDATES - the M2-4a B73 mechanism (sigma_major 2-27 "
            "mm vs ~95 mm odometry overcount) is closed.",
            "Single-point yaw jumps the lead measured are unchanged by "
            "design; residual suspicious events are mostly yaw-only "
            "and self-correct.",
        ],
        "limits": "period_ms/age_ms ranges and k_strafe=0.10, "
                  "reloc_confirm_* and tightened reloc gates are all "
                  "ASSUMED pending M1-8/M2-7 measurements; K frames "
                  "remain idealised detections (no real K230 output); "
                  "gate-ON variants now fail wholesale on HOLD timeout "
                  "at realistic frame rates, so k_cross needs "
                  "re-tuning against measured process noise before any "
                  "gate-ON claim.",
    }
    out = ROOT / "evidence" / "m2" / "m2-4b.json"
    out.write_text(json.dumps(E, indent=2, ensure_ascii=False) + "\n")
    print("wrote", out)


if __name__ == "__main__":
    main()
