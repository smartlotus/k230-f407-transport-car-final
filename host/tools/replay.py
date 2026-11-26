"""Replay a .tlm record through the host core and compare regenerated frames.

Contract: docs/contracts/telemetry.md section 4. Usage:

    python -B -m host.tools.replay run.tlm [--tolerance] [--json out.json]

Exact mode (default) requires every regenerated frame to be byte-identical to
the record. --tolerance is for board records: I/A/G/V/R/E must match exactly;
O/C/S compare integers and flags exactly while every float field gets the
absolute per-unit allowance in TOLERANCES and status_crc is skipped. A record
that ends mid-step is a truncated tail, not a divergence.
"""
import json
import struct
import sys
from pathlib import Path

from host.sim.kin import binding
from host.tools import telemetry as tlm

# Field names for divergence reports (index 0 is always "step" where present).
FIELD_NAMES = {
    "H": ["ver", "config_id", "level", "drill", "ports"],
    "I": ["step", "now_ms", "buttons", "wheel_ok", "wheel_ms",
          "p0", "p1", "p2", "p3", "move_id", "move_done", "arm_ok", "arm_ms"],
    "A": ["step", "applied_id", "yaw", "lift", "slide", "gap", "flags"],
    "G": ["step", "ms", "ax", "ay", "yaw_rate", "stationary"],
    "V": ["step", "hex"],
    "R": ["step", "hex"],
    "E": ["step", "ok", "target_id", "target_frame_id", "alignment_frame_id",
          "target_camera_id", "alignment_camera_id", "yaw", "lift", "slide",
          "gap", "checked_transfer", "flags"],
    "O": ["step", "calls", "kind", "w0", "w1", "w2", "w3", "move_id",
          "vision_len", "vision_crc", "radar_len", "radar_crc", "status_crc"],
    "C": ["step", "id", "axes", "yaw", "lift", "slide", "gap", "close"],
    "S": ["step"] + tlm.S_NAMES,
    "X": ["step", "dropped_frames", "dropped_bytes"],
}

EXACT_TYPES = ("I", "A", "G", "V", "R", "E")
TOL_TYPES = ("O", "C", "S")

# Absolute per-field tolerances for --tolerance (contract section 4): every
# float field in O/C/S must appear here exactly once, in its own unit. An
# unclassified float field is a replay error so new fields cannot slip
# through (tolerance_coverage_errors + the KeyError path in
# _frames_equal_tolerant).
TOLERANCES = {
    # lengths, mm -> 0.5
    **{("S", n): 0.5 for n in ("x", "y", "sigma_major", "lane_clearance",
                               "base_x", "base_y", "fix_shift_mm")},
    ("C", "lift"): 0.5, ("C", "slide"): 0.5, ("C", "gap"): 0.5,
    # linear speeds, mm/s -> 0.5
    ("S", "speed_limit"): 0.5, ("S", "vx"): 0.5, ("S", "vy"): 0.5,
    # angles and rates, rad / rad-s -> 0.001
    ("S", "yaw"): 0.001, ("S", "sigma_yaw"): 0.001,
    ("S", "gyro_bias"): 0.001, ("S", "wz"): 0.001,
    # degree fields -> 0.0573 deg (0.001 rad expressed in degrees)
    ("S", "base_yaw"): 0.0573, ("C", "yaw"): 0.0573,
    # wheel speeds, rpm -> 0.5
    ("O", "w0"): 0.5, ("O", "w1"): 0.5, ("O", "w2"): 0.5, ("O", "w3"): 0.5,
}


def tolerance_coverage_errors():
    """Float fields in O/C/S missing from TOLERANCES (must be empty)."""
    missing = ["S." + n for n in tlm.S_FLOAT_FIELDS
               if ("S", n) not in TOLERANCES]
    missing += ["C." + n for n in ("yaw", "lift", "slide", "gap")
                if ("C", n) not in TOLERANCES]
    missing += ["O." + n for n in ("w0", "w1", "w2", "w3")
                if ("O", n) not in TOLERANCES]
    return missing


def _float_bits(text):
    return struct.unpack("<f", struct.pack("<I", int(text, 16)))[0]


def _field_name(frame, index):
    names = FIELD_NAMES.get(frame.type)
    if names and index < len(names):
        return names[index]
    return "field%d" % index


def _first_field_diff(rec_frame, rep_frame):
    """First differing field index between two same-type frames, or None."""
    if len(rec_frame.fields) != len(rep_frame.fields):
        return min(len(rec_frame.fields), len(rep_frame.fields))
    for i, (a, b) in enumerate(zip(rec_frame.fields, rep_frame.fields)):
        if a != b:
            return i
    return None


def _frames_equal_tolerant(rec, rep, max_diffs):
    """Contract tolerance comparison for O/C/S; returns (ok, divergence).
    Raises KeyError on a float field missing from TOLERANCES."""
    if rec.type != rep.type:
        return False, {"type": rep.type, "field": "<type>",
                       "recorded": rec.type, "replay": rep.type}
    names = FIELD_NAMES.get(rec.type, [])
    for i, (a, b) in enumerate(zip(rec.fields, rep.fields)):
        name = names[i] if i < len(names) else "field%d" % i
        if a == b:
            continue
        # status_crc is never compared.
        if rec.type == "O" and name == "status_crc":
            continue
        # Integer/flag fields must be identical; float fields get tolerances.
        is_float_field = False
        if rec.type == "O" and name in ("w0", "w1", "w2", "w3") \
                and rep.fields[2] != "2":
            is_float_field = True
        elif rec.type == "C" and name in ("yaw", "lift", "slide", "gap"):
            is_float_field = True
        elif rec.type == "S" and i >= 1 and name in tlm.S_FLOAT_FIELDS:
            is_float_field = True
        if not is_float_field:
            return False, {"type": rep.type, "field": name,
                           "recorded": a, "replay": b}
        tol = TOLERANCES.get((rep.type, name))
        if tol is None:
            raise KeyError("unclassified float field %s.%s"
                           % (rep.type, name))
        fa, fb = _float_bits(a), _float_bits(b)
        diff = abs(fa - fb)
        key = "%s.%s" % (rep.type, name)
        max_diffs[key] = max(max_diffs.get(key, 0.0), diff)
        if diff > tol:
            return False, {"type": rep.type, "field": name,
                           "recorded": a, "replay": b}
    return True, None


def _inject_step(car, frames, last_a):
    """Feed one recorded step's frames into the replay-mode host core."""
    i_frame = None
    a_frame = None
    g_frames, v_hex, r_hex = [], [], []
    e_frame = o_frame = None
    for fr in frames:
        d = tlm.frame_dict(fr)
        if fr.type == "I":
            i_frame = d
        elif fr.type == "A":
            a_frame = d
        elif fr.type == "G":
            g_frames.append(d)
        elif fr.type == "V":
            v_hex.append(d.get("data", b""))
        elif fr.type == "R":
            r_hex.append(d.get("data", b""))
        elif fr.type == "E":
            e_frame = d
        elif fr.type == "O":
            o_frame = d
    if a_frame is not None:
        last_a[0] = a_frame
    if i_frame is None:
        return False
    car.set_clock(i_frame["now_ms"])
    buttons = i_frame["buttons"]
    zone = (buttons >> 4) & 3 if buttons & 4 else 1
    car.set_buttons(buttons & 1, (buttons >> 1) & 1, zone)
    car.set_wheels(i_frame["wheel_ms"], i_frame["pulses"],
                   i_frame["move_id"], i_frame["move_done"],
                   i_frame["wheel_ok"])
    a = last_a[0]
    if a is None:
        car.set_arm(i_frame["arm_ok"], i_frame["arm_ms"], 0,
                    0.0, 0.0, 0.0, 0.0, 0)
    else:
        car.set_arm(i_frame["arm_ok"], i_frame["arm_ms"], a["applied_id"],
                    a["yaw"], a["lift"], a["slide"], a["gap"], a["flags"])
    for g in g_frames:
        car.push_imu(g["ms"], g["ax"], g["ay"], g["yaw_rate"], g["stationary"])
    vision = b"".join(v_hex)
    if vision:
        car.feed_vision(vision)
    radar = b"".join(r_hex)
    if radar:
        car.feed_radar(radar)
    if e_frame is None:
        car.set_evidence(0, 0, [0, 0, 0], [0, 0], [0.0] * 4, 0, 0)
    else:
        car.set_evidence(1, e_frame["ok"],
                         [e_frame["target_id"], e_frame["target_frame_id"],
                          e_frame["alignment_frame_id"]],
                         [e_frame["target_camera_id"],
                          e_frame["alignment_camera_id"]],
                         [e_frame["yaw"], e_frame["lift"], e_frame["slide"],
                          e_frame["gap"]],
                         e_frame["checked_transfer"], e_frame["flags"])
    if o_frame is not None:
        car.set_write_results(o_frame["calls"])
    return True


def _block_frames(data):
    frames, errors = tlm.parse_stream(data)
    return frames, errors


def prepare_record(tlm_path):
    """Parse a record once for repeated replays (calib_odometry).

    Returns {"by_step", "expected", "meta", "sidecar", "hdict"}; on a bad
    record meta["error"] is set and the frames are empty. replay() and
    replay_status() share this through _record_setup so the checks stay
    identical; callers that replay the same record under many candidate
    configurations pay the parse cost once.
    """
    path = Path(tlm_path)
    data = path.read_bytes()
    sidecar = {}
    side_path = path.with_name(path.name + ".json")
    if side_path.exists():
        try:
            sidecar = json.loads(side_path.read_text())
        except ValueError:
            sidecar = {}
    frames, errors = tlm.parse_stream(data)

    meta = {
        "file": str(path),
        "bytes": len(data),
        "sha256": __import__("hashlib").sha256(data).hexdigest(),
        "frames": len(frames),
        "parse_errors": errors,
        "tolerance": False,
        "truncated_tail": None,
        "partial_bytes": tlm.partial_tail_bytes(data),
    }

    by_step = tlm.frames_by_step(frames)
    # frames_by_step attaches each H to the block of the step that follows it,
    # so the first H in step order is the step-1 header.
    h = next((f for s in sorted(by_step) for f in by_step[s]
              if f.type == "H"), None)
    if h is None:
        meta["error"] = "no H frame in record"
        return {"by_step": {}, "expected": [], "meta": meta,
                "sidecar": sidecar, "hdict": {}}
    hdict = tlm.frame_dict(h)
    level = hdict.get("level", 0)
    meta["level"] = level
    meta["config_id"] = hdict.get("config_id")
    if level < 2:
        meta["error"] = "record level %d has no I frames; not replayable" % level
        return {"by_step": {}, "expected": [], "meta": meta,
                "sidecar": sidecar, "hdict": hdict}

    last_i_step = max((s for s, fs in by_step.items()
                       if s and any(f.type == "I" for f in fs)), default=0)
    if last_i_step == 0:
        meta["error"] = "no I frames in record"
        return {"by_step": {}, "expected": [], "meta": meta,
                "sidecar": sidecar, "hdict": hdict}
    expected = list(range(1, last_i_step + 1))
    missing = next((s for s in expected
                    if not any(f.type == "I" for f in by_step.get(s, []))),
                   None)
    if missing is not None:
        meta["error"] = "第 %d 步缺失" % missing
        meta["missing_step"] = missing
        return {"by_step": {}, "expected": [], "meta": meta,
                "sidecar": sidecar, "hdict": hdict}
    meta["steps"] = len(expected)
    return {"by_step": by_step, "expected": expected, "meta": meta,
            "sidecar": sidecar, "hdict": hdict}


def _build_car(prep, overrides):
    """Build a configured replay-mode CarHost for a prepared record."""
    sidecar, hdict = prep["sidecar"], prep["hdict"]
    car = binding.CarHost()
    car.reset()
    # A board record replays against board configuration: profile.board first
    # (it resets the config), then the H-frame port mask, then the sidecar's
    # configure overrides and caller overrides.
    if sidecar.get("source") == "board":
        car.configure("profile.board", 1)
    if hdict.get("ports") is not None:
        car.configure("ports.mask", hdict["ports"])
    merged = dict(sidecar.get("configure") or {})
    if overrides:
        merged.update(overrides)
    # The wheel bus produced the recorded port values; replay injects them at
    # the port boundary, so the bus must stay off even when the record ran it.
    merged.pop("wheel_bus", None)
    merged = {k: v for k, v in merged.items() if not k.startswith("zdt.")}
    warnings = []
    for key, value in merged.items():
        if not car.configure(key, value):
            warnings.append("unknown configure key " + str(key))
    car.configure("telemetry_level", prep["meta"]["level"])
    car.configure("drill", hdict.get("drill", 0))
    car.replay(True)
    car.init()
    return car, warnings


def _record_setup(tlm_path, overrides):
    """Parse a record and build a configured replay-mode CarHost.

    Returns (car, by_step, expected, meta). meta carries the report fields
    replay() needs plus "partial_bytes"; on a setup error "error" is set and
    car/by_step/expected are None. replay_status() shares this path so both
    entry points configure the core identically.
    """
    prep = prepare_record(tlm_path)
    meta = prep["meta"]
    if meta.get("error"):
        return None, None, None, meta
    car, warnings = _build_car(prep, overrides)
    if warnings:
        meta.setdefault("configure_warnings", []).extend(warnings)
    meta["sidecar"] = prep["sidecar"]
    meta["hdict"] = prep["hdict"]
    return car, prep["by_step"], prep["expected"], meta


def replay_prepared(prep, overrides=None):
    """replay_status() on a record already parsed by prepare_record()."""
    meta = prep["meta"]
    if meta.get("error"):
        return {"meta": meta, "s_frames": [], "inject_failed_step": None}
    car, warnings = _build_car(prep, overrides)
    if warnings:
        meta.setdefault("configure_warnings", []).extend(warnings)
    return _replay_core(car, prep, meta)


def _replay_core(car, prep, meta):
    last_a = [None]
    s_frames = []
    failed = None
    for step in prep["expected"]:
        rec_frames = prep["by_step"].get(step, [])
        if not _inject_step(car, rec_frames, last_a):
            failed = step
            break
        car.step()
        rep_data = car.take_telemetry()
        rep_frames, _ = _block_frames(rep_data)
        for fr in rep_frames:
            if fr.type == "S":
                s_frames.append(tlm.frame_dict(fr))
    return {"meta": meta, "s_frames": s_frames,
            "inject_failed_step": failed}


def replay_status(tlm_path, overrides=None):
    """Replay a record without comparing; returns per-step S status dicts.

    Used by calib_latency: the same recorded inputs are injected into a
    freshly configured core and the regenerated S frames are parsed, so a
    candidate configuration (e.g. locu.latency_ms) can be scored on the
    recorded session. Returns {"meta": ..., "s_frames": [dict, ...],
    "inject_failed_step": int|None}.
    """
    car, by_step, expected, meta = _record_setup(tlm_path, overrides)
    if car is None:
        return {"meta": meta, "s_frames": [], "inject_failed_step": None}
    return _replay_core(car, {"by_step": by_step, "expected": expected}, meta)


def replay(tlm_path, tolerance=False, overrides=None, json_path=None):
    """Replay one record; returns the result dict (also written to json_path)."""
    car, by_step, expected, meta = _record_setup(tlm_path, overrides)
    partial_bytes = meta["partial_bytes"]

    result = {
        "file": meta["file"],
        "bytes": meta["bytes"],
        "sha256": meta["sha256"],
        "frames": meta["frames"],
        "parse_errors": meta["parse_errors"],
        "steps": 0,
        "consistent": False,
        "first_divergence": None,
        "max_float_diff": {},
        "tolerance": bool(tolerance),
        "truncated_tail": None,
    }
    for key in ("level", "config_id", "configure_warnings"):
        if key in meta:
            result[key] = meta[key]
    if "missing_step" in meta:
        result["missing_step"] = meta["missing_step"]
    if tolerance:
        missing_tol = tolerance_coverage_errors()
        if missing_tol:
            result["error"] = ("unclassified float fields in O/C/S: " +
                               ", ".join(missing_tol))
            _finish(result, json_path)
            return result
    if car is None:
        result["error"] = meta.get("error", "record setup failed")
        _finish(result, json_path)
        return result
    result["steps"] = meta["steps"]

    # --- per-step inject / regenerate / compare -------------------------------
    last_i_step = expected[-1]
    last_a = [None]
    max_diffs = {}
    divergence = None
    completed = 0
    truncated_tail = None
    for step in expected:
        rec_frames = by_step.get(step, [])
        if not _inject_step(car, rec_frames, last_a):
            divergence = {"step": step, "type": "<inject>", "field": "I",
                          "recorded": "missing", "replay": "n/a"}
            break
        car.step()
        rep_data = car.take_telemetry()
        rep_frames, rep_errors = _block_frames(rep_data)
        rec_block = b"".join(f.raw.encode("ascii") for f in rec_frames)
        if step == last_i_step:
            if not tolerance:
                if len(rec_block) < len(rep_data) and \
                        rep_data.startswith(rec_block):
                    # Contract rule 2: the last step's recorded bytes are a
                    # strict prefix of the regenerated block — a truncated
                    # capture, not a divergence. The step does not count as
                    # completed.
                    truncated_tail = {"step": step,
                                      "recorded_bytes": len(rec_block),
                                      "replay_bytes": len(rep_data),
                                      "partial_line_bytes": partial_bytes}
                    break
            elif len(rec_frames) < len(rep_frames):
                # Tolerance mode: the prefix rule is per frame, not per byte
                # (recorded floats may differ inside the tolerance). Every
                # recorded frame must equal the replay frame at the same
                # position; a mismatch is a real divergence at that field.
                prefix_ok = True
                for a, b in zip(rec_frames, rep_frames):
                    try:
                        ok, div = _compare_frame_pair(step, a, b, max_diffs)
                    except KeyError as exc:
                        result["error"] = "tolerance: %s" % exc
                        prefix_ok = False
                        divergence = None
                        break
                    if not ok:
                        divergence = div
                        prefix_ok = False
                        break
                if prefix_ok:
                    truncated_tail = {"step": step,
                                      "recorded_bytes": len(rec_block),
                                      "replay_bytes": len(rep_data),
                                      "partial_line_bytes": partial_bytes}
                break
        if not tolerance:
            if rep_data != rec_block:
                divergence = _exact_divergence(step, rec_frames, rep_frames,
                                               rep_data, rec_block)
                break
        else:
            try:
                ok, div = _tolerant_step(step, rec_frames, rep_frames,
                                         max_diffs)
            except KeyError as exc:
                result["error"] = "tolerance: %s" % exc
                break
            if not ok:
                divergence = div
                break
        completed += 1

    if truncated_tail is None and completed == len(expected) and partial_bytes:
        # Only a dangling partial line: every complete step compared equal.
        # After an early divergence or error the tail is unverified, so no
        # truncated_tail is claimed.
        truncated_tail = {"step": None, "recorded_bytes": None,
                          "replay_bytes": None,
                          "partial_line_bytes": partial_bytes}
    result["truncated_tail"] = truncated_tail
    result["steps_completed"] = completed
    result["consistent"] = divergence is None and "error" not in result
    if divergence is not None:
        result["first_divergence"] = divergence
    result["max_float_diff"] = max_diffs
    _finish(result, json_path)
    return result


def _exact_divergence(step, rec_frames, rep_frames, rep_data, rec_block):
    """Locate the first byte/frame/field difference for the report."""
    # Frame-count or type mismatch first.
    for i, (a, b) in enumerate(zip(rec_frames, rep_frames)):
        if a.type != b.type:
            return {"step": step, "type": b.type,
                    "field": "<frame-order>", "recorded": a.type,
                    "replay": b.type}
        if a.raw != b.raw:
            idx = _first_field_diff(a, b)
            return {"step": step, "type": a.type,
                    "field": _field_name(a, idx) if idx is not None else "<raw>",
                    "recorded": a.fields[idx] if idx is not None and
                    idx < len(a.fields) else a.raw.strip(),
                    "replay": b.fields[idx] if idx is not None and
                    idx < len(b.fields) else b.raw.strip()}
    if len(rec_frames) != len(rep_frames):
        longer = rep_frames if len(rep_frames) > len(rec_frames) else rec_frames
        fr = longer[min(len(rec_frames), len(rep_frames))]
        return {"step": step, "type": fr.type, "field": "<frame-count>",
                "recorded": len(rec_frames), "replay": len(rep_frames)}
    # Same frames, different bytes -> find first differing byte offset.
    for i, (a, b) in enumerate(zip(rec_block, rep_data)):
        if a != b:
            return {"step": step, "type": "<bytes>", "field": "offset%d" % i,
                    "recorded": "%02X" % a, "replay": "%02X" % b}
    return {"step": step, "type": "<unknown>", "field": "?",
            "recorded": "differ", "replay": "differ"}


def _compare_frame_pair(step, a, b, max_diffs):
    """Compare one recorded frame `a` with replay frame `b` under the
    tolerance rules. Returns (ok, divergence); raises KeyError on an
    unclassified float field."""
    if a.type != b.type:
        return False, {"step": step, "type": b.type,
                       "field": "<frame-order>", "recorded": a.type,
                       "replay": b.type}
    if a.type in EXACT_TYPES:
        if a.raw != b.raw:
            idx = _first_field_diff(a, b)
            return False, {"step": step, "type": a.type,
                           "field": _field_name(a, idx)
                           if idx is not None else "<raw>",
                           "recorded": a.fields[idx]
                           if idx is not None and idx < len(a.fields)
                           else a.raw.strip(),
                           "replay": b.fields[idx]
                           if idx is not None and idx < len(b.fields)
                           else b.raw.strip()}
    elif a.type in TOL_TYPES:
        ok, div = _frames_equal_tolerant(a, b, max_diffs)
        if not ok:
            div["step"] = step
            return False, div
    else:
        # H/S-timing frames outside O/C/S: H has no step; compare raw.
        if a.raw != b.raw:
            return False, {"step": step, "type": a.type,
                           "field": "<raw>", "recorded": a.raw.strip(),
                           "replay": b.raw.strip()}
    return True, None


def _tolerant_step(step, rec_frames, rep_frames, max_diffs):
    # Content divergences in the frames both sides have are reported before
    # any frame-count difference (a cut record names the field, not
    # <frame-count>).
    for a, b in zip(rec_frames, rep_frames):
        ok, div = _compare_frame_pair(step, a, b, max_diffs)
        if not ok:
            return False, div
    if len(rec_frames) != len(rep_frames):
        longer = rep_frames if len(rep_frames) > len(rec_frames) else rec_frames
        fr = longer[min(len(rec_frames), len(rep_frames))]
        return False, {"step": step, "type": fr.type, "field": "<frame-count>",
                       "recorded": len(rec_frames), "replay": len(rep_frames)}
    return True, None


def _finish(result, json_path):
    if json_path:
        Path(json_path).parent.mkdir(parents=True, exist_ok=True)
        Path(json_path).write_text(json.dumps(result, indent=2,
                                              sort_keys=True) + "\n")


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(prog="host.tools.replay",
                                   description="Replay a .tlm telemetry record")
    parser.add_argument("file", help="recorded .tlm file")
    parser.add_argument("--tolerance", action="store_true",
                        help="float-tolerant comparison for board records")
    parser.add_argument("--json", dest="json_path", default=None,
                        help="write the result document here")
    parser.add_argument("--set", dest="sets", action="append", default=[],
                        help="extra configure override key=value")
    args = parser.parse_args(argv)
    overrides = {}
    for item in args.sets:
        key, _, raw = item.partition("=")
        try:
            value = int(raw)
        except ValueError:
            try:
                value = float(raw)
            except ValueError:
                value = raw
        overrides[key] = value
    result = replay(args.file, tolerance=args.tolerance,
                    overrides=overrides or None, json_path=args.json_path)
    if result.get("error"):
        print("replay: %s" % result["error"], file=sys.stderr)
    for err in result.get("parse_errors", []):
        print("parse error line %d: %s" % (err["line"], err["error"]),
              file=sys.stderr)
    if result["consistent"] and not result.get("parse_errors"):
        print("consistent: %d steps, %d frames" %
              (result.get("steps_completed", 0), result["frames"]))
        tt = result.get("truncated_tail")
        if tt:
            print("truncated tail: step=%s recorded=%s replay=%s partial=%d" %
                  (tt.get("step"), tt.get("recorded_bytes"),
                   tt.get("replay_bytes"), tt.get("partial_line_bytes")))
        return 0
    div = result.get("first_divergence")
    if div:
        print("divergence at step %s frame %s field %s: recorded=%s replay=%s" %
              (div.get("step"), div.get("type"), div.get("field"),
               div.get("recorded"), div.get("replay")), file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
