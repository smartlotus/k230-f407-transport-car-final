"""Telemetry contract v1 (docs/contracts/telemetry.md): encoder differential,
parser, levels, record/replay, drop accounting, level invariance, tolerance.

The C/Python encoder differential drives firmware/tests/c/telemetry_host.c with
packed u32 cases and compares against host.tools.telemetry.ReferenceEncoder,
which is written from the contract text only.
"""
import json
import random
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from corepaths import INCLUDES, TESTS_C, sources
from tools import hostcc
from host.sim.kin import binding
from host.sim.kin.binding import CarHost
from host.sim.kin.montecarlo import sample_spec
from host.sim.kin.rig import Rig
from host.sim.kin.scenario import run_scenario, DEFAULT as SCEN_DEFAULT
from host.tools import telemetry as tlm
from host.tools import replay as replay_mod
from host.tools.telemetry_recorder import TelemetryRecorder

ROOT = Path(__file__).resolve().parents[2]
PROFILES = ROOT / "host" / "sim" / "kin" / "profiles"
CONTRACT_MD = ROOT / "docs" / "contracts" / "telemetry.md"

U32 = lambda v: struct.pack("<I", int(v) & 0xFFFFFFFF)
I32 = lambda v: struct.pack("<i", int(v))


def fbits(v):
    """float or f32 bit-pattern int -> u32 word."""
    if isinstance(v, float):
        return struct.unpack("<I", struct.pack("<f", v))[0]
    return int(v) & 0xFFFFFFFF


# ---------------------------------------------------------------------------
# Case packing for telemetry_host.c (mirrors its fread order exactly)
# ---------------------------------------------------------------------------

def _pack_arm_fb(arm, w):
    w += [arm.get("applied_id", 0), fbits(arm.get("actual_yaw", 0)),
          fbits(arm.get("actual_lift", 0)), fbits(arm.get("actual_slide", 0)),
          fbits(arm.get("actual_gap", 0))]
    w += [1 if arm.get("valid") else 0, 1 if arm.get("moving") else 0,
          1 if arm.get("limit_fault") else 0, 1 if arm.get("contact") else 0,
          1 if arm.get("holding") else 0]
    return w


def _pack_sense(sense, w):
    tgt = sense.get("target", {})
    w += [sense.get("target_id", 0), sense.get("target_frame_id", 0),
          sense.get("alignment_frame_id", 0), sense.get("target_camera_id", 0),
          sense.get("alignment_camera_id", 0), fbits(tgt.get("yaw", 0)),
          fbits(tgt.get("lift", 0)), fbits(tgt.get("slide", 0)),
          fbits(tgt.get("gap", 0)), sense.get("checked_transfer", 0),
          1 if sense.get("aligned") else 0,
          1 if sense.get("placement_confirmed") else 0]
    return w


def _pack_arm_cmd(cmd, w):
    w += [cmd.get("id", 0), cmd.get("axes", 0), fbits(cmd.get("yaw", 0)),
          fbits(cmd.get("lift", 0)), fbits(cmd.get("slide", 0)),
          fbits(cmd.get("gap", 0)), 1 if cmd.get("close") else 0]
    return w


def pack_case(config, step, status, port_accepted=0xFFFFFFFF):
    """One differential case -> little-endian u32 stream for telemetry_host."""
    w = [config.get("telemetry_level", 0), config.get("config_id", 0),
         config.get("drill", 0)]
    wheel = step.get("wheel", {})
    arm = step.get("arm", {})
    w += [step["step"], step.get("now_ms", 0), step.get("buttons", 0),
          1 if step.get("wheel_ok") else 0, wheel.get("ms", 0)]
    w += [int(p) for p in (wheel.get("pulses") or [0] * 4)[:4]]
    w += [wheel.get("move_id", 0), 1 if wheel.get("move_done") else 0,
          1 if step.get("arm_ok") else 0, arm.get("ms", 0)]
    w = _pack_arm_fb(arm, w)
    gyro = step.get("gyro", [])
    # The harness reads the raw count word, caps the variable at 8, then reads
    # that many samples — send the raw word and at most 8 samples.
    raw_count = int(step.get("gyro_count", len(gyro)))
    count = min(raw_count, 8, len(gyro))
    w.append(raw_count & 0xFF)
    for g in gyro[:count]:
        w += [g.get("ms", 0), fbits(g.get("ax", 0)), fbits(g.get("ay", 0)),
              fbits(g.get("yaw_rate", 0)), 1 if g.get("stationary") else 0]
    vision = bytes(step.get("vision", b""))[:512]
    radar = bytes(step.get("radar", b""))[:512]
    w.append(len(vision))
    w += list(vision)
    w.append(len(radar))
    w += list(radar)
    w += [1 if step.get("sense_called") else 0, 1 if step.get("sense_ok") else 0]
    w = _pack_sense(step.get("sense", {}), w)
    w += [step.get("calls", 0), step.get("wheel_kind", 0)]
    w += [fbits(v) for v in (step.get("rpm") or [0.0] * 4)[:4]]
    w += [int(p) for p in (step.get("rel_pulses") or [0] * 4)[:4]]
    w += [step.get("rel_move_id", 0),
          1 if step.get("arm_cmd_called") else 0]
    w = _pack_arm_cmd(step.get("arm_cmd", {}), w)
    vout = bytes(step.get("vision_out", b""))
    rout = bytes(step.get("radar_out", b""))
    w += [len(vout), len(rout), tlm.crc16_ccitt(vout),
          tlm.crc16_ccitt(rout)]

    pose = status.get("pose", {})
    twist = status.get("twist", {})
    scan = status.get("scan", {})
    tr = status.get("transfer", {})
    bt = status.get("base_target", {})
    w += [status.get("state", 0), status.get("stop", 0), status.get("zone", 0),
          status.get("round_id", 0), status.get("now_ms", 0),
          status.get("elapsed_ms", 0), status.get("idle_ms", 0)]
    for name in ("time_up", "stationary", "wheels_still", "slip",
                 "motion_allowed", "motors_enabled", "route_ready",
                 "vision_alive", "vision_mode_confirmed", "may_hold",
                 "holding", "bias_ready"):
        w.append(1 if status.get(name) else 0)
    w += [status.get("loc", 0), fbits(pose.get("x_mm", 0)),
          fbits(pose.get("y_mm", 0)), fbits(pose.get("yaw_rad", 0)),
          fbits(status.get("sigma_major_mm", 0)),
          fbits(status.get("sigma_yaw_rad", 0)),
          fbits(status.get("gyro_bias", 0)),
          fbits(status.get("speed_limit_mm_s", 0)),
          fbits(twist.get("vx_mm_s", 0)), fbits(twist.get("vy_mm_s", 0)),
          fbits(twist.get("yaw_rate_rad_s", 0)),
          fbits(status.get("lane_clearance_mm", 0)),
          status.get("radar", 0), status.get("failed_stage", 0),
          status.get("grid_count", 0), status.get("turn_fallbacks", 0),
          scan.get("mode", 0), scan.get("station", 0), scan.get("target_id", 0),
          status.get("vision_accepted", 0), status.get("vision_rejected", 0),
          status.get("feature_frames", 0),
          status.get("mission", 0), status.get("mission_fault", 0),
          status.get("stage", 0), status.get("waypoint", 0),
          status.get("operation", 0),
          tr.get("id", 0), tr.get("station", 0), tr.get("batch", 0),
          tr.get("color", 0), tr.get("slot", 0), tr.get("layer", 0),
          1 if tr.get("pick") else 0, 1 if tr.get("carrier") else 0,
          fbits(bt.get("x_mm", 0)), fbits(bt.get("y_mm", 0)),
          fbits(bt.get("yaw_deg", 0)),
          status.get("grip_stage", 0), status.get("grip_fault", 0)]
    for key in ("cargo", "process", "buffer", "buffer_layers"):
        w += [int(v) for v in (status.get(key) or [0, 0, 0])[:3]]
    task = str(status.get("task", ""))
    tb = [ord(c) & 0xFF for c in task[:16]]
    w.append(len(tb))
    w += tb
    w += [status.get("drill", 0), status.get("follow_state", 0),
          status.get("follow_reached", 0), status.get("radar_scans", 0),
          status.get("route_scan", 0), port_accepted & 0xFFFFFFFF]
    return b"".join(U32(v) for v in w)


# ---------------------------------------------------------------------------
# Random case generator (fixed seed; covers every frame's emission conditions)
# ---------------------------------------------------------------------------

_STEPS = [1, 2, 3, 4, 5, 6, 19, 20, 21, 99, 100, 101, 499, 500, 501, 502,
          999, 1000, 1001, 4096, 12345]
_TASKS = ["", "521+231+125+312", "A" * 15, "B" * 16, "9" * 20,
          "x\x00y", "tilde~dash-", "MixedCase42", "caf\u00e9", "tab\there"]


def _rfloat(rng):
    """Random f32 bit pattern: full u32 space (NaN/Inf/-0/denormal included)."""
    return rng.getrandbits(32)


def _rsmall(rng):
    return rng.uniform(-1200.0, 1200.0)


def _pick(rng, seq):
    return seq[rng.randrange(len(seq))]


def _gen_status(rng, step_no):
    pose = {"x_mm": _rfloat(rng) if rng.random() < 0.6 else _rsmall(rng),
            "y_mm": _rfloat(rng) if rng.random() < 0.6 else _rsmall(rng),
            "yaw_rad": _rfloat(rng) if rng.random() < 0.6 else rng.uniform(-3.2, 3.2)}
    st = {
        "state": _pick(rng, [0, 1, 1, 2, 2, 3, 4]),
        "stop": rng.randrange(8),
        "zone": _pick(rng, [1, 2]),
        "round_id": rng.randrange(0, 6),
        "now_ms": step_no * 10 + rng.randrange(0, 10),
        "elapsed_ms": rng.randrange(0, 200000),
        "idle_ms": rng.randrange(0, 60000),
        "time_up": rng.random() < 0.1,
        "stationary": rng.random() < 0.3,
        "wheels_still": rng.random() < 0.3,
        "slip": rng.random() < 0.1,
        "motion_allowed": rng.random() < 0.8,
        "motors_enabled": rng.random() < 0.7,
        "route_ready": rng.random() < 0.7,
        "vision_alive": rng.random() < 0.8,
        "vision_mode_confirmed": rng.random() < 0.6,
        "may_hold": rng.random() < 0.2,
        "holding": rng.random() < 0.2,
        "bias_ready": rng.random() < 0.8,
        "loc": _pick(rng, [0, 1, 1, 2, 3]),
        "pose": pose,
        "sigma_major_mm": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 60),
        "sigma_yaw_rad": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 0.2),
        "gyro_bias": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-0.1, 0.1),
        "speed_limit_mm_s": _pick(rng, [0.0, 250.0, 400.0, 800.0, _rsmall(rng)]),
        "twist": {"vx_mm_s": _rfloat(rng) if rng.random() < 0.5 else _rsmall(rng),
                  "vy_mm_s": _rfloat(rng) if rng.random() < 0.5 else _rsmall(rng),
                  "yaw_rate_rad_s": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-3, 3)},
        "lane_clearance_mm": _pick(rng, [0.0, 11.0, 50.76, 1e9, _rsmall(rng)]),
        "radar": _pick(rng, [0, 1, 2, 3, 4, 5, 6]),
        "failed_stage": _pick(rng, [0, 1, 2, 3, 4, 5, 6, 7, 255]),
        "grid_count": rng.randrange(0, 5),
        "turn_fallbacks": rng.randrange(0, 4),
        "scan": {"mode": rng.randrange(0, 3), "station": rng.randrange(0, 4),
                 "target_id": rng.randrange(0, 9)},
        "vision_accepted": rng.randrange(0, 5000),
        "vision_rejected": rng.randrange(0, 200),
        "feature_frames": rng.randrange(0, 5000),
        "mission": _pick(rng, [0, 0, 1, 2, 3, 4, 5, 6]),
        "mission_fault": rng.randrange(0, 5),
        "stage": rng.randrange(0, 8),
        "waypoint": rng.randrange(0, 40),
        "operation": rng.randrange(0, 6),
        "transfer": {"id": rng.randrange(0, 9), "station": rng.randrange(0, 4),
                     "batch": rng.randrange(0, 3), "color": rng.randrange(0, 4),
                     "slot": rng.randrange(0, 4), "layer": rng.randrange(0, 4),
                     "pick": rng.random() < 0.5, "carrier": rng.random() < 0.3},
        "base_target": {"x_mm": _rfloat(rng) if rng.random() < 0.5 else _rsmall(rng),
                        "y_mm": _rfloat(rng) if rng.random() < 0.5 else _rsmall(rng),
                        "yaw_deg": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-180, 180)},
        "grip_stage": rng.randrange(0, 13),
        "grip_fault": rng.randrange(0, 6),
        "cargo": [rng.randrange(0, 4) for _ in range(3)],
        "process": [rng.randrange(0, 3) for _ in range(3)],
        "buffer": [rng.randrange(0, 4) for _ in range(3)],
        "buffer_layers": [rng.randrange(0, 3) for _ in range(3)],
        "task": _pick(rng, _TASKS),
        "drill": _pick(rng, [0, 0, 1, 6, 7]),
        "follow_state": _pick(rng, [0, 1, 2, 3, 4, 5]),
        "follow_reached": rng.randrange(0, 40),
        "radar_scans": rng.randrange(0, 5),
        "route_scan": rng.randrange(0, 5),
        "now_ms": step_no * 10,
    }
    return st


def _gen_step(rng, step_no, prev):
    """One TelemetryStep dict; `prev` lets ~35% of cases repeat content so the
    A/C/S change-detection branches see both outcomes."""
    clone = prev is not None and rng.random() < 0.35
    gyro = []
    for _ in range(rng.choice([0, 0, 1, 1, 1, 2, 3, 8])):
        # ms is a u32 timestamp in the C struct: keep it non-negative so the
        # packed word and the Python dict carry the same value.
        gyro.append({"ms": max(0, step_no * 10 - rng.randrange(0, 30)),
                     "ax": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-12, 12),
                     "ay": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-12, 12),
                     "yaw_rate": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-4, 4),
                     "stationary": rng.random() < 0.5})
    vlen = rng.choice([0, 0, 1, 17, 95, 96, 97, 200, 384, 512])
    rlen = rng.choice([0, 0, 1, 95, 96, 97, 200, 280, 512])
    kind = rng.choice([0, 1, 1, 1, 2])
    if clone and prev is not None:
        arm = dict(prev.get("arm", {}))
        arm_cmd = dict(prev.get("arm_cmd", {}))
        sense = prev.get("sense")
    else:
        arm = {"ms": step_no * 10 - 5, "applied_id": rng.randrange(0, 60),
               "actual_yaw": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-180, 180),
               "actual_lift": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 500),
               "actual_slide": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 200),
               "actual_gap": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 100),
               "valid": rng.random() < 0.9, "moving": rng.random() < 0.4,
               "limit_fault": rng.random() < 0.05, "contact": rng.random() < 0.3,
               "holding": rng.random() < 0.3}
        arm_cmd = {"id": rng.randrange(0, 60), "axes": rng.randrange(0, 16),
                   "yaw": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-180, 180),
                   "lift": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 500),
                   "slide": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 200),
                   "gap": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 100),
                   "close": rng.random() < 0.5}
        sense = {"target_id": rng.randrange(0, 9),
                 "target_frame_id": rng.randrange(0, 500),
                 "alignment_frame_id": rng.randrange(0, 500),
                 "target_camera_id": rng.randrange(0, 3),
                 "alignment_camera_id": rng.randrange(0, 3),
                 "target": {"yaw": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(-3, 3),
                            "lift": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 500),
                            "slide": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 200),
                            "gap": _rfloat(rng) if rng.random() < 0.5 else rng.uniform(0, 100)},
                 "checked_transfer": rng.randrange(0, 9),
                 "aligned": rng.random() < 0.7,
                 "placement_confirmed": rng.random() < 0.4}
    sense_called = rng.random() < 0.25
    sense_ok = sense_called and rng.random() < 0.8
    vision_out = bytes(rng.getrandbits(8) for _ in range(rng.choice([0, 0, 4, 16, 64])))
    radar_out = bytes(rng.getrandbits(8) for _ in range(rng.choice([0, 0, 2, 8, 40])))
    return {
        "step": step_no, "now_ms": step_no * 10 + rng.randrange(0, 10),
        "buttons": rng.choice([0, 1, 2, 4 | (rng.randrange(4) << 4),
                               rng.randrange(256)]),
        "wheel_ok": rng.random() < 0.9,
        "wheel": {"ms": step_no * 10, "move_id": rng.randrange(0, 500),
                  "move_done": rng.random() < 0.3,
                  "pulses": [rng.randint(-2**31, 2**31 - 1) for _ in range(4)]},
        "arm_ok": rng.random() < 0.9, "arm": arm,
        "gyro_count": len(gyro), "gyro": gyro,
        "vision": bytes(rng.getrandbits(8) for _ in range(vlen)),
        "radar": bytes(rng.getrandbits(8) for _ in range(rlen)),
        "sense_called": sense_called, "sense_ok": sense_ok, "sense": sense,
        "calls": rng.choice([rng.randrange(0, 8192), rng.randrange(0, 4096),
                             4095, 0, 1023 + 2048 * rng.randrange(2)]),
        "wheel_kind": kind,
        "rpm": [_rfloat(rng) if rng.random() < 0.6 else rng.uniform(-600, 600)
                for _ in range(4)] if kind == 1 else [0] * 4,
        "rel_pulses": [rng.randint(-2**20, 2**20) for _ in range(4)] if kind == 2 else [0] * 4,
        "rel_move_id": rng.randrange(0, 500) if kind == 2 else 0,
        "arm_cmd_called": rng.random() < 0.2, "arm_cmd": arm_cmd,
        "vision_out": vision_out, "radar_out": radar_out,
    }


def _gen_cases(n, seed):
    rng = random.Random(seed)
    cases = []
    prev_step = None
    step_no = 0
    for _ in range(n):
        step_no = _pick(rng, _STEPS) if rng.random() < 0.7 else step_no + rng.randrange(1, 4)
        level = rng.choice([0, 0, 1, 1, 2, 2, 2, 2])
        cfg = {"telemetry_level": level, "config_id": rng.getrandbits(32),
               "drill": _pick(rng, [0, 0, 1, 6, 7])}
        step = _gen_step(rng, step_no, prev_step)
        st = _gen_status(rng, step_no)
        pa = rng.choice([0xFFFFFFFF, 0xFFFFFFFF, 1, 1, 0])
        cases.append((cfg, step, st, pa))
        prev_step = step
    return cases


def _run_harness(cases, capacity=16384, mask=0xFFFF):
    exe = hostcc.build(
        [TESTS_C / "telemetry_host.c", *sources("app/telemetry.c")],
        "telemetry_host", includes=INCLUDES)
    # The stream opens with one u32 port_mask (fixed for the whole run, like a
    # real Car_Init), then the packed cases.
    blob = U32(mask) + b"".join(pack_case(cfg, st_, status, pa)
                              for cfg, st_, status, pa in cases)
    proc = subprocess.run([str(exe), str(capacity)], input=blob,
                          capture_output=True, timeout=120)
    if proc.returncode != 0:
        raise RuntimeError("telemetry_host failed: " + proc.stderr.decode())
    out = proc.stdout
    results = []
    pos = 0
    for _ in cases:
        (tag,) = struct.unpack_from("<I", out, pos)
        pos += 4
        if tag == 0xFFFFFFFF:
            dframes, dbytes = struct.unpack_from("<II", out, pos)
            pos += 8
            results.append(("drop", dframes, dbytes))
        else:
            (n,) = struct.unpack_from("<I", out, pos)
            pos += 4
            results.append(out[pos:pos + n])
            pos += n
    assert pos == len(out), "harness output trailing bytes"
    return results


def _py_encode_all(cases, capacity, mask=0xFFFF):
    enc = tlm.ReferenceEncoder(port_mask=mask)
    results = []
    for cfg, step, status, pa in cases:
        res = enc.encode(step, status, cfg, capacity=capacity)
        if isinstance(res, tuple):
            _, frames, nbytes = res
            enc.port_result(False, frames, nbytes)
            results.append(("drop", frames, nbytes))
        elif res:
            if pa != 0xFFFFFFFF:
                enc.port_result(pa != 0, res.count(b"\n"), len(res))
            results.append(res)
        else:
            results.append(b"")
    return results


class EncoderDifferentialTests(unittest.TestCase):
    """C encoder vs the contract-only Python reference, >= 500 random steps."""

    @classmethod
    def setUpClass(cls):
        cls.cases = _gen_cases(560, seed=20260707)

    def test_c_python_byte_identical_560_steps(self):
        c_out = _run_harness(self.cases)
        py_out = _py_encode_all(self.cases, capacity=16384)
        self.assertEqual(len(c_out), len(py_out))
        bad = [i for i, (a, b) in enumerate(zip(c_out, py_out)) if a != b]
        self.assertEqual(bad, [], "first diffs at cases %s" % bad[:5])

    def test_drop_path_small_capacity(self):
        cases = _gen_cases(160, seed=99)[:160]
        c_out = _run_harness(cases, capacity=300)
        py_out = _py_encode_all(cases, capacity=300)
        bad = [i for i, (a, b) in enumerate(zip(c_out, py_out)) if a != b]
        self.assertEqual(bad, [], "drop-path diffs at %s" % bad[:5])
        # Sanity: the small capacity really did drop some blocks.
        self.assertTrue(any(isinstance(r, tuple) for r in c_out))

    def test_port_mask_reaches_h_frame(self):
        """A non-default CarPorts mask (e.g. a board record's) is encoded into
        the H frame identically by C and the Python reference."""
        cases = _gen_cases(40, seed=31337)[:40]
        mask = 65435   # 0xFFFF minus wheels_move_rel/arm_command/arm_read
        c_out = _run_harness(cases, mask=mask)
        py_out = _py_encode_all(cases, capacity=16384, mask=mask)
        bad = [i for i, (a, b) in enumerate(zip(c_out, py_out)) if a != b]
        self.assertEqual(bad, [], "mask diffs at %s" % bad[:5])
        h = next(b for b in c_out if isinstance(b, (bytes, bytearray))
                 and b.startswith(b"$T,H,"))
        self.assertIn(b",65435*", h)

    def test_crc16_matches_c_implementation(self):
        """Python crc16_ccitt vs C Telemetry_Crc16 on fixed vectors."""
        exe = hostcc.build(
            [TESTS_C / "telemetry_host.c", *sources("app/telemetry.c")],
            "telemetry_host", includes=INCLUDES)
        self.assertEqual(tlm.crc16_ccitt(b"123456789"), 0x29B1)
        vectors = [b"", b"\x00", bytes(range(256)), b"\xAA\x55" * 40,
                   bytes(range(200)), b"\xFF" * 513]
        for vec in vectors:
            hexs = vec.hex().upper()
            proc = subprocess.run([str(exe), "16384", "crc:" + hexs],
                                  capture_output=True, text=True, timeout=30)
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertEqual(int(proc.stdout.strip(), 16),
                             tlm.crc16_ccitt(vec), "crc16 mismatch on %d bytes"
                             % len(vec))


# ---------------------------------------------------------------------------
# Parser tests
# ---------------------------------------------------------------------------

class ParserTests(unittest.TestCase):
    def _stream(self):
        enc = tlm.ReferenceEncoder()
        cfg = {"telemetry_level": 2, "config_id": 0x6C56A38F, "drill": 0}
        blocks = []
        for step in range(1, 4):
            t = {"step": step, "now_ms": step * 10, "buttons": 1,
                 "wheel_ok": 1,
                 "wheel": {"ms": step * 10, "pulses": [10, -10, 10, -10],
                           "move_id": step, "move_done": 0},
                 "arm_ok": 1, "arm": {"ms": step * 10, "applied_id": 3,
                                      "actual_yaw": 0.5, "actual_lift": 200.0,
                                      "actual_slide": 30.0, "actual_gap": 10.0,
                                      "valid": 1, "moving": 0,
                                      "limit_fault": 0, "contact": 1,
                                      "holding": 0},
                 "gyro_count": 1,
                 "gyro": [{"ms": step * 10 - 2, "ax": 0.01, "ay": 0.0,
                           "yaw_rate": 0.02, "stationary": 1}],
                 "vision": bytes(range(4)) if step == 2 else b"",
                 "radar": b"\x01\x02" if step == 3 else b"",
                 "sense_called": step == 3, "sense_ok": step == 3,
                 "sense": {"target_id": 5, "target_frame_id": 9,
                           "alignment_frame_id": 10, "target_camera_id": 1,
                           "alignment_camera_id": 2,
                           "target": {"yaw": 0.1, "lift": 210.0,
                                      "slide": 35.0, "gap": 12.0},
                           "checked_transfer": 5, "aligned": 1,
                           "placement_confirmed": 0},
                 "calls": 1 | 2 | 64 | 128, "wheel_kind": 1,
                 "rpm": [100.0, -100.0, 100.0, -100.0], "rel_pulses": [0] * 4,
                 "rel_move_id": 0, "arm_cmd_called": step == 1,
                 "arm_cmd": {"id": 7, "axes": 15, "yaw": 1.0, "lift": 210.0,
                             "slide": 35.0, "gap": 12.0, "close": 1},
                 "vision_out": b"\x01\x02\x03\x04" if step == 2 else b"",
                 "radar_out": b"\x05\x06" if step == 3 else b""}
            st = {"state": 2, "stop": 0, "zone": 1, "round_id": step,
                  "elapsed_ms": step * 100, "idle_ms": 0,
                  "motion_allowed": 1, "motors_enabled": 1, "route_ready": 1,
                  "vision_alive": 1, "vision_mode_confirmed": 1,
                  "bias_ready": 1, "loc": 1,
                  "pose": {"x_mm": 100.0 * step, "y_mm": -50.0,
                           "yaw_rad": 0.25},
                  "sigma_major_mm": 5.0, "sigma_yaw_rad": 0.01,
                  "gyro_bias": 0.001, "speed_limit_mm_s": 400.0,
                  "twist": {"vx_mm_s": 399.0, "vy_mm_s": 0.0,
                            "yaw_rate_rad_s": 0.0},
                  "lane_clearance_mm": 50.0, "radar": 5, "failed_stage": 255,
                  "grid_count": 1, "turn_fallbacks": 0,
                  "scan": {"mode": 1, "station": 2, "target_id": 5},
                  "vision_accepted": 10 * step, "vision_rejected": 0,
                  "feature_frames": 8 * step, "mission": 1, "mission_fault": 0,
                  "stage": 1, "waypoint": step, "operation": 1,
                  "transfer": {"id": 5, "station": 2, "batch": 0, "color": 3,
                               "slot": 2, "layer": 1, "pick": 1, "carrier": 0},
                  "base_target": {"x_mm": 550.0, "y_mm": -280.0,
                                  "yaw_deg": 30.0},
                  "grip_stage": 4, "grip_fault": 0,
                  "cargo": [3, 1, 0], "process": [0, 0, 0],
                  "buffer": [3, 1, 0], "buffer_layers": [1, 0, 0],
                  "task": "521+231+125+312", "drill": 0, "follow_state": 2,
                  "follow_reached": step, "now_ms": step * 10}
            blocks.append(enc.encode(t, st, cfg))
        return b"".join(blocks)

    def test_parse_roundtrip(self):
        data = self._stream()
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        types = [f.type for f in frames]
        for want in ("H", "I", "A", "G", "V", "R", "E", "O", "C", "S"):
            self.assertIn(want, types)
        by_step = tlm.frames_by_step(frames)
        self.assertEqual(by_step[1][0].type, "H")
        i_steps = [f.step for f in frames if f.type == "I"]
        self.assertEqual(i_steps, [1, 2, 3])
        # frame_dict typed access
        o = next(f for f in frames if f.type == "O" and f.step == 2)
        d = tlm.frame_dict(o)
        self.assertEqual(d["kind"], 1)
        self.assertAlmostEqual(d["w"][0], 100.0)
        e = next(f for f in frames if f.type == "E")
        self.assertEqual(tlm.frame_dict(e)["target_id"], 5)

    def test_bad_checksum_counted_with_line(self):
        data = self._stream()
        lines = data.splitlines(keepends=True)
        # Corrupt the checksum of line 2 (an I frame).
        bad = lines[1]
        star = bad.rindex(b"*")
        lines[1] = bad[:star + 1] + (b"0" if bad[star + 1:star + 2] != b"0" else b"1") \
            + bad[star + 2:]
        frames, errors = tlm.parse_stream(b"".join(lines))
        self.assertEqual(len(errors), 1)
        self.assertEqual(errors[0]["line"], 2)
        self.assertIn("checksum", errors[0]["error"])
        # The corrupted frame is dropped; parsing continues.
        self.assertTrue(any(f.type == "S" for f in frames))

    def test_bad_field_count_and_unknown_type(self):
        # Build a valid X frame via the encoder for a real checksum.
        enc = tlm.ReferenceEncoder()
        enc.pending_frames, enc.pending_bytes = 2, 30
        blk = enc.encode({"step": 7, "now_ms": 70}, {"now_ms": 70},
                         {"telemetry_level": 1})
        xline = blk.splitlines(keepends=True)[-1]

        def fix(raw):
            star = raw.index(b"*")
            body = raw[1:star]
            x = tlm.checksum(body)
            return raw[:star + 1] + ("%02X\n" % x).encode()
        bad_i = fix(b"$T,I,1,2*00\n")
        bad_type = fix(b"$T,Q,1,2,3*00\n")
        data = xline + bad_i + bad_type
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(len(frames), 1)
        self.assertEqual(len(errors), 2)
        self.assertEqual({e["line"] for e in errors}, {2, 3})

    def test_vr_chunking_and_contract_examples(self):
        enc = tlm.ReferenceEncoder()
        step = {"step": 1, "now_ms": 10, "buttons": 0, "wheel_ok": 0,
                "wheel": {}, "arm_ok": 0, "arm": {},
                "gyro_count": 0, "gyro": [],
                "vision": bytes(range(200)), "radar": bytes(range(150)),
                "sense_called": 0, "calls": 0, "wheel_kind": 0,
                "vision_out": b"", "radar_out": b""}
        st = {"now_ms": 10}
        blk = enc.encode(step, st, {"telemetry_level": 2,
                                    "config_id": 0x1234, "drill": 0})
        frames, errors = tlm.parse_stream(blk)
        self.assertEqual(errors, [])
        v = [f for f in frames if f.type == "V"]
        r = [f for f in frames if f.type == "R"]
        self.assertEqual(len(v), 3)   # 96 + 96 + 8
        self.assertEqual(len(r), 2)   # 96 + 54
        self.assertEqual(b"".join(bytes.fromhex(f.fields[1]) for f in v),
                         bytes(range(200)))
        # Contract doc examples parse cleanly.
        text = CONTRACT_MD.read_text()
        ex = text.split("## 示例", 1)[1]
        ex_lines = [ln for ln in ex.splitlines() if ln.startswith("$T,")]
        self.assertGreaterEqual(len(ex_lines), 10)
        eframes, eerrors = tlm.parse_stream(("\n".join(ex_lines) + "\n").encode())
        self.assertEqual(eerrors, [])
        self.assertEqual(len(eframes), len(ex_lines))
        h = tlm.frame_dict(eframes[0])
        self.assertEqual(h["config_id"], "6C56A38F")
        self.assertEqual(h["level"], 2)
        x = tlm.frame_dict(eframes[-1])
        self.assertEqual((x["dropped_frames"], x["dropped_bytes"]), (8, 675))


# ---------------------------------------------------------------------------
# Level semantics via the host core (no plant/K230: fast)
# ---------------------------------------------------------------------------

def _host_stream(level, steps, configure=None):
    car = CarHost()
    car.reset()
    car.configure("telemetry_level", level)
    for k, v in (configure or {}).items():
        assert car.configure(k, v), k
    car.init()
    out = bytearray()
    for i in range(1, steps + 1):
        car.set_clock(i * 10)
        car.set_buttons(0, 0, 1)
        car.set_wheels(i * 10, [0, 0, 0, 0], 0, 0, 0)
        car.push_imu(i * 10 - 2, 0.01, -0.005, 0.02, 1)
        if i == 3:
            car.feed_vision(b"\x01\x02\x03\x04")
            car.feed_radar(b"\xAA\x55")
        car.step()
        out += car.take_telemetry()
    return bytes(out)


def _carhost_record(path, steps, configure=None):
    """Deterministic bare-CarHost run -> .tlm file plus a minimal sidecar.
    Used by the truncation tests: small, fast, and replayable because every
    input is injected identically on replay."""
    car = CarHost()
    car.reset()
    car.configure("telemetry_level", 2)
    for k, v in (configure or {}).items():
        assert car.configure(k, v), k
    car.init()
    blocks = []
    for i in range(1, steps + 1):
        car.set_clock(i * 10)
        car.set_buttons(0, 0, 1)
        car.set_wheels(i * 10, [0, 0, 0, 0], 0, 0, 0)
        car.push_imu(i * 10 - 2, 0.01, -0.005, 0.02, 1)
        if i == 3:
            car.feed_vision(b"\x01\x02\x03\x04")
            car.feed_radar(b"\xAA\x55")
        car.step()
        blocks.append(car.take_telemetry())
    data = b"".join(blocks)
    Path(path).write_bytes(data)
    Path(str(path) + ".json").write_text(json.dumps({
        "source": "host",
        "configure": dict(configure or {}),
        "telemetry_level": 2}) + "\n")
    return data


class LevelTests(unittest.TestCase):
    def test_level0_silent(self):
        data = _host_stream(0, 20)
        self.assertEqual(data, b"")

    def test_level1_only_h_and_s(self):
        data = _host_stream(1, 12)
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        self.assertTrue(frames)
        self.assertTrue(all(f.type in ("H", "S") for f in frames))
        s_steps = sorted({f.step for f in frames if f.type == "S"})
        self.assertEqual(s_steps, [1, 5, 10])
        self.assertEqual(frames[0].type, "H")

    def test_level2_full_stream_and_i_continuity(self):
        data = _host_stream(2, 8)
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        i_steps = [f.step for f in frames if f.type == "I"]
        self.assertEqual(i_steps, list(range(1, 9)))
        types = {f.type for f in frames}
        self.assertTrue({"I", "O", "S"} <= types)

    def test_h_every_500_steps(self):
        data = _host_stream(2, 505)
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        by_step = tlm.frames_by_step(frames)
        self.assertEqual(by_step[1][0].type, "H")
        self.assertEqual(by_step[501][0].type, "H")
        # Exactly two H frames in 505 steps.
        self.assertEqual(sum(1 for f in frames if f.type == "H"), 2)


# ---------------------------------------------------------------------------
# R1: truncated record endings (contract section 4, rule 1)
# ---------------------------------------------------------------------------

def _line_offsets(data):
    """Byte offset of each line start, parallel to splitlines(keepends)."""
    offs, pos = [], 0
    for ln in data.splitlines(keepends=True):
        offs.append(pos)
        pos += len(ln)
    return offs


def _find_line(data, prefix, step_field=None):
    """(index, offset, line) of the first line starting with prefix whose
    step field (3rd comma field) equals step_field when given."""
    offs = _line_offsets(data)
    for i, ln in enumerate(data.splitlines(keepends=True)):
        if not ln.startswith(prefix):
            continue
        if step_field is not None:
            fields = ln[1:].split(b",")
            # "$T,S,<step>,..." -> after '$': T,S,<step>
            if int(fields[2]) != step_field:
                continue
        return i, offs[i], ln
    raise AssertionError("line not found: %r step=%r" % (prefix, step_field))


class TruncationTests(unittest.TestCase):
    """Serial captures end mid-step: a dangling partial line is dropped, and a
    last step whose recorded bytes are a strict prefix of the replay block is
    truncation, not divergence (exit code stays 0)."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.base = Path(cls.tmp.name) / "trunc.tlm"
        cls.data = _carhost_record(cls.base, 12)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def _write(self, name, data):
        p = Path(self.tmp.name) / name
        p.write_bytes(data)
        return p

    def test_midline_truncation_is_consistent(self):
        # Cut inside step 10's S line (S is due at step % 5 == 0): the partial
        # line is dropped, step 10's earlier frames are a strict prefix.
        _, off, sline = _find_line(self.data, b"$T,S,", step_field=10)
        cut = off + len(sline) // 2
        path = self._write("midline.tlm", self.data[:cut])
        res = replay_mod.replay(str(path))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertEqual(res["parse_errors"], [])
        tt = res["truncated_tail"]
        self.assertIsNotNone(tt)
        self.assertEqual(tt["step"], 10)
        self.assertGreater(tt["recorded_bytes"], 0)
        self.assertGreater(tt["replay_bytes"], tt["recorded_bytes"])
        self.assertGreater(tt["partial_line_bytes"], 0)
        self.assertEqual(res["steps_completed"], 9)
        # Same under --tolerance.
        res_tol = replay_mod.replay(str(path), tolerance=True)
        self.assertTrue(res_tol["consistent"], res_tol.get("first_divergence"))
        self.assertEqual(res_tol["truncated_tail"]["step"], 10)
        # CLI exits 0.
        proc = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.replay", str(path)],
            capture_output=True, text=True, cwd=str(ROOT))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        self.assertIn("truncated tail", proc.stdout)

    def test_cut_after_o_frame_on_s_due_step(self):
        # Step 10's block ends with S; keep everything through O's newline so
        # the recorded step is complete-but-incomplete (no partial line).
        _, off_o, oline = _find_line(self.data, b"$T,O,", step_field=10)
        end_o = off_o + len(oline)
        path = self._write("after-o.tlm", self.data[:end_o])
        res = replay_mod.replay(str(path))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertEqual(res["parse_errors"], [])
        tt = res["truncated_tail"]
        self.assertIsNotNone(tt)
        self.assertEqual(tt["step"], 10)
        self.assertEqual(tt["partial_line_bytes"], 0)
        self.assertGreater(tt["replay_bytes"], tt["recorded_bytes"])

    def test_partial_line_of_next_step_i(self):
        # Steps 1-10 complete, then the first bytes of step 11's I line with
        # no newline: step is null, partial_line_bytes > 0.
        _, off_i, _ = _find_line(self.data, b"$T,I,", step_field=11)
        path = self._write("next-i.tlm", self.data[:off_i + 20])
        res = replay_mod.replay(str(path))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertEqual(res["parse_errors"], [])
        tt = res["truncated_tail"]
        self.assertIsNotNone(tt)
        self.assertIsNone(tt["step"])
        self.assertEqual(tt["partial_line_bytes"], 20)
        self.assertEqual(res["steps_completed"], 10)

    def test_early_divergence_beats_truncation(self):
        # Same mid-line cut as test 1, plus a wheel-pulse edit in step 3: the
        # divergence is reported at the edited step, not masked as truncation.
        _, off, sline = _find_line(self.data, b"$T,S,", step_field=10)
        data = bytearray(self.data[:off + len(sline) // 2])
        # Step 3's I frame sits well before the cut; its offset is unchanged.
        i_idx, i_off, iline = _find_line(self.data, b"$T,I,", step_field=3)
        raw = bytearray(iline)
        star = raw.rindex(b"*")
        inner = raw[1:star].split(b",")
        inner[7] = str(int(inner[7]) + 1).encode()   # p0 += 1
        inner2 = b",".join(inner)
        fixed = b"$" + inner2 + ("*%02X\n" % tlm.checksum(inner2)).encode()
        assert len(fixed) == len(iline)
        data[i_off:i_off + len(iline)] = fixed
        path = self._write("early-div.tlm", bytes(data))
        res = replay_mod.replay(str(path))
        self.assertFalse(res["consistent"])
        self.assertIsNotNone(res["first_divergence"])
        self.assertLess(res["first_divergence"]["step"], 11)
        self.assertIsNone(res["truncated_tail"])

    def test_modified_last_step_o_is_divergence_not_truncation(self):
        # Complete record; bump one rpm bit-pattern low bit in step 12's O
        # frame (checksum recomputed). Not a prefix -> real divergence.
        _, off, oline = _find_line(self.data, b"$T,O,", step_field=12)
        raw = bytearray(oline)
        star = raw.rindex(b"*")
        inner = raw[1:star].split(b",")
        # O fields after T,O: step,calls,kind,w0.. -> w0 at index 5
        w0 = int(inner[5], 16)
        inner[5] = ("%08X" % ((w0 + 1) & 0xFFFFFFFF)).encode()
        inner2 = b",".join(inner)
        fixed = b"$" + inner2 + ("*%02X\n" % tlm.checksum(inner2)).encode()
        assert len(fixed) == len(oline)
        data = self.data[:off] + fixed + self.data[off + len(oline):]
        path = self._write("bad-o.tlm", data)
        res = replay_mod.replay(str(path))
        self.assertFalse(res["consistent"])
        div = res["first_divergence"]
        self.assertEqual(div["step"], 12)
        self.assertEqual(div["type"], "O")
        self.assertIsNone(res["truncated_tail"])

    def test_complete_record_has_null_truncated_tail(self):
        res = replay_mod.replay(str(self.base))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertIsNone(res["truncated_tail"])
        self.assertEqual(res["steps_completed"], 12)


class ToleranceTruncationTests(unittest.TestCase):
    """m1-7c: under --tolerance the truncated-tail prefix rule compares
    frames (each pair under the tolerance rules), not bytes — a recorded
    float may differ inside the allowance without breaking the prefix.
    Content divergences are reported before frame-count differences."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.base = Path(cls.tmp.name) / "tol-trunc.tlm"
        cls.data = _carhost_record(cls.base, 12)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def _write(self, name, data):
        p = Path(self.tmp.name) / name
        p.write_bytes(data)
        return p

    def _edit_o(self, step, index, value):
        """Record bytes with step's O frame field `index` (in the comma
        fields after '$') replaced by `value`; checksum recomputed."""
        _, off, oline = _find_line(self.data, b"$T,O,", step_field=step)
        raw = bytearray(oline)
        star = raw.rindex(b"*")
        inner = raw[1:star].split(b",")
        inner[index] = value
        inner2 = b",".join(inner)
        fixed = b"$" + inner2 + ("*%02X\n" % tlm.checksum(inner2)).encode()
        assert len(fixed) == len(oline)
        return self.data[:off] + fixed + self.data[off + len(oline):]

    def _cut_after_o(self, step):
        """Record bytes through step's O line (S and anything after it gone)."""
        _, off, oline = _find_line(self.data, b"$T,O,", step_field=step)
        return self.data[:off + len(oline)]

    def test_tolerance_truncated_tail_with_in_tolerance_float(self):
        # Step 10 is S-due ([I,G,O,S]); w0 += 1 ulp stays inside the 0.5 rpm
        # allowance, so the recorded frames are still a tolerant prefix.
        data = self._edit_o(10, 5, b"00000001")       # w0: 0.0 -> ~1e-45
        data = self._cut_after_o_from(data, 10)
        path = self._write("tol-trunc-ulp.tlm", data)
        res = replay_mod.replay(str(path), tolerance=True)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertEqual(res["parse_errors"], [])
        tt = res["truncated_tail"]
        self.assertIsNotNone(tt)
        self.assertEqual(tt["step"], 10)
        self.assertGreater(tt["replay_bytes"], tt["recorded_bytes"])
        self.assertEqual(res["steps_completed"], 9)
        proc = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.replay",
             "--tolerance", str(path)],
            capture_output=True, text=True, cwd=str(ROOT))
        self.assertEqual(proc.returncode, 0, proc.stderr)
        # Exact mode on the same bytes: the w0 edit breaks the byte prefix,
        # so the divergence is reported at O.w0.
        res_exact = replay_mod.replay(str(path))
        self.assertFalse(res_exact["consistent"])
        div = res_exact["first_divergence"]
        self.assertEqual(div["step"], 10)
        self.assertEqual(div["type"], "O")
        self.assertEqual(div["field"], "w0")

    def test_tolerance_truncated_tail_out_of_tolerance_float(self):
        # w0 += 1.0 rpm exceeds the 0.5 rpm allowance: a real divergence at
        # O.w0 even though the record is also truncated.
        data = self._edit_o(10, 5, b"3F800000")       # w0 = 1.0 rpm
        data = self._cut_after_o_from(data, 10)
        path = self._write("tol-trunc-big.tlm", data)
        res = replay_mod.replay(str(path), tolerance=True)
        self.assertFalse(res["consistent"])
        div = res["first_divergence"]
        self.assertEqual(div["step"], 10)
        self.assertEqual(div["type"], "O")
        self.assertEqual(div["field"], "w0")
        self.assertIsNone(res["truncated_tail"])

    def test_tolerance_content_divergence_beats_frame_count(self):
        # Step 10's O.calls edited and the S frame cut: the recorded frames
        # are fewer, but the mismatch is a field divergence (calls), not a
        # <frame-count> report.
        data = self._edit_o(10, 3, b"7")              # calls 3 -> 7
        data = self._cut_after_o_from(data, 10)
        path = self._write("tol-trunc-calls.tlm", data)
        res = replay_mod.replay(str(path), tolerance=True)
        self.assertFalse(res["consistent"])
        div = res["first_divergence"]
        self.assertEqual(div["step"], 10)
        self.assertEqual(div["type"], "O")
        self.assertEqual(div["field"], "calls")
        self.assertIsNone(res["truncated_tail"])

    def _cut_after_o_from(self, data, step):
        _, off, oline = _find_line(data, b"$T,O,", step_field=step)
        return data[:off + len(oline)]


# ---------------------------------------------------------------------------
# Record + replay: the nine acceptance scenarios
# ---------------------------------------------------------------------------

def _odometry_spec():
    profile = json.loads((PROFILES / "odometry.json").read_text())
    spec, _drawn = sample_spec(profile, 0, 1)
    return spec


RECORD_SPECS = [
    ("z1-g3", {"zone": 1, "grids": [3]}, "run_scenario"),
    ("z2-g37", {"zone": 2, "grids": [3, 7]}, "run_scenario"),
    ("drill6", None, "drill6"),
    ("odometry", None, "odometry"),
    ("slip", {"fault": "slip"}, "run_scenario"),
    ("link-loss", {"fault": "link-loss"}, "run_scenario"),
    ("stalled", {"fault": "stalled"}, "run_scenario"),
    ("lane-lost", {"configure": {"ignore_lane_clearance": 0,
                                 "start_sigma_mm": 30.0}}, "run_scenario"),
    ("pos-mode0", {"configure": {"position_mode": 0.0}}, "run_scenario"),
]


def _record_drill6(path):
    """Chassis drill 6 via Rig directly (run_scenario has no drill mode)."""
    rec = TelemetryRecorder(path, meta={
        "source": "host",
        "configure": {"drill": 6, "telemetry_level": 2},
        "scenario": {"drill": 6},
    })
    rig = Rig(configure={"drill": 6, "telemetry_level": 2})
    rig.telemetry_sink = rec.feed

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1
    rig.on_tick = press
    st = rig.run()
    sidecar = rec.finish()
    return st, sidecar


def _steps_in_record(path):
    data = Path(path).read_bytes()
    frames, _ = tlm.parse_stream(data)
    steps = sorted({f.step for f in frames if f.step})
    return len(steps), steps[0], steps[-1]


class RecordReplayTests(unittest.TestCase):
    """Nine scenarios recorded at level 2 and replayed byte-exact."""

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.records = {}
        cls.results = {}
        root = Path(cls.tmp.name)
        for name, spec, kind in RECORD_SPECS:
            tlm_path = root / (name + ".tlm")
            if kind == "run_scenario":
                full = dict(SCEN_DEFAULT)
                full.update(spec or {})
                result = run_scenario(full, record=str(tlm_path))
                cls.results[name] = result
            elif kind == "odometry":
                result = run_scenario(_odometry_spec(), record=str(tlm_path))
                cls.results[name] = result
            else:
                st, sidecar = _record_drill6(tlm_path)
                cls.results[name] = {"outcome": st["state"],
                                     "sidecar": sidecar}
            cls.records[name] = tlm_path

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_all_nine_replay_byte_exact(self):
        for name, _spec, kind in RECORD_SPECS:
            with self.subTest(scenario=name):
                res = replay_mod.replay(str(self.records[name]))
                self.assertTrue(res["consistent"],
                                "%s: %s" % (name, res.get("first_divergence")))
                self.assertFalse(res["parse_errors"])
                n_steps, first, last = _steps_in_record(self.records[name])
                self.assertEqual(res["steps_completed"], n_steps)
                self.assertEqual(first, 1)
                self.assertEqual(res["steps"], n_steps)
                # steps == sim cycles: every Car_Step emits exactly one L2
                # block, and run_scenario reports its tick count.
                if kind == "run_scenario" or name == "odometry":
                    self.assertEqual(n_steps, self.results[name]["cycles"],
                                     name)

    def test_record_sidecars(self):
        for name, _s, _k in RECORD_SPECS:
            side = json.loads(
                Path(str(self.records[name]) + ".json").read_text())
            self.assertEqual(side["source"], "host")
            self.assertEqual(side["telemetry_level"], 2)
            self.assertTrue(side["sha256"])
            self.assertEqual(side["bytes"],
                             Path(str(self.records[name])).stat().st_size)

    # --- mutation checks (brief section 4, written up in evidence) ---------

    def test_mutation_a_replay_without_e_injection_diverges(self):
        """(a) Replay that never injects E frames must be caught: the sense
        port then returns false and regenerated E frames carry ok=0."""
        orig = replay_mod._inject_step

        def no_e(car, frames, last_a):
            return orig(car, [f for f in frames if f.type != "E"], last_a)

        replay_mod._inject_step = no_e
        try:
            res = replay_mod.replay(str(self.records["z1-g3"]))
        finally:
            replay_mod._inject_step = orig
        self.assertFalse(res["consistent"])
        self.assertIsNotNone(res["first_divergence"])

    def test_mutation_b_vision_one_step_late_diverges(self):
        """(b) Replay feeding vision bytes one step late must be caught."""
        orig_feed = binding.CarHost.feed_vision
        state = {"prev": None}

        def feed_late(self, data):
            if state["prev"] is not None:
                orig_feed(self, state["prev"])
            state["prev"] = data

        binding.CarHost.feed_vision = feed_late
        try:
            res = replay_mod.replay(str(self.records["z1-g3"]))
        finally:
            binding.CarHost.feed_vision = orig_feed
        self.assertFalse(res["consistent"])
        self.assertIsNotNone(res["first_divergence"])


# ---------------------------------------------------------------------------
# Divergence / corruption / drop detection (reuse the shortest records)
# ---------------------------------------------------------------------------

class DetectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        root = Path(cls.tmp.name)
        # Short records keep these tests fast: lane-lost faults early, drill
        # and pos-mode0 are moderate. pos-mode0 also feeds mutation (c).
        cls.base = root / "pos-mode0.tlm"
        run_scenario(dict(SCEN_DEFAULT, configure={"position_mode": 0.0}),
                     record=str(cls.base))
        cls.lane = root / "lane-lost.tlm"
        run_scenario(dict(SCEN_DEFAULT,
                          configure={"ignore_lane_clearance": 0,
                                     "start_sigma_mm": 30.0}),
                     record=str(cls.lane))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def _rewrite(self, src, dst, edit):
        data = Path(src).read_bytes()
        Path(dst).write_bytes(edit(data))
        return dst

    def test_k_cross_divergence(self):
        out = Path(self.tmp.name) / "kcross.json"
        res = replay_mod.replay(str(self.base),
                                overrides={"follower.k_cross": 0.037},
                                json_path=str(out))
        self.assertFalse(res["consistent"])
        div = res["first_divergence"]
        self.assertIn(div["type"], ("O", "S"))
        # Not earlier than the first step that actually moves the wheels.
        data = Path(self.base).read_bytes()
        frames, _ = tlm.parse_stream(data)
        first_move = None
        for f in frames:
            if f.type == "O":
                d = tlm.frame_dict(f)
                if d["kind"] == 2 or (d["kind"] == 1 and
                                      any(abs(w) > 1e-6 for w in d["w"])):
                    first_move = f.step
                    break
        self.assertIsNotNone(first_move)
        self.assertGreaterEqual(div["step"], first_move)

    def test_wheel_pulse_edit_diverges_within_two_steps(self):
        data = Path(self.base).read_bytes()
        lines = data.splitlines(keepends=True)
        # Find the I frame of a mid-run step and bump one pulse by 1.
        target = None
        for idx, ln in enumerate(lines):
            if not ln.startswith(b"$T,I,"):
                continue
            step = int(ln.split(b",")[2])
            if step > 200:
                target = idx
                break
        self.assertIsNotNone(target)
        raw = lines[target]
        star_b = raw.rindex(b"*")
        inner = raw[1:star_b]         # 'T,I,<fields>'
        inner_fields = inner.split(b",")
        # inner_fields[0]='T', [1]='I', [2]='step', [3]='now_ms', [4]='buttons',
        # [5]='wheel_ok', [6]='wheel_ms', [7]='p0'
        inner_fields[7] = str(int(inner_fields[7]) + 1).encode()
        inner2 = b",".join(inner_fields)
        x = tlm.checksum(inner2)
        lines[target] = b"$" + inner2 + ("*%02X\n" % x).encode()
        edited = Path(self.tmp.name) / "pulse.tlm"
        edited.write_bytes(b"".join(lines))
        res = replay_mod.replay(str(edited))
        self.assertFalse(res["consistent"])
        step = int(lines[target].split(b",")[2])
        self.assertGreaterEqual(res["first_divergence"]["step"], step)
        self.assertLessEqual(res["first_divergence"]["step"], step + 2)

    def test_deleted_i_frame_reports_missing_step(self):
        data = Path(self.base).read_bytes()
        lines = data.splitlines(keepends=True)
        victim = None
        for idx, ln in enumerate(lines):
            if ln.startswith(b"$T,I,") and int(ln.split(b",")[2]) == 50:
                victim = idx
                break
        self.assertIsNotNone(victim)
        edited = Path(self.tmp.name) / "missing-i.tlm"
        edited.write_bytes(b"".join(l for i, l in enumerate(lines) if i != victim))
        res = replay_mod.replay(str(edited))
        self.assertFalse(res["consistent"])
        self.assertEqual(res.get("missing_step"), 50)
        self.assertIn("50", res.get("error", ""))
        # CLI exit code is non-zero too.
        proc = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.replay", str(edited)],
            capture_output=True, text=True, cwd=str(ROOT))
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("50", proc.stderr)

    def test_corrupt_checksum_reports_line(self):
        data = Path(self.lane).read_bytes()
        lines = data.splitlines(keepends=True)
        # Corrupt the checksum of a late S frame.
        victim = None
        for idx in range(len(lines) - 1, -1, -1):
            if lines[idx].startswith(b"$T,S,"):
                victim = idx
                break
        self.assertIsNotNone(victim)
        raw = lines[victim]
        star = raw.rindex(b"*")
        digit = raw[star + 1:star + 2]
        lines[victim] = raw[:star + 1] + \
            (b"0" if digit != b"0" else b"1") + raw[star + 2:]
        edited = Path(self.tmp.name) / "badcrc.tlm"
        edited.write_bytes(b"".join(lines))
        res = replay_mod.replay(str(edited))
        self.assertTrue(res["parse_errors"])
        self.assertEqual(res["parse_errors"][0]["line"], victim + 1)
        proc = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.replay", str(edited)],
            capture_output=True, text=True, cwd=str(ROOT))
        self.assertNotEqual(proc.returncode, 0)
        self.assertIn("line %d" % (victim + 1), proc.stderr)

    @staticmethod
    def _carhost_blocks(refuse_at=None):
        """Run 8 deterministic CarHost steps; returns per-step accepted block
        bytes (b"" for refused steps)."""
        car = CarHost()
        car.reset()
        car.configure("telemetry_level", 2)
        car.init()
        blocks = []
        for i in range(1, 9):
            car.set_clock(i * 10)
            car.set_wheels(i * 10, [0, 0, 0, 0], 0, 0, 0)
            car.push_imu(i * 10 - 2, 0.0, 0.0, 0.01, 1)
            if refuse_at is not None and i == refuse_at:
                car.telemetry_refuse(3)   # this and the next 2 steps refused
            car.step()
            blocks.append(car.take_telemetry())
        return blocks

    @staticmethod
    def _x_line(step, df, db):
        body = "T,X,%d,%d,%d" % (step, df, db)
        return ("$" + body + "*%02X\n" % tlm.checksum(body.encode())).encode()

    def test_telemetry_refuse_produces_x_and_gap(self):
        """Host_TelemetryRefuse(3): refused blocks are lost, the next accepted
        step carries an X frame whose counts equal the refused blocks' frames
        and bytes exactly, and replay stops at the gap."""
        clean = self._carhost_blocks()
        data = b"".join(self._carhost_blocks(refuse_at=4))
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        x = [f for f in frames if f.type == "X"]
        self.assertEqual(len(x), 1)
        d = tlm.frame_dict(x[0])
        self.assertEqual(d["step"], 7)

        # Exact expectation: replay the encoder's pending accounting. A refused
        # step's block is its clean-run block plus an X frame reporting the
        # pending total at encode time (steps 5 and 6 carry one; step 4 does
        # not because pending was still zero).
        pending_f = pending_b = 0
        expected = None
        for s in range(1, 9):
            x_bytes = len(self._x_line(s, pending_f, pending_b)) \
                if pending_f else 0
            blk_frames = clean[s - 1].count(b"\n") + (1 if pending_f else 0)
            blk_bytes = len(clean[s - 1]) + x_bytes
            if 4 <= s <= 6:
                pending_f += blk_frames
                pending_b += blk_bytes
            else:
                if s == 7 and pending_f:
                    expected = (pending_f, pending_b)
                pending_f = pending_b = 0
        self.assertIsNotNone(expected)
        self.assertEqual((d["dropped_frames"], d["dropped_bytes"]), expected)

        # Replay of this stream stops at the first missing step (4).
        path = Path(self.tmp.name) / "refused.tlm"
        path.write_bytes(data)
        path.with_name(path.name + ".json").write_text(json.dumps({
            "source": "host", "configure": {"telemetry_level": 2}}))
        res = replay_mod.replay(str(path))
        self.assertFalse(res["consistent"])
        self.assertEqual(res.get("missing_step"), 4)

    def test_mutation_c_forced_write_results_diverges(self):
        """(c) Replay forcing every write-port call to return true must be
        caught on the position_mode=0 record, where move_rel was rejected."""
        orig = binding.CarHost.set_write_results

        def forced(self, calls):
            orig(self, calls | 0x2AA)   # bits 1,3,5,7,9 all return true

        binding.CarHost.set_write_results = forced
        try:
            res = replay_mod.replay(str(self.base))
        finally:
            binding.CarHost.set_write_results = orig
        self.assertFalse(res["consistent"])
        self.assertIsNotNone(res["first_divergence"])


# ---------------------------------------------------------------------------
# Level invariance: telemetry must never change control
# ---------------------------------------------------------------------------

class InvarianceTests(unittest.TestCase):
    NOMINAL_SPECS = [
        {"zone": 1, "grids": []}, {"zone": 1, "grids": [3]},
        {"zone": 1, "grids": [3, 7]}, {"zone": 2, "grids": []},
        {"zone": 2, "grids": [3]}, {"zone": 2, "grids": [3, 7]},
    ]

    def _run(self, spec, level):
        full = dict(SCEN_DEFAULT)
        full.update(spec)
        configure = dict(full["configure"])
        configure["telemetry_level"] = level
        return run_scenario(dict(full, configure=configure))

    def test_level0_vs_level2_trace_identical(self):
        for spec in self.NOMINAL_SPECS:
            with self.subTest(spec=spec):
                r0 = self._run(spec, 0)
                r2 = self._run(spec, 2)
                self.assertEqual(r0["trace_sha256"], r2["trace_sha256"])
                self.assertEqual(r0["outcome"], r2["outcome"])

    def test_disturbed_scenario_identical(self):
        spec = _odometry_spec()
        r0 = self._run(spec, 0)
        r2 = self._run(spec, 2)
        self.assertEqual(r0["trace_sha256"], r2["trace_sha256"])


# ---------------------------------------------------------------------------
# Tolerance mode and CLI
# ---------------------------------------------------------------------------

class ToleranceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.base = Path(cls.tmp.name) / "tol.tlm"
        run_scenario(dict(SCEN_DEFAULT, configure={"position_mode": 0.0}),
                     record=str(cls.base))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def _edit_last_s(self, delta_mm):
        return self._edit_last_s_field("x", delta_mm)

    def _edit_last_s_field(self, name, delta):
        data = Path(self.base).read_bytes()
        lines = data.splitlines(keepends=True)
        victim = None
        for idx in range(len(lines) - 1, -1, -1):
            if lines[idx].startswith(b"$T,S,"):
                victim = idx
                break
        raw = lines[victim]
        star = raw.rindex(b"*")
        inner = raw[1:star]              # 'T,S,<fields>'
        fields = inner.split(b",")
        # fields: [T, S, step, s_fields...]; S_NAMES[i] sits at fields[3+i]
        fidx = 3 + tlm.S_NAMES.index(name)
        old = tlm.bits_f32(fields[fidx].decode())
        new = tlm.f32_bits(old + delta)
        fields[fidx] = new.encode()
        inner2 = b",".join(fields)
        lines[victim] = b"$" + inner2 + ("*%02X\n" % tlm.checksum(inner2)).encode()
        out = Path(self.tmp.name) / ("tol-%s-%s.tlm" % (name, delta))
        out.write_bytes(b"".join(lines))
        return out

    def _replay_edited(self, name, delta):
        return replay_mod.replay(str(self._edit_last_s_field(name, delta)),
                                 tolerance=True)

    def test_tolerance_consistent_and_small_edit_ok(self):
        res = replay_mod.replay(str(self.base), tolerance=True)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        small = self._edit_last_s(0.2)
        res = replay_mod.replay(str(small), tolerance=True)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        big = self._edit_last_s(2.0)
        res = replay_mod.replay(str(big), tolerance=True)
        self.assertFalse(res["consistent"])
        self.assertEqual(res["first_divergence"]["field"], "x")

    def test_tolerance_absolute_per_unit(self):
        """R2: every float field has an absolute per-unit tolerance; there is
        no relative rule. Edits inside the unit's allowance pass, outside it
        the divergence names the field."""
        # mm: vx is mm/s -> 0.5 allowance (a +0.0005 nudge is inside).
        res = self._replay_edited("vx", 0.0005)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        res = self._replay_edited("vx", 1.0)
        self.assertFalse(res["consistent"])
        self.assertEqual(res["first_divergence"]["field"], "vx")
        # rad/s: gyro_bias -> 0.001 allowance; +0.01 must diverge.
        res = self._replay_edited("gyro_bias", 0.01)
        self.assertFalse(res["consistent"])
        self.assertEqual(res["first_divergence"]["field"], "gyro_bias")
        # mm: sigma_major -> 0.5 allowance.
        res = self._replay_edited("sigma_major", 0.2)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        res = self._replay_edited("sigma_major", 2.0)
        self.assertFalse(res["consistent"])
        self.assertEqual(res["first_divergence"]["field"], "sigma_major")
        # rad: yaw -> 0.001 allowance.
        res = self._replay_edited("yaw", 0.0005)
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        res = self._replay_edited("yaw", 0.01)
        self.assertFalse(res["consistent"])
        self.assertEqual(res["first_divergence"]["field"], "yaw")

    def test_tolerance_coverage_complete(self):
        """Every float field in O/C/S must be classified exactly once."""
        self.assertEqual(replay_mod.tolerance_coverage_errors(), [])
        for name in tlm.S_FLOAT_FIELDS:
            self.assertIn(("S", name), replay_mod.TOLERANCES, name)
        for name in ("yaw", "lift", "slide", "gap"):
            self.assertIn(("C", name), replay_mod.TOLERANCES, name)
        for name in ("w0", "w1", "w2", "w3"):
            self.assertIn(("O", name), replay_mod.TOLERANCES, name)

    def test_unclassified_float_field_is_a_replay_error(self):
        """Removing a tolerance entry must fail loudly, not silently pass."""
        saved = dict(replay_mod.TOLERANCES)
        try:
            del replay_mod.TOLERANCES[("S", "vx")]
            res = replay_mod.replay(str(self.base), tolerance=True)
        finally:
            replay_mod.TOLERANCES.clear()
            replay_mod.TOLERANCES.update(saved)
        self.assertFalse(res["consistent"])
        self.assertIn("unclassified", res.get("error", ""))

    def test_cli_record_then_replay(self):
        tlm_path = Path(self.tmp.name) / "cli.tlm"
        proc = subprocess.run(
            [sys.executable, "-B", "tools/run.py", "sim", "kin",
             "--zone", "1", "--grids", "", "--seed", "0",
             "--set", "max_ms=15000", "--record", str(tlm_path)],
            capture_output=True, text=True, cwd=str(ROOT), timeout=300)
        self.assertTrue(tlm_path.exists(), proc.stderr[-2000:])
        proc = subprocess.run(
            [sys.executable, "-B", "-m", "host.tools.replay", str(tlm_path)],
            capture_output=True, text=True, cwd=str(ROOT), timeout=300)
        self.assertEqual(proc.returncode, 0, proc.stderr[-2000:])
        self.assertIn("consistent", proc.stdout)


# ---------------------------------------------------------------------------
# R3: read ports that write garbage and then return false
# ---------------------------------------------------------------------------

class DirtyReadTests(unittest.TestCase):
    """test.dirty_reads makes wheels_read/arm_read scribble over the output
    struct and return false; the core must record and use all zeros."""

    def _run(self, steps, dirty, drill=0):
        car = CarHost()
        car.reset()
        car.configure("telemetry_level", 2)
        if drill:
            car.configure("drill", drill)
        if dirty:
            car.configure("test.dirty_reads", 1)
        car.init()
        blocks, statuses = [], []
        for i in range(1, steps + 1):
            car.set_clock(i * 10)
            car.set_buttons(0, 0, 1)
            car.set_wheels(i * 10, [1, -1, 1, -1], i, 0, 1)  # valid sample
            car.push_imu(i * 10 - 2, 0.01, -0.005, 0.02, 1)
            car.step()
            blocks.append(car.take_telemetry())
            statuses.append(car.status())
        return b"".join(blocks), statuses

    def test_failed_reads_record_and_use_zeros(self):
        data, _ = self._run(30, dirty=True)
        frames, errors = tlm.parse_stream(data)
        self.assertEqual(errors, [])
        i_frames = [f for f in frames if f.type == "I"]
        self.assertEqual(len(i_frames), 30)
        for f in i_frames:
            d = tlm.frame_dict(f)
            self.assertEqual(d["wheel_ok"], 0)
            self.assertEqual(d["wheel_ms"], 0)
            self.assertEqual(d["pulses"], [0, 0, 0, 0])
            self.assertEqual(d["move_id"], 0)
            self.assertEqual(d["move_done"], 0)
            self.assertEqual(d["arm_ok"], 0)
            self.assertEqual(d["arm_ms"], 0)
        for f in frames:
            if f.type != "A":
                continue
            d = tlm.frame_dict(f)
            self.assertEqual(d["applied_id"], 0)
            self.assertEqual(d["yaw"], 0.0)
            self.assertEqual(d["lift"], 0.0)
            self.assertEqual(d["slide"], 0.0)
            self.assertEqual(d["gap"], 0.0)
            self.assertEqual(d["flags"], 0)

    def test_failed_arm_read_is_invalid_feedback(self):
        """Drill 6 self-check needs only fresh wheel/IMU + bias learning; a
        clean run reaches READY while the dirty run never does (the failed
        wheel read alone already blocks it, and arm.valid stays false)."""
        _, clean = self._run(340, dirty=False, drill=6)
        self.assertTrue(any(s["state"] == "READY" for s in clean),
                        "clean drill run never reached READY")
        _, dirty = self._run(340, dirty=True, drill=6)
        self.assertFalse(any(s["state"] == "READY" for s in dirty),
                         "dirty run reached READY despite failed reads")
        self.assertTrue(all(s["state"] == "BOOT" for s in dirty))


# ---------------------------------------------------------------------------
# R5: NULL telemetry port -> no encoding, no drop accounting
# ---------------------------------------------------------------------------

class NullPortTests(unittest.TestCase):
    def test_null_telemetry_port_produces_no_bytes(self):
        car = CarHost()
        car.reset()
        car.configure("telemetry_level", 2)
        car.configure("ports.mask", 0x7FFF)   # bit 15 (telemetry) clear
        car.init()
        for i in range(1, 8):
            car.set_clock(i * 10)
            car.set_wheels(i * 10, [0, 0, 0, 0], 0, 0, 0)
            car.push_imu(i * 10 - 2, 0.0, 0.0, 0.01, 1)
            car.step()
            self.assertEqual(car.take_telemetry(), b"")

    def test_null_telemetry_port_trace_identical_to_level0(self):
        """Level 2 with the telemetry port NULLed must not change control:
        trace_sha256 equals the level-0 run."""
        spec_mask = dict(SCEN_DEFAULT)
        spec_mask["configure"] = {"telemetry_level": 2, "ports.mask": 0x7FFF}
        spec_l0 = dict(SCEN_DEFAULT)
        spec_l0["configure"] = {"telemetry_level": 0}
        r_mask = run_scenario(spec_mask)
        r0 = run_scenario(spec_l0)
        self.assertEqual(r_mask["outcome"], r0["outcome"])
        self.assertEqual(r_mask["trace_sha256"], r0["trace_sha256"])


# ---------------------------------------------------------------------------
# R4: board-profile records (port mask + CarConfig_Default configuration)
# ---------------------------------------------------------------------------

def _record_board(path, configure, scenario, stop_after_ms=None):
    """Record through Rig with a board-sidecar. ``configure`` goes to Rig
    verbatim (profile.board must be first); the sidecar lists only the value
    overrides so source=board supplies the board profile on replay."""
    meta_cfg = {k: v for k, v in configure.items() if k != "profile.board"}
    rec = TelemetryRecorder(path, meta={
        "source": "board",
        "configure": meta_cfg,
        "scenario": scenario,
    })
    rig = Rig(configure=dict(configure))
    rig.telemetry_sink = rec.feed

    def press(r, st):
        if st["state"] == "READY":
            r.buttons["start"] = 1

    rig.on_tick = press
    if stop_after_ms is not None:
        rig.stop_when = lambda st: st["now_ms"] >= stop_after_ms
    st = rig.run()
    sidecar = rec.finish()
    return st, sidecar


class BoardProfileTests(unittest.TestCase):
    """Records made with profile.board + a reduced ports.mask replay against
    board configuration; UNKNOWN quantities are supplied via configure."""

    BOARD_MASK = 65435   # 0xFFFF minus wheels_move_rel/arm_command/arm_read

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        root = Path(cls.tmp.name)
        cls.drill = root / "board-drill6.tlm"
        # Board drill 6: board config + the one UNKNOWN the chassis needs
        # (encoder pulses/rev); arm and relative-move ports absent like a
        # board that lacks them. The drill must really run to DONE.
        st, _ = _record_board(
            cls.drill,
            {"profile.board": 1, "ports.mask": cls.BOARD_MASK,
             "wheels.pulses_per_rev": 3200, "drill": 6,
             "telemetry_level": 2},
            {"drill": 6, "profile": "board"})
        cls.drill_state = st["state"]
        # Same board profile with no overrides at all: pulses_per_rev stays
        # UNKNOWN(0) -> config invalid -> the run stalls at the config check.
        cls.unknown = root / "board-unknown.tlm"
        st2, _ = _record_board(
            cls.unknown,
            {"profile.board": 1, "ports.mask": cls.BOARD_MASK},
            {"profile": "board"}, stop_after_ms=1500)
        cls.unknown_state = st2["state"]

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_board_drill6_replays_byte_exact(self):
        self.assertEqual(self.drill_state, "DONE")
        res = replay_mod.replay(str(self.drill))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertFalse(res["parse_errors"])
        n_steps, first, last = _steps_in_record(self.drill)
        self.assertEqual(res["steps_completed"], n_steps)
        self.assertEqual(first, 1)
        # The H frame reports the masked port set.
        data = Path(self.drill).read_bytes()
        frames, _ = tlm.parse_stream(data)
        h = tlm.frame_dict(next(f for f in frames if f.type == "H"))
        self.assertEqual(h["ports"], self.BOARD_MASK)

    def test_board_unknown_config_replays_byte_exact(self):
        # The car never left BOOT: config_ok() fails on pulses_per_rev == 0.
        self.assertEqual(self.unknown_state, "BOOT")
        res = replay_mod.replay(str(self.unknown))
        self.assertTrue(res["consistent"], res.get("first_divergence"))
        self.assertFalse(res["parse_errors"])

    def test_host_source_diverges(self):
        """Same record, sidecar source=host -> host fixture config -> the
        radar/vision/manip differences must surface as a divergence."""
        src = Path(self.drill)
        dst = Path(self.tmp.name) / "board-as-host.tlm"
        shutil.copyfile(src, dst)
        side = json.loads(Path(str(src) + ".json").read_text())
        side["source"] = "host"
        Path(str(dst) + ".json").write_text(json.dumps(side))
        res = replay_mod.replay(str(dst))
        self.assertFalse(res["consistent"])
        self.assertIsNotNone(res["first_divergence"])

    def test_ignoring_ports_mask_diverges_at_h_ports(self):
        """Replay that does not apply the H-frame ports mask regenerates an
        H frame whose ports field reports every port bound; that is the
        first divergence (downstream O calls/arm fields would differ too)."""
        orig = binding.CarHost.configure

        def no_mask(self, key, value):
            if key == "ports.mask":
                return True
            return orig(self, key, value)

        binding.CarHost.configure = no_mask
        try:
            res = replay_mod.replay(str(self.drill))
        finally:
            binding.CarHost.configure = orig
        self.assertFalse(res["consistent"])
        div = res["first_divergence"]
        self.assertEqual(div["type"], "H")
        self.assertEqual(div["field"], "ports")
        self.assertEqual(div["recorded"], str(self.BOARD_MASK))
        self.assertEqual(div["replay"], "65535")


if __name__ == "__main__":
    unittest.main()
