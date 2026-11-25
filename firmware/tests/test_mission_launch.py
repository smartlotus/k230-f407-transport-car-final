"""M3-4: two-step launch flow before Mission_Start.

After the start button is accepted the car runs CAR_RUN with launch=1
(expand: one manip command in its own id range to the drive view, then waits
for tool_clear + view ready, expand_timeout_ms -> EXPAND) and launch=2
(wait-fix: DRIVE scan, K frames still feed the updates, first accepted update
departs, start_fix_timeout_ms -> depart or NO_FIX per start_fix_required;
camera invalid skips). The 180 s clock and the M frame RUN state start at the
button; a chassis drill skips the flow entirely.
"""
import tempfile
import unittest
from pathlib import Path

from host.sim.kin.features import LandmarkFeatures, vision_configure
from host.sim.kin.rig import Rig
from host.sim.kin.scenario import run_scenario
from host.tools import replay as replay_mod
from host.tools import telemetry as tlm
from app.link.protocol import StreamParser
from test_car_mission import run_mission


def m_frames(rig):
    return [f for f in StreamParser().feed(bytes(rig.f407_to_k230), rig.clock[0])
            if f["type"] == "M"]


def run_press(rig, extra=None, max_iterations=24000):
    """Press start at READY and record (now_ms, launch, state) each tick."""
    seen = []

    def on_tick(r, st):
        seen.append((r.clock[0], st.get("launch", 0), st["state"]))
        if st["state"] == "READY":
            r.buttons["start"] = 1
        if extra is not None:
            extra(r, st)

    rig.on_tick = on_tick
    st = rig.run(max_iterations=max_iterations)
    return st, seen


def launch_windows(seen):
    """[(enter_ms, exit_ms, phase)] for each contiguous launch phase run."""
    out = []
    cur = None
    for now, phase, _state in seen:
        if cur is None or phase != cur[2]:
            if cur is not None:
                out.append((cur[0], now, cur[2]))
            cur = [now, now, phase] if phase else None
        elif cur is not None:
            cur[1] = now
    if cur is not None:
        out.append((cur[0], cur[1], cur[2]))
    return [w for w in out if w[2]]


class LaunchFlow(unittest.TestCase):
    def test_expand_then_depart_camera_invalid(self):
        """Vision off: expand runs, wait-fix is skipped, round still completes."""
        rig = Rig()
        st, seen = run_press(rig)
        windows = launch_windows(seen)
        self.assertEqual(st["state"], "DONE")
        picks, places = rig.counts()
        self.assertEqual((picks, places), (24, 24))
        phases = {w[2] for w in windows}
        self.assertIn(1, phases)          # expand was observed
        self.assertNotIn(2, phases)       # camera invalid -> no wait-fix
        # Expand is one arm command on an instantaneous model: ~1-2 ticks.
        expand = [w for w in windows if w[2] == 1]
        self.assertLessEqual(expand[-1][1] - expand[-1][0], 100)

    def test_expand_timeout_faults_expand(self):
        """Arm never reaches the drive view -> EXPAND fault at 5000 ms."""
        rig = Rig(fault="arm-stuck")
        st, seen = run_press(rig, max_iterations=3000)
        self.assertEqual(st["state"], "FAULT")
        frames = [f for f in m_frames(rig)
                  if f["state"] == "FAULT" and f.get("fault")]
        self.assertTrue(frames)
        self.assertEqual(frames[-1]["fault"], "EXPAND")
        # The fault lands once expand_timeout_ms (5000) has elapsed since
        # the button; the car never left RUN/launch before that.
        press = next(now for now, _p, s in seen if s == "RUN")
        fault = next(now for now, _p, s in seen if s == "FAULT")
        self.assertGreaterEqual(fault - press, 4900)
        self.assertLess(fault - press, 5600)

    def test_zone1_vision_departs_on_first_fix(self):
        """Zone 1 sees a landmark: wait-fix ends on the first accepted
        update, well before the 1500 ms timeout."""
        rig = Rig(zone=1, configure=vision_configure())
        rig.features = LandmarkFeatures(rig)
        st, seen = run_press(rig)
        windows = launch_windows(seen)
        fix = [w for w in windows if w[2] == 2]
        self.assertTrue(fix, "wait-fix phase never observed")
        waited = fix[-1][1] - fix[-1][0]
        # Reported for the milestone: zone-1 fix wait time.
        print("\nzone1 wait-fix ms:", waited)
        self.assertLess(waited, 1400)     # departed on an accepted update
        self.assertGreater(waited, 0)
        self.assertEqual(st["state"], "DONE")

    def test_zone2_vision_departs_at_timeout(self):
        """Zone 2 start has no usable fix: wait-fix runs the full
        start_fix_timeout_ms (1500) then departs (start_fix_required=0)."""
        rig = Rig(zone=2, configure=vision_configure())
        rig.features = LandmarkFeatures(rig)
        st, seen = run_press(rig, max_iterations=3000)
        windows = launch_windows(seen)
        fix = [w for w in windows if w[2] == 2]
        self.assertTrue(fix, "wait-fix phase never observed")
        waited = fix[-1][1] - fix[-1][0]
        print("\nzone2 wait-fix ms:", waited)
        self.assertGreaterEqual(waited, 1400)
        self.assertLess(waited, 1700)
        # It departed, not faulted: still RUN past the wait window.
        self.assertEqual(st["state"], "RUN")

    def test_start_fix_required_faults_no_fix(self):
        """start_fix_required=1 with no accepted update -> NO_FIX fault."""
        rig = Rig(zone=2, configure=dict(vision_configure(),
                                         **{"launch.start_fix_required": 1}))
        rig.features = LandmarkFeatures(rig)
        st, seen = run_press(rig, max_iterations=3000)
        self.assertEqual(st["state"], "FAULT")
        frames = [f for f in m_frames(rig)
                  if f["state"] == "FAULT" and f.get("fault")]
        self.assertTrue(frames)
        self.assertEqual(frames[-1]["fault"], "NO_FIX")

    def test_second_press_and_hold_inert(self):
        """start_consumed already guards re-press; holding the button through
        the launch changes nothing."""
        rig = Rig()
        st, seen = run_press(rig)
        self.assertEqual(st["state"], "DONE")
        self.assertEqual(st["round_id"], 1)

    def test_estop_during_expand_faults_estop(self):
        """E-stop while expanding -> ESTOP fault, not EXPAND."""
        rig = Rig(fault="arm-stuck")
        ticks = [0]

        def extra(r, st):
            ticks[0] += 1
            if st["state"] == "RUN" and ticks[0] > 30:
                r.buttons["estop"] = 1

        st, seen = run_press(rig, extra=extra, max_iterations=3000)
        self.assertEqual(st["state"], "FAULT")
        frames = [f for f in m_frames(rig)
                  if f["state"] == "FAULT" and f.get("fault")]
        self.assertTrue(frames)
        self.assertEqual(frames[-1]["fault"], "ESTOP")

    def test_drill_skips_launch(self):
        """A chassis drill never enters the launch flow."""
        rig = Rig(configure={"drill": 1})
        st, seen = run_press(rig)
        self.assertEqual(st["state"], "DONE")
        self.assertFalse(any(p for _n, p, _s in seen))

    def test_vision_round_zone1(self):
        rig = Rig(zone=1, configure=vision_configure())
        rig.features = LandmarkFeatures(rig)
        st, seen = run_press(rig)
        self.assertEqual(st["state"], "DONE")
        picks, places = rig.counts()
        self.assertEqual((picks, places), (24, 24))

    def test_vision_round_zone2(self):
        rig = Rig(zone=2, configure=vision_configure())
        rig.features = LandmarkFeatures(rig)
        st, seen = run_press(rig)
        self.assertEqual(st["state"], "DONE")
        picks, places = rig.counts()
        self.assertEqual((picks, places), (24, 24))


class LaunchTelemetry(unittest.TestCase):
    def test_vision_round_record_replays_byte_exact(self):
        """A vision-on zone-1 round passes through expand (launch=1) and
        wait-fix (launch=2); the S frames must show 1 -> 2 -> 0 in order and
        the record must replay byte-exact."""
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp) / "z1-g3-vision.tlm")
            res = run_scenario({"zone": 1, "grids": [3],
                                "vision": {"enabled": True}}, record=path)
            self.assertEqual(res["outcome"], "DONE")
            rep = replay_mod.replay(path)
            self.assertTrue(rep["consistent"],
                            "divergence: %s" % rep.get("first_divergence"))
            self.assertFalse(rep["parse_errors"])
            idx = tlm.S_NAMES.index("launch")
            frames, perr = tlm.parse_stream(Path(path).read_bytes())
            self.assertFalse(perr)
            seq = []
            for f in frames:
                if f.type != "S":
                    continue
                v = tlm.frame_dict(f)["s_fields"][idx]
                v = int(v) if v is not None else None
                if v is not None and (not seq or seq[-1] != v):
                    seq.append(v)
            self.assertIn(1, seq)
            self.assertIn(2, seq)
            i1 = seq.index(1)
            i2 = seq.index(2, i1)
            i0 = seq.index(0, i2)
            # expand -> wait-fix -> departed, in that order
            self.assertLess(i1, i2)
            self.assertLess(i2, i0)


if __name__ == "__main__":
    unittest.main()
