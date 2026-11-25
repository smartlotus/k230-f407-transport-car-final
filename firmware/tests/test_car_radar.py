"""M3-1: car-level radar protocol v6 integration on the kin rig.

Each test asserts observable outputs only: status fields, the peer's wire
log, wheel rpm and the mission's final counters. All rig mutations happen
inside one continuous run(): stopping and re-entering run() restarts the
K230 runtime and shifts observable timing.
"""
import unittest

from host.sim.kin.rig import Rig
from host.ref.radar_v6 import CMD_SINGLE_MEASURE, CMD_SELECT_ZONE

BOOT, READY, RUN, RET, DONE, FAULT = "BOOT", "READY", "RUN", "RETURN", "DONE", "FAULT"
MAX = 120000


def car_scans(rig):
    """Wire log entries of CMD_SINGLE_MEASURE sent by the car."""
    return [e for e in rig.peer.log if e[1] == "car" and e[3] == CMD_SINGLE_MEASURE]


def ref_route(grids):
    """Route a rig booted with `grids` builds before departure."""
    ref = Rig(grids=grids)
    ref.stop_when = lambda st: st["state"] == READY
    st = ref.run(max_iterations=MAX)
    assert st["state"] == READY
    return ref.car.route_dump()


class CarRadar(unittest.TestCase):
    def test_ready_mute_drops_to_boot_and_recovers(self):
        """Brief case 2: muted at READY -> BOOT/ROUTE in ~5 s; unmuted ->
        READY again with radar_scans 2 and no second bias wait."""
        rig = Rig()
        rec = {"prev": None, "ready1": None, "boot": None, "unmute": None,
               "ready2": None, "boot_checks": []}

        def hook(r, s):
            entered_ready = s["state"] == READY and rec["prev"] != READY
            if entered_ready and rec["ready1"] is None:
                rec["ready1"] = s["now_ms"]
                r.peer.silent = True
                rec["mute"] = s["now_ms"]
            elif s["state"] == BOOT and rec.get("mute") is not None \
                    and rec["unmute"] is None:
                rec["boot_checks"].append(s["selfcheck"])
                if len(rec["boot_checks"]) >= 3:
                    rec["boot"] = rec["boot"] or s["now_ms"]
                    r.peer.silent = False
                    rec["unmute"] = s["now_ms"]
                elif rec["boot"] is None:
                    rec["boot"] = s["now_ms"]
            elif entered_ready and rec["unmute"] is not None:
                rec["ready2"] = s["now_ms"]
            rec["prev"] = s["state"]
        rig.on_tick = hook
        rig.stop_when = lambda st: rec["ready2"] is not None
        st = rig.run(max_iterations=MAX)
        self.assertIsNotNone(rec["boot"], "car never dropped to BOOT")
        # The BOOT drop is the 5 s link timeout: measure it from the last
        # radar answer on the wire, not from the mute itself.
        answers = [e[0] for e in rig.peer.log
                   if e[1] == "radar" and e[0] <= rec["mute"]]
        self.assertTrue(answers, "no radar frames logged before the mute")
        drop = rec["boot"] - max(answers)
        self.assertTrue(4900 <= drop <= 5200, drop)
        # While muted in BOOT the self-check reports the radar/route side.
        self.assertTrue(all(c == "ROUTE" for c in rec["boot_checks"]),
                        rec["boot_checks"])
        self.assertEqual(st["state"], READY)
        self.assertEqual(st["radar_scans"], 2)
        # READY returns promptly after the radar is READY again: no second
        # 3 s bias accumulation on top of the handshake (measured ~520 ms).
        self.assertLess(rec["ready2"] - rec["unmute"], 1500)

    def test_rescan_picks_up_changed_field(self):
        """Brief case 3: boot scan [3], grids -> [3,7] at READY + press:
        grid_count 2, radar_scans 2, route_scan 2, DONE with 24/24."""
        rig = Rig(grids=[3])
        mark = {}

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                r.peer.grids = [3, 7]
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertEqual(st["state"], DONE)
        self.assertEqual(st["grid_count"], 2)
        self.assertEqual(st["radar_scans"], 2)
        self.assertEqual(st["route_scan"], 2)
        self.assertEqual((st["picks"], st["places"]), (12, 12))
        self.assertEqual(rig.car.route_dump(), ref_route([3, 7]))

    def test_scan_duration_gates_departure(self):
        """Brief case 4: scan_ms=1500 -> mission starts >=1500 ms after the
        press, launch phase 3 visible, wheels zero until then."""
        rig = Rig(radar={"scan_ms": 1500})
        mark, phases, depart = {}, set(), [None]

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
            if s.get("launch"):
                phases.add(s["launch"])
            if mark.get("press") is not None and s["mission"] == "IDLE":
                mark["rpm_max"] = max(mark.get("rpm_max", 0.0),
                                      max(abs(v) for v in r.car.wheel_rpm()[0]))
            if depart[0] is None and s["mission"] != "IDLE":
                depart[0] = s["now_ms"]
                mark["depart_elapsed"] = s["elapsed_ms"]
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertEqual(st["state"], DONE)
        self.assertIn(3, phases, "launch phase 3 (radar rescan) never shown")
        self.assertIsNotNone(mark.get("press"))
        self.assertIsNotNone(depart[0])
        self.assertEqual(mark.get("rpm_max"), 0.0,
                         "wheels moved during the rescan wait")
        self.assertGreaterEqual(depart[0] - mark["press"], 1500)
        # The 180 s clock counts from the press: elapsed at departure is the
        # whole scan wait (10 ms tick tolerance).
        self.assertGreaterEqual(mark["depart_elapsed"],
                                depart[0] - mark["press"] - 20)

    def test_scan_timeout_falls_back_to_boot_route(self):
        """Brief case 5: peer muted in the press step, 2000 ms scan budget ->
        departure ~2000 ms after the press on the boot route."""
        rig = Rig(configure={"launch.radar_scan_timeout_ms": 2000})
        mark, muted, depart, route = {}, [False], [None], [None]
        run_checks = set()

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                route[0] = r.car.route_dump()
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
                r.peer.silent = True
                muted[0] = True
            if depart[0] is None and s["mission"] != "IDLE":
                depart[0] = s["now_ms"]
            if s["mission"] != "IDLE" and s["selfcheck"]:
                run_checks.add(s["selfcheck"])
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertTrue(muted[0])
        self.assertEqual(st["state"], DONE)
        self.assertEqual(st["radar_scans"], 1)
        self.assertEqual(st["route_scan"], 1)
        self.assertIsNotNone(depart[0])
        self.assertGreaterEqual(depart[0] - mark["press"], 2000)
        self.assertLess(depart[0] - mark["press"], 3000)
        self.assertEqual(rig.car.route_dump(), route[0],
                         "timed-out rescan did not keep the boot route")
        # The radar is parked mid-handshake here; it must not produce ROUTE
        # reports for the whole run (condition is pre-round only).
        self.assertNotIn("ROUTE", run_checks, run_checks)

    def test_unroutable_rescan_keeps_old_route(self):
        """Brief case 6: rescan returns all 25 grids -> boot route kept."""
        rig = Rig(grids=[3])
        mark, route = {}, [None]

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                route[0] = r.car.route_dump()
                r.peer.grids = list(range(25))
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertEqual(st["state"], DONE)
        self.assertEqual(st["radar_scans"], 2)
        self.assertEqual(st["route_scan"], 1)
        self.assertEqual(rig.car.route_dump(), route[0])

    def test_rescan_disabled_sends_no_second_scan(self):
        """Brief case 7: launch.radar_rescan 0 -> one CMD_SINGLE_MEASURE."""
        rig = Rig(configure={"launch.radar_rescan": 0})
        mark = {}

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertEqual(st["state"], DONE)
        self.assertEqual(len(car_scans(rig)), 1)
        self.assertEqual(st["radar_scans"], 1)

    def test_radar_silent_after_departure_still_done(self):
        """Brief case 8: radar muted once the mission runs -> DONE; no car
        frame on the wire after the mission started."""
        rig = Rig()
        mark, muted = {}, [False]

        def hook(r, s):
            if s["state"] == READY and mark.get("press") is None:
                r.buttons["start"] = 1
                mark["press"] = s["now_ms"]
            if not muted[0] and s["mission"] != "IDLE":
                r.peer.silent = True
                muted[0] = True
                mark["depart"] = s["now_ms"]
        rig.on_tick = hook
        st = rig.run(max_iterations=MAX)
        self.assertTrue(muted[0])
        self.assertEqual(st["state"], DONE)
        late = [e for e in rig.peer.log if e[1] == "car" and e[0] > mark["depart"]]
        self.assertEqual(late, [], "car wrote radar frames after departure")

    def test_unroutable_boot_scan_retries(self):
        """Brief case 9: unroutable boot scan -> BOOT with ROUTE, a new scan
        about every 3 s; routable grids -> READY."""
        rig = Rig(grids=list(range(25)))
        unroutable = list(range(25))
        seen = set()

        def hook(r, s):
            if s["now_ms"] > 12000 and r.peer.grids != [3]:
                r.peer.grids = [3]
            if s["state"] == BOOT and s["selfcheck"] and \
                    list(r.peer.grids) == unroutable and s["radar_scans"] >= 1:
                seen.add(s["selfcheck"])
        rig.on_tick = hook
        rig.stop_when = lambda st: st["state"] == READY
        st = rig.run(max_iterations=MAX)
        self.assertEqual(st["state"], READY)
        # ROUTE outranks BIAS in the self-check order: while the field is
        # unroutable BOOT must be held by ROUTE alone.
        self.assertEqual(seen, {"ROUTE"}, seen)
        scans = car_scans(rig)
        self.assertGreaterEqual(len(scans), 3)
        gaps = [b[0] - a[0] for a, b in zip(scans, scans[1:])]
        self.assertTrue(all(2500 <= g <= 4000 for g in gaps), gaps)

    def test_zone_switch_before_start(self):
        """Brief case 10: zone button switched while READY -> new handshake
        selects the zone and the route is rebuilt for it."""
        rig = Rig()
        route_z1, mark = [None], {}

        def hook(r, s):
            if s["state"] == READY and mark.get("z1") is None:
                route_z1[0] = r.car.route_dump()
                mark["z1"] = s["now_ms"]
                r.buttons["zone"] = 2
        rig.on_tick = hook
        rig.stop_when = lambda st: st["zone"] == 2 and st["state"] == READY
        st = rig.run(max_iterations=MAX)
        sels = [e for e in rig.peer.log if e[1] == "car" and e[3] == CMD_SELECT_ZONE]
        self.assertTrue(any(e[5] == bytes([2]) for e in sels),
                        "no CMD_SELECT_ZONE for zone 2")
        self.assertEqual(st["state"], READY)
        self.assertEqual(st["zone"], 2)
        self.assertNotEqual(rig.car.route_dump(), route_z1[0],
                            "route not rebuilt for zone 2")


if __name__ == "__main__":
    unittest.main()
