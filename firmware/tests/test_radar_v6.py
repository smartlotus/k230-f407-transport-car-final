"""Acceptance tests of the core radar client (firmware/core/radar/Radar.c) against
docs/contracts/radar-v6.md, the original client (radar_ref) and the Python codec.
"""
import ctypes
import json
import random
import re
import unittest

import radar_ref
from corepaths import INCLUDES, ROOT, sources
from radar_cases import car_commands, corrupt, handshake, random_payload
from host.ref import radar_v6 as v6
from host.sim.kin import radar_client as radar_core
from host.sim.kin.radar_peer import RadarPeer
from tools import hostcc

VECTORS = ROOT / "docs" / "contracts" / "radar-v6-vectors.json"
START_MS = 1000


def frames_from_car(peer, kinds=None):
    """[(t, type, sequence, payload)] of what the client sent."""
    return [(now - START_MS, kind, sequence, payload)
            for now, side, _, kind, sequence, payload in peer.log
            if side == "car" and (kinds is None or kind in kinds)]


def first_time(states, name, after=-1):
    return next(t for t, state in states if state == name and t > after)


class CodecTests(unittest.TestCase):
    def test_constants_match_the_original_sources(self):
        core = radar_core.header_constants()
        header = radar_ref.header_constants()
        self.assertEqual(core["RADAR_V6_VERSION"], header["LINK_PROTOCOL_VERSION"])
        self.assertEqual(core["RADAR_V6_MAX_NODE"], header["LINK_MAX_NODE_ID"])
        self.assertEqual(core["RADAR_V6_MAX_PAYLOAD"], header["LINK_MAX_PAYLOAD"])
        for name in ("CMD_HELLO", "CMD_HEARTBEAT", "CMD_SELECT_ZONE", "CMD_SINGLE_MEASURE",
                     "CMD_GET_PERSISTED_STATE", "EVT_HELLO", "EVT_ACK", "EVT_STATUS",
                     "EVT_ERROR", "EVT_OBSTACLE_GRID", "EVT_PERSISTED_STATE"):
            self.assertEqual(core["RADAR_" + name], header["LINK_" + name], name)
        source = (radar_ref.ORIGINAL / "radar_v6.c").read_text(encoding="utf-8")
        client = {name: int(value) for name, value in
                  re.findall(r"#define\s+(CLIENT_[A-Z_]+_MS)\s+(\d+)U", source)}
        for ours, theirs in (("RADAR_HELLO_RETRY_MS", "CLIENT_HELLO_RETRY_MS"),
                             ("RADAR_HELLO_PROBE_MS", "CLIENT_HELLO_PROBE_MS"),
                             ("RADAR_HEARTBEAT_MS", "CLIENT_HEARTBEAT_MS"),
                             ("RADAR_ACK_TIMEOUT_MS", "CLIENT_ACK_TIMEOUT_MS"),
                             ("RADAR_OPERATION_TIMEOUT_MS", "CLIENT_OPERATION_TIMEOUT_MS"),
                             ("RADAR_LINK_TIMEOUT_MS", "CLIENT_LINK_TIMEOUT_MS"),
                             ("RADAR_RETRY_MS", "CLIENT_ZONE_RETRY_MS")):
            self.assertEqual(core[ours], client[theirs], ours)
        self.assertEqual(core["RADAR_STATUS_LOCKED"], v6.STATUS_LOCKED)
        self.assertEqual(core["RADAR_ERROR_NEED_ZONE"], v6.ERROR_NEED_ZONE)
        self.assertEqual(core["RADAR_OVERFLOW_RETRIES"], 2)

    def test_vectors(self):
        for row in json.loads(VECTORS.read_text(encoding="utf-8"))["vectors"]:
            with self.subTest(row["name"]):
                payload, wire = bytes.fromhex(row["payload"]), bytes.fromhex(row["wire"])
                frame = (row["node"], row["type"], row["sequence"], payload)
                self.assertEqual(radar_core.encode(*frame), wire)
                self.assertEqual(radar_core.decode(wire[:-1]), frame)

    def test_encoder_agrees_with_the_original_on_random_frames(self):
        rng = random.Random(71)
        for index in range(3000):
            node = rng.choice((0, 1, 1, 1, 2, 254, rng.randrange(255)))
            frame = (node, rng.getrandbits(8), rng.getrandbits(16), random_payload(rng))
            self.assertEqual(radar_core.encode(*frame), radar_ref.encode(*frame), (index, frame))

    def test_encoder_limits(self):
        self.assertEqual(radar_core.encode(1, v6.CMD_HELLO, 1, bytes(v6.MAX_PAYLOAD + 1)), b"")
        self.assertEqual(radar_core.encode(255, v6.CMD_HELLO, 1), b"")
        for frame in ((1, v6.CMD_HELLO, 1, b""), (1, v6.EVT_SCAN_POINTS, 9, bytes(224)),
                      (1, v6.EVT_SCAN_POINTS, 9, bytes(range(1, 225)))):
            full = v6.encode(*frame)
            self.assertEqual(radar_core.encode(*frame, capacity=len(full)), full)
            self.assertEqual(radar_core.encode(*frame, capacity=len(full) - 1), b"")
        # The version byte is whatever the caller passes; tests use it to build bad frames.
        self.assertEqual(radar_core.encode(1, v6.CMD_HELLO, 1, version=5),
                         v6.encode(1, v6.CMD_HELLO, 1, version=5))

    def test_block_decoder_agrees_with_the_reference(self):
        rng = random.Random(72)
        valid = invalid = 0
        for index in range(4000):
            version = v6.VERSION if rng.random() < 0.85 else rng.choice((5, 7, 0x81))
            wire = v6.encode(rng.choice((0, 1, 1, 2, 254)), rng.getrandbits(8),
                             rng.getrandbits(16), random_payload(rng, rng.randrange(0, 225)),
                             version=version)
            if rng.random() < 0.5:
                wire = corrupt(rng, wire)
            for block in wire.split(b"\x00"):
                if not block or len(block) > 300:
                    continue
                expected = v6.parse(block)
                self.assertEqual(radar_core.decode(block), expected, (index, block.hex()))
                valid += expected is not None
                invalid += expected is None
        self.assertGreater(valid, 1500)
        self.assertGreater(invalid, 1500)

    def test_block_decoder_special_cases(self):
        def block(raw):
            return v6.cobs_encode(bytes(raw))

        def raw_frame(version=6, node=1, kind=v6.EVT_ACK, payload=b"\x05\x00", size=None,
                      head=b"LR"):
            body = bytearray(head + bytes([version, node, kind, 1, 0]))
            body += (len(payload) if size is None else size).to_bytes(2, "little") + payload
            return body + v6.crc16(body).to_bytes(2, "little")

        self.assertIsNotNone(radar_core.decode(block(raw_frame())))
        self.assertIsNone(radar_core.decode(block(raw_frame(node=255))))
        self.assertIsNone(radar_core.decode(block(raw_frame(version=5))))
        self.assertIsNone(radar_core.decode(block(raw_frame(head=b"LS"))))
        self.assertIsNone(radar_core.decode(block(raw_frame(size=3))))
        self.assertIsNone(radar_core.decode(block(raw_frame()[:-1])))
        self.assertIsNone(radar_core.decode(block(raw_frame()[:10])))
        self.assertIsNone(radar_core.decode(b""))
        self.assertIsNone(radar_core.decode(bytes([5, 1, 2])))          # run past the end
        bad_crc = raw_frame()
        bad_crc[-1] ^= 0x40
        self.assertIsNone(radar_core.decode(block(bad_crc)))
        self.assertEqual(radar_core.decode(block(raw_frame(payload=bytes(224)))),
                         (1, v6.EVT_ACK, 1, bytes(224)))
        self.assertIsNone(radar_core.decode(block(raw_frame(payload=bytes(225)))))

    def test_stream_counters_match_the_original_decoder(self):
        rng = random.Random(73)
        client = radar_core.CoreClient(zone=1, node=9, start_ms=START_MS)   # node 9: never addressed
        self.assertTrue(client.begun)
        accepted = rejected = 0
        for index in range(400):
            stream = bytearray()
            for _ in range(rng.randrange(1, 12)):
                version = v6.VERSION if rng.random() < 0.9 else rng.choice((5, 7, 0x81))
                wire = v6.encode(rng.choice((0, 1, 1, 2, 254)), rng.getrandbits(8),
                                 rng.getrandbits(16), random_payload(rng, rng.randrange(0, 60)),
                                 version=version)
                if rng.random() < 0.5:
                    wire = corrupt(rng, wire)
                stream += wire
            stream += b"\x00"                 # every stream ends on a frame boundary
            frames, bad = radar_ref.decode(bytes(stream))
            splitter = v6.Splitter()
            self.assertEqual(splitter.feed(bytes(stream)), frames)
            accepted += len(frames)
            rejected += bad
            client.feed(bytes(stream), START_MS + index)
            self.assertEqual((client.accepted, client.rejected), (accepted, rejected), index)
        self.assertEqual(client.state, "HELLO")
        self.assertGreater(accepted, 800)
        self.assertGreater(rejected, 500)

    def test_grid_to_edges_matches_the_original_planner(self):
        path = hostcc.build(sources("nav/path_plan.c"), "path_plan_core", includes=INCLUDES,
                            shared=True)
        lib = ctypes.CDLL(str(path))
        lib.grid_to_edges.argtypes = [ctypes.c_int, ctypes.POINTER(ctypes.c_int)]
        for grid in range(-3, 40):
            edges = (ctypes.c_int * 2)()
            count = lib.grid_to_edges(grid, edges)
            self.assertEqual(list(edges[:count]), radar_ref.grid_to_edges(grid), grid)


class ClientTests(unittest.TestCase):
    def start(self, zone=1, node=1, **peer_args):
        peer = RadarPeer(**peer_args)
        client = radar_core.CoreClient(zone=zone, node=node, start_ms=START_MS)
        self.assertTrue(client.begun)
        return client, peer

    def run_to_ready(self, client, peer, until_ms=30000, scans=1, at=0, **kwargs):
        """Run from START_MS + at until READY with `scans` results; times are relative
        to `at`. The clock must never go back: pass `at` when the client already ran."""
        states = kwargs.pop("states", [])
        elapsed = radar_core.converse(
            client, peer, START_MS + at, until_ms, states=states,
            stop=lambda: client.state == "READY" and client.scans >= scans, **kwargs)
        self.assertIsNotNone(elapsed, (states, client.error))
        return elapsed, states

    # -- clean start -----------------------------------------------------------
    def test_clean_start_matrix_matches_the_original_client(self):
        count = 0
        for zone in (1, 2):
            for boot_zone in (0, 1, 2):
                for grids in ([], [3], [3, 7]):
                    for scan_ms in (0, 1400):
                        for grid_first in (True, False):
                            for heartbeat_ack in (False, True):
                                label = (zone, boot_zone, grids, scan_ms, grid_first,
                                         heartbeat_ack)
                                args = dict(grids=grids, boot_zone=boot_zone, scan_ms=scan_ms,
                                            heartbeat_ack=heartbeat_ack)
                                reference_peer = RadarPeer(**args)
                                reference_peer.grid_first = grid_first
                                reference = radar_ref.RefClient(zone, start_ms=START_MS)
                                radar_ref.converse(reference, reference_peer, START_MS, 6000)
                                self.assertEqual(reference.status, "DONE", label)

                                client, peer = self.start(zone=zone, **args)
                                peer.grid_first = grid_first
                                elapsed, _ = self.run_to_ready(client, peer, until_ms=6000)
                                self.assertEqual(client.grids, reference.grids, label)
                                self.assertEqual(client.grids, grids, label)
                                self.assertEqual(car_commands(peer),
                                                 car_commands(reference_peer), label)
                                self.assertEqual(car_commands(peer), handshake(zone, boot_zone),
                                                 label)
                                self.assertEqual((client.scans, client.failures), (1, 0), label)
                                self.assertFalse(client.scan_overflow, label)
                                self.assertEqual(client.scan_sequence, peer.scan_sequence, label)
                                self.assertGreaterEqual(elapsed, scan_ms, label)
                                self.assertLessEqual(elapsed, scan_ms + 100, label)
                                self.assertEqual(client.error[0], "NONE", label)
                                count += 1
        self.assertEqual(count, 144)

    def test_frames_carry_the_node_and_consecutive_sequences_from_1(self):
        client, peer = self.start(zone=2, node=7, scan_ms=300)
        peer.node = 7
        self.run_to_ready(client, peer)
        radar_core.converse(client, peer, START_MS + 400, 3000)
        sent = [(node, sequence) for _, side, node, _, sequence, _ in peer.log if side == "car"]
        self.assertGreater(len(sent), 8)
        self.assertEqual({node for node, _ in sent}, {7})
        self.assertEqual([sequence for _, sequence in sent], list(range(1, len(sent) + 1)))

    def test_hello_and_persisted_diagnostics(self):
        client, peer = self.start(zone=2, firmware=(2, 7))
        peer.poses = {1: (140, 2260, 5700), 2: (-35, 160, 17280)}
        peer.saved = [3, 7]
        peer.record = 41
        peer.source_zone = 2
        self.run_to_ready(client, peer)
        self.assertEqual(client.hello, dict(firmware=(2, 7), zone=2, pose=(-35, 160, 17280),
                                            running=0, max_points=600))
        self.assertEqual(client.persisted, dict(
            storage_version=1, record_sequence=41, source_zone=2, grid_valid=1, grid_count=2,
            zone1=(140, 2260, 5700), zone2=(-35, 160, 17280)))

    def test_bad_profile_never_starts(self):
        for kwargs in (dict(confirmed=False), dict(node=0), dict(node=255), dict(zone=0),
                       dict(zone=3)):
            with self.subTest(kwargs):
                client = radar_core.CoreClient(start_ms=START_MS, **kwargs)
                self.assertFalse(client.begun)
                self.assertEqual(client.state, "DISABLED")
                peer = RadarPeer()
                radar_core.converse(client, peer, START_MS, 2000)
                self.assertEqual((client.state, peer.log), ("DISABLED", []))
                client.feed(v6.encode(1, v6.EVT_HELLO, 1, v6.hello_payload(1)), START_MS)
                self.assertEqual(client.state, "DISABLED")
                self.assertFalse(client.rescan(START_MS))

    # -- not connected ---------------------------------------------------------
    def test_silent_device_gets_hello_every_200ms_forever(self):
        client, peer = self.start(silent=True)
        states = []
        radar_core.converse(client, peer, START_MS, 30000, states=states)
        self.assertEqual(states, [(0, "HELLO")])
        sent = frames_from_car(peer)
        self.assertEqual({kind for _, kind, _, _ in sent}, {v6.CMD_HELLO})
        self.assertEqual([t for t, _, _, _ in sent], list(range(0, 30000, 200)))
        self.assertEqual((client.failures, client.scans), (0, 0))

    def test_late_device_is_picked_up(self):
        client, peer = self.start(silent=True, grids=[7])

        def on_tick(t):
            if t == 23450:
                peer.silent = False

        elapsed, _ = self.run_to_ready(client, peer, until_ms=40000, on_tick=on_tick)
        self.assertLessEqual(elapsed, 23450 + 300)
        self.assertEqual((client.grids, client.failures), ([7], 0))

    def test_other_protocol_version_is_recorded_and_never_connects(self):
        client, peer = self.start(protocol=5)
        states = []
        radar_core.converse(client, peer, START_MS, 5000, states=states)
        self.assertEqual(states, [(0, "HELLO")])
        self.assertEqual({kind for _, kind, _, _ in frames_from_car(peer)}, {v6.CMD_HELLO})
        self.assertEqual(client.error, ("PROTOCOL", 5, 0, "HELLO"))
        self.assertEqual(client.failures, 0)
        self.assertIsNone(client.hello)

    def test_invalid_hello_events_are_ignored(self):
        client, peer = self.start(silent=True)
        client.step(START_MS)
        for payload in (v6.hello_payload(3), v6.hello_payload(1)[:12],
                        v6.hello_payload(1) + b"\x00"):
            client.feed(v6.encode(1, v6.EVT_HELLO, 1, payload), START_MS)
            self.assertEqual(client.state, "HELLO")
        self.assertIsNone(client.hello)

    def test_unsolicited_hello_connects(self):
        client, _ = self.start()
        client.feed(v6.encode(1, v6.EVT_HELLO, 9, v6.hello_payload(1)), START_MS)
        self.assertEqual(client.state, "READ")
        client, _ = self.start(zone=2)
        client.feed(v6.encode(1, v6.EVT_HELLO, 9, v6.hello_payload(1)), START_MS)
        self.assertEqual(client.state, "SELECT")

    def test_zone_confirmation_before_the_select_command_is_sent_does_not_count(self):
        client, peer = self.start(zone=2, boot_zone=1)
        client.feed(v6.encode(1, v6.EVT_HELLO, 9, v6.hello_payload(1)), START_MS)
        self.assertEqual(client.state, "SELECT")
        early = (v6.encode(1, v6.EVT_ACK, 10, bytes([v6.CMD_SELECT_ZONE, 0]))
                 + v6.encode(1, v6.EVT_HELLO, 11, v6.hello_payload(2)))
        client.feed(early, START_MS)
        self.assertEqual(client.state, "SELECT")
        self.run_to_ready(client, peer)
        self.assertEqual(car_commands(peer, after_connect=True),
                         [(v6.CMD_SELECT_ZONE, bytes([2])), (v6.CMD_GET_PERSISTED_STATE, b""),
                          (v6.CMD_SINGLE_MEASURE, b"")])
        self.assertEqual(client.failures, 0)

    def test_select_ack_cannot_pair_with_a_hello_from_before_the_command(self):
        """The confirming hello must arrive after the command was sent: a hello
        latched before the command left, paired with the command's own ACK,
        must not advance SELECT."""
        client, peer = self.start(zone=2, boot_zone=1)
        client.feed(v6.encode(1, v6.EVT_HELLO, 9, v6.hello_payload(1)), START_MS)
        self.assertEqual(client.state, "SELECT")
        client.feed(v6.encode(1, v6.EVT_HELLO, 10, v6.hello_payload(2)), START_MS)
        sent = None
        for now in range(START_MS, START_MS + 2000, 10):
            client.step(now)
            sent = client.take()
            if sent:
                break
        self.assertTrue(sent, "client never offered the select command")
        client.feed(v6.encode(1, v6.EVT_ACK, 12,
                            bytes([v6.CMD_SELECT_ZONE, 0])), now)
        self.assertEqual(client.state, "SELECT")

    def test_frames_of_another_node_are_counted_but_ignored(self):
        client, peer = self.start(node=1)
        peer.node = 2                      # a device with another id on the same bus
        states = []
        radar_core.converse(client, peer, START_MS, 3000, states=states)
        self.assertEqual(states, [(0, "HELLO")])
        client.feed(v6.encode(2, v6.EVT_HELLO, 5, v6.hello_payload(1)), START_MS + 3000)
        client.feed(v6.encode(0, v6.EVT_HELLO, 6, v6.hello_payload(1)), START_MS + 3000)
        self.assertEqual(client.state, "HELLO")
        self.assertEqual((client.accepted, client.rejected), (2, 0))

    def test_events_before_the_connection_are_ignored(self):
        client, peer = self.start(grids=[7])
        stale = (v6.encode(1, v6.EVT_ACK, 1, bytes([v6.CMD_SINGLE_MEASURE, 0]))
                 + v6.encode(1, v6.EVT_OBSTACLE_GRID, 2, v6.grid_payload(55, [9]))
                 + v6.encode(1, v6.EVT_STATUS, 3, v6.status_payload(v6.STATUS_LOCKED))
                 + v6.encode(1, v6.EVT_PERSISTED_STATE, 4, v6.persisted_payload([9]))
                 + v6.encode(1, v6.EVT_ERROR, 5, bytes([7, 0, 0])))
        client.feed(stale, START_MS)
        self.assertEqual((client.state, client.scans, client.failures), ("HELLO", 0, 0))
        self.run_to_ready(client, peer)
        self.assertEqual((client.grids, client.scans, client.failures), ([7], 1, 0))

    # -- link keeping ----------------------------------------------------------
    def test_ready_link_is_kept_by_heartbeats_and_probes(self):
        for heartbeat_ack in (False, True):
            with self.subTest(heartbeat_ack=heartbeat_ack):
                client, peer = self.start(heartbeat_ack=heartbeat_ack)
                states = []
                radar_core.converse(client, peer, START_MS, 60000, states=states)
                self.assertEqual(states[-1][1], "READY")
                self.assertLessEqual(states[-1][0], 100)
                self.assertEqual((client.failures, client.scans), (0, 1))
                beats = [t for t, _, _, _ in frames_from_car(peer, {v6.CMD_HEARTBEAT})]
                probes = [t for t, _, _, _ in frames_from_car(peer, {v6.CMD_HELLO})][1:]
                self.assertTrue(118 <= len(beats) <= 120, len(beats))
                self.assertTrue(29 <= len(probes) <= 30, len(probes))
                self.assertTrue(all(490 <= b - a <= 520 for a, b in zip(beats, beats[1:])))
                self.assertTrue(all(1990 <= b - a <= 2020 for a, b in zip(probes, probes[1:])))
                self.assertTrue(490 <= beats[0] <= 520, beats[0])
                self.assertTrue(1990 <= probes[0] <= 2020, probes[0])

    def test_link_loss_after_5s_then_recovery_with_a_new_scan(self):
        client, peer = self.start(grids=[3])
        states = []

        def on_tick(t):
            if t == 3000:
                peer.silent = True
            if t == 11000:
                peer.silent = False
                peer.zone = 0                 # restarted device: no session zone
                peer.grids = [3, 7]

        radar_core.converse(client, peer, START_MS, 14000, states=states, on_tick=on_tick)
        last_answer = max(now - START_MS for now, side, _, _, _, _ in peer.log
                          if side == "radar" and now - START_MS <= 3000)
        fault = first_time(states, "FAULT")
        self.assertTrue(5000 <= fault - last_answer <= 5020, (fault, last_answer))
        after_fault = [(t, kind) for t, kind, _, _ in frames_from_car(peer) if fault < t < 11000]
        self.assertEqual({kind for _, kind in after_fault}, {v6.CMD_HELLO})
        retries = [t for t, _ in after_fault]
        self.assertTrue(500 <= retries[0] - fault <= 520, (retries[0], fault))
        self.assertTrue(all(b - a == 200 for a, b in zip(retries, retries[1:])), retries)
        self.assertEqual(states[-1][1], "READY")
        self.assertLessEqual(states[-1][0], 11300)
        self.assertEqual([name for _, name in states if _ > 11000],
                         ["SELECT", "READ", "SCAN", "READY"])
        self.assertEqual((client.scans, client.grids), (2, [3, 7]))
        self.assertEqual((client.failures, client.link_drops), (1, 1))
        self.assertEqual(client.error[0], "LINK_LOST")
        self.assertEqual(client.error[3], "READY")

    def test_grid_survives_the_outage(self):
        client, peer = self.start(grids=[3, 7])
        self.run_to_ready(client, peer)
        peer.silent = True
        radar_core.converse(client, peer, START_MS + 100, 9000)
        self.assertIn(client.state, ("HELLO", "FAULT"))
        self.assertEqual((client.scans, client.grids), (1, [3, 7]))

    def test_frames_of_another_node_do_not_feed_the_watchdog(self):
        client, peer = self.start()
        states = []

        def on_tick(t):
            if t == 3000:
                peer.silent = True
            if t >= 3000 and t % 100 == 0:
                client.feed(v6.encode(2, v6.EVT_STATUS, t & 0xFFFF, v6.status_payload(1)),
                            START_MS + t)

        radar_core.converse(client, peer, START_MS, 9000, states=states, on_tick=on_tick)
        self.assertTrue(6990 <= first_time(states, "FAULT") <= 7020, states)
        self.assertEqual(client.error[0], "LINK_LOST")

    def test_any_frame_of_the_node_feeds_the_watchdog(self):
        # No answer to heartbeats or probes, but an unknown event every second.
        client, peer = self.start()
        states = []

        def on_tick(t):
            if t == 3000:
                peer.silent = True
            if t >= 3000 and t % 1000 == 0:
                client.feed(v6.encode(1, v6.EVT_STATS, t & 0xFFFF, bytes(25)), START_MS + t)

        radar_core.converse(client, peer, START_MS, 20000, states=states, on_tick=on_tick)
        self.assertEqual(states[-1][1], "READY")
        self.assertEqual(client.failures, 0)

    # -- failures and retries --------------------------------------------------
    def check_single_failure(self, arrange, kind, code, detail, state, zone=1, heal=None,
                             fault_at=None, until_ms=30000):
        client, peer = self.start(zone=zone, grids=[3, 7])
        arrange(peer)
        states = []

        def on_tick(t):
            if heal is not None and client.failures >= 1:
                heal(peer)

        elapsed, _ = self.run_to_ready(client, peer, until_ms=until_ms, states=states,
                                       on_tick=on_tick)
        self.assertEqual(client.error, (kind, code, detail, state), states)
        self.assertEqual((client.failures, client.link_drops, client.scans), (1, 0, 1), states)
        self.assertEqual(client.grids, [3, 7])
        fault = first_time(states, "FAULT")
        if fault_at is not None:
            self.assertTrue(fault_at <= fault <= fault_at + 20, (fault, fault_at, states))
        # The back-off is silent and ends with a CMD_HELLO. Read it off the wire: with a
        # device that answers at once the HELLO state lasts less than one cycle.
        retry, kind = next((t, kind) for t, kind, _, _ in frames_from_car(peer) if t > fault)
        self.assertEqual(kind, v6.CMD_HELLO, states)
        self.assertTrue(500 <= retry - fault <= 520, (fault, retry, states))
        self.assertLessEqual(elapsed, retry + 200)
        return client, peer, states

    def test_refused_commands(self):
        for command, state in ((v6.CMD_SELECT_ZONE, "SELECT"),
                               (v6.CMD_GET_PERSISTED_STATE, "READ"),
                               (v6.CMD_SINGLE_MEASURE, "SCAN")):
            with self.subTest(v6.name(command)):
                self.check_single_failure(lambda peer: peer.nack.update({command: 3}),
                                          "DEVICE", 3, command, state)

    def test_device_error_events_during_a_transaction(self):
        for command, state in ((v6.CMD_SELECT_ZONE, "SELECT"),
                               (v6.CMD_GET_PERSISTED_STATE, "READ"),
                               (v6.CMD_SINGLE_MEASURE, "SCAN")):
            with self.subTest(v6.name(command)):
                self.check_single_failure(lambda peer: peer.error_on.update({command: 7}),
                                          "DEVICE", 7, command, state)

    def test_scan_without_a_zone_recovers_through_selection(self):
        # The device forgot the zone between READ and SCAN: error 10, then a fresh handshake.
        client, peer = self.start(grids=[3])
        states = []

        def on_tick(t):
            if client.state == "SCAN" and client.failures == 0 and peer.scans_started == 0:
                peer.zone = 0

        self.run_to_ready(client, peer, states=states, on_tick=on_tick)
        self.assertEqual(client.error, ("DEVICE", v6.ERROR_NEED_ZONE, v6.CMD_SINGLE_MEASURE,
                                        "SCAN"))
        self.assertEqual((client.failures, client.scans, client.grids), (1, 1, [3]))
        # No probe falls into this short run, so every CMD_HELLO is a handshake.
        self.assertEqual(car_commands(peer, after_connect=True)[-4:], handshake(1, 0))

    def test_illegal_grid_events(self):
        def heal(peer):
            peer.grids = [3, 7]

        def ids(*grids):
            def arrange(peer):
                peer.grids = list(grids)
            return arrange

        def mangled(change):
            def arrange(peer):
                peer.mangle[v6.EVT_OBSTACLE_GRID] = change
            return arrange

        cases = [
            ("id 25", ids(3, 25)),
            ("id 0xFF", ids(3, 0xFF)),
            ("count over the bytes", mangled(lambda p: p[:4] + bytes([p[4] + 1]) + p[5:])),
            ("extra byte", mangled(lambda p: p + b"\x03")),
            ("short", mangled(lambda p: p[:4])),
            ("26 ids", mangled(lambda p: p[:4] + bytes([26]) + bytes(range(25)) + b"\x00")),
        ]
        for name, arrange in cases:
            with self.subTest(name):
                self.check_single_failure(arrange, "BAD_EVENT", v6.EVT_OBSTACLE_GRID,
                                          0, "SCAN", heal=heal)

    def test_illegal_persisted_events(self):
        cases = [
            ("short", lambda p: p[:32]),
            ("count over the bytes", lambda p: p[:10] + bytes([1]) + p[11:]),
            ("id 25", lambda p: p[:10] + bytes([1]) + p[11:] + bytes([25])),
            ("26 ids", lambda p: p[:10] + bytes([26]) + p[11:] + bytes(26)),
            # The grid-valid flag does not relax the id check (the original checks always).
            ("valid flag set, id 25", lambda p: p[:9] + bytes([1, 1]) + p[11:] + bytes([25])),
            ("valid flag clear, id 0xFF", lambda p: p[:9] + bytes([0, 1]) + p[11:] + b"\xff"),
        ]
        for name, change in cases:
            with self.subTest(name):
                self.check_single_failure(
                    lambda peer: peer.mangle.update({v6.EVT_PERSISTED_STATE: change}),
                    "BAD_EVENT", v6.EVT_PERSISTED_STATE, 0, "READ")

    def test_lost_ack_times_out_after_1500ms(self):
        # A clean start sends HELLO at 0 and then one command per cycle: 10, 20, 30 ms.
        for command, state, sent_at in ((v6.CMD_SELECT_ZONE, "SELECT", 10),
                                        (v6.CMD_GET_PERSISTED_STATE, "READ", 20),
                                        (v6.CMD_SINGLE_MEASURE, "SCAN", 30)):
            with self.subTest(v6.name(command)):
                client, peer = self.start(grids=[3, 7])
                states = []
                armed = []

                def on_tick(t):
                    # Runs before the cycle that sends `command`: swallow its ACK only.
                    if not armed and client.state == state:
                        armed.append(t)
                        peer.drop.add(v6.EVT_ACK)

                self.run_to_ready(client, peer, states=states, on_tick=on_tick)
                self.assertEqual(armed, [sent_at])
                self.assertEqual(client.error, ("TIMEOUT", 0, command, state), states)
                self.assertEqual((client.failures, client.scans, client.grids), (1, 1, [3, 7]))
                fault = first_time(states, "FAULT")
                self.assertTrue(sent_at + 1500 <= fault <= sent_at + 1520, (fault, states))

    def test_lost_final_events_time_out_8000ms_after_the_ack(self):
        cases = [
            (v6.EVT_PERSISTED_STATE, v6.CMD_GET_PERSISTED_STATE, "READ", 20),
            (v6.EVT_OBSTACLE_GRID, v6.CMD_SINGLE_MEASURE, "SCAN", 30),
            (v6.EVT_STATUS, v6.CMD_SINGLE_MEASURE, "SCAN", 30),
        ]
        for event, command, state, acked_at in cases:
            with self.subTest(v6.name(event)):
                client, peer, states = self.check_single_failure(
                    lambda peer: peer.drop.add(event), "TIMEOUT", 0, command, state,
                    fault_at=acked_at + 8000)
                # Probes kept the link alive through the wait: a time-out, not a link loss.
                self.assertEqual(client.link_drops, 0)

    def test_lost_zone_confirmation_is_completed_by_the_next_probe(self):
        client, peer = self.start(grids=[3])
        states = []

        def on_tick(t):
            if t == 10:
                self.assertEqual(client.state, "SELECT")
                peer.drop.add(v6.EVT_HELLO)

        elapsed, _ = self.run_to_ready(client, peer, states=states, on_tick=on_tick)
        self.assertEqual(client.failures, 0)
        self.assertTrue(1990 <= first_time(states, "READ") <= 2030, states)
        self.assertLessEqual(elapsed, 2100)

    def test_zone_lost_while_ready_restarts_the_handshake(self):
        client, peer = self.start(zone=2, grids=[3])
        states = []

        def on_tick(t):
            if t == 3000:
                peer.zone = 0
                peer.grids = [7]

        radar_core.converse(client, peer, START_MS, 6000, states=states, on_tick=on_tick)
        fault = first_time(states, "FAULT")
        self.assertTrue(3000 < fault <= 5020, states)          # next probe answer
        self.assertEqual(client.error, ("ZONE", 0, 0, "READY"))
        self.assertEqual(states[-1][1], "READY")
        self.assertEqual((client.scans, client.grids, client.failures), (2, [7], 1))

    def test_error_events_while_ready(self):
        client, peer = self.start(grids=[3])
        self.run_to_ready(client, peer)
        now = START_MS + 200
        client.feed(v6.encode(1, v6.EVT_ERROR, 50, bytes([7, 0x34, 0x12])), now)
        self.assertEqual((client.state, client.failures), ("READY", 0))
        self.assertEqual(client.error, ("DEVICE", 7, 0x1234, "READY"))
        client.feed(v6.encode(1, v6.EVT_ERROR, 51, bytes([7, 0x34])), now)       # bad length
        self.assertEqual((client.state, client.failures), ("READY", 0))
        client.feed(v6.encode(1, v6.EVT_ERROR, 52, bytes([v6.ERROR_NEED_ZONE, 0, 0])), now)
        self.assertEqual((client.state, client.failures), ("FAULT", 1))
        self.assertEqual(client.error, ("ZONE", v6.ERROR_NEED_ZONE, 0, "READY"))

    def test_ack_of_another_command_and_malformed_events_are_ignored(self):
        client, peer = self.start(grids=[3], scan_ms=2000)
        states = []
        radar_core.converse(client, peer, START_MS, 500, states=states)
        self.assertEqual(client.state, "SCAN")
        now = START_MS + 500
        noise = (v6.encode(1, v6.EVT_ACK, 1, bytes([v6.CMD_SELECT_ZONE, 9]))      # other command
                 + v6.encode(1, v6.EVT_ACK, 2, bytes([v6.CMD_SINGLE_MEASURE]))    # bad length
                 + v6.encode(1, v6.EVT_STATUS, 3, bytes([4, 0, 0, 14]))           # bad length
                 + v6.encode(1, v6.EVT_STATUS, 4, bytes([4, 0, 2, 14, 0]))        # running > 1
                 + v6.encode(1, v6.EVT_STATUS, 5, bytes([4, 0, 0, 14, 2]))        # overflow > 1
                 + v6.encode(1, v6.EVT_RESULT, 6, bytes(8))                       # unused event
                 + v6.encode(1, 0x99, 7, b"\x01\x02"))                            # unknown type
        client.feed(noise, now)
        self.assertEqual((client.state, client.failures, client.scans), ("SCAN", 0, 0))
        self.run_to_ready(client, peer, at=510)
        self.assertEqual((client.grids, client.failures), ([3], 0))

    # -- overflow --------------------------------------------------------------
    def test_one_overflowed_scan_is_repeated(self):
        client, peer = self.start(grids=[3, 7])
        peer.overflow = 1
        self.run_to_ready(client, peer)
        self.assertEqual((peer.scans_started, client.scans, client.failures), (2, 1, 0))
        self.assertFalse(client.scan_overflow)
        self.assertEqual(client.error, ("OVERFLOW", 0, v6.CMD_SINGLE_MEASURE, "SCAN"))
        self.assertEqual(client.grids, [3, 7])

    def test_persistent_overflow_is_accepted_after_two_repeats(self):
        client, peer = self.start(grids=[3, 7])
        peer.overflow = 100
        self.run_to_ready(client, peer)
        self.assertEqual((peer.scans_started, client.scans, client.failures), (3, 1, 0))
        self.assertTrue(client.scan_overflow)
        self.assertEqual(client.grids, [3, 7])
        # The repeat budget starts again for the next scan.
        self.assertTrue(client.rescan(START_MS + 200))
        radar_core.converse(client, peer, START_MS + 200, 2000,
                            stop=lambda: client.state == "READY" and client.scans == 2)
        self.assertEqual((peer.scans_started, client.scans), (6, 2))
        peer.overflow = 0
        self.assertTrue(client.rescan(START_MS + 2300))
        radar_core.converse(client, peer, START_MS + 2300, 2000,
                            stop=lambda: client.state == "READY" and client.scans == 3)
        self.assertEqual((peer.scans_started, client.scans), (7, 3))
        self.assertFalse(client.scan_overflow)

    # -- rescan and park -------------------------------------------------------
    def test_rescan_replaces_the_grid_only_when_the_new_scan_is_accepted(self):
        client, peer = self.start(grids=[3], scan_ms=1000)
        self.run_to_ready(client, peer)
        first = (client.scan_sequence, client.scan_ms)
        peer.grids = [7, 21]
        now = START_MS + 2000
        self.assertTrue(client.rescan(now))
        self.assertEqual(client.state, "SCAN")
        self.assertFalse(client.rescan(now))                     # only from READY
        states = []
        seen = []

        def on_tick(t):
            seen.append((client.scans, tuple(client.grids)))

        elapsed = radar_core.converse(client, peer, now, 5000, states=states, on_tick=on_tick,
                                      stop=lambda: client.scans == 2)
        self.assertTrue(1000 <= elapsed <= 1050, elapsed)
        self.assertEqual(set(seen), {(1, (3,))})                 # old grid readable throughout
        self.assertEqual((client.state, client.grids), ("READY", [7, 21]))
        self.assertEqual(client.scan_sequence, first[0] + 1)
        self.assertTrue(now + 1000 <= client.scan_ms <= now + 1050)
        self.assertEqual(client.failures, 0)
        scans = frames_from_car(peer, {v6.CMD_SINGLE_MEASURE})
        self.assertEqual(len(scans), 2)

    def test_rescan_is_refused_outside_ready(self):
        client, peer = self.start(silent=True)
        self.assertFalse(client.rescan(START_MS))
        radar_core.converse(client, peer, START_MS, 300)
        self.assertFalse(client.rescan(START_MS + 300))
        self.assertEqual(client.state, "HELLO")

    def test_failed_rescan_keeps_the_old_grid_and_recovers(self):
        client, peer = self.start(grids=[3])
        self.run_to_ready(client, peer)
        peer.grids = [7]
        peer.nack[v6.CMD_SINGLE_MEASURE] = 4
        now = START_MS + 1000
        self.assertTrue(client.rescan(now))
        states = []
        radar_core.converse(client, peer, now, 300, states=states)
        self.assertEqual((client.state, client.scans, client.grids), ("FAULT", 1, [3]))
        radar_core.converse(client, peer, now + 300, 3000, states=states,
                            stop=lambda: client.scans == 2)
        self.assertEqual((client.state, client.scans, client.grids, client.failures),
                         ("READY", 2, [7], 1))

    def test_events_that_arrive_before_the_rescan_command_is_sent_do_not_count(self):
        client, peer = self.start(grids=[3])
        self.run_to_ready(client, peer)
        now = START_MS + 1000
        peer.grids = [7]
        self.assertTrue(client.rescan(now))
        early = (v6.encode(1, v6.EVT_ACK, 1, bytes([v6.CMD_SINGLE_MEASURE, 0]))
                 + v6.encode(1, v6.EVT_OBSTACLE_GRID, 2, v6.grid_payload(999, [9]))
                 + v6.encode(1, v6.EVT_STATUS, 3, v6.status_payload(v6.STATUS_LOCKED)))
        client.feed(early, now)
        self.assertEqual((client.state, client.scans, client.grids), ("SCAN", 1, [3]))
        radar_core.converse(client, peer, now, 1000, stop=lambda: client.scans == 2)
        self.assertEqual((client.grids, client.scan_sequence), ([7], peer.scan_sequence))

    def test_park_stops_all_traffic_and_keeps_the_result(self):
        client, peer = self.start(grids=[3, 7])
        self.run_to_ready(client, peer)
        radar_core.converse(client, peer, START_MS + 100, 1000)
        sent_before = len(frames_from_car(peer))
        counters = (client.accepted, client.rejected)
        client.park()
        states = []
        radar_core.converse(client, peer, START_MS + 1100, 20000, states=states)
        self.assertEqual(len(frames_from_car(peer)), sent_before)
        self.assertEqual(states, [(0, "READY")])
        self.assertEqual((client.scans, client.grids, client.failures), (1, [3, 7], 0))
        client.feed(v6.encode(1, v6.EVT_HELLO, 77, v6.hello_payload(0))
                    + v6.encode(1, v6.EVT_ERROR, 78, bytes([10, 0, 0])) + b"\x05junk\x00",
                    START_MS + 30000)
        self.assertEqual(client.state, "READY")
        self.assertEqual((client.accepted, client.rejected), counters)
        self.assertFalse(client.rescan(START_MS + 30000))
        self.assertEqual(client.prepare(START_MS + 30010), b"")

    def test_park_before_ready_goes_quiet_too(self):
        client, peer = self.start(silent=True)
        radar_core.converse(client, peer, START_MS, 500)
        sent_before = len(frames_from_car(peer))
        client.park()
        radar_core.converse(client, peer, START_MS + 500, 5000)
        self.assertEqual(len(frames_from_car(peer)), sent_before)
        self.assertEqual(client.state, "HELLO")

    # -- port and arithmetic ---------------------------------------------------
    def test_refused_writes_reoffer_the_same_frame(self):
        client, peer = self.start(grids=[3])
        client.refuse_writes(True)
        offered = set()
        for t in range(0, 1000, 10):
            self.assertGreater(client.step(START_MS + t), 0)
            offered.add(client.prepare(START_MS + t))
            self.assertEqual(client.take(), b"")
        self.assertEqual(offered, {v6.encode(1, v6.CMD_HELLO, 1)})
        self.assertEqual((client.state, client.failures), ("HELLO", 0))
        client.refuse_writes(False)
        self.run_to_ready(client, peer, at=1000)
        self.assertEqual(frames_from_car(peer)[0], (1000, v6.CMD_HELLO, 1, b""))

    def test_refused_command_write_does_not_start_its_timeout(self):
        client, peer = self.start(grids=[3])
        states = []

        def on_tick(t):
            if t == 10:
                self.assertEqual(client.state, "SELECT")
                client.refuse_writes(True)
            if t == 3000:
                client.refuse_writes(False)

        elapsed, _ = self.run_to_ready(client, peer, states=states, on_tick=on_tick)
        self.assertEqual(client.failures, 0, states)
        self.assertTrue(3000 <= elapsed <= 3100, elapsed)
        selects = frames_from_car(peer, {v6.CMD_SELECT_ZONE})
        self.assertEqual(len(selects), 1)

    def test_sequence_wraps_past_zero(self):
        client, peer = self.start(grids=[3])
        self.run_to_ready(client, peer)
        client.set_next_sequence(0xFFFE)
        radar_core.converse(client, peer, START_MS + 100, 3000)
        sequences = [sequence for _, _, sequence, _ in frames_from_car(peer)]
        tail = sequences[sequences.index(0xFFFE):]
        self.assertEqual(tail[:5], [0xFFFE, 0xFFFF, 1, 2, 3])

    def test_millisecond_clock_wrap(self):
        start = 0xFFFFFFFF - 2500           # wraps 2.5 s into the run
        peer = RadarPeer(grids=[3], scan_ms=1400)
        client = radar_core.CoreClient(zone=1, start_ms=start)
        states = []

        def on_tick(t):
            if t == 20000:
                peer.silent = True

        radar_core.converse(client, peer, start, 30000, states=states, on_tick=on_tick)
        ready = first_time(states, "READY")
        self.assertTrue(1400 <= ready <= 1500, states)
        last_answer = max(now - start for now, side, _, _, _, _ in peer.log if side == "radar")
        self.assertTrue(17900 <= last_answer < 20000, last_answer)
        fault = first_time(states, "FAULT")
        self.assertTrue(last_answer + 5000 <= fault <= last_answer + 5020, states)
        self.assertEqual((client.failures, client.link_drops, client.scans), (1, 1, 1))
        beats = [now - start for now, side, _, kind, _, _ in peer.log
                 if side == "car" and kind == v6.CMD_HEARTBEAT and now - start < 20000]
        self.assertTrue(all(490 <= b - a <= 520 for a, b in zip(beats, beats[1:])))
        self.assertTrue(38 <= len(beats) <= 40, len(beats))

    def test_answers_split_into_single_bytes_and_noise_between_frames(self):
        rng = random.Random(74)
        client, peer = self.start(grids=[3, 7], scan_ms=300)
        backlog = bytearray()

        def deliver(answer):
            if answer:
                # Line noise ahead of every burst; the next delimiter resynchronises.
                backlog.extend(bytes(rng.randrange(1, 256) for _ in range(rng.randrange(0, 6))))
                backlog.extend(b"\x00" + answer)
            chunk = bytes(backlog[:3])
            del backlog[:3]
            return chunk

        elapsed, _ = self.run_to_ready(client, peer, deliver=deliver)
        self.assertEqual((client.grids, client.scans, client.failures), ([3, 7], 1, 0))
        self.assertGreater(client.rejected, 0)
        self.assertLess(elapsed, 2500)


if __name__ == "__main__":
    unittest.main()
