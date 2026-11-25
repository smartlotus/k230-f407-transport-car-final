"""Radar v6 reference: the original client (unmodified, host build), the Python codec
and the device model agree with each other. No firmware/core code is involved here;
test_radar_v6.py compares the core client against this reference.
"""
import json
import random
import unittest

import radar_ref
from corepaths import ROOT
from radar_cases import car_commands, corrupt, handshake, random_payload
from host.ref import radar_v6 as v6
from host.sim.kin.radar_peer import RadarPeer

VECTORS = ROOT / "docs" / "contracts" / "radar-v6-vectors.json"
START_MS = 1000


class CodecTests(unittest.TestCase):
    def test_constants_match_the_original_header(self):
        header = radar_ref.header_constants()
        self.assertEqual(header["LINK_PROTOCOL_VERSION"], v6.VERSION)
        self.assertEqual(header["LINK_BROADCAST_NODE_ID"], v6.BROADCAST_NODE)
        self.assertEqual(header["LINK_DEFAULT_NODE_ID"], v6.DEFAULT_NODE)
        self.assertEqual(header["LINK_MAX_NODE_ID"], v6.MAX_NODE)
        self.assertEqual(header["LINK_MAX_PAYLOAD"], v6.MAX_PAYLOAD)
        ids = {name[len("LINK_"):]: value for name, value in header.items()
               if name.startswith(("LINK_CMD_", "LINK_EVT_"))}
        self.assertEqual(len(ids), 29)
        self.assertEqual({value: name for name, value in ids.items()}, v6.NAMES)
        for name, value in ids.items():
            self.assertEqual(getattr(v6, name), value, name)

    def test_vectors_are_current_and_reproduced_by_the_original_encoder(self):
        document = json.loads(VECTORS.read_text(encoding="utf-8"))
        from host.tools import gen_radar_vectors
        self.assertEqual(VECTORS.read_text(encoding="utf-8"), gen_radar_vectors.render())
        self.assertGreaterEqual(len(document["vectors"]), 27)
        for row in document["vectors"]:
            with self.subTest(row["name"]):
                payload, wire = bytes.fromhex(row["payload"]), bytes.fromhex(row["wire"])
                frame = (row["node"], row["type"], row["sequence"], payload)
                self.assertEqual(radar_ref.encode(*frame), wire)
                self.assertEqual(v6.encode(*frame), wire)
                self.assertEqual(radar_ref.decode(wire), ([frame], 0))
                self.assertEqual(v6.parse(wire[:-1]), frame)
                self.assertNotIn(0, wire[:-1])
                self.assertLessEqual(len(wire) - 1, v6.MAX_ENCODED_FRAME)

    def test_encoder_agrees_on_random_frames(self):
        rng = random.Random(61)
        for index in range(3000):
            node = rng.choice((0, 1, 1, 1, 2, 254, rng.randrange(255)))
            frame = (node, rng.getrandbits(8), rng.getrandbits(16), random_payload(rng))
            self.assertEqual(radar_ref.encode(*frame), v6.encode(*frame), (index, frame))

    def test_encoder_limits(self):
        self.assertEqual(radar_ref.encode(1, v6.CMD_HELLO, 1, bytes(v6.MAX_PAYLOAD + 1)), b"")
        self.assertRaises(ValueError, v6.encode, 1, v6.CMD_HELLO, 1, bytes(v6.MAX_PAYLOAD + 1))
        self.assertEqual(radar_ref.encode(255, v6.CMD_HELLO, 1), b"")
        self.assertRaises(ValueError, v6.encode, 255, v6.CMD_HELLO, 1)
        full = v6.encode(1, v6.CMD_HELLO, 1)
        self.assertEqual(radar_ref.encode(1, v6.CMD_HELLO, 1, capacity=len(full)), full)
        self.assertEqual(radar_ref.encode(1, v6.CMD_HELLO, 1, capacity=len(full) - 1), b"")

    def test_decoder_agrees_on_damaged_streams(self):
        rng = random.Random(62)
        good_total = bad_total = 0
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
            splitter = v6.Splitter()
            frames = splitter.feed(bytes(stream))
            reference, bad = radar_ref.decode(bytes(stream))
            self.assertEqual(reference, frames, index)
            self.assertEqual(bad, splitter.bad, index)
            good_total += len(frames)
            bad_total += bad
        # The sample must exercise both outcomes heavily, or the comparison proves little.
        self.assertGreater(good_total, 800)
        self.assertGreater(bad_total, 500)

    def test_decoder_rejects_a_frame_with_node_255_and_long_payload(self):
        raw = bytearray(b"LR" + bytes([v6.VERSION, 255, v6.EVT_ACK, 1, 0, 2, 0, 1, 0]))
        raw += v6.crc16(raw).to_bytes(2, "little")
        wire = v6.cobs_encode(bytes(raw)) + b"\x00"
        self.assertEqual(radar_ref.decode(wire), ([], 1))
        self.assertIsNone(v6.parse(wire[:-1]))


class OriginalClientTests(unittest.TestCase):
    """What the unmodified original does against the device model. These pin the
    behaviour docs/contracts/radar-v6.md cites."""

    def run_case(self, zone=1, until_ms=25000, keep_polling=False, on_tick=None, **peer_args):
        peer = RadarPeer(**peer_args)
        client = radar_ref.RefClient(zone, start_ms=START_MS)
        self.assertTrue(client.started)
        finished = radar_ref.converse(client, peer, START_MS, until_ms,
                                      keep_polling=keep_polling, on_tick=on_tick)
        return client, peer, finished

    def test_clean_start_matrix(self):
        count = 0
        for zone in (1, 2):
            for boot_zone in (0, 1, 2):
                for grids in ([], [3], [3, 7]):
                    for scan_ms in (0, 1400):
                        for grid_first in (True, False):
                            for heartbeat_ack in (False, True):
                                peer = RadarPeer(grids=grids, boot_zone=boot_zone,
                                                 scan_ms=scan_ms, heartbeat_ack=heartbeat_ack)
                                peer.grid_first = grid_first
                                client = radar_ref.RefClient(zone, start_ms=START_MS)
                                finished = radar_ref.converse(client, peer, START_MS, 6000)
                                label = (zone, boot_zone, grids, scan_ms, grid_first,
                                         heartbeat_ack)
                                self.assertEqual(client.status, "DONE", label)
                                self.assertEqual(client.grids, grids, label)
                                self.assertEqual(car_commands(peer), handshake(zone, boot_zone),
                                                 label)
                                self.assertGreaterEqual(finished, scan_ms, label)
                                self.assertLess(finished, scan_ms + 100, label)
                                count += 1
        self.assertEqual(count, 144)

    def test_first_frame_is_hello_with_sequence_zero_and_the_configured_node(self):
        client, peer, _ = self.run_case(zone=2, node=1)
        now, side, node, kind, sequence, payload = peer.log[0]
        self.assertEqual((side, node, kind, sequence, payload),
                         ("car", 1, v6.CMD_HELLO, 0, b""))

    def test_silent_device_gets_hello_every_200ms_until_the_20s_timeout(self):
        client, peer, finished = self.run_case(silent=True)
        self.assertEqual((client.status, client.fault), ("ERROR", "TIMEOUT"))
        self.assertEqual(finished, 20000)
        times = [now - START_MS for now, side, _, kind, _, _ in peer.log if side == "car"]
        self.assertEqual({kind for _, _, _, kind, _, _ in peer.log}, {v6.CMD_HELLO})
        self.assertEqual(times[:5], [0, 200, 400, 600, 800])
        # 0, 200, ..., 20000: the poll at the deadline still sends before the
        # startup wrapper gives up.
        self.assertEqual(len(times), 101)
        self.assertEqual(times[-1], 20000)

    def test_other_protocol_version_never_connects(self):
        client, peer, _ = self.run_case(protocol=5)
        self.assertEqual((client.status, client.fault), ("ERROR", "TIMEOUT"))
        self.assertEqual({kind for _, side, _, kind, _, _ in peer.log if side == "car"},
                         {v6.CMD_HELLO})

    def test_refused_zone_selection_is_retried_after_500ms(self):
        peer = RadarPeer()
        peer.nack[v6.CMD_SELECT_ZONE] = 3
        client = radar_ref.RefClient(2, start_ms=START_MS)
        finished = radar_ref.converse(client, peer, START_MS, 6000)
        self.assertEqual(client.status, "DONE")
        selects = [now for now, side, _, kind, _, _ in peer.log
                   if side == "car" and kind == v6.CMD_SELECT_ZONE]
        self.assertEqual(len(selects), 2)
        self.assertGreaterEqual(selects[1] - selects[0], 500)
        self.assertLess(finished, 700)

    def test_scan_failures_end_the_original_startup_without_a_retry(self):
        def refused(peer):
            peer.nack[v6.CMD_SINGLE_MEASURE] = 2

        def device_error(peer):
            peer.error_on[v6.CMD_SINGLE_MEASURE] = 7

        def grid_25(peer):
            peer.grids = [3, 25]

        def grid_outside(peer):
            peer.grids = [3, 0xFF]

        for arrange in (refused, device_error, grid_25, grid_outside):
            with self.subTest(arrange.__name__):
                peer = RadarPeer()
                arrange(peer)
                client = radar_ref.RefClient(1, start_ms=START_MS)
                finished = radar_ref.converse(client, peer, START_MS, 6000)
                self.assertEqual((client.status, client.fault), ("ERROR", "RADAR"))
                self.assertLess(finished, 100)
                self.assertEqual(peer.scans_started + len(peer.nack) + len(peer.error_on) +
                                 (0 if arrange in (grid_25, grid_outside) else 1), 1)

    def test_lost_grid_event_times_out_8s_after_the_ack(self):
        peer = RadarPeer()
        peer.drop.add(v6.EVT_OBSTACLE_GRID)
        client = radar_ref.RefClient(1, start_ms=START_MS)
        finished = radar_ref.converse(client, peer, START_MS, 12000)
        self.assertEqual((client.status, client.fault), ("ERROR", "RADAR"))
        self.assertGreaterEqual(finished, 8000)
        self.assertLess(finished, 8100)

    def test_lost_persisted_state_stalls_the_original_until_20s(self):
        peer = RadarPeer()
        peer.drop.add(v6.EVT_PERSISTED_STATE)
        client = radar_ref.RefClient(1, start_ms=START_MS)
        finished = radar_ref.converse(client, peer, START_MS, 25000)
        self.assertEqual((client.status, client.fault), ("ERROR", "TIMEOUT"))
        self.assertEqual(finished, 20000)

    def test_overflowed_scan_is_used_by_the_original(self):
        client, peer, _ = self.run_case(grids=[3])
        self.assertEqual(client.status, "DONE")
        peer = RadarPeer(grids=[3])
        peer.overflow = 1
        client = radar_ref.RefClient(1, start_ms=START_MS)
        radar_ref.converse(client, peer, START_MS, 6000)
        self.assertEqual((client.status, client.grids, peer.scans_started),
                         ("DONE", [3], 1))

    def test_link_keeping_heartbeat_500ms_probe_2000ms(self):
        client, peer, finished = self.run_case(until_ms=12000, keep_polling=True)
        self.assertEqual(client.status, "DONE")
        self.assertTrue(client.ready)
        after = [(now - START_MS, kind) for now, side, _, kind, _, _ in peer.log
                 if side == "car" and now - START_MS > finished]
        beats = [t for t, kind in after if kind == v6.CMD_HEARTBEAT]
        probes = [t for t, kind in after if kind == v6.CMD_HELLO]
        self.assertEqual(beats[:4], [500, 1000, 1500, 2000])
        self.assertEqual([b - a for a, b in zip(beats, beats[1:])], [500] * (len(beats) - 1))
        self.assertTrue(all(abs(b - a - 2000) <= 5 for a, b in zip(probes, probes[1:])), probes)
        self.assertGreaterEqual(len(probes), 5)

    def test_link_drops_5s_after_the_last_frame_and_recovers(self):
        peer = RadarPeer()
        states = []

        def on_tick(t):
            if t == 3000:
                peer.silent = True
            if t == 11000:
                peer.silent = False
                peer.zone = 0                 # the device restarted: no session zone

        client = radar_ref.RefClient(1, start_ms=START_MS)
        for now in range(START_MS, START_MS + 16000, 5):
            on_tick(now - START_MS)
            if client.status in ("DONE", "ERROR"):
                client.poll(now)
            else:
                client.step(now)
            peer.feed(client.take())
            client.feed(peer.poll(now))
            if not states or states[-1][1] != client.link:
                states.append((now - START_MS, client.link))
        links = [link for _, link in states]
        self.assertEqual(links[:4], ["WAIT_HELLO", "NEED_ZONE", "READING_STATE", "READY"])
        dropped = next(t for t, link in states if link == "WAIT_HELLO" and t > 3000)
        last_answer = max(now - START_MS for now, side, _, _, _, _ in peer.log
                          if side == "radar" and now - START_MS <= 3000)
        self.assertGreaterEqual(dropped - last_answer, 5000)
        self.assertLess(dropped - last_answer, 5100)
        self.assertEqual(links[-1], "READY")
        self.assertGreater(states[-1][0], 11000)

    def test_grid_to_edges_table(self):
        table = {grid: radar_ref.grid_to_edges(grid) for grid in range(-2, 30)}
        self.assertEqual(table[3], [1])
        self.assertEqual(table[7], [4])
        self.assertEqual(table[24], [11, 8])
        self.assertEqual(table[20], [12, 10])
        self.assertEqual(sorted(g for g, edges in table.items() if edges),
                         [1, 2, 3, 5, 7, 9, 11, 13, 15, 17, 19, 20, 21, 23, 24])


if __name__ == "__main__":
    unittest.main()
