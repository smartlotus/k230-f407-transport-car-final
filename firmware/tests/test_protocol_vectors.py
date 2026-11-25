"""The C parser and the Python codec agree on the golden vectors and on random damage."""
import json
import random
import subprocess
import unittest

from app.link.protocol import StreamParser, encode_fields
from corepaths import INCLUDES, ROOT, TESTS_C, sources
from tools import hostcc

VECTORS = json.loads((ROOT / "docs/contracts/protocol-v2-vectors.json").read_text(encoding="utf-8"))


class CParser:
    def __init__(self):
        exe = hostcc.build([TESTS_C / "protocol_vectors_host.c", *sources("link/protocol.c")],
                           "protocol_vectors", includes=INCLUDES)
        self.process = subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def ask(self, text):
        self.process.stdin.write(text.encode("ascii") + b"\n")
        self.process.stdin.flush()
        return self.process.stdout.readline().decode("ascii").strip()

    def fresh(self):
        assert self.ask("N") == "ok"

    def feed(self, data):
        reply = self.ask("F " + bytes(data).hex())
        return [] if reply == "-" else [(item[0], int(item[2:])) for item in reply.split(";")]

    def close(self):
        self.process.stdin.close()
        self.process.wait(timeout=5)
        self.process.stdout.close()


def python_feed(parser, data):
    return [(f["type"], f["seq"]) for f in parser.feed(data)]


class GoldenVectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.c = CParser()

    @classmethod
    def tearDownClass(cls):
        cls.c.close()

    def test_vector_file_covers_every_frame_type_both_ways(self):
        rows = VECTORS["vectors"]
        self.assertGreaterEqual(len(rows), 40)
        for kind in "CAVKM":
            self.assertTrue(any(r["valid"] and r["frame"][1] == kind for r in rows), kind)
            self.assertTrue(any(not r["valid"] and r["frame"][1] == kind for r in rows), kind)

    def test_both_codecs_accept_and_reject_the_same_vectors(self):
        for row in VECTORS["vectors"]:
            with self.subTest(vector=row["name"]):
                data = row["frame"].encode("utf-8")
                self.c.fresh()
                from_c = self.c.feed(data)
                decoded = StreamParser().feed(data)
                self.assertEqual(bool(from_c), row["valid"], "C parser")
                self.assertEqual(bool(decoded), row["valid"], "Python parser")
                if row["valid"]:
                    self.assertEqual(from_c, [(decoded[0]["type"], decoded[0]["seq"])])
                    for key, expected in row["decoded"].items():
                        actual = decoded[0][key]
                        if isinstance(expected, list):
                            actual = [list(item) for item in actual]
                        self.assertEqual(actual, expected, key)

    def test_python_encoder_reproduces_every_valid_frame_byte_for_byte(self):
        for row in VECTORS["vectors"]:
            if row["valid"]:
                with self.subTest(vector=row["name"]):
                    body = row["frame"][1:row["frame"].rindex("*")]
                    self.assertEqual(encode_fields(body.split(",")), row["frame"].encode("ascii"))

    def test_sequence_rules(self):
        for case in VECTORS["sequences"]:
            with self.subTest(case=case["name"]):
                self.c.fresh()
                parser = StreamParser()
                for frame, accepted in zip(case["frames"], case["accepted"]):
                    data = frame.encode("utf-8")
                    self.assertEqual(bool(self.c.feed(data)), accepted, frame)
                    self.assertEqual(bool(parser.feed(data)), accepted, frame)

    def test_random_damage_never_splits_the_two_parsers(self):
        rng = random.Random(20261120)
        valid = [r["frame"].encode("ascii") for r in VECTORS["vectors"] if r["valid"]]
        alphabet = b"0123456789,-+.*$%ACKMV eE\n\x00\xff"
        accepted = 0
        for trial in range(3000):
            data = bytearray(rng.choice(valid))
            for unused in range(rng.randint(1, 3)):
                at = rng.randrange(len(data))
                action = rng.random()
                if action < .4:
                    data[at] = rng.choice(alphabet)
                elif action < .6:
                    del data[at]
                elif action < .8:
                    data.insert(at, rng.choice(alphabet))
                else:
                    data = data[:at]
                if not data:
                    data = bytearray(b"$")
            if rng.random() < .5 and b"*" in data and data.startswith(b"$"):
                body = bytes(data[1:data.rindex(b"*")])
                checksum = 0
                for byte in body:
                    checksum ^= byte
                data = bytearray(b"$" + body + b"*%02X\n" % checksum)
            self.c.fresh()
            from_c = self.c.feed(data)
            from_python = python_feed(StreamParser(), bytes(data))
            self.assertEqual(from_c, from_python, bytes(data))
            accepted += bool(from_c)
        self.assertGreater(accepted, 50)
        self.assertLess(accepted, 2500)

    def test_arbitrary_bytes_and_split_delivery(self):
        rng = random.Random(7)
        self.c.fresh()
        parser = StreamParser()
        stream = bytearray()
        expected = []
        for seq in range(1, 60):
            stream += bytes(rng.randrange(256) for unused in range(rng.randrange(40))).replace(b"$", b"#")
            stream += encode_fields(("C", seq, "PING", None, None, None))
            expected.append(("C", seq))
        got_c, got_python = [], []
        at = 0
        while at < len(stream):
            size = rng.randint(1, 37)
            got_c += self.c.feed(stream[at:at + size])
            got_python += python_feed(parser, bytes(stream[at:at + size]))
            at += size
        self.assertEqual(got_c, expected)
        self.assertEqual(got_python, expected)


if __name__ == "__main__":
    unittest.main()
