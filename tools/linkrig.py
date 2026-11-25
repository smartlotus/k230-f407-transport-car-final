"""Drive host builds of the F407 link core from Python tests and simulations."""
import subprocess

from tools import hostcc


class LinkHost:
    """The real vision_link.c behind a line protocol (firmware/tests/c/link_host.c)."""
    MODES = {"QR": 0, "COLOR": 1, "RING": 2, "DRIVE": 3, "TOP": 4, "IDLE": 5}
    STATIONS = {None: 0, "RAW": 1, "PROCESS": 2, "BUFFER": 3}
    STATES = {"BOOT": 0, "READY": 1, "RUN": 2, "RETURN": 3, "DONE": 4, "FAULT": 5}

    def __init__(self, config_id="a1b2c3d4", first_sequence=None):
        exe = hostcc.build([hostcc.TESTS_C / "link_host.c",
                            *hostcc.core_sources("link/vision_link.c", "link/protocol.c")],
                           "link_host", includes=hostcc.core_includes())
        args = [str(exe), config_id] + ([str(first_sequence)] if first_sequence is not None else [])
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def command(self, text):
        self.process.stdin.write(text.encode("ascii") + b"\n")
        self.process.stdin.flush()
        reply = self.process.stdout.readline()
        if not reply:
            raise RuntimeError("link host exited on: " + text)
        return reply

    def tick(self, now):
        wire = self.command("T %d" % now)
        return b"" if wire == b"-\n" else wire

    def feed(self, data, now):
        if data:
            self.command("R %d %s" % (now, bytes(data).hex()))

    def loss(self):
        self.command("L 0")

    def allow_session(self, at_rest):
        self.command("H %d" % (1 if at_rest else 0))

    def select(self, mode, target=0, station=None):
        return self.command("M %d %d %d" % (self.MODES[mode], self.STATIONS[station], target)) == b"ok\n"

    def status(self, round_id, state, zone, picks, places, elapsed_ds, task=None, fault=None):
        self.command("S %d %d %d %d %d %d %s %s" % (round_id, self.STATES[state], zone, picks, places,
                                                     elapsed_ds, task or "-", fault or "-"))

    def take_features(self):
        row = self.command("K 0").decode("ascii").split()
        if row == ["-"]:
            return None
        items = [tuple(int(n) for n in item[2:].split(",")) for item in row[5:]]
        count = int(row[3])
        return {"frame_id": int(row[0]), "received_ms": int(row[1]), "age_ms": int(row[2]),
                "points": items[:count], "edges": items[count:]}

    def diagnostics(self):
        row = self.command("D 0").decode("ascii").split()
        return {"peer_alive": row[0] == "1", "mode_confirmed": row[1] == "1", "observation_valid": row[2] == "1",
                "accepted": int(row[3]), "rejected": int(row[4]), "has_pixels": row[5] == "1",
                "task_code": None if row[6] == "-" else row[6], "peer_fault": int(row[7]),
                "feature_frames": int(row[8]), "camera": int(row[9])}

    def close(self):
        self.process.stdin.close()
        code = self.process.wait(timeout=5)
        self.process.stdout.close()
        if code:
            raise RuntimeError("link host exit code %d" % code)
