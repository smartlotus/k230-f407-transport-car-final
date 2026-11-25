"""Replay K230SIM1 byte-stream faults against the continuous PC controller."""

import json

from actuator_loop import ActuatorLoop, MAX_BYTES, decode, encode
from campaign_ledger import write_json


class PacketStream:
    """Keep partial bytes until a newline, with a bounded buffer and resync."""

    def __init__(self):
        self.pending = bytearray()
        self.discard = False

    def feed(self, chunk):
        frames = []
        for part in chunk.splitlines(keepends=True):
            ended = part.endswith(b"\n")
            if len(self.pending) + len(part) > MAX_BYTES:
                self.discard = True
                self.pending.clear()
            if not self.discard:
                self.pending.extend(part)
            if ended:
                if not self.discard:
                    frames.append(bytes(self.pending))
                self.pending.clear()
                self.discard = False
        return frames


def move(seq=1, *, axis="LIFT", action_id=None, issued=100):
    values = {"optical_height_mm": 280} if axis == "LIFT" else {"slide_mm": 15}
    return {"type": "COMMAND", "axis": axis, "command": f"{axis}_MOVE",
            "action_id": action_id or f"axis-{seq}", "sequence": seq, "observation_id": 9,
            "issued_ms": issued, "valid_until_ms": issued + 100, "values": values}


class Replay:
    def __init__(self):
        self.device = ActuatorLoop()
        self.device_stream = PacketStream()
        self.host_stream = PacketStream()
        self.events = []
        self.completions = {}
        self.rejected = []
        self.outgoing = {}
        self.physical = {}
        self.timed_out = set()

    def issue(self, action):
        self.outgoing[action["action_id"]] = action
        self.events.append({"event": "ISSUE", "action": action})
        return encode(action)

    def deliver(self, bytes_, now, *, drop_done=False, feedback_delay=0):
        self.events.append({"event": "TX_CHUNK", "time_ms": now, "hex": bytes_.hex()})
        delayed = []
        for packet in self.device_stream.feed(bytes_):
            try:
                action = decode(packet, "COMMAND")

                def apply(values):
                    axis = action["axis"]
                    self.physical[axis] = values
                    return {"at_position": True, "axes": {axis: values}}

                receipts = self.device.receive(packet, now, apply)
            except ValueError as exc:
                self.rejected.append(str(exc))
                self.events.append({"event": "REJECT", "time_ms": now, "reason": str(exc)})
                continue
            for receipt in receipts:
                frame = decode(receipt, "RECEIPT")
                if frame["status"] != "DONE":
                    self.receive(receipt, now)
                elif drop_done:
                    self.events.append({"event": "DROPPED_DONE", "time_ms": now, "hex": receipt.hex()})
                elif feedback_delay:
                    self.receive(encode({**frame, "status": "BUSY", "feedback": {"at_position": False}}), now)
                    delayed.append((now + feedback_delay, receipt))
                else:
                    self.receive(receipt, now)
        return delayed

    def receive(self, bytes_, now):
        self.events.append({"event": "RX_CHUNK", "time_ms": now, "hex": bytes_.hex()})
        for packet in self.host_stream.feed(bytes_):
            frame = decode(packet, "RECEIPT")
            key = frame["action_id"]
            target = self.outgoing.get(key)
            valid = target and (target["sequence"], target["axis"], target["observation_id"]) == (
                frame["sequence"], frame["actuator"], frame["observation_id"])
            if valid and frame["status"] == "DONE" and frame.get("feedback", {}).get("at_position"):
                self.completions.setdefault(key, frame)
                self.timed_out.discard(key)

    def timeout(self, action_id, now):
        if action_id not in self.completions:
            self.timed_out.add(action_id)
        self.events.append({"event": "TIMEOUT", "time_ms": now, "action_id": action_id,
                            "unknown": action_id in self.timed_out})

    def reconnect_and_query(self, action_id, now):
        self.device_stream = PacketStream()
        self.host_stream = PacketStream()
        self.events.append({"event": "RECONNECT", "time_ms": now})
        request = encode({"type": "QUERY", "action_id": action_id})
        request = self.device_stream.feed(request)[0]
        key = decode(request, "QUERY")["action_id"]
        result = self.device.query_receipt(key)
        self.events.append({"event": "QUERY", "time_ms": now, "hex": request.hex(), "known": result is not None})
        if result is not None:
            self.receive(result, now)


def framing(run):
    first = run.issue(move())
    second = run.issue(move(2, axis="SLIDE"))
    run.deliver(first[:37], 120)
    early = run.device.executed
    run.deliver(first[37:] + second, 121)
    return early == 0 and run.device.executed == len(run.completions) == 2


def corrupted(run):
    command = run.issue(move())
    corrupt = command.replace(b'"sequence":1', b'"sequence":2', 1)
    run.deliver(corrupt + b"x" * (MAX_BYTES + 10) + b"\n" + command, 120)
    return run.rejected == ["Simulator checksum"] and run.device.executed == len(run.completions) == 1


def invalid_axis(run):
    action = move()
    wrong = {**action, "axis": "SLIDE"}
    run.deliver(encode(wrong), 124)
    run.deliver(run.issue(action), 125)
    return run.rejected == ["AXIS_COMMAND_MISMATCH"] and run.device.executed == len(run.completions) == 1


def duplicate_or_old(run):
    first, second = run.issue(move()), run.issue(move(2))
    run.deliver(second, 120)
    run.deliver(first, 121)
    run.deliver(second, 122)
    run.deliver(encode({**move(2), "values": {"optical_height_mm": 300}}), 123)
    return (run.rejected == ["COMMAND_SEQUENCE_REPLAY", "ACTION_ID_REBOUND"]
            and run.device.executed == len(run.completions) == 1)


def clock_skew(run):
    run.deliver(run.issue(move(issued=140)), 120)
    run.deliver(run.issue(move(2, issued=1)), 122)
    run.deliver(run.issue(move(3)), 124)
    return (run.rejected == ["ACTION_EXPIRED_OR_CLOCK_INVALID"] * 2
            and run.device.executed == len(run.completions) == 1)


def delayed_feedback(run):
    finish = run.deliver(run.issue(move()), 120, feedback_delay=55)
    finish += run.deliver(run.issue(move(2, axis="SLIDE")), 123, feedback_delay=41)
    waiting = len(run.completions) == 0 and run.device.executed == 2
    for already_confirmed, (stamp, receipt) in enumerate(sorted(finish)):
        run.receive(receipt[:41], stamp)
        if len(run.completions) != already_confirmed:
            return False
        run.receive(receipt[41:], stamp + 1)
    return waiting and list(run.completions) == ["axis-2", "axis-1"]


def loss_before_execution(run):
    wire = run.issue(move())
    run.deliver(wire[:53], 120)
    run.timeout("axis-1", 240)
    run.reconnect_and_query("axis-1", 260)
    retained = run.timed_out == {"axis-1"} and run.device.executed == len(run.completions) == 0
    run.deliver(wire, 270)
    return retained and run.rejected == ["ACTION_EXPIRED_OR_CLOCK_INVALID"] and run.device.executed == 0


def loss_after_execution(run):
    wire = run.issue(move())
    run.deliver(wire, 120, drop_done=True)
    run.timeout("axis-1", 240)
    uncertain = run.timed_out == {"axis-1"} and not run.completions and run.device.executed == 1
    run.reconnect_and_query("axis-1", 260)
    run.reconnect_and_query("axis-1", 261)
    return uncertain and not run.timed_out and run.device.executed == len(run.completions) == 1


FAULTS = (
    ("fragmented_and_coalesced", "RESUME", framing),
    ("checksum_and_oversize", "RESUME", corrupted),
    ("wrong_axis", "RESUME", invalid_axis),
    ("duplicate_and_out_of_order", "RESUME", duplicate_or_old),
    ("early_or_expired_clock", "RESUME", clock_skew),
    ("lift_and_slide_feedback_delayed", "WAIT_FOR_DONE", delayed_feedback),
    ("timeout_lost_before_execution", "STOP_UNKNOWN", loss_before_execution),
    ("timeout_lost_after_execution", "QUERY_THEN_RESUME", loss_after_execution),
)


def fault_matrix(out):
    cases = {}
    log_path = out / "continuous-replay.jsonl"
    with log_path.open("w", encoding="utf-8") as log:
        for tag, expected, execute in FAULTS:
            replay = Replay()
            passed = execute(replay)
            cases[tag] = {"pass": passed, "expected": expected, "executed": replay.device.executed,
                          "confirmed": len(replay.completions), "unknown": sorted(replay.timed_out),
                          "rejects": replay.rejected, "end_feedback": replay.physical}
            for event in replay.events:
                log.write(json.dumps({"case": tag, **event}) + "\n")
    write_json(out / "continuous-protocol.json", {
        "transport": "K230SIM1 PC virtual controller, raw chunks in chronological replay",
        "cases": cases, "passed": sum(row["pass"] for row in cases.values()),
    })
    return all(row["pass"] for row in cases.values())
