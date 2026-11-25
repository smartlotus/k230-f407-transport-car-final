"""Write docs/contracts/protocol-v2-vectors.json, the shared fixture for the C and Python codecs."""
import json
from pathlib import Path

OUT = Path(__file__).resolve().parents[2] / "docs" / "contracts" / "protocol-v2-vectors.json"


def wrap(body):
    c = 0
    for b in body.encode("ascii"):
        c ^= b
    return "$%s*%02X\n" % (body, c)


V_RING = "V,12,OK,RING,ARM,18,450,2,IMAGE_PX,320,180,-,-,-,-,1,0,-,PROCESS,PROCESS_PLANE,-,0,-,-"
V_QR = "V,13,OK,QR,QR,17,410,-,NONE,-,-,-,-,-,-,1,0,-,-,-,-,0,-,156+123+516+231"
K_MAX = "K,65535,4294967295,ARM,250,12,2" + ",3,6399,3599,100" * 12 + ",2,6399,3599,6399,3599,100" * 2
VALID = [
    ("hello", "C,1,HELLO,2,a1b2c3d4,-", {"type": "C", "seq": 1, "command": "HELLO", "protocol": 2, "config_id": "a1b2c3d4"}),
    ("ping", "C,3,PING,-,-,-", {"type": "C", "seq": 3, "command": "PING"}),
    ("ping-seq-0", "C,0,PING,-,-,-", {"seq": 0}),
    ("ping-seq-max", "C,65535,PING,-,-,-", {"seq": 65535}),
    ("stop", "C,9,STOP,-,-,-", {"command": "STOP"}),
    ("mode-drive", "C,2,MODE,DRIVE,-,-", {"command": "MODE", "mode": "DRIVE", "target_id": None, "station": None}),
    ("mode-idle", "C,2,MODE,IDLE,-,-", {"mode": "IDLE"}),
    ("mode-qr", "C,2,MODE,QR,-,-", {"mode": "QR"}),
    ("mode-ring", "C,4,MODE,RING,2,PROCESS", {"mode": "RING", "target_id": 2, "station": "PROCESS"}),
    ("mode-color", "C,5,MODE,COLOR,6,RAW", {"mode": "COLOR", "target_id": 6, "station": "RAW"}),
    ("mode-top", "C,6,MODE,TOP,1,BUFFER", {"mode": "TOP", "target_id": 1, "station": "BUFFER"}),
    ("ack-hello", "A,0,1,ACK,HELLO_OK", {"type": "A", "seq": 0, "command_seq": 1, "status": "ACK", "reason": "HELLO_OK"}),
    ("ack-config-mismatch", "A,2,1,ERROR,CONFIG_MISMATCH", {"status": "ERROR", "reason": "CONFIG_MISMATCH"}),
    ("ack-proto-mismatch", "A,2,1,ERROR,PROTO_MISMATCH", {"status": "ERROR", "reason": "PROTO_MISMATCH"}),
    ("ack-pong", "A,3,3,PONG,OBSERVATION_ONLY", {"status": "PONG", "command_seq": 3}),
    ("ack-heartbeat", "A,7,0,PONG,HEARTBEAT", {"command_seq": 0, "reason": "HEARTBEAT"}),
    ("ack-mode", "A,1,2,ACK,MODE_SET", {"status": "ACK", "reason": "MODE_SET"}),
    ("ack-escaped-reason", "A,3,1,ACK,a%2Cb%2A%E4%B8%AD", {"reason": "a,b*\u4e2d"}),
    ("features-two-points", "K,5,120,ARM,62,2,0,0,3184,1502,91,2,4120,640,77",
     {"type": "K", "seq": 5, "frame_id": 120, "cam": "ARM", "age_ms": 62,
      "points": [[0, 3184, 1502, 91], [2, 4120, 640, 77]], "edges": []}),
    ("features-empty", "K,6,121,ARM,60,0,0", {"frame_id": 121, "points": [], "edges": []}),
    ("features-point-and-edge", "K,7,122,ARM,64,1,1,0,3184,1502,91,0,200,1710,6100,1695,83",
     {"points": [[0, 3184, 1502, 91]], "edges": [[0, 200, 1710, 6100, 1695, 83]]}),
    ("features-largest", K_MAX, {"seq": 65535, "frame_id": 4294967295, "age_ms": 250}),
    ("features-zero-bounds", "K,8,1,ARM,0,1,1,0,0,0,0,0,0,0,0,0,0", {"frame_id": 1, "age_ms": 0}),
    ("observation-ring", V_RING, {"type": "V", "kind": "RING", "camera_id": "ARM", "frame_id": 18, "target_id": 2,
                                  "coord_frame": "IMAGE_PX", "u_px": 320.0, "v_px": 180.0, "stable": True,
                                  "station": "PROCESS", "x_mm": None}),
    ("observation-qr", V_QR, {"kind": "QR", "camera_id": "QR", "coord_frame": "NONE", "raw_payload": "156+123+516+231"}),
    ("observation-not-found-without-frame", "V,14,NOT_FOUND,COLOR,-,-,500,3,NONE,-,-,-,-,-,0,0,0,-,RAW,-,-,0,-,-",
     {"status": "NOT_FOUND", "camera_id": None, "frame_id": None, "target_id": 3}),
    ("observation-top", "V,15,OK,TOP,ARM,40,900,5,IMAGE_PX,311.5,174.25,-,-,-,88,1,0,-,BUFFER,BUFFER_TOP,-,0,-,-",
     {"kind": "TOP", "u_px": 311.5, "v_px": 174.25, "score_hint": 88.0}),
    ("status-ready", "M,2,3,READY,1,-,0,0,0,-", {"type": "M", "round_id": 3, "state": "READY", "zone": 1, "task": None,
                                                 "picks": 0, "places": 0, "elapsed_ds": 0, "fault": None}),
    ("status-ready-fault", "M,3,3,READY,2,-,0,0,0,NO_IMU", {"zone": 2, "fault": "NO_IMU"}),
    ("status-run", "M,9,3,RUN,1,156+123+516+231,4,3,412,-", {"state": "RUN", "task": "156+123+516+231", "picks": 4, "places": 3}),
    ("status-done-limits", "M,10,65535,DONE,2,123+123+213+321,12,12,65535,-",
     {"round_id": 65535, "picks": 12, "places": 12, "elapsed_ds": 65535}),
    ("status-boot", "M,1,0,BOOT,1,-,0,0,0,-", {"state": "BOOT"}),
    ("status-return", "M,11,3,RETURN,1,156+123+516+231,12,11,2890,-", {"state": "RETURN"}),
    ("status-fault-16-chars", "M,12,3,FAULT,1,156+123+516+231,2,1,100,ABCDEFGHIJKLMNOP",
     {"state": "FAULT", "fault": "ABCDEFGHIJKLMNOP"}),
]
INVALID = [
    ("control-unknown-command", "C,1,MOVE,-,-,-"),
    ("control-mode-lane-removed", "C,1,MODE,LANE,-,-"),
    ("control-mode-selftest-removed", "C,1,MODE,SELFTEST,-,-"),
    ("control-target-7", "C,1,MODE,COLOR,7,RAW"),
    ("control-target-0", "C,1,MODE,COLOR,0,RAW"),
    ("control-unknown-station", "C,1,MODE,RING,1,XYZ"),
    ("hello-uppercase-config", "C,1,HELLO,2,A1B2C3D4,-"),
    ("hello-short-config", "C,1,HELLO,2,a1b2c3d,-"),
    ("hello-protocol-256", "C,1,HELLO,256,a1b2c3d4,-"),
    ("hello-extra-argument", "C,1,HELLO,2,a1b2c3d4,RAW"),
    ("ping-with-argument", "C,1,PING,QR,-,-"),
    ("control-seq-65536", "C,65536,PING,-,-,-"),
    ("control-negative-seq", "C,-1,PING,-,-,-"),
    ("control-missing-field", "C,1,PING,-,-"),
    ("control-empty-field", "C,1,PING,,-,-"),
    ("ack-unknown-status", "A,1,0,MOTOR,done"),
    ("ack-bad-escape", "A,1,0,ACK,%ZZ"),
    ("features-wrong-camera", "K,5,120,QR,62,0,0"),
    ("features-frame-zero", "K,5,0,ARM,62,0,0"),
    ("features-age-251", "K,5,120,ARM,251,0,0"),
    ("features-13-points", "K,5,120,ARM,62,13,0" + ",0,1,1,1" * 13),
    ("features-3-edges", "K,5,120,ARM,62,0,3" + ",0,1,1,2,2,1" * 3),
    ("features-count-mismatch", "K,5,120,ARM,62,2,0,0,3184,1502,91"),
    ("features-u-6400", "K,5,120,ARM,62,1,0,0,6400,1502,91"),
    ("features-v-3600", "K,5,120,ARM,62,1,0,0,3184,3600,91"),
    ("features-point-kind-4", "K,5,120,ARM,62,1,0,4,3184,1502,91"),
    ("features-edge-kind-3", "K,5,120,ARM,62,0,1,3,200,1710,6100,1695,83"),
    ("features-score-101", "K,5,120,ARM,62,1,0,0,3184,1502,101"),
    ("features-negative-u", "K,5,120,ARM,62,1,0,0,-1,1502,91"),
    ("observation-v1-camera-name", V_RING.replace(",ARM,", ",CSI2,")),
    ("observation-kind-lane", V_RING.replace(",RING,", ",LANE,")),
    ("observation-millimetres", "V,12,OK,RING,ARM,18,450,2,ROBOT_MM,320,180,12.5,40,-,-,1,0,-,PROCESS,PROCESS_PLANE,-,0,-,-"),
    ("observation-mm-in-pixel-frame", "V,12,OK,RING,ARM,18,450,2,IMAGE_PX,320,180,12.5,40,-,-,1,0,-,PROCESS,PROCESS_PLANE,-,0,-,-"),
    ("observation-ok-without-frame", V_RING.replace(",ARM,18,", ",ARM,-,")),
    ("observation-nan", V_RING.replace(",320,180,", ",NaN,180,")),
    ("observation-score-101", V_RING.replace(",-,-,-,-,1,0,", ",-,-,-,101,1,0,")),
    ("observation-missing-field", V_RING.rsplit(",", 1)[0]),
    ("status-unknown-state", "M,2,3,IDLE,1,-,0,0,0,-"),
    ("status-zone-3", "M,2,3,READY,3,-,0,0,0,-"),
    ("status-places-over-picks", "M,2,3,RUN,1,156+123+516+231,3,4,10,-"),
    ("status-13-picks", "M,2,3,RUN,1,156+123+516+231,13,0,10,-"),
    ("status-short-task", "M,2,3,RUN,1,156+123+516+23,0,0,10,-"),
    ("status-task-digit-7", "M,2,3,RUN,1,756+123+516+231,0,0,10,-"),
    ("status-lowercase-fault", "M,2,3,FAULT,1,-,0,0,10,no_imu"),
    ("status-fault-17-chars", "M,2,3,FAULT,1,-,0,0,10,ABCDEFGHIJKLMNOPQ"),
    ("status-missing-field", "M,2,3,READY,1,-,0,0,0"),
    ("v1-motion-prior-removed", "P,2,402,1020,986,0,0"),
    ("v1-field-pose-removed", "L,3,1,402,1000,1000,0,14,1900,0"),
    ("v1-material-snapshot-removed", "S,8,1,NOT_FOUND,CSI2,9,320," + "a" * 64 + ",640,360,IMAGE_PX,0,1,0,-," + "b" * 32),
    ("unknown-type", "Z,1,PING"),
    ("field-over-96-bytes", "A,1,0,ACK," + "x" * 97),
]
RAW_INVALID = [
    ("bad-checksum", "$C,1,PING,-,-,-*00\n"),
    ("lowercase-checksum", wrap("C,2,MODE,QR,-,-").replace("*5D", "*5d")),
    ("missing-star", "$C,1,PING,-,-,-63\n"),
    ("line-over-768-bytes", "$" + "z" * 800 + "\n"),
    ("control-character-in-field", wrap("A,1,0,ACK,a\tb")),
    ("star-inside-field", wrap("A,1,0,ACK,a*b")),
]


def build():
    vectors = [{"name": n, "valid": True, "frame": wrap(b), "decoded": d} for n, b, d in VALID]
    vectors += [{"name": n, "valid": False, "frame": wrap(b)} for n, b in INVALID]
    vectors += [{"name": n, "valid": False, "frame": f} for n, f in RAW_INVALID]
    assert len({v["name"] for v in vectors}) == len(vectors)

    def ping(seq):
        return wrap("C,%d,PING,-,-,-" % seq)
    sequences = [
        {"name": "sequence-wraps-forward", "note": "A frame is new when it is 1..32767 ahead of the last accepted one.",
         "frames": [ping(65534), ping(65535), ping(0), ping(1), ping(1), ping(0), ping(40000), ping(32768), ping(32768)],
         "accepted": [True, True, True, True, False, False, False, True, False]},
        {"name": "hello-starts-a-session", "note": "HELLO is accepted regardless of the previous sequence.",
         "frames": [ping(500), ping(3), wrap("C,1,HELLO,2,a1b2c3d4,-"), ping(2), ping(2)],
         "accepted": [True, False, True, True, False]},
        {"name": "resynchronises-after-noise", "note": "Bytes before '$' and a broken frame do not block the next frame.",
         "frames": ["noise\u0000", "$C,7,PING,-", ping(8)], "accepted": [False, False, True]},
    ]
    return {"protocol_version": 2, "note": "Authority for both codecs. frame includes the trailing LF.",
            "vectors": vectors, "sequences": sequences}


def main():
    data = build()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(data, indent=1, ensure_ascii=True) + "\n", encoding="utf-8")
    print("%d vectors, %d valid, %d sequences" % (len(data["vectors"]), sum(v["valid"] for v in data["vectors"]),
                                                  len(data["sequences"])))


if __name__ == "__main__":
    main()
