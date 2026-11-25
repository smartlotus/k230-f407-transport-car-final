"""Regression for F407 motion prior to CanMV L frame through the production loop."""
import subprocess
from tempfile import TemporaryDirectory
from pathlib import Path
import unittest

from verify_board_pair import ROOT, BridgeConfig, UartAdapter, StreamParser, encode_ack, run_loop
from k230.field_keypoints import KeypointLocalizer
from k230.keypoint_pose import match_points


POINTS = [(0, 10., 10., .9), (1, 110., 10., .8)]
H = (1,0,0,0,1,0,0,0,1)
ANCHORS = [(0,1010,1010),(1,1110,1010)]


class MemoryUart:
    def __init__(self, wire):
        self.incoming = wire
        self.sent = b""

    def any(self):
        return len(self.incoming)

    def read(self, count):
        part = self.incoming[:count]
        self.incoming = self.incoming[count:]
        return part

    def write(self, data):
        self.sent += data
        return len(data)


class Camera:
    def start(self):
        pass

    def get_frame(self, camera_id):
        return {"image": object(),"camera_id":camera_id,"frame_id":12,"timestamp_ms":100,
                "pose_id":"test","is_simulated":False}

    def close(self):
        pass


class PriorBridgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = TemporaryDirectory(prefix="r40-prior-")
        exe = Path(cls.tmp.name)/"fixture"
        ack = encode_ack(0,"PONG","FIXTURE",command_seq=1).decode().replace("\n","\\n")
        code = r"""
#include "vision_link.h"
#include <stdio.h>
#include <string.h>
#include <assert.h>
int main(void)
{
    VisionLink link;
    VisionControl tx;
    const VisionPrior prior = {95,402,1020,986,0};
    VisionLink_Init(&link);
    assert(!VisionLink_PreparePrior(&link, &prior, 100, &tx));
    assert(VisionLink_PrepareControl(&link, 90, &tx));
    VisionLink_ControlStarted(&link, &tx, 90);
    static const char ack[] = "__ACK__";
    VisionLink_Feed(&link, (const uint8_t*)ack, strlen(ack), 95);
    assert(VisionLink_PreparePrior(&link, &prior, 100, &tx));
    assert(tx.kind == VISION_SEND_PRIOR && tx.sequence == 2);
    fwrite(tx.data, 1, tx.size, stdout);
    VisionLink_ControlStarted(&link, &tx, 100);
    assert(link.pending == VISION_NO_REQUEST && link.request_ms == 90 && link.next_sequence == 3);
    assert(!VisionLink_PreparePrior(&link, &prior, 189, &tx));
    assert(!VisionLink_PreparePrior(&link, &prior, 216, &tx));
    return 0;
}
"""
        fixture=exe.with_suffix(".c")
        fixture.write_text(code.replace("__ACK__",ack))
        subprocess.run(["gcc","-std=c11","-Wall","-Wextra","-Werror","-I",str(ROOT/"Link"),
                        str(fixture),str(ROOT/"Link/vision_link.c"),str(ROOT/"Link/protocol.c"),
                        "-o",str(exe),"-lm"],check=True)
        cls.wire = subprocess.check_output([str(exe)])

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_prior_yields_distinct_vision_solution_on_l_wire(self):
        cfg = BridgeConfig(2, 12, 13)
        port = MemoryUart(self.wire)
        uart = UartAdapter(cfg.UART, port, lambda:100)
        loc = KeypointLocalizer({"profile_id":402,"pose_id":"test","image_to_body_mm":H,
                                 "landmarks_mm":ANCHORS},detector=lambda image:POINTS)
        result = run_loop(Camera(),None,uart,cfg,clock_ms=lambda:100,
                          sleep_ms=lambda _:None,emit=lambda _:None,max_iterations=1,localizer=loc)
        frames = StreamParser().feed(port.sent,100)
        fixes = [v for v in frames if v["type"]=="L"]
        self.assertEqual(result["field_pose_frames"],1)
        self.assertEqual([(v["x_mm"],v["y_mm"],v["age_ms"]) for v in fixes],[(1000,1000,0)])

    def test_prior_expires_and_wrong_profile_is_rejected(self):
        port=MemoryUart(self.wire)
        uart=UartAdapter(BridgeConfig(2,12,13).UART,port,lambda:100)
        self.assertEqual(uart.poll(),[])
        self.assertIsNotNone(uart.current_prior(402,245))
        self.assertIsNone(uart.current_prior(402,246))
        self.assertIsNone(uart.current_prior(403,100))

    def test_ambiguous_pair_and_missing_prior_are_rejected(self):
        both=ANCHORS+[(0,1210,1010),(1,1310,1010)]
        self.assertIsNone(match_points(POINTS,H,both,(1100,1000,0)))
        self.assertIsNone(match_points(POINTS,H,ANCHORS,None))


if __name__ == "__main__":
    unittest.main()
