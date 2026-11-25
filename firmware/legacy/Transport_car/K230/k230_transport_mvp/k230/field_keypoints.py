"""R37 KPU keypoints and field-pose adapter for the K230/F407 bridge."""

import math
from .keypoint_pose import match_points

ROWS, COLS = 24, 40
INPUT = (1, 3, 96, 160)
OUTPUT = (1, 12, ROWS, COLS)
R37_SHA256 = "2a3825cc6059cc7ce676497923f6253b30a8f7b94c5fb6abc6a866c02d27d26e"


def decode(logits):
    points = []
    planes = logits[0]
    for kind in range(4):
        scores = planes[kind]
        dx, dy = planes[kind*2+4], planes[kind*2+5]
        for row in range(ROWS):
            for col in range(COLS):
                value = float(scores[row,col])
                if not math.isfinite(value) or value < -.200670695:
                    continue
                if any(float(scores[y,x]) > value
                       for y in range(max(0,row-1),min(ROWS,row+2))
                       for x in range(max(0,col-1),min(COLS,col+2))):
                    continue
                ox, oy = float(dx[row,col]), float(dy[row,col])
                if not math.isfinite(ox) or not math.isfinite(oy):
                    continue
                ox, oy = max(-.6,min(.6,ox)), max(-.6,min(.6,oy))
                points.append((kind,4*(col+ox),4*(row+oy),1/(1+math.exp(-min(50,value)))))
    points.sort(key=lambda row: -row[3])
    return points[:12]


class KeypointLocalizer:
    camera_id = "UVC"
    needs_prior = True

    def __init__(self, config, detector=None):
        self.profile_id = config["profile_id"]
        self.pose_id = config["pose_id"]
        self.homography = config["image_to_body_mm"]
        self.anchors = config["landmarks_mm"]
        if (type(self.profile_id) is not int or not 1 <= self.profile_id <= 65535 or
                not self.pose_id or len(self.homography) != 9 or
                not all(math.isfinite(v) for v in self.homography) or
                not 2 <= len(self.anchors) <= 32 or not all(len(p) == 3 and type(p[0]) is int and
                    p[0] in (0,1,2,3) and all(math.isfinite(v) and abs(v) <= 4000 for v in p[1:])
                    for p in self.anchors)):
            raise ValueError("Surveyed field, image-to-body calibration and profile are required")
        self.detector = detector
        self.model_path = config.get("model_path")
        self.kpu = self.ai2d = self.builder = self.buffer = self.tensor = None
        self.stats = {"inference":0,"matches":0,"missing_prior":0,"last_candidates":0}

    def start(self):
        if self.detector is not None:
            return
        import hashlib
        import ubinascii
        import nncase_runtime as nn
        from ulab import numpy as np
        with open(self.model_path,"rb") as file:
            h = hashlib.sha256()
            while True:
                block = file.read(4096)
                if not block:
                    break
                h.update(block)
        if ubinascii.hexlify(h.digest()).decode() != R37_SHA256:
            raise ValueError("Wrong R37 keypoint model")
        self.kpu = nn.kpu()
        self.kpu.load_kmodel(self.model_path)
        if self.kpu.inputs_size() != 1 or self.kpu.outputs_size() != 1:
            raise ValueError("Unexpected keypoint KModel graph")
        self.buffer = np.zeros(INPUT,dtype=np.uint8)
        self.tensor = nn.from_numpy(self.buffer)
        self.kpu.set_input_tensor(0,self.tensor)
        self.ai2d = nn.ai2d()
        self.ai2d.set_dtype(nn.ai2d_format.NCHW_FMT,nn.ai2d_format.NCHW_FMT,np.uint8,np.uint8)
        self.ai2d.set_pad_param(True,[0,0,0,0,3,3,0,0],0,[114,114,114])
        self.ai2d.set_resize_param(True,nn.interp_method.tf_bilinear,nn.interp_mode.half_pixel)
        self.builder = self.ai2d.build([1,3,360,640],[1,3,96,160])

    def detect(self, raw):
        if self.detector is not None:
            return self.detector(raw)
        import nncase_runtime as nn
        rgb = raw.to_rgb888(x_size=640,y_size=360)
        pixels = rgb.to_numpy_ref()
        if tuple(pixels.shape) != (360,640,3):
            raise ValueError("Unexpected UVC RGB buffer")
        planar = pixels.reshape((360*640,3)).transpose().copy().reshape((1,3,360,640))
        self.builder.run(nn.from_numpy(planar),self.tensor)
        self.kpu.run()
        output = self.kpu.get_output_tensor(0).to_numpy()
        if tuple(output.shape) != OUTPUT:
            raise ValueError("Unexpected keypoint output tensor")
        return decode(output)

    def observe(self, frame, prior):
        if prior is None:
            self.stats["missing_prior"] += 1
            return None
        if (not frame or frame.get("camera_id") != self.camera_id or frame.get("is_simulated") or
                frame.get("pose_id") != self.pose_id):
            return None
        points = self.detect(frame["image"])
        self.stats["inference"] += 1
        self.stats["last_candidates"] = len(points)
        pose = match_points(points,self.homography,self.anchors,prior)
        if pose is not None:
            self.stats["matches"] += 1
        return pose

    def close(self):
        if self.kpu is not None or self.builder is not None:
            import gc
            import nncase_runtime as nn
            self.kpu = self.ai2d = self.builder = self.buffer = self.tensor = None
            gc.collect()
            nn.shrink_memory_pool()
