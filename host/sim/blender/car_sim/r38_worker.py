"""Operate the F407 C fusion and frozen R37 ONNX model outside Blender's Python."""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import onnxruntime as ort

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
APP = ROOT/"firmware/stm32/Transport_car"
sys.path[:0] = [str(ROOT/"research/field_keypoints"),str(APP/"K230/k230_transport_mvp")]
from data import inference_intrinsics, landmarks, preprocess
from match import angle_delta, floor_pose, rot
from ports.protocol import encode_ack, encode_field_pose
from campaign_ledger import digest

MODEL_SHA = "adc397fb5e96472a6750c9dbf2928c0a455bcb4d27a01559383d9794ae7a73c2"
THRESHOLD = .45
PROFILE = 402


def compile_host(out):
    exe = out/"r38_pose_host"
    authority = ["wsl.exe","-d","Ubuntu-24.04","--exec"] if sys.platform=="win32" else []
    files = [HERE/"r38_pose_host.c", ROOT/"research/field_keypoints/yahboom_imu.c",
             APP/"Application/src/IMU.c",APP/"Application/src/PoseFusion.c",
             APP/"Link/vision_link.c",APP/"Link/protocol.c"]
    headers = [APP/"Application/inc", APP/"Link", ROOT/"research/field_keypoints"]
    def translated(path):
        # WSL helper invocations must leave the Blender JSON input pipe to this worker.
        if not authority:
            return str(path)
        return subprocess.check_output([*authority,"wslpath","-u",str(path)],
                                       text=True,stdin=subprocess.DEVNULL,timeout=30).strip()

    root=translated(ROOT)
    program=translated(exe)
    source = [root+"/"+path.relative_to(ROOT).as_posix() for path in (*headers,*files)]
    subprocess.run([*authority,"gcc","-O2","-std=c11","-Wall","-Wextra","-Werror",
                    *[f"-I{x}" for x in source[:3]],*source[3:],"-lm","-o",program],
                   check=True,stdin=subprocess.DEVNULL,timeout=60)
    return subprocess.Popen([*authority,program],stdin=subprocess.PIPE,stdout=subprocess.PIPE)


class Worker:
    def __init__(self, hub, model, pipe):
        if digest(model)!=MODEL_SHA:
            raise ValueError("Expected the frozen R37 float ONNX")
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.model = ort.InferenceSession(str(model),options,providers=["CPUExecutionProvider"])
        self.anchors,self.classes = landmarks(cv2.imread(str(hub/"assets/r2/field/field_mask.png"),0))
        self.pipe = pipe
        self.seq = 1
        self.snapshot = None

    def send(self,text):
        self.pipe.stdin.write((text+"\n").encode("ascii"))
        self.pipe.stdin.flush()
        line = self.pipe.stdout.readline().decode("ascii").rstrip()
        if not line:
            raise RuntimeError("F407 fusion subprocess exited")
        return line

    def detections(self,image):
        look = cv2.imread(image)
        if look is None:
            raise OSError(f"Missing navigation frame {image}")
        if look.shape[:2]==(180,320):
            look=cv2.resize(look,(160,90),interpolation=cv2.INTER_LINEAR)
        array=preprocess(look).transpose(2,0,1)[None].astype(np.float32)/255
        logits=self.model.run(None,{"rgb":array})[0][0]
        probability=1/(1+np.exp(-np.clip(logits[:4],-50,50)))
        found=[]
        for it,m in enumerate(probability):
            ys,xs=np.nonzero((m>=THRESHOLD)&(m==cv2.dilate(m,np.ones((3,3),np.uint8))))
            found.extend((it,float(4*(x+np.clip(logits[4+2*it,y,x],-.6,.6))),
                          float(4*(y+np.clip(logits[5+2*it,y,x],-.6,.6))),float(m[y,x])) for y,x in zip(ys,xs))
        return sorted(found,key=lambda a:-a[3])[:12]

    def run(self,request):
        op=request["op"]
        if op=="startup":
            body=request["origin"]
            if self.send("R %s %s %s %s"%(*body,int(request["wheel"])))!="OK":
                raise RuntimeError("Could not initialize fusion")
            if self.send("H "+encode_ack(1,"PONG","R38_SIM",command_seq=1).decode().strip())!="OK":
                raise RuntimeError("Could not initialize F407 vision link")
            return {"initialized":True}
        if op=="step":
            row=self.send("S %d %s %s %s %s %s %s %d"%
                          (request["now"],*request["wheel_twist"],*request["imu"],int(request["present"])))
            frames,accepted,delivered,last_fix,imu_good,strict,*values=map(float,row.split())
            self.snapshot=dict(imu_groups=int(frames),fixes=int(accepted),delivered=int(delivered),
                               last_fix_ms=int(last_fix),imu_fresh=bool(imu_good),visual_imu_valid=bool(strict),
                               fused=values[:3],baseline=values[3:6],wheel=values[6:9])
            return self.snapshot
        if op!="observe":
            raise ValueError(op)
        if request.get("skip"):
            return {"status":"CAMERA_BLACKOUT","queued":False,"detections":[]}
        local_x,local_y,height,local_yaw=request["mount"]
        state=np.array(self.snapshot["fused"])
        guide=(* (state[:2]+rot(state[2])@(local_x,local_y)),angle_delta(state[2]+local_yaw,0))
        obs=self.detections(request["image"])
        match,status=floor_pose(obs,self.anchors,self.classes,inference_intrinsics(request["optics"]),height,np.array(guide))
        if match is None:
            return {"status":status,"queued":False,"detections":obs}
        camera,res,n=match
        yaw=angle_delta(camera[2]-local_yaw,0)
        pos=camera[:2]-rot(yaw)@(local_x,local_y)
        self.seq+=1
        pose=(round(pos[0]*1000),round(pos[1]*1000),round(math.degrees(yaw)*1000),
              min(75,round(14+res*1000)),min(9400,round(1900+res*100000)))
        wire=encode_field_pose(self.seq,self.seq-1,PROFILE,pose,18).decode("ascii").strip()
        if self.send("V "+wire)!="OK":
            raise RuntimeError("L frame could not be queued")
        return dict(status=status,queued=True,detections=obs,inliers=n,residual_m=res,candidate_body=[*pos,yaw])


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--hub",required=True,type=Path)
    cli.add_argument("--model",required=True,type=Path)
    args=cli.parse_args()
    cv2.setNumThreads(1)
    with TemporaryDirectory(prefix="r38-pose-") as temp:
        pipe=compile_host(Path(temp))
        try:
            service=Worker(args.hub,args.model,pipe)
            for line in sys.stdin:
                print(json.dumps(service.run(json.loads(line))),flush=True)
        finally:
            pipe.stdin.close()
            pipe.stdout.close()
            if pipe.wait(timeout=15):
                raise RuntimeError("Navigation firmware host exited with an error")


if __name__=="__main__":
    main()
