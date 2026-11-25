"""Recheck the full-round results, deferred visual frames, and independent judge."""

import argparse
import json
import math
import statistics
from pathlib import Path

import cv2

from campaign_ledger import digest, read_json, write_json
from r38_campaign import CASES, EXPECTED, verdict
from mission_judge import judge_round
from r38_worker import Worker

COLOR = ((10,150,240),(60,205,65),(250,160,30),(245,170,180))


def overlay(image, observations, destination):
    frame=cv2.imread(str(image))
    frame=cv2.resize(frame,(640,360),interpolation=cv2.INTER_NEAREST)
    for species,x,y,confidence in observations:
        px=round(4*(x+.5)-.5)
        py=round(4*(y-3+.5)-.5)
        cv2.circle(frame,(px,py),6,COLOR[species],2)
        cv2.putText(frame,f"{species}/{confidence:.2f}",(px+9,py-3),cv2.FONT_HERSHEY_SIMPLEX,
                    .44,COLOR[species],1,cv2.LINE_AA)
    if not cv2.imwrite(str(destination),frame):
        raise OSError(f"Could not write {destination}")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hub",required=True,type=Path)
    parser.add_argument("--model",required=True,type=Path)
    parser.add_argument("--campaign",required=True,type=Path)
    parser.add_argument("--out",required=True,type=Path)
    parser.add_argument("--verify-images",action="store_true")
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    summary=read_json(args.campaign/"summary.json")
    manifest=read_json(args.campaign/"manifest.json")
    assert digest(args.model)==manifest["model_sha256"]
    assert set(summary)==set(manifest["cases"])
    model=Worker(args.hub,args.model,None) if args.verify_images else None
    rows={}
    for name,expected in summary.items():
        assert name in CASES
        assert expected["acceptance_pass"], (name,expected["status"],expected.get("reason"))
        case_dir=args.campaign/name
        path=case_dir/"round-run.json"
        assert digest(path)==expected["round_run_sha256"]
        assert digest(case_dir/"round-metrics.json")==expected["judge_sha256"]
        report=read_json(path)
        metrics=judge_round(args.hub,report)
        assert json.loads(json.dumps(metrics))==read_json(case_dir/"round-metrics.json"),name
        witnessed=verdict(name,report,metrics)
        assert all(expected[key]==value for key,value in witnessed.items()),name
        telemetry=report["navigation_sensors"]
        time=telemetry["imu"]
        imu_groups=telemetry["localization_status"]["imu_groups"]
        delivered=telemetry["localization_status"]["delivered"]
        accepted=telemetry["localization_status"]["fixes"]
        assert all(b["tick"]==a["tick"]+1 for a,b in zip(time,time[1:]))
        assert all(b["imu_groups"]-a["imu_groups"] in (0,12) and
                   b["fixes"]>=a["fixes"] and b["delivered"]>=a["delivered"]
                   for a,b in zip(time,time[1:]))
        observations=telemetry["vision_observations"]
        queued=[row for row in observations if row["queued"]]
        assert 0<=accepted<=delivered<=len(queued)
        image_witness=[]
        match_error=[]
        for row in queued:
            x,y,yaw=row["candidate_body"]
            cx,cy,ca=row["actual_body_for_scoring"]
            match_error.append([1000*math.hypot(x-cx,y-cy),abs((yaw-ca+math.pi)%math.tau-math.pi)])
        if model is not None:
            for i,row in enumerate(queued[::max(1,len(queued)//8)][:8]):
                image=case_dir/"camera-keypoints"/row["image"].replace(chr(92), "/").rsplit("/", 1)[-1]
                result=model.detections(str(image))
                assert len(result)==len(row["detections"]),image
                assert all(max(abs(a-b) for a,b in zip(original,new))<2e-5
                           for original,new in zip(row["detections"],result)),image
                image_witness.append({"file":image.name,"sha256":digest(image),
                                      "detections":len(result),"tick":row["tick"]})
                if i==0:
                    overlay(image,result,args.out/f"{name}-keypoints.png")
        if name in EXPECTED:
            assert report["result"]["reason"]==EXPECTED[name]
            commands=[item for item in report["actuation"] if item.get("event")=="BASE_VELOCITY"]
            stop=commands[-1]["receipts"][-1]
            assert stop["feedback"]["moving"] is False and stop["feedback"]["held"] is False
        localization_mm=[]
        for leg in report["motion"]:
            truth=leg["integrated_start"]
            for sample in leg["samples"]:
                # The estimate drives this step; compare with the start of the step.
                localization_mm.append(1000*math.dist(sample["estimated_pose"][:2],truth[:2]))
                truth=sample["integrated_pose"]
        localization_mm.sort()
        same_time={"p95":localization_mm[math.ceil(.95*len(localization_mm))-1],
                   "median":statistics.median(localization_mm)} if localization_mm else None
        rows[name]={"passed":True,"imu_groups":imu_groups,"queued":len(queued),"delivered":delivered,
                    "accepted":accepted,"match_error_mm_and_rad":match_error,
                    "same_timestamp_navigation_xy_mm":same_time,"readback_verified_images":image_witness}
        print(f"PASS {name} independent judge, sensor and actuation evidence",flush=True)
    write_json(args.out/"audit.json",{"campaign_sha256":digest(args.campaign/"summary.json"),
                                     "model_sha256":digest(args.model),"cases":rows})


if __name__=="__main__":
    main()
