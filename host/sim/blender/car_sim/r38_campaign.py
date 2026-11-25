"""Run two complete no-marker mission cases and verify conservative stops."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import math
from pathlib import Path
import sys

from campaign_worker import SIM, blender_case, write_qr_texture
from campaign_ledger import digest, read_json, write_json
from competition_cases import competition_cases
from mission_judge import judge_round
from r35_campaign import BLOCKER, percentile
from r38_worker import MODEL_SHA

CASES = {
    "start1-geometric": (5000,"geometric",None,BLOCKER),
    "start2-rigid": (5005,"rigid",None,BLOCKER),
    "imu-gap": (5000,"geometric","imu-gap",BLOCKER),
    "radar-blocked": (5000,"geometric",None,{**BLOCKER,"center_m":[.74,.86]}),
    "without-wheel": (5000,"geometric","no-wheel",BLOCKER),
}
EXPECTED = {"imu-gap":"IMU_DATA_STALE","radar-blocked":"RADAR_NO_CLEAR_ROUTE",
            "without-wheel":"VISION_IMU_UNAVAILABLE"}


def verdict(name, report, metrics):
    sensors=report["navigation_sensors"]
    localized=sensors["localization_status"]
    result=report["result"]
    used=sensors["vision_observations"]
    samples=[s for leg in report["motion"] for s in leg["samples"]]
    errors=[1000*math.dist(s["estimated_pose"][:2],s["integrated_pose"][:2]) for s in samples]
    motion_ticks=sensors["motion_effect_ticks"]
    landing=sensors["stops"][-1] if sensors["stops"] else None
    if name in EXPECTED:
        counts=metrics["material_counts"]
        gate=(result["status"]=="HOLD" and result["reason"]==EXPECTED[name]
              and counts=={"picks":0,"places":0} and landing is not None and not report["bay_state_at_exit"]
              and not report["held_at_exit"])
    else:
        gate=(metrics["gate_pass"] and localized["fixes"]>=3 and motion_ticks>0
              and localized["imu_groups"]>=10 and sensors["imu_motion_ticks"]>0
              and len(sensors["reroutes"])>0)
    return dict(status=result["status"],reason=result.get("reason"),decoded=result.get("decoded"),
                steps=len(report["events"]),simulated_navigation_s=report["simulated_navigation_s"],
                acceptance_pass=gate,independent_round_gate=metrics["gate_pass"],checks=metrics["checks"],
                action_counts=metrics["material_counts"],return_error_mm=metrics["return_error_mm"],
                nav_error_p95_mm=percentile(errors,.95),first_nav_violation=metrics["first_nav_violation"],
                vision_frames=len(used),visual_candidates_queued=sum(s["queued"] for s in used),
                visual_corrections_accepted=localized["fixes"],visual_effect_ticks=motion_ticks,
                imu_groups=localized["imu_groups"],imu_effect_ticks=sensors["imu_motion_ticks"],
                last_imu_fresh=localized["imu_fresh"],pose_estimation_ticks=len(sensors["imu"]),
                radar_rays_with_returns=sum(len(s["returns"]) for s in sensors["radar_scans"]),
                detour_count=len(sensors["reroutes"]),stops=sensors["stops"],
                wheel_uncertainty_max_mm=sensors["maximum_wheel_uncertainty_mm"],
                wheel_bridge_max_m=max((r["bridge_distance_m"] for r in sensors["imu"]),default=0.))


def run_case(args, name):
    seed,variant,fault,blocker=CASES[name]
    fixture=next(c for c in competition_cases("development") if c["seed"]==seed and c["variant"]==variant)
    case={**fixture,"collect_data":False,"radar_blocker":blocker,"fusion_fault":fault}
    folder=args.out/name
    folder.mkdir()
    write_json(folder/"case.json",case)
    write_qr_texture(folder,case["task"])
    print("RUN",name,case["task"],flush=True)
    try:
        blender_case(args.blender,"mission_round.py",args.hub,folder,
                     ("--python",sys.executable,"--case",str(folder/"case.json"),
                      "--xy-model","keypoint","--xy-archive",str(args.model)))
        run_path=folder/"round-run.json"
        report=read_json(run_path)
        metrics=judge_round(args.hub,report)
        write_json(folder/"round-metrics.json",metrics)
        summary=verdict(name,report,metrics)
        summary["round_run_sha256"]=digest(run_path)
        summary["judge_sha256"]=digest(folder/"round-metrics.json")
    except (RuntimeError,OSError,ValueError,KeyError) as exc:
        summary={"status":"INFRA_ERROR","reason":str(exc),"acceptance_pass":False}
    write_json(folder/"summary.json",summary)
    print("DONE",name,summary["status"],summary.get("reason"),"PASS" if summary["acceptance_pass"] else "FAIL",flush=True)
    return name,summary


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--hub",type=Path,default=SIM.parents[1])
    cli.add_argument("--blender",type=Path,required=True)
    cli.add_argument("--model",type=Path,required=True)
    cli.add_argument("--out",type=Path,required=True)
    cli.add_argument("--case",action="append",choices=tuple(CASES))
    cli.add_argument("--jobs",type=int,choices=(1,2),default=2)
    args=cli.parse_args()
    args.hub,args.model,args.out=(x.resolve() for x in (args.hub,args.model,args.out))
    if digest(args.model)!=MODEL_SHA:
        cli.error("The model must match the R37 selected float ONNX")
    names=args.case or list(CASES)
    if len(set(names))!=len(names):
        cli.error("Duplicate case")
    args.out.mkdir(parents=True,exist_ok=False)
    manifest={
        "cases":names,"model_sha256":MODEL_SHA,"field_sha256":digest(args.hub/"assets/r2/field/field_gray_v1.blend"),
        "code_sha256":{key:digest(SIM/key) for key in ("r38_campaign.py","r38_pose_host.c","r38_worker.py","r38_nav.py",
                              "mission_round.py","mission_judge.py","r35_nav.py","r35_radar.py")},
        "navigation":{"control_s":.12,"camera_s":.60,"radar_s":.36,"imu_hz":100,
                      "wheel_scale_error_xy":[.0004,-.0004],"gyro_bias_rad_s":.004,
                      "hectometric_wheel_accuracy_is_simulated":True,
                      "policy":"wheel + inertial propagation with bounded global visual corrections; wheel on terminal 20 mm"},
        "source_scope":"Blender dynamic grayscale field, actual render and inference, C firmware link and Yahboom parser, "
                       "range simulator, kinematic body, R35 workcell physical scene and independent judge",
        "negative_expected":{n:EXPECTED[n] for n in names if n in EXPECTED},
    }
    write_json(args.out/"manifest.json",manifest)
    summary={}
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        work=[pool.submit(run_case,args,name) for name in names]
        for future in as_completed(work):
            name,result=future.result()
            summary[name]=result
            write_json(args.out/"summary.json",summary)
    return int(not all(x["acceptance_pass"] for x in summary.values()))


if __name__=="__main__":
    sys.exit(main())
