"""Plot both independently scored trajectories and the received landmark corrections."""

import argparse
from pathlib import Path

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.patches import Circle

from campaign_ledger import read_json


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ("hub","rounds","out"):
        parser.add_argument("--"+key,type=Path,required=True)
    a=parser.parse_args()
    code=cv2.imread(str(a.hub/"assets/r2/field/field_mask.png"),0)
    palette=np.full((256,3),[248,246,241],np.uint8)
    palette[0],palette[1],palette[2],palette[3],palette[6]=(
        [223,228,229],[245,227,171],[183,193,186],[180,204,236],[144,135,120])
    fig,axes=plt.subplots(1,2,figsize=(10.6,5.45),layout="constrained",facecolor="white")
    for shape,name,ax in zip(("geometric","MuJoCo rigid"),("start1-geometric","start2-rigid"),axes):
        run=read_json(a.rounds/name/"round-run.json")
        nav=run["navigation_sensors"]
        summary=read_json(a.rounds/name/"summary.json")
        ax.imshow(palette[code],extent=(-1.5,1.5,-1.5,1.5),alpha=.82)
        ax.set(xlim=(-1.24,1.24),ylim=(-1.24,1.24),xlabel="Field X (m)",ylabel="Field Y (m)")
        positions={}
        for i,leg in enumerate(run["motion"]):
            path=np.array([leg["integrated_start"],*[s["integrated_pose"] for s in leg["samples"]]])
            positions.update({s["tick"]:actual for s,actual in zip(leg["samples"],path[:-1])})
            ax.plot(path[:,0],path[:,1],color="#185575",lw=1.6,alpha=.82,solid_capstyle="round",
                    label="Executed trajectory" if i==0 else None)
        accepted=[positions[r["tick"]] for last,r in zip(nav["imu"],nav["imu"][1:])
                  if r["fixes"]>last["fixes"] and r["tick"] in positions]
        if accepted:
            x,y,_=np.asarray(accepted).T
            ax.scatter(x,y,s=14,c="#D38613",edgecolor="white",linewidths=.35,zorder=4,label="Visual correction")
        for i,fixture in enumerate(run["field_fixture_geometry"]):
            fixed="active_from_tick" not in fixture
            ax.add_patch(Circle(fixture["center_m"],fixture["radius_m"],color="#758A7B" if fixed else "#A6354B"))
            if not fixed:
                ax.annotate("Radar obstacle",fixture["center_m"],xytext=(.12,.56),fontsize=8,
                            arrowprops={"arrowstyle":"->","color":"#A6354B"})
        sx,sy,_=run["motion"][0]["integrated_start"]
        ax.scatter([sx],[sy],marker="s",s=45,c="#353136",edgecolor="white",zorder=5,label="Start / park")
        ax.set_title("Start "+("1" if "1" in name else "2")+" · "+shape+"\n"+
                     f'{summary["visual_corrections_accepted"]} visual fixes · {summary["detour_count"]} detours · '
                     f'{summary["return_error_mm"]:.2f} mm park error',loc="left",fontsize=10.5,pad=9)
        ax.legend(loc="upper left",fontsize=7.2,framealpha=.95)
        for spine in ax.spines.values():
            spine.set_color("#C6CECF")
    fig.suptitle("R38  Field keypoints + wheel odometry + Yahboom IMU",fontsize=13.5,x=.5)
    fig.savefig(a.out,dpi=170)


if __name__=="__main__":
    main()
