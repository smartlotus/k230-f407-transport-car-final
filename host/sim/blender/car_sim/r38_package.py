"""Package the R38 model, inputs, source, and independently scored mission evidence."""

import argparse
import io
import json
from pathlib import Path
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

from campaign_ledger import digest, read_json

APP = "firmware/stm32/Transport_car"
PATHS = (
    "requirements-host.txt","research/car_sim","research/topface","research/field_keypoints",
    "k230_transport_mvp","assets/r2",
    *(f"{APP}/Application/{x}" for x in ("inc/IMU.h","inc/PoseFusion.h","inc/PoseLink.h",
                                         "src/IMU.c","src/PoseFusion.c")),
    *(f"{APP}/Link/{x}" for x in ("protocol.c","protocol.h","vision_link.c","vision_link.h")),
    f"{APP}/K230/k230_transport_mvp/ports/protocol.py",
    f"{APP}/K230/k230_transport_mvp/ports/__init__.py",
)
OMIT_EVIDENCE = "research/car_sim/evidence/"


def package(root, model, campaign, audit, out, verify):
    source = subprocess.check_output(["git","rev-parse","HEAD"],cwd=root,text=True).strip()
    bundle = {"source_commit":source,"case_summary_sha256":digest(campaign/"summary.json"),"members":{}}
    assert read_json(audit/"audit.json")["campaign_sha256"]==bundle["case_summary_sha256"]
    assert read_json(campaign/"manifest.json")["model_sha256"]==digest(model)
    git = subprocess.check_output(["git","archive","--format=zip",source,*PATHS],cwd=root)
    import hashlib

    def add(zip_, name, data):
        if name in bundle["members"]:
            raise ValueError(f"Duplicate archive name {name}")
        zip_.writestr(name,data)
        bundle["members"][name] = {"sha256":hashlib.sha256(data).hexdigest(),"bytes":len(data)}

    temp = out.with_suffix(".zip.part")
    with ZipFile(io.BytesIO(git)) as tree, ZipFile(temp,"w",ZIP_DEFLATED,compresslevel=4) as zip_:
        for item in tree.infolist():
            name=item.filename
            if item.is_dir() or (name.startswith(OMIT_EVIDENCE) and "/r38-" not in name):
                continue
            add(zip_,name,tree.read(item))
        doc="research/car_sim/evidence/r38-full-fusion-report.md"
        add(zip_,"START_HERE_R38.md",tree.read(doc))
        add(zip_,"models/field_heatmap.onnx",model.read_bytes())
        for folder, prefix in ((campaign,"evidence/rounds"),(audit,"evidence/audit")):
            for file in sorted(folder.rglob("*")):
                if file.is_file():
                    add(zip_,f"{prefix}/{file.relative_to(folder).as_posix()}",file.read_bytes())
        zip_.writestr("SHA256.json",json.dumps(bundle,indent=2)+"\n")
    if temp.stat().st_size > 400*1024**2:
        raise ValueError("R38 portable delivery exceeded its 400 MiB bound")
    with ZipFile(temp) as zip_:
        if zip_.testzip() is not None or len(bundle["members"])+1!=len(zip_.namelist()):
            raise ValueError("R38 archive member coverage differs")
        zip_.extractall(verify)
    for name,expected in bundle["members"].items():
        file=verify/name
        if file.stat().st_size!=expected["bytes"] or digest(file)!=expected["sha256"]:
            raise ValueError(f"Archive readback differs: {name}")
    temp.replace(out)
    print(json.dumps({"source_commit":source,"sha256":digest(out),"bytes":out.stat().st_size,
                      "members":len(bundle["members"])}))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("hub","model","campaign","audit","out","verify"):
        parser.add_argument("--"+name,type=Path,required=True)
    a=parser.parse_args()
    package(a.hub,a.model,a.campaign,a.audit,a.out,a.verify)


if __name__=="__main__":
    main()
