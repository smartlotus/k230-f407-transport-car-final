"""Build and read back a portable R35 result package from frozen local evidence."""

import argparse
from hashlib import file_digest, sha256
from io import BytesIO
import json
from pathlib import Path, PurePosixPath
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

from r35_camera_xy import ARCHIVE_SHA256


SIM = Path(__file__).resolve().parent
REPO = SIM.parents[1]
COMPARTMENTS = ("case.json", "summary.json", "round-run.json", "round-metrics.json",
                "blender.log", "vision.log", "camera-xy.log", "finish-overhead.png", "qr-at-arrival.png")


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def bundle(args, stage):
    result = json.loads(args.audit.read_text(encoding="utf-8"))
    if digest(args.models) != ARCHIVE_SHA256:
        raise ValueError("a08 delivery does not match")
    manifest = {"source_commit": args.source, "input_archive_sha256": ARCHIVE_SHA256, "files": {}}
    files = manifest["files"]

    with ZipFile(stage, "x", ZIP_DEFLATED, compresslevel=4) as z:
        def add(name, content):
            path = PurePosixPath(name)
            if path.is_absolute() or ".." in path.parts or name in files:
                raise ValueError(name)
            files[name] = sha256(content).hexdigest()
            z.writestr(name, content)

        add("README.md", args.report.read_bytes())
        add("results/AUDIT.json", args.audit.read_bytes())
        for image in args.figure:
            add(f"results/{image.name}", image.read_bytes())
        add(f"models/{args.models.name}", args.models.read_bytes())
        archived = subprocess.check_output(["git", "-C", str(REPO), "archive", "--format=zip",
                                            "--prefix=source/", args.source, "--", "assets/r2",
                                            "research/car_sim", "research/topface", "k230_transport_mvp"])
        with ZipFile(BytesIO(archived)) as tree:
            for entry in tree.infolist():
                if not entry.is_dir():
                    add(entry.filename, tree.read(entry))
        for base in args.campaigns:
            prefix = f"results/{base.name}"
            for name in ("manifest.json", "comparison.json"):
                add(f"{prefix}/{name}", (base / name).read_bytes())
            for key in json.loads((base / "comparison.json").read_text())["cases"]:
                case = base / key
                record = result["runs"][f"{base.name}/{key}"]
                for name in COMPARTMENTS:
                    path = case / name
                    if path.is_file():
                        add(f"{prefix}/{key}/{name}", path.read_bytes())
                if "summary" not in record:
                    continue
                detail = json.loads((case / "round-run.json").read_text())
                for row in detail["navigation_sensors"]["vision_observations"]:
                    image = Path(row["image"])
                    data = image.read_bytes()
                    if sha256(data).hexdigest() != row["image_sha256"]:
                        raise ValueError(f"Frame changed: {image}")
                    add(f"{prefix}/{key}/frames/{image.name}", data)
                for physics in sorted(case.glob("actions/**/stack-release-physics.json")):
                    add(f"{prefix}/{key}/{physics.relative_to(case).as_posix()}", physics.read_bytes())
        z.writestr("SHA256.json", json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")

    with ZipFile(stage) as z:
        expected = set(files) | {"SHA256.json"}
        if set(z.namelist()) != expected or len(z.namelist()) != len(expected):
            raise ValueError("File inventory differs")
        for name, sha in files.items():
            with z.open(name) as member:
                if file_digest(member, "sha256").hexdigest() != sha:
                    raise ValueError(name)
        if json.loads(z.read("SHA256.json")) != manifest:
            raise ValueError("Manifest differs")
    return len(files)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--source", required=True)
    cli.add_argument("--models", type=Path, required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--audit", type=Path, required=True)
    cli.add_argument("--report", type=Path, required=True)
    cli.add_argument("--figure", type=Path, action="append", default=[])
    cli.add_argument("campaigns", nargs="+", type=Path)
    args = cli.parse_args()
    with TemporaryDirectory(prefix=".r35-bundle-", dir=args.out.parent) as temp:
        if args.out.exists():
            raise FileExistsError(args.out)
        stage = Path(temp) / "delivery.zip"
        total = bundle(args, stage)
        if args.out.exists():
            raise FileExistsError(args.out)
        stage.rename(args.out)
    print(json.dumps({"path": str(args.out), "bytes": args.out.stat().st_size,
                      "sha256": digest(args.out), "verified_members": total}))
