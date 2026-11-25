"""Export a local campaign's status, actual wire receipts and rendered preview."""

import gzip
import json
import shutil
import subprocess
from zipfile import ZIP_DEFLATED, ZipFile

from PIL import Image

from actuator_loop import encode
from campaign_ledger import digest, read_json, write_json


def wire_rows(report):
    for row in report["actuation"]:
        if row.get("wire"):
            yield "mission-axes", row
    for event in report["events"]:
        result = event["result"]
        for index, scan in enumerate(result.get("scans", [])):
            for row in scan["trace"]:
                if row.get("wire"):
                    yield f"raw-scan-{event['index']}-{index}", row
        for row in result.get("carrier", {}).get("events", []):
            if row.get("wire"):
                yield f"raw-transfer-{event['index']}", row


def video(episode, out):
    path = episode / "frame-index.json"
    if path.is_file():
        names = [row["path"] for row in read_json(path)["frames"] if row["retained"]
                 and row["path"].startswith("actions/")]
    else:
        names = [file.relative_to(episode).as_posix() for file in sorted((episode / "actions").rglob("*.png"))]
        if names:
            names = [names[round(i * (len(names) - 1) / 7)] for i in range(8)]
    paths = [episode / "qr-at-arrival.png", *(episode / name for name in names), episode / "finish-overhead.png"]
    pictures = []
    for source in paths:
        if source.is_file():
            with Image.open(source) as img:
                pictures.append(img.convert("RGB").resize((640, 360)))
    if not pictures:
        return {"status": "NO_RENDERED_PREVIEW"}
    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg:
        command = [ffmpeg, "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                   "-s", "640x360", "-r", "2", "-i", "pipe:0", "-vf", "fps=24", "-an", "-c:v", "libx264",
                   "-preset", "fast", "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(out / "replay.mp4")]
        result = subprocess.run(command, input=b"".join(img.tobytes() for img in pictures), capture_output=True)
        if result.returncode == 0 and (out / "replay.mp4").is_file():
            return {"status": "VIDEO", "file": "replay.mp4", "frames": len(pictures)}
    sheet = Image.new("RGB", (1280, 360 * ((len(pictures) + 1) // 2)), "white")
    for index, img in enumerate(pictures):
        sheet.paste(img, (index % 2 * 640, index // 2 * 360))
    sheet.save(out / "replay-frames.png")
    return {"status": "IMAGE_SEQUENCE", "file": "replay-frames.png", "frames": len(pictures)}


def export(ledger, jobs, out):
    episodes = ledger.root / "episodes"
    replay = out / "continuous-wire.jsonl.gz"
    rounds = [row for row in jobs if row["worker"] in {"development_rounds", "locked_rounds", "soak_recovery"}
              and row["status"] in {"PASS", "FAIL"}]
    # Keep the individual local clocks intact for replay of each byte stream.
    with gzip.open(replay, "wt", compresslevel=4, encoding="utf-8") as stream:
        for row in rounds:
            data = read_json(episodes / row["key"] / "round-run.json")
            for channel, sample in wire_rows(data):
                output = {"episode": row["key"], "clock_domain": channel,
                          "command": sample["wire"] + "\n",
                          "receipts": [encode(receipt).decode("ascii") for receipt in sample["receipts"]]}
                stream.write(json.dumps(output, ensure_ascii=False) + "\n")
    for name in ("protocol.json", "continuous-protocol.json", "continuous-replay.jsonl",
                 "success.wire", "ack-loss.wire", "timeout.wire"):
        source = episodes / "protocol" / name
        if source.is_file():
            shutil.copyfile(source, out / name)
    ranked = sorted(rounds, key=lambda row: (
        row["status"] != "PASS", not row["key"].endswith("-selected"),
        row["worker"] != "development_rounds", row["key"],
    ))
    preview = video(episodes / ranked[0]["key"], out) if ranked else {"status": "NO_ROUND"}
    preview["episode"] = ranked[0]["key"] if ranked else None
    write_json(out / "preview.json", preview)


def archive(out):
    destination = out / "k230-simulation-evidence.zip"
    files = [path for path in sorted(out.iterdir()) if path.is_file() and path != destination]
    fingerprints = {path.name: digest(path) for path in files}
    with ZipFile(destination, "x", ZIP_DEFLATED, compresslevel=5) as output:
        for path in files:
            output.write(path, path.name)
        output.writestr("SHA256.json", json.dumps(fingerprints, indent=2))
    with ZipFile(destination) as output:
        if output.testzip() is not None:
            raise ValueError("Simulation evidence archive failed CRC readback")
