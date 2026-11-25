"""Verify terminal K230 receipts and build a portable reproduction package."""

import argparse
from collections import Counter
from contextlib import closing
import hashlib
import json
from pathlib import Path
import re
import sqlite3
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

from assets import ASSETS
from campaign_assessment import ROUND_WORKERS
from campaign_ledger import TERMINAL, digest, identity, read_json
from competition_review import summarize as competition_receipt


ROOT = Path(__file__).resolve().parents[2]
SOURCE_PATHS = ("assets/r2", "k230_transport_mvp", "research/car_sim", "research/topface",
                "docs/plans/k230-vision-sim-iterations.md", "AGENTS.md", ".ops/PROTOCOL.md")


def zip_hash(archive, name):
    fingerprint = hashlib.sha256()
    with archive.open(name) as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            fingerprint.update(chunk)
    return fingerprint.hexdigest()


def verify_ledger(campaign, manifest, status):
    with closing(sqlite3.connect((campaign / "queue.sqlite").as_uri() + "?mode=ro", uri=True)) as db:
        if db.execute("PRAGMA quick_check").fetchone()[0] != "ok":
            raise ValueError("Campaign SQLite integrity check failed")
        terminals = {key: (verdict, attempt, fingerprint) for key, verdict, attempt, fingerprint in
                     db.execute("SELECT id, status, attempt, fingerprint FROM jobs")}
    specs = {row["key"]: row for row in manifest["contract"]["jobs"]}
    if set(terminals) != set(specs) or any(verdict not in TERMINAL for verdict, _, _ in terminals.values()):
        raise ValueError("Campaign must reach consistent terminal state before packing")
    counts = Counter(verdict for verdict, _, _ in terminals.values())
    frozen_jobs = {row["key"]: (row["status"], row["attempt"]) for row in status["jobs"]}
    if counts != status["counts"] or terminals["delivery"][0] != "PASS":
        raise ValueError("Terminal counts or delivery publication differ from SQLite")
    if frozen_jobs != {key: row[:2] for key, row in terminals.items()}:
        raise ValueError("Terminal status rows differ from SQLite")
    for key, (verdict, attempt, fingerprint) in terminals.items():
        if identity([manifest["manifest_id"], specs[key]]) != fingerprint:
            raise ValueError(f"Job fingerprint differs for {key}")
        if verdict == "BLOCKED":
            continue
        folder = campaign / "episodes" / key
        receipt = read_json(folder / "receipt.json")
        if (receipt["key"], receipt["status"], receipt["attempt"], receipt["fingerprint"]) != (
                key, verdict, attempt, fingerprint):
            raise ValueError(f"Receipt differs from SQLite for {key}")
        if not set(specs[key]["artifacts"]).issubset(receipt["files"]):
            raise ValueError(f"Receipt lacks required artifacts for {key}")
        for name, expected in receipt["files"].items():
            path = (folder / name).resolve()
            if not path.is_relative_to(folder) or digest(path) != expected:
                raise ValueError(f"Published artifact differs: {key}/{name}")
    return specs


def failure_index(campaign, jobs, specs):
    representatives = {}
    for job in jobs:
        if job["status"] not in {"FAIL", "BLOCKED"}:
            continue
        key = job["key"]
        category = (job["worker"], job["reason"] or job["status"])
        if category in representatives:
            representatives[category]["count"] += 1
            continue
        episode = campaign / "episodes" / key
        trace_path = episode / "round-run.json"
        trace = read_json(trace_path) if trace_path.is_file() else None
        first = next((event for event in trace["events"] if not event["accepted"]), None) if trace else None
        occurrence = {"round_result": trace["result"] if trace else None}
        image, evidence_role = None, None
        if first:
            result = first["result"]
            occurrence.update(step=first["index"], intent=first["intent"], before=first["before"],
                              after=first["after"], observed_status=result["status"],
                              observed_reason=result.get("reason"))
            action = episode / first["artifacts"]
            image, evidence_role = failure_image(action, first, trace)
            physics_report = (result.get("receipt") or {}).get("physics_report")
            if physics_report:
                release_paths = ((action / name).resolve() for name in ("stack-release-input.json", physics_report))
                occurrence["release_artifacts"] = [path.relative_to(campaign).as_posix() for path in release_paths
                                                  if path.is_relative_to(episode) and path.is_file()]
        elif (episode / "round-metrics.json").is_file():
            scored = read_json(episode / "round-metrics.json")
            occurrence.update(failed_gates=[name for name, passed in scored["checks"].items() if not passed],
                              first_nav_violation=scored["first_nav_violation"],
                              first_wrong_start_zone=scored["wrong_start_zone"],
                              wrong_release_steps=scored.get("wrong_release_steps", []))
            result = occurrence["round_result"]
            if result and result.get("reason") == "QR_NOT_CONFIRMED":
                occurrence.update(step=result["step"], observed_status=result["status"],
                                  observed_reason=result["reason"], observed_task_code=result["decoded"],
                                  expected_task_code=specs[key]["case"]["task"])
                qr = episode / "qr-at-arrival.png"
                if qr.is_file():
                    image, evidence_role = qr, "failure_observation"
        representatives[category] = {
            "case": key, "suite": job["suites"], "expected": specs[key]["case"].get("expected", "PASS"),
            "status": job["status"], "reason": job["reason"], "count": 1, "first_failure": occurrence,
            "evidence_path": image.relative_to(campaign).as_posix() if image else None,
            "evidence_role": evidence_role,
        }
    return list(representatives.values())


def failure_image(folder, first, trace):
    result = first["result"]
    matches = [result.get("post_withdrawal_rgb"), result.get("witness")]
    scans = result.get("scans", [])
    # Prefer the first retained frame that shows a failed low alignment gate.
    for scan in scans:
        if scan["reason"] != "REJECT_LOW_OBSERVATION":
            continue
        for row in scan["trace"]:
            residual, limit = row.get("pixel_residual"), row.get("limit_px")
            if not row.get("accepted") and residual is not None and limit is not None and residual > limit:
                matches.append(row.get("rgb"))
    matches.extend(row.get("rgb") for scan in reversed(scans) for row in reversed(scan["trace"]))
    reason = result.get("reason")
    if reason:
        for row in reversed(trace["actuation"]):
            observation = row.get("observation")
            if isinstance(observation, dict) and observation.get("reason") == reason:
                matches.append(row.get("frame"))
    for name in matches:
        if name and (folder / name).is_file():
            return folder / name, "failure_observation"
    images = sorted(folder.rglob("*.png"))
    return (images[-1], "retained_action_context") if images else (None, None)


def select_samples(jobs, failures, specs):
    chosen = [row["case"] for row in failures if row["status"] == "FAIL"]
    for workers in ({"baseline"}, {"recovery_probe"}, {"protocol"}, {"stack"}):
        case = next((row["key"] for row in jobs if row["status"] == "PASS" and row["worker"] in workers
                     and not row["key"].startswith("sealed-")), None)
        if case is not None:
            chosen.append(case)
    for variant in ("geometric", "rigid"):
        case = next((row["key"] for row in jobs if row["status"] == "PASS" and row["worker"] in ROUND_WORKERS
                     and specs[row["key"]]["case"].get("variant") == variant
                     and specs[row["key"]]["case"].get("split") != "sealed"), None)
        if case is not None:
            chosen.append(case)
    return sorted(set(chosen))


def replay_instructions(key, spec):
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]*", key):
        raise ValueError(f"Invalid replay case key: {key}")
    needs_campaign_episodes = spec["worker"] == "model_comparison"
    episodes = ""
    if needs_campaign_episodes:
        episodes = ' --episodes "$campaignEpisodes"'
    elif spec["case"].get("weight_role") == "selected":
        episodes = ' --episodes "$bundle/episodes"'
    return {
        "spec": f"case-specs/{key}.json",
        "requires_campaign_episodes": needs_campaign_episodes,
        "powershell": [
            f"$out = Join-Path (Get-Location).Path ('reproduced-{key}-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))",
            "New-Item -ItemType Directory -Path $out -ErrorAction Stop",
            "python -B research/car_sim/campaign_worker.py --hub . --out $out --blender $blender "
            f'--spec "$bundle/case-specs/{key}.json"{episodes}',
            "if ($LASTEXITCODE -ne 0) { throw 'K230 case worker did not publish a result' }",
            'Get-Content "$out/result.json" -Raw',
        ],
    }


def source_archive(manifest, checkout, filename):
    commit = manifest["source_commit"]
    if not re.fullmatch(r"[0-9a-f]{40}", commit or ""):
        raise ValueError("Campaign has no immutable Git source revision")
    subprocess.run(["git", "-C", str(checkout), "archive", "--format=zip", "-o", str(filename),
                    commit, "--", *SOURCE_PATHS], check=True)
    contract = manifest["contract"]
    expected = {**contract["sources"], **contract["r2_receipts"]}
    expected.update({ASSETS[key]: row["sha256"] for key, row in contract["assets"].items() if "sha256" in row})
    with ZipFile(filename) as archive:
        for name, sha in expected.items():
            if zip_hash(archive, name) != sha:
                raise ValueError(f"Frozen archive hash differs for {name}")


def competition_index(campaign, jobs):
    rounds = []
    for row in jobs:
        if row["worker"] in ROUND_WORKERS and row["status"] in {"PASS", "FAIL"}:
            score = competition_receipt(campaign / "episodes" / row["key"])
            rounds.append({"episode": row["key"], "verdict": row["status"], **score})
    return rounds


def recovery_artifacts(campaign, key):
    for witness in sorted((campaign / "attempts" / key).glob("*/recovery-injection.json")):
        injected = read_json(witness)
        attempt = witness.parent.name
        if (injected["case"], injected["attempt"], injected["partial"]) != (key, attempt, "interrupted.json"):
            raise ValueError(f"Worker interruption evidence differs from its attempt path: {key}")
        root = f"replay/recovery/{key}/{attempt}"
        yield witness, f"{root}/{witness.name}"
        work = witness.parent / "work"
        partial, qr = (work / name for name in ("interrupted.json", "qr-at-arrival.png"))
        if partial.is_file():
            yield partial, f"{root}/{partial.name}"
        if qr.is_file():
            if digest(qr) != injected["prior_qr_sha256"]:
                raise ValueError(f"Worker interruption QR evidence has changed: {key}")
            yield qr, f"{root}/{qr.name}"


def registered_opening(campaign, manifest):
    fixtures = [spec["case"] for spec in manifest["contract"]["jobs"] if spec["worker"] == "locked_rounds"]
    if fixtures:
        seal = identity(fixtures)
        opening = campaign.parent / "sealed" / seal / "opening.json"
        if opening.is_file():
            expected = {"campaign": manifest["contract"]["campaign"], "manifest_id": manifest["manifest_id"],
                        "sealed_fixture_sha256": seal}
            if read_json(opening) != expected:
                raise ValueError("Sealed opening differs from campaign manifest")
            return opening
    return None


def readme(manifest, sample, specs):
    contract = manifest["contract"]
    runtime = contract["runtime"]
    packages = ", ".join(f"{name} {value}" for name, value in runtime["packages"].items() if value)
    fence = chr(96) * 3
    example = [
        "", "解包 source.zip，将命令在源码根目录运行。先校验冻结资产。",
        "", fence + "powershell", "python -B research/car_sim/assets.py --verify --hub .", fence,
        "", f"运行清单记录的 Python 发行包版本为 {packages}。", "",
        f"参考提交 {manifest['source_commit']}。完整运行环境及平台版本见 manifest.json。"
    ]
    if sample:
        example += [
            "", "以下命令复现单例。先设置 $bundle 为本交付包的解包目录，$blender 为本机 Blender 可执行文件。",
            "", fence + "powershell", *replay_instructions(sample, specs[sample])["powershell"], fence,
        ]
    watchdog = "research/car_sim/supervise_campaign.py" in contract["sources"]
    runner = "supervise_campaign.py" if watchdog else "run_campaign.py"
    rerun = f"python -B research/car_sim/{runner} --hub . --out experiments --campaign delivery-reproduction --profile {contract['profile']}"
    resume = ("意外退出后执行同一命令，监督入口会按原合同恢复。" if watchdog
              else "意外退出后在原命令追加 --resume。")
    return "\n".join(["# K230 本地仿真交付", "",
                      "结果、封存统计和失败分类分别见 report.md、comparison.json 与 failures/index.json。",
                      "逐个重放失败时，按 failures/index.json 中相应条目的 replay.powershell 执行。"
                      "模型比较还需将 $campaignEpisodes 指向本机原批次的 episodes 目录。"
                      "调度器中断与续跑使用下文的完整批次命令。",
                      "逐步协议记录和对应原始报文在 replay/protocol。连续反馈保留在包根目录。",
                      "逐轮抓放、环分和计时见 competition/index.json。",
                      "若包含 T00，case-evidence/baseline/baseline.json 保存 R2 同帧对照及原始分母。"
                      "封存整轮的成对对照来自同一场景和同一释放模式下的冻结角色与锁定角色，登记见 sealed/opening.json。",
                      "耐久批次的逐轮帧序、延迟、丢帧、缓存和资源指标在 soak。"
                      "测试 worker 的中断现场在 replay/recovery，可与 queue.sqlite 中同场次的新旧尝试比对。",
                      "若该批次采集了视觉标签，data 内含数据核对结果与对照图。",
                      *example,
                      "", "从新的输出目录复现保存的运行配置。" + resume,
                      "", fence + "powershell", rerun, fence, "",
                      "SHA256.json 列出包内文件的字节摘要。queue.sqlite、status.json 和 manifest.json 记录原运行。",
                      "case-evidence 保留代表证据。逐轮完整数据使用 manifest.json 中的 campaign ID 查询原目录。", ""])


def pack(checkout, campaign, output):
    if output.exists():
        raise FileExistsError(output)
    manifest, status = (read_json(campaign / name) for name in ("manifest.json", "status.json"))
    if status["phase"] != "TERMINAL" or identity(manifest["contract"]) != manifest["manifest_id"]:
        raise ValueError("A verified terminal campaign is required")
    specs = verify_ledger(campaign, manifest, status)
    jobs = [row for row in status["jobs"] if row["key"] != "delivery"]
    failures = failure_index(campaign, jobs, specs)
    samples = select_samples(jobs, failures, specs)
    soak = [row for row in jobs if row["worker"] == "soak_recovery"]
    probes = {row["key"] for row in soak if specs[row["key"]]["case"].get("recovery_probe")}
    example = next((row["key"] for row in jobs if row["key"] in samples and row["status"] == "PASS"
                    and row["worker"] in ROUND_WORKERS), None)
    if example is None:
        example = next((row["key"] for row in jobs if row["key"] in samples and row["status"] == "PASS"), None)
    output.parent.mkdir(parents=True, exist_ok=True)
    hashes = {}
    with TemporaryDirectory(prefix="pack-k230-", dir=output.parent) as temporary:
        scratch = Path(temporary)
        source, staged = (scratch / name for name in ("source.zip", "delivery.zip"))
        source_archive(manifest, checkout, source)
        with ZipFile(staged, "x", ZIP_DEFLATED, compresslevel=4) as archive:
            def add(path, name):
                hashes[name] = digest(path)
                archive.write(path, name)

            def text(name, value):
                data = value.encode("utf-8")
                hashes[name] = hashlib.sha256(data).hexdigest()
                archive.writestr(name, data)

            def json_item(name, value):
                text(name, json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n")

            add(source, "source.zip")
            for name in ("manifest.json", "status.json", "queue.sqlite"):
                add(campaign / name, name)
            opening = registered_opening(campaign, manifest)
            if opening is not None:
                add(opening, "sealed/opening.json")
            for path in sorted((campaign / "episodes" / "delivery").iterdir()):
                if path.is_file() and path.name not in {"result.json", "receipt.json",
                                                       "k230-simulation-evidence.zip"}:
                    add(path, path.name)
            protocol = campaign / "episodes" / "protocol"
            for tag in ("success", "ack-loss", "timeout"):
                for name in (f"{tag}.jsonl", f"{tag}-field.json", f"{tag}.wire"):
                    if (protocol / name).is_file():
                        add(protocol / name, f"replay/protocol/{name}")
            rig = campaign / "episodes" / "rig"
            if (rig / "rig.json").is_file():
                add(rig / "rig.json", "replay/gripper/rig.json")
                for image in sorted(rig.glob("occlusion-*.png")):
                    add(image, f"replay/gripper/{image.name}")
            for key in sorted(set(samples) | probes | {failure["case"] for failure in failures}):
                json_item(f"case-specs/{key}.json", specs[key])
                folder = campaign / "episodes" / key
                for name in ("result.json", "case.json", "round-run.json", "round-metrics.json", "frame-index.json",
                             "soak-metrics.json", "execution.json", "flat_placement.json", "stack_trial.json",
                             "grasp.json", "metrics.json", "qr-at-arrival.png", "finish-overhead.png", "receipt.json",
                             "baseline.json", "workflow-tests.log", "recovery-tests.log"):
                    if (folder / name).is_file():
                        add(folder / name, f"case-evidence/{key}/{name}")
            if soak:
                json_item("soak/index.json", soak)
            for row in soak:
                key = row["key"]
                folder = campaign / "episodes" / key
                if row["status"] in {"PASS", "FAIL"}:
                    for name in ("soak-metrics.json", "execution.json", "receipt.json"):
                        add(folder / name, f"soak/{key}/{name}")
                if key in probes:
                    for path, name in recovery_artifacts(campaign, key):
                        add(path, name)
            model_dir = campaign / "episodes" / "model_comparison"
            for name in ("model-comparison.json", "adapter/report.json", "adapter/candidate.npz"):
                if (model_dir / name).is_file():
                    add(model_dir / name, f"episodes/model_comparison/{name}")
            for index, failure in enumerate(failures, 1):
                key = failure["case"]
                failure["replay"] = replay_instructions(key, specs[key])
                if failure["evidence_path"]:
                    rgb = campaign / failure["evidence_path"]
                    name = f"failures/{index:02d}-{rgb.name}"
                    add(rgb, name)
                    failure["archive_image"] = name
                for relative in failure["first_failure"].get("release_artifacts", []):
                    artifact = campaign / relative
                    name = f"failures/{index:02d}-release/{artifact.name}"
                    add(artifact, name)
                    failure.setdefault("archive_release_artifacts", []).append(name)
            json_item("failures/index.json", failures)
            json_item("competition/index.json", competition_index(campaign, jobs))
            episodes = campaign / "episodes"
            if any((episodes / job["key"] / "dataset.json").is_file() for job in jobs
                   if job["worker"] == "development_rounds"):
                from topface_audit import audit as audit_labels

                sheet = scratch / "labels-and-predictions.png"
                json_item("data/labels-audit.json", audit_labels(checkout, episodes, sheet))
                add(sheet, "data/labels-and-predictions.png")
            text("README.md", readme(manifest, example, specs))
            archive.writestr("SHA256.json", json.dumps(hashes, ensure_ascii=False, indent=2))
        with ZipFile(staged) as archive:
            if any(zip_hash(archive, name) != sha for name, sha in hashes.items()):
                raise ValueError("Final delivery archive did not survive SHA-256 readback")
        if output.exists():
            raise FileExistsError(output)
        staged.rename(output)
    return {"files": len(hashes), "samples": samples, "failure_categories": len(failures),
            "bundle_sha256": digest(output), "source_commit": manifest["source_commit"]}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--checkout", type=Path, default=ROOT)
    cli.add_argument("--campaign", required=True, type=Path)
    cli.add_argument("--zip", required=True, type=Path)
    args = cli.parse_args()
    print(json.dumps(pack(args.checkout.resolve(), args.campaign.resolve(), args.zip.resolve())))
