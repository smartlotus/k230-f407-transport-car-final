"""Restart an interrupted local campaign using the same on-disk contract."""

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import time

from campaign_ledger import read_json, supervisor_lock


def supervise(out, campaign, runner_args, max_restarts):
    directory = out / campaign
    runner = Path(__file__).with_name("run_campaign.py")
    command = [sys.executable, "-B", "-u", str(runner), "--out", str(out), "--campaign", campaign, *runner_args]
    status_path, manifest_path = (directory / name for name in ("status.json", "manifest.json"))
    with supervisor_lock(directory / "watchdog"):
        for restart in range(max_restarts + 1):
            if (directory / "STOP").exists():
                return 2
            resume = ["--resume"] if manifest_path.exists() and "--resume" not in runner_args else []
            child = subprocess.run([*command, *resume], check=False)
            if child.returncode in (0, 2):
                return child.returncode
            phase = read_json(status_path)["phase"] if status_path.is_file() else None
            if phase in {"TERMINAL", "DISK_BUDGET", "STOPPED"} or (directory / "STOP").exists():
                return child.returncode
            if not manifest_path.is_file() or restart == max_restarts:
                return child.returncode
            print(json.dumps({"campaign": campaign, "event": "RESUME_AFTER_EXIT",
                              "runner_exit": child.returncode, "restart": restart + 1}), flush=True)
            time.sleep(min(5, 1 + restart))
    return 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--campaign", required=True)
    parser.add_argument("--max-restarts", type=int, default=3)
    args, passthrough = parser.parse_known_args()
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,63}", args.campaign) or args.max_restarts < 0:
        parser.error("Use a valid campaign ID and nonnegative restart budget")
    return supervise(args.out.resolve(), args.campaign, passthrough, args.max_restarts)


if __name__ == "__main__":
    raise SystemExit(main())
