"""Report which toolchains and optional packages this machine provides."""
import argparse
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

BLENDER_HINTS = ("/Applications/Blender.app/Contents/MacOS/Blender",
                 "C:/Program Files/Blender Foundation/Blender 5.3/blender.exe")
MODULES = ("numpy", "cv2", "onnxruntime", "scipy", "mujoco", "PIL")


def version(command):
    try:
        out = subprocess.run(command, capture_output=True, text=True, timeout=20)
    except (OSError, subprocess.TimeoutExpired):
        return None
    lines = (out.stdout or out.stderr).strip().splitlines()
    return lines[0].strip() if out.returncode == 0 and lines else None


def probe():
    cc = next((shutil.which(n) for n in (os.environ.get("CC"), "cc", "gcc", "clang") if n and shutil.which(n)), None)
    blender = shutil.which("blender") or next((p for p in BLENDER_HINTS if Path(p).exists()), None)
    tools = {
        "python": {"path": sys.executable, "version": sys.version.split()[0],
                   "ok": sys.version_info >= (3, 11), "required": True},
        "git": {"path": shutil.which("git"), "version": version(["git", "--version"]), "required": True},
        "c_compiler": {"path": cc, "version": version([cc, "--version"]) if cc else None, "required": True},
        "cmake": {"path": shutil.which("cmake"), "version": version(["cmake", "--version"]), "required": False},
        "ninja": {"path": shutil.which("ninja"), "version": version(["ninja", "--version"]), "required": False},
        "arm_gcc": {"path": shutil.which("arm-none-eabi-gcc"),
                    "version": version(["arm-none-eabi-gcc", "--version"]), "required": False},
        "blender": {"path": blender, "version": version([blender, "--version"]) if blender else None,
                    "required": False},
        "docker": {"path": shutil.which("docker"), "version": version(["docker", "--version"]), "required": False},
    }
    for row in tools.values():
        row.setdefault("ok", bool(row["path"] and row["version"]))
    modules = {name: importlib.util.find_spec(name) is not None for name in MODULES}
    native_arm = all(tools[k]["ok"] for k in ("cmake", "ninja", "arm_gcc"))
    can = {"host_tests": all(tools[k]["ok"] for k in ("python", "c_compiler")),
           "arm_build": native_arm or tools["docker"]["ok"],
           "arm_build_native": native_arm,
           "arm_build_docker": tools["docker"]["ok"],
           "blender_sim": tools["blender"]["ok"] and modules["numpy"] and modules["onnxruntime"]}
    return {"platform": sys.platform, "tools": tools, "python_modules": modules, "capabilities": can}


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--json", action="store_true")
    cli.add_argument("--strict", action="store_true", help="exit 1 when a required tool is missing")
    args = cli.parse_args(argv)
    report = probe()
    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        for name, row in report["tools"].items():
            state = "ok" if row["ok"] else ("MISSING" if row["required"] else "missing")
            print("%-11s %-8s %s" % (name, state, row["version"] or row["path"] or "-"))
        print("modules     " + " ".join("%s=%s" % (k, "yes" if v else "no") for k, v in report["python_modules"].items()))
        print("can run     " + " ".join("%s=%s" % (k, "yes" if v else "no") for k, v in report["capabilities"].items()))
    missing = [n for n, row in report["tools"].items() if row["required"] and not row["ok"]]
    return 1 if args.strict and missing else 0


if __name__ == "__main__":
    raise SystemExit(main())
