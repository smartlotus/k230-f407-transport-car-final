"""Single entry for checks, builds and simulations on every host OS."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
SUITES = {
    "firmware": ("firmware/tests", "test_*.py"),
    "firmware-legacy": ("firmware/legacy/Transport_car/tests", "verify*.py"),
    "k230": ("k230/tests", "test_*.py"),
    "host": ("host/tests", "test_*.py"),
}


def environment(suite=None):
    env = dict(os.environ)
    env["PYTHONDONTWRITEBYTECODE"] = "1"
    if suite == "firmware-legacy":
        # The frozen R40 tests call `gcc` with -Wextra -Werror. Clang adds a warning that GCC
        # does not raise for the frozen sources, so give clang hosts a `gcc` that disables it.
        shim = legacy_gcc()
        if shim:
            env["PATH"] = str(shim) + os.pathsep + env["PATH"]
        return env
    paths = [str(ROOT), str(ROOT / "k230")]
    env["PYTHONPATH"] = os.pathsep.join(paths + [p for p in [env.get("PYTHONPATH")] if p])
    return env


def legacy_gcc():
    import shutil
    real = shutil.which("gcc") or shutil.which("cc")
    if not real or os.name == "nt":
        return None
    probe = subprocess.run([real, "--version"], capture_output=True, text=True)
    if "clang" not in probe.stdout + probe.stderr:
        return None
    folder = ROOT / "build" / "host" / "legacy-cc"
    folder.mkdir(parents=True, exist_ok=True)
    script = folder / "gcc"
    script.write_text('#!/bin/sh\nexec "%s" "$@" -Wno-missing-field-initializers\n' % real)
    script.chmod(0o755)
    return folder


def test(args):
    names = [args.suite] if args.suite else list(SUITES)
    failed = []
    for name in names:
        folder, pattern = SUITES[name]
        start = ROOT / folder
        if not any(start.glob(args.pattern or pattern)):
            print("[%s] no tests" % name)
            continue
        print("[%s] %s/%s" % (name, folder, args.pattern or pattern), flush=True)
        command = [sys.executable, "-B", "-m", "unittest", "discover", "-s", str(start),
                   "-t", str(start), "-p", args.pattern or pattern]
        if args.verbose:
            command.append("-v")
        if subprocess.run(command, cwd=ROOT, env=environment(name)).returncode:
            failed.append(name)
    print("FAILED: " + ", ".join(failed) if failed else "ALL SUITES PASSED")
    return 1 if failed else 0


def delegate(module, argv):
    return subprocess.run([sys.executable, "-B", "-m", module, *argv], cwd=ROOT, env=environment()).returncode


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__)
    sub = cli.add_subparsers(dest="command", required=True)
    sub.add_parser("doctor", add_help=False)
    t = sub.add_parser("test")
    t.add_argument("--suite", choices=sorted(SUITES))
    t.add_argument("--pattern")
    t.add_argument("-v", "--verbose", action="store_true")
    sub.add_parser("build", add_help=False)
    sub.add_parser("sim", add_help=False)
    sub.add_parser("gen-config", add_help=False)
    args, rest = cli.parse_known_args(argv)
    if args.command == "test":
        if rest:
            cli.error("unrecognized arguments: " + " ".join(rest))
        return test(args)
    module = {"doctor": "host.tools.doctor", "build": "host.tools.build",
              "sim": "host.sim.kin.cli", "gen-config": "host.tools.gen_config"}[args.command]
    return delegate(module, rest)


if __name__ == "__main__":
    raise SystemExit(main())
