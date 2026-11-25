"""Compile host C fixtures with one warning policy on GCC and clang."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
WARNINGS = ("-Wall", "-Wextra", "-Werror")
CORE = ROOT / "firmware" / "core"
TESTS_C = ROOT / "firmware" / "tests" / "c"


def core_includes():
    return sorted(p for p in CORE.iterdir() if p.is_dir()) + [CORE]


def core_sources(*names):
    """Resolve 'folder/file.c' names relative to firmware/core."""
    return [CORE / name for name in names]


def compiler():
    for name in (os.environ.get("CC"), "cc", "gcc", "clang"):
        if name and shutil.which(name):
            return shutil.which(name)
    raise RuntimeError("No C compiler found; set CC")


def _key(sources, flags):
    digest = hashlib.sha256(" ".join(flags).encode())
    seen = set()
    roots = [Path(flag[2:]) for flag in flags if flag.startswith("-I")]
    for path in [Path(s) for s in sources] + sorted(h for r in roots for h in r.glob("*.h")):
        if path not in seen:
            seen.add(path)
            digest.update(str(path).encode() + b"\0" + path.read_bytes())
    return digest.hexdigest()[:20]


def build(sources, name, includes=(), defines=(), std="c11", shared=False, extra=()):
    """Return the path of a cached executable or shared library."""
    sources = [str(Path(s).resolve()) for s in sources]
    flags = ["-std=" + std, *WARNINGS, "-O1", "-g",
             *("-I" + str(Path(i).resolve()) for i in includes),
             *("-D" + d for d in defines), *extra]
    if shared:
        flags += ["-shared", "-fPIC"]
    suffix = (".dll" if os.name == "nt" else ".dylib" if sys.platform == "darwin" else ".so") if shared \
        else (".exe" if os.name == "nt" else "")
    cc = compiler()
    out = ROOT / "build" / "host" / (name + "-" + _key(sources, [cc, *flags]) + suffix)
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        scratch = out.with_name(out.name + ".tmp%d" % os.getpid())
        result = subprocess.run([cc, *flags, *sources, "-lm", "-o", str(scratch)],
                                capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError("C build failed for %s\n%s" % (name, result.stderr))
        os.replace(scratch, out)
    return out
