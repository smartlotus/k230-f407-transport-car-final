"""`tools/run.py build host|arm`.

build host: compile the shared car library and the car_sil entry point, print paths.
build arm:  CMake Release build of firmware/port/stm32 for ARM. Uses a local
            arm-none-eabi-gcc + cmake + ninja when present, otherwise the
            k230-f407-arm-build Docker image (OrbStack/Docker).
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

from tools import hostcc

ROOT = Path(__file__).resolve().parents[2]
PORT = ROOT / "firmware" / "port" / "stm32"
BUILD_ARM = ROOT / "build" / "arm"
IMAGE = "k230-f407-arm-build"
DOCKERFILE = ROOT / "tools" / "docker" / "arm-build.Dockerfile"


def build_host():
    from host.sim.kin import binding
    lib = binding.library()
    sil = hostcc.build([*binding._sources(),
                        ROOT / "firmware" / "host" / "car_sil.c"],
                       "car_sil",
                       includes=hostcc.core_includes() + [ROOT / "firmware" / "board"])
    print("host library: %s" % lib)
    print("car_sil:      %s" % sil)
    return 0


def _have_local_toolchain():
    return all(shutil.which(t) for t in
               ("arm-none-eabi-gcc", "cmake", "ninja"))


def _docker_image():
    try:
        out = subprocess.run(["docker", "image", "inspect", IMAGE],
                             capture_output=True, timeout=30)
        return out.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def _ensure_docker_image():
    if _docker_image():
        return True
    print("building Docker image %s (one time)" % IMAGE, file=sys.stderr)
    return subprocess.run(
        ["docker", "build", "-f", str(DOCKERFILE), "-t", IMAGE, str(ROOT)],
        timeout=1800).returncode == 0


def _cmake_configure(build, toolchain=None):
    cmd = ["cmake", "-S", str(PORT), "-B", str(build), "-G", "Ninja",
           "-DCMAKE_BUILD_TYPE=Release"]
    if toolchain:
        cmd += ["-DCMAKE_TOOLCHAIN_FILE=" + toolchain]
    return subprocess.run(cmd, timeout=600).returncode


def _cmake_build(build):
    return subprocess.run(["cmake", "--build", str(build)], timeout=900).returncode


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _report(build):
    elf = build / "transport_car_v2.elf"
    size = subprocess.run(["arm-none-eabi-size", str(elf)],
                          capture_output=True, text=True, check=True).stdout
    # "text  data   bss    dec    hex  filename" — last line holds the totals.
    fields = size.strip().splitlines()[-1].split()
    text, data, bss = (int(v) for v in fields[:3])
    objcopy = shutil.which("arm-none-eabi-objcopy")
    if objcopy:
        subprocess.run([objcopy, "-O", "ihex", str(elf), str(build / "transport_car_v2.hex")],
                       check=True)
        subprocess.run([objcopy, "-O", "binary", str(elf), str(build / "transport_car_v2.bin")],
                       check=True)
    version = subprocess.run(["arm-none-eabi-gcc", "--version"],
                             capture_output=True, text=True).stdout.splitlines()[0]
    report = {
        "toolchain": version.strip(),
        "text": text, "data": data, "bss": bss,
        "flash": text + data, "ram": data + bss,
        "elf_sha256": _sha256(elf),
    }
    for name in ("hex", "bin"):
        path = build / ("transport_car_v2." + name)
        if path.exists():
            report[name + "_sha256"] = _sha256(path)
    print(json.dumps(report, indent=2, sort_keys=True))
    return report


def build_arm():
    if _have_local_toolchain():
        build = BUILD_ARM / "local-arm-none-eabi"
        build.mkdir(parents=True, exist_ok=True)
        toolchain = PORT / "cmake" / "arm-none-eabi.cmake"
        if _cmake_configure(build, str(toolchain)) != 0 or _cmake_build(build) != 0:
            return 1
        _report(build)
        return 0
    if not shutil.which("docker"):
        print("no arm-none-eabi toolchain and no docker; cannot build arm",
              file=sys.stderr)
        return 1
    if not _ensure_docker_image():
        print("docker image build failed", file=sys.stderr)
        return 1
    build = BUILD_ARM / "Release"
    build.mkdir(parents=True, exist_ok=True)
    container_build = "/out"
    cmd = ["docker", "run", "--rm",
           "-v", "%s:/src:ro" % ROOT,
           "-v", "%s:%s" % (build, container_build),
           IMAGE,
           "bash", "-c",
           "cmake -S /src/firmware/port/stm32 -B %s -G Ninja "
           "-DCMAKE_BUILD_TYPE=Release "
           "-DCMAKE_TOOLCHAIN_FILE=/src/firmware/port/stm32/cmake/arm-none-eabi.cmake "
           "&& cmake --build %s" % (container_build, container_build)]
    if subprocess.run(cmd, timeout=1800).returncode != 0:
        return 1
    # size/objcopy/version run inside the image; hashes are taken on the mounted files.
    report = subprocess.run(
        ["docker", "run", "--rm",
         "-v", "%s:%s" % (build, container_build),
         IMAGE, "bash", "-c",
         "arm-none-eabi-size %s/transport_car_v2.elf; "
         "arm-none-eabi-objcopy -O ihex %s/transport_car_v2.elf %s/transport_car_v2.hex; "
         "arm-none-eabi-objcopy -O binary %s/transport_car_v2.elf %s/transport_car_v2.bin; "
         "arm-none-eabi-gcc --version | head -1"
         % ((container_build,) * 5)],
        capture_output=True, text=True, timeout=300)
    if report.returncode != 0:
        print(report.stderr, file=sys.stderr)
        return 1
    print(report.stdout)
    text = data = bss = None
    for line in report.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 6 and parts[-1].endswith("transport_car_v2.elf"):
            text, data, bss = (int(v) for v in parts[:3])
    if text is None:
        print("could not parse arm-none-eabi-size output", file=sys.stderr)
        return 1
    version = next((ln.strip() for ln in report.stdout.splitlines()
                    if "gcc" in ln.lower()), "arm-none-eabi-gcc")
    out = {"toolchain": version, "text": text, "data": data, "bss": bss,
           "flash": text + data, "ram": data + bss,
           "elf_sha256": _sha256(build / "transport_car_v2.elf")}
    for name in ("hex", "bin"):
        path = build / ("transport_car_v2." + name)
        if path.exists():
            out[name + "_sha256"] = _sha256(path)
    print(json.dumps(out, indent=2, sort_keys=True))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(prog="build")
    parser.add_argument("target", choices=("host", "arm"))
    args = parser.parse_args(argv)
    return build_host() if args.target == "host" else build_arm()


if __name__ == "__main__":
    raise SystemExit(main())
