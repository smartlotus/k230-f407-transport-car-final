"""Validate config/*.json and generate the firmware header and the K230 configuration.

    python -B tools/run.py gen-config            write generated files (host target)
    python -B tools/run.py gen-config --check    fail when generated files are stale
    python -B tools/run.py gen-config --target vehicle   fail when a value needed on the car is UNKNOWN

Every leaf is {"value", "unit", "source", "note"?}. config_id is the first 8 hex digits of the
SHA-256 of all values in canonical JSON; notes, units and sources do not affect it.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
FILES = ("vehicle", "camera_arm", "camera_qr", "field", "site", "mission", "board")
SOURCES = ("MEASURED", "CALIBRATED", "DATASHEET", "ASSUMED", "UNKNOWN")
HEADER = ROOT / "firmware" / "board" / "config_gen.h"
K230 = ROOT / "k230" / "app" / "config_gen.py"
# Values the car cannot run without. Checked by --target vehicle.
REQUIRED_FOR_VEHICLE = (
    "vehicle.wheels.pulses_per_rev", "camera_arm.device", "camera_arm.fx_px", "camera_arm.fy_px",
    "camera_arm.cx_px", "camera_arm.cy_px", "camera_arm.k1", "camera_arm.k2", "camera_arm.mount",
    "camera_arm.latency_ms", "camera_qr.device", "board.k230_uart_id", "board.k230_tx_pin",
    "board.k230_rx_pin", "board.radar_uart", "board.imu_uart", "board.wheel_uart",
    "board.wheel_addresses", "board.wheel_ack", "board.wheel_counts_per_rev",
    "board.wheel_steps_per_rev", "board.wheel_output",
    "board.start_button_pin", "board.zone_switch_pin",
)


class ConfigError(ValueError):
    pass


def load(folder=None):
    folder = Path(folder or ROOT / "config")
    return {name: json.loads((folder / (name + ".json")).read_text(encoding="utf-8")) for name in FILES}


def leaves(tree, prefix=""):
    """Yield (dotted path, leaf dict) in sorted order."""
    for key in sorted(tree):
        node = tree[key]
        path = prefix + key
        if isinstance(node, dict) and "value" in node and "source" in node:
            yield path, node
        elif isinstance(node, dict):
            yield from leaves(node, path + ".")
        else:
            raise ConfigError("%s: expected a group or a {value, unit, source} leaf" % path)


def validate(config):
    values = {}
    for name in FILES:
        for path, leaf in leaves(config[name], name + "."):
            extra = set(leaf) - {"value", "unit", "source", "note"}
            if extra or "unit" not in leaf:
                raise ConfigError("%s: unexpected or missing keys %s" % (path, sorted(extra) or ["unit"]))
            if leaf["source"] not in SOURCES:
                raise ConfigError("%s: unknown source %r" % (path, leaf["source"]))
            if (leaf["value"] is None) != (leaf["source"] == "UNKNOWN"):
                raise ConfigError("%s: value must be null exactly when source is UNKNOWN" % path)
            values[path] = leaf["value"]
    mount = values.get("camera_arm.mount")
    if mount is not None and not _mount_is_rotation(mount):
        raise ConfigError("camera_arm.mount: expected 9 numbers forming a rotation matrix "
                          "(orthonormal rows, det +1, tol 1e-3)")
    return values


def _mount_is_rotation(mount):
    """camera_arm.mount: flat list of 9 numbers, rows orthonormal, det +1."""
    if not isinstance(mount, list) or len(mount) != 9:
        return False
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in mount):
        return False
    tol = 1e-3
    for i in range(3):
        row = mount[3 * i:3 * i + 3]
        if abs(math.sqrt(sum(c * c for c in row)) - 1.0) > tol:
            return False
        for j in range(i + 1, 3):
            other = mount[3 * j:3 * j + 3]
            if abs(sum(a * b for a, b in zip(row, other))) > tol:
                return False
    det = (mount[0] * (mount[4] * mount[8] - mount[5] * mount[7])
           - mount[1] * (mount[3] * mount[8] - mount[5] * mount[6])
           + mount[2] * (mount[3] * mount[7] - mount[4] * mount[6]))
    return abs(det - 1.0) <= tol


def config_id(values):
    text = json.dumps(values, sort_keys=True, separators=(",", ":"), ensure_ascii=True)
    return hashlib.sha256(text.encode("ascii")).hexdigest()[:8]


def unknown(values):
    return sorted(path for path, value in values.items() if value is None)


def _c(value):
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return ("%.9g" % value) + ("f" if re.search(r"[.eE]", "%.9g" % value) else ".0f")
    if isinstance(value, str):
        if not re.fullmatch(r"[ -~]*", value) or '"' in value or "\\" in value:
            raise ConfigError("string not representable in C: %r" % value)
        return '"%s"' % value
    if isinstance(value, list):
        return "{" + ", ".join(_c(item) for item in value) + "}"
    raise ConfigError("unsupported value %r" % (value,))


def render_header(values):
    cid = config_id(values)
    lines = ["#ifndef TRANSPORT_CONFIG_GEN_H", "#define TRANSPORT_CONFIG_GEN_H",
             "/* Generated by host/tools/gen_config.py from the JSON files in config/. Do not edit. */",
             "#define CFG_CONFIG_ID 0x%su" % cid, '#define CFG_CONFIG_ID_TEXT "%s"' % cid,
             "#define CFG_UNKNOWN_COUNT %d" % len(unknown(values))]
    group = None
    for path in sorted(values):
        name = "CFG_" + re.sub(r"[^A-Za-z0-9]", "_", path).upper()
        if path.split(".")[0] != group:
            group = path.split(".")[0]
            lines.append("/* %s */" % group)
        value = values[path]
        if value is None:
            lines.append("#define %s_UNKNOWN 1" % name)
            continue
        lines.append("#define %s %s" % (name, _c(value)))
        if isinstance(value, list):
            lines.append("#define %s_COUNT %d" % (name, len(value)))
    return "\n".join(lines + ["#endif", ""])


def render_k230(values):
    cid = config_id(values)
    keys = ("camera_arm.device", "camera_arm.width_px", "camera_arm.height_px", "camera_qr.device",
            "camera_qr.width_px", "camera_qr.height_px", "board.k230_uart_id", "board.k230_tx_pin",
            "board.k230_rx_pin", "board.vision_baud")
    lines = ['"""Generated by host/tools/gen_config.py from the JSON files in config/. Do not edit. None means UNKNOWN."""',
             'CONFIG_ID = "%s"' % cid]
    for key in keys:
        lines.append("%s = %r" % (re.sub(r"[^A-Za-z0-9]", "_", key).upper(), values[key]))
    return "\n".join(lines) + "\n"


def main(argv=None):
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--config", help="folder with the JSON files (default: config/)")
    cli.add_argument("--target", choices=("host", "vehicle"), default="host")
    cli.add_argument("--check", action="store_true")
    cli.add_argument("--override",
                     help="JSON object {dotted leaf path: value} applied after validation")
    cli.add_argument("--out", help="write generated files into DIR (names unchanged)")
    args = cli.parse_args(argv)
    try:
        values = validate(load(args.config))
        if args.override:
            patch = json.loads(Path(args.override).read_text(encoding="utf-8"))
            if not isinstance(patch, dict):
                raise ConfigError("override file must be a JSON object {path: value}")
            patch = {k: v for k, v in patch.items() if not k.startswith("_")}
            unknown_paths = sorted(p for p in patch if p not in values)
            if unknown_paths:
                raise ConfigError("override names no config leaf: " + ", ".join(unknown_paths))
            values.update(patch)
    except (ConfigError, OSError, ValueError) as error:
        print("config error: %s" % error, file=sys.stderr)
        return 2
    if args.target == "vehicle":
        missing = [path for path in REQUIRED_FOR_VEHICLE if values.get(path) is None]
        if missing:
            print("UNKNOWN values block a vehicle build:\n  " + "\n  ".join(missing), file=sys.stderr)
            return 1
    out_dir = Path(args.out) if args.out else None
    outputs = (((out_dir / HEADER.name) if out_dir else HEADER, render_header(values)),
               ((out_dir / K230.name) if out_dir else K230, render_k230(values)))
    if args.check:
        stale = [str(path.relative_to(ROOT)) for path, text in outputs
                 if not path.exists() or path.read_text(encoding="utf-8") != text]
        if stale:
            print("stale generated files: " + ", ".join(stale), file=sys.stderr)
            return 1
    else:
        for path, text in outputs:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(text, encoding="utf-8")
    print("config_id %s, %d values, %d UNKNOWN" % (config_id(values), len(values), len(unknown(values))))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
