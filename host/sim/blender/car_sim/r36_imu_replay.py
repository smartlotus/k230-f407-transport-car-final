"""Reproduce the F407 C pose estimate with camera images and sampled IMU on a planar plant."""

import argparse
import heapq
import json
import math
from pathlib import Path
import random
import subprocess
import sys
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from campaign_ledger import write_json
from route_control import angle_delta


ROOT = Path(__file__).resolve().parents[2]
APP = ROOT / "firmware/stm32/Transport_car"
sys.path.insert(0, str(APP / "K230/k230_transport_mvp"))
from k230.field_pose import estimate_pose
from ports.protocol import encode_ack, encode_field_pose


DT = .01
MM_PIXEL = 1.25
WIDTH, HEIGHT = 640, 480
OFFSET = np.array([.08, .02])
H = (MM_PIXEL, 0, 1000 * OFFSET[0] - WIDTH * MM_PIXEL / 2,
     0, -MM_PIXEL, 1000 * OFFSET[1] + HEIGHT * MM_PIXEL / 2, 0, 0, 1)
TARGETS = ((.62, 0., 0.), (0., 0., math.pi / 2), (0., .54, math.pi / 2), (0., 0., 0.))


def host_path(path):
    if sys.platform != "win32":
        return str(path)
    return subprocess.check_output(["wsl.exe", "-d", "Ubuntu-24.04", "--exec", "wslpath", "-u",
                                    str(path)], text=True).strip()


class Firmware:
    def __init__(self, folder):
        exe = folder / "pose_host"
        authority = [] if sys.platform != "win32" else ["wsl.exe", "-d", "Ubuntu-24.04", "--exec"]
        files = ["tests/pose_host.c", "Application/src/PoseFusion.c", "Application/src/IMU.c",
                 "Link/vision_link.c", "Link/protocol.c"]
        source = host_path(APP)
        subprocess.run([*authority, "gcc", "-O2", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        "-I", f"{source}/Application/inc", "-I", f"{source}/Link",
                        *[f"{source}/{f}" for f in files], "-o", host_path(exe), "-lm"], check=True)
        self.worker = subprocess.Popen([*authority, host_path(exe)], stdin=subprocess.PIPE,
                                       stdout=subprocess.PIPE)

    def query(self, message):
        self.worker.stdin.write(message.encode("ascii"))
        self.worker.stdin.flush()
        reply = self.worker.stdout.readline()
        if not reply:
            raise RuntimeError("F407 replay process exited")
        return reply

    def close(self):
        self.worker.stdin.close()
        self.worker.stdout.close()
        if self.worker.wait(timeout=10) != 0:
            raise RuntimeError("F407 replay process failed")

    def initialize(self):
        for instance in (0, 1):
            assert int(self.query(f"R {instance} 0 0 0 0\n"))
            self.feed(instance, 1, encode_ack(1, "PONG", "SIM", command_seq=1))

    def feed(self, channel, stamp, frame):
        return int(self.query(f"F {channel} {stamp} " + frame.decode("ascii")))

    def imu(self, channel, stamp, sample, stationary):
        x, y, yaw = sample
        return int(self.query(f"I {channel} {stamp} {x:.8f} {y:.8f} {yaw:.8f} {int(stationary)}\n"))

    def read(self, channel, milliseconds):
        valid, *state = self.query(f"G {channel} {milliseconds}\n").split()
        return np.array([float(value) for value in state]), bool(int(valid))


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(((c, -s), (s, c)))


class SceneCamera:
    def __init__(self):
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.detector = cv2.aruco.ArucoDetector(self.dictionary)
        positions = [(x, y) for y in (-.24, -.08, .08, .24, .40, .56, .72, .88)
                     for x in np.arange(-.88, .89, .16) if y < .25 or abs(x) < .30]
        self.landmarks = {k: (round(x * 1000), round(y * 1000)) for k, (x, y) in enumerate(positions)}
        self.images = {k: cv2.aruco.generateImageMarker(self.dictionary, k, 80) for k in self.landmarks}
        self.corners = np.array(((-30, 30), (30, 30), (30, -30), (-30, -30)), dtype=np.float64)
        self.source = np.float32(((0, 0), (79, 0), (79, 79), (0, 79)))

    def render(self, pose):
        gray = np.full((HEIGHT, WIDTH), 212, dtype=np.uint8)
        orient = rotation(pose[2])
        for tag, center in self.landmarks.items():
            body = (np.array(center) + self.corners - 1000 * pose[:2]) @ orient
            optical = body - OFFSET * 1000
            uv = optical * np.array([1 / MM_PIXEL, -1 / MM_PIXEL]) + [WIDTH / 2, HEIGHT / 2]
            if uv[:, 0].min() < 4 or uv[:, 0].max() >= WIDTH - 4 or uv[:, 1].min() < 4 or uv[:, 1].max() >= HEIGHT - 4:
                continue
            transform = cv2.getPerspectiveTransform(self.source, uv.astype(np.float32))
            warped = cv2.warpPerspective(self.images[tag], transform, (WIDTH, HEIGHT),
                                         flags=cv2.INTER_NEAREST, borderValue=255)
            np.minimum(gray, warped, out=gray)
        return gray

    def observe(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        points = [(int(i), *corner.reshape(4, 2).mean(axis=0)) for i, corner in zip(ids[:, 0], corners)]
        return estimate_pose(points, self.landmarks, H)


class BlenderCamera(SceneCamera):
    def __init__(self, blender, work, log):
        super().__init__()
        self.folder = work
        work.mkdir()
        for id_, pattern in self.images.items():
            if not cv2.imwrite(str(work / f"tag-{id_}.png"), pattern):
                raise OSError("Cannot write AprilTag texture")
        write_json(work / "scene.json", {"width": WIDTH, "height": HEIGHT, "mm_per_pixel": MM_PIXEL,
                                          "landmarks_mm": self.landmarks})
        script = Path(__file__).with_name("r36_blender_camera.py")
        self.worker = subprocess.Popen([str(blender), "-b", "--factory-startup", "--python-exit-code",
                                       "1", "--python", str(script), "--", str(work)],
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace")
        self.log = log
        self.wait_for("R36_CAMERA_READY")

    def wait_for(self, marker):
        for line in self.worker.stdout:
            if line.strip() == marker:
                return
            self.log.write(line)
        raise RuntimeError(f"Blender exited before {marker}")

    def render(self, pose):
        location = pose[:2] + rotation(pose[2]) @ OFFSET
        target = self.folder / "current.png"
        self.worker.stdin.write(json.dumps({"pose": [*location, pose[2]], "path": str(target)}) + "\n")
        self.worker.stdin.flush()
        self.wait_for("R36_CAMERA_DONE")
        rendered = cv2.imread(str(target), cv2.IMREAD_GRAYSCALE)
        if rendered is None:
            raise OSError("Blender did not produce a readable localization frame")
        return rendered

    def close(self):
        self.worker.stdin.close()
        self.worker.stdout.close()
        if self.worker.wait(timeout=20) != 0:
            raise RuntimeError("Blender camera worker failed")


def metric(errors):
    if not errors:
        return None
    return {"median_mm": float(np.median(errors)), "p95_mm": float(np.quantile(errors, .95)),
            "max_mm": float(max(errors))}


def rollout(firmware, camera, mode, seed, out):
    firmware.initialize()
    true = np.zeros(3)
    speed = np.zeros(3)
    count = 0
    blocked = None
    pending = []
    trace = []
    rejects = fixes = captures = 0
    fused_error, imu_error = [], []
    rng = random.Random(seed)
    recorded = False
    for tick in range(1, 3601):
        stamp = tick * 10
        estimate, valid = firmware.read(0, stamp)
        requested = np.zeros(3)
        if valid and blocked is None and count < len(TARGETS):
            target = TARGETS[count]
            err = np.array(target[:2]) - estimate[:2]
            d_yaw = angle_delta(target[2], estimate[2])
            if np.linalg.norm(err) < .012 and abs(d_yaw) < .030 and np.linalg.norm(speed) < .055:
                count += 1
            else:
                requested[:2] = err * min(2.2, .24 / max(1e-8, np.linalg.norm(err)))
                requested[2] = min(.70, max(-.70, d_yaw * 2.8))
        elif not valid and fixes and blocked is None:
            blocked = stamp

        delta = np.clip(requested - speed, (-.85 * DT, -.85 * DT, -2.4 * DT), (.85 * DT, .85 * DT, 2.4 * DT))
        updated = speed + delta
        old_yaw = true[2]
        true += (speed + updated) * .5 * DT
        body = rotation((old_yaw + true[2]) * .5).T @ (delta[:2] / DT)
        stationary = abs(updated[2]) < .0001 and np.linalg.norm(updated[:2]) < .0001 and not np.any(requested)
        yaw_rate = (updated[2] + speed[2]) * .5
        speed = updated
        sample = (body[0] + .011 + rng.gauss(0., .013),
                  body[1] - .007 + rng.gauss(0., .013), yaw_rate + .004 + rng.gauss(0., .002))
        gap = mode == "imu-gap" and 2400 <= stamp <= 2480
        if not gap:
            for channel in (0, 1):
                firmware.imu(channel, stamp, sample, stationary)

        if tick % 14 == 0:
            image = camera.render(true)
            if mode == "blackout" and stamp >= 2200:
                image.fill(0)
            fix = camera.observe(image)
            if fix is not None:
                if not recorded:
                    cv2.imwrite(str(out / f"{mode}-camera.png"), image)
                    recorded = True
                captures += 1
                if mode == "outlier" and captures % 7 == 0:
                    fix = (fix[0] + 1000, *fix[1:])
                if mode == "wrong-profile":
                    profile = 403
                else:
                    profile = 402
                frame = encode_field_pose(captures + 1, captures, profile, fix, 18)
                heapq.heappush(pending, (stamp + 30, frame))

        while pending and pending[0][0] <= stamp:
            _, frame = heapq.heappop(pending)
            if firmware.feed(0, stamp, frame):
                fixes += 1
            else:
                rejects += 1
        estimate, valid = firmware.read(0, stamp)
        inertial, _ = firmware.read(1, stamp)
        if fixes and valid:
            fused_error.append(float(1000 * np.linalg.norm(true[:2] - estimate[:2])))
            imu_error.append(float(1000 * np.linalg.norm(true[:2] - inertial[:2])))
        if tick % 10 == 0:
            trace.append({"ms": stamp, "true": true.tolist(), "inertial": inertial[:3].tolist(),
                          "fused": estimate[:3].tolist(), "valid": valid, "waypoints": count,
                          "speed_mps": float(np.linalg.norm(speed[:2]))})
        if (count == len(TARGETS) or blocked is not None) and np.linalg.norm(speed) < .002:
            break
    return {
        "mode": mode, "seed": seed, "captures": captures, "fixes": fixes, "ignored_or_rejected": rejects,
        "waypoints_reached": count, "halted_ms": blocked, "finished_ms": stamp,
        "returned": count == len(TARGETS) and float(np.linalg.norm(true[:2])) <= .030,
        "return_error_mm": float(1000 * np.linalg.norm(true[:2])),
        "final_velocity_mps": float(np.linalg.norm(speed[:2])),
        "fused": metric(fused_error), "inertial_only_same_motion": metric(imu_error), "trace": trace,
    }


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", required=True, type=Path)
    cli.add_argument("--blender", type=Path)
    args = cli.parse_args()
    args.out.mkdir(parents=True)
    cv2.setNumThreads(1)
    with TemporaryDirectory(prefix="r36-imu-") as temp:
        work = Path(temp)
        firmware = Firmware(work)
        modes = ("nominal",) if args.blender else ("nominal", "outlier", "blackout", "imu-gap", "wrong-profile")
        try:
            with (args.out / "camera.log").open("w", encoding="utf-8") as log:
                camera = BlenderCamera(args.blender, work / "camera", log) if args.blender else SceneCamera()
                try:
                    results = [rollout(firmware, camera, mode, 36, args.out) for mode in modes]
                finally:
                    if args.blender:
                        camera.close()
        finally:
            firmware.close()
    result = {r["mode"]: r for r in results}
    good = [result[mode] for mode in modes if mode in ("nominal", "outlier")]
    pass_gate = all(r["returned"] and r["fused"]["p95_mm"] < 30
                    and r["fused"]["p95_mm"] < r["inertial_only_same_motion"]["p95_mm"] for r in good)
    if not args.blender:
        pass_gate = (pass_gate and result["outlier"]["ignored_or_rejected"] >= 2
                     and all(result[m]["halted_ms"] and not result[m]["returned"]
                             and result[m]["final_velocity_mps"] < .002 for m in ("blackout", "imu-gap"))
                     and not result["wrong-profile"]["fixes"] and not result["wrong-profile"]["waypoints_reached"])
    backend = "Blender CPU AprilTag floor render" if args.blender else "Analytic AprilTag floor raster"
    write_json(args.out / "replay.json", {"status": "PASS" if pass_gate else "FAIL",
        "mode": backend + " + simulated 100 Hz IMU + production C estimator", "runs": result})
    for row in results:
        print(row["mode"], row["waypoints_reached"], row["returned"], row["halted_ms"],
              "P95", row["fused"] and row["fused"]["p95_mm"],
              row["inertial_only_same_motion"] and row["inertial_only_same_motion"]["p95_mm"])
    return 0 if pass_gate else 1


if __name__ == "__main__":
    sys.exit(main())
