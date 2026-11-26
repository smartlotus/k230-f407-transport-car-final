"""The kin rig: real C car core + ideal plant + synthetic radar peer + real K230 runtime.

One virtual clock drives everything. The car steps every 10 ms; the K230 run_loop
advances it through sleep_ms (20 ms per task-mode iteration, 5 ms while IDLE).
"""
import math

from app.config_gen import CONFIG_ID as ROOT_CONFIG_ID
from app.runtime import run_loop
from app.link.uart_adapter_optimized import UartAdapter
from host.tools.gen_config import load as _load_config

from .binding import CarHost, status as car_status
from .plant import Plant
from .radar_peer import RadarPeer

_CONFIG = _load_config()


def _leaf(*path):
    node = _CONFIG
    for key in path:
        node = node[key]
    return node["value"]


TASK = "521+231+125+312"
POINTS = ((0, 3184, 1502, 91), (2, 4120, 640, 77))
# Route initial poses from the field config (the pose the localizer initialises to).
ZONE_INITIAL = {z: tuple(_leaf("field", "start_zones", "zone%d_initial" % z)) for z in (1, 2)}
# Plant mechanics from the vehicle config; pulses_per_rev stays a host default while UNKNOWN.
WHEEL_RADIUS_MM = float(_leaf("vehicle", "wheels", "radius_mm"))
WHEEL_HALF_SPAN_MM = (float(_leaf("vehicle", "wheels", "track_mm")) +
                      float(_leaf("vehicle", "wheels", "wheelbase_mm"))) * 0.5
WHEEL_PULSES_PER_REV = _leaf("vehicle", "wheels", "pulses_per_rev") or 3200.0
WHEEL_SIGNS = tuple(_leaf("vehicle", "wheels", "sign"))

STEP_MS = 10
LOC_NAMES = ("INIT", "OK", "DEGRADED", "LOST")


class _Done(Exception):
    pass


class _Camera:
    close_errors = []

    def __init__(self, clock):
        self.clock = clock
        self.frames = {}
        self.age_ms = 30           # frame age the runtime will report (M2-4b)

    def start(self):
        pass

    def camera_for_mode(self, mode):
        return "CSI2" if mode == "QR" else "CSI1"

    def get_frame(self, camera_id):
        self.frames[camera_id] = self.frames.get(camera_id, 0) + 1
        return {"camera_id": camera_id, "frame_id": self.frames[camera_id],
                "timestamp_ms": self.clock[0] - self.age_ms}

    def close(self):
        pass


class _Features:
    camera_id = "ARM"

    def observe(self, frame):
        return POINTS, ()

    def close(self):
        pass


class _Detector:
    """ModelDetector port: canned observations, with the two vision fault injectors.

    M3-2: in QR mode the board is only visible when the car's true position is
    within +-site.qr_view_half_mm of the board's along-lane coordinate
    (site.qr_board_y_mm + site.qr_dy_mm at the node-1 scan point, whose lane
    runs along Y). Otherwise the row is a NOT_FOUND observation, the same
    shape vision_adapter produces for an absent code.
    """

    def __init__(self, fault, task=TASK, site=None, pose=None):
        self.fault = fault
        self.task = task
        self.site = dict(site or {})
        self.pose = pose          # callable() -> (x_mm, y_mm, yaw_deg) or None
        self.requested = set()

    def _qr_visible(self):
        if self.pose is None:
            return True
        _x, y, _yaw = self.pose()
        board_y = float(self.site.get("qr_board_y_mm",
                                      _leaf("site", "qr_board_y_mm"))) \
            + float(self.site.get("qr_dy_mm", 0.0))
        return abs(y - board_y) <= float(self.site.get("qr_view_half_mm", 70.0))

    def detect(self, mode, frame, target_id=None, station=None):
        self.requested.add((mode, station))
        row = {"status": "OK", "kind": mode, "camera_id": frame["camera_id"],
               "frame_id": frame["frame_id"], "timestamp_ms": frame["timestamp_ms"],
               "target_id": target_id, "stable": True, "is_simulated": False,
               "station": station, "target_pose_valid": False,
               "coord_frame": "NONE" if mode == "QR" else "IMAGE_PX",
               "u_px": None if mode == "QR" else 320.0,
               "v_px": None if mode == "QR" else 180.0,
               "raw_payload": self.task if mode == "QR" else None}
        if mode == "QR":
            if not self._qr_visible():
                row.update({"status": "NOT_FOUND", "reason": "QR_INVALID_OR_ABSENT",
                            "stable": False, "raw_payload": None})
        else:
            if self.fault == "wrong-vision":
                row["target_id"] = 1 if target_id != 1 else 2
            if self.fault == "simulated-vision":
                row["is_simulated"] = True
        return row


class _Transport:
    """K230 side of the vision UART: writes feed the car, reads drain its output."""

    def __init__(self, rig):
        self.rig = rig
        self.incoming = bytearray()

    def write(self, data):
        data = bytes(data)
        self.rig.k230_to_f407 += data
        self.rig.car.feed_vision(data)
        return len(data)

    def any(self):
        return len(self.incoming)

    def read(self, count):
        out = bytes(self.incoming[:count])
        del self.incoming[:count]
        return out

    def deinit(self):
        pass


class Rig:
    def __init__(self, fault="", zone=1, grids=None, radar_silent=False,
                 configure=None, config_id=None, wheel_radius_mm=None,
                 plant_kwargs=None, imu=None, start_offset=(0.0, 0.0, 0.0),
                 task=TASK, site=None, radar=None, wheel_bus=None):
        self.fault = fault
        self.clock = [0]
        self.car = CarHost()
        self.car.reset()
        self._wheel_bus = wheel_bus is not None
        if self._wheel_bus:
            # The bus reports encoder counts, not pulses_per_rev domain.
            if not self.car.configure("wheels.pulses_per_rev", 65536.0):
                raise ValueError("wheels.pulses_per_rev must be 65536 on the bus")
            if not self.car.configure("wheel_bus", 1):
                raise ValueError("wheel_bus rejected by Host_Configure")
            for key, value in wheel_bus.items():
                if not self.car.configure("zdt." + key, value):
                    raise ValueError("unknown wheel_bus option " + key)
        for key, value in (configure or {}).items():
            if not self.car.configure(key, value):
                raise ValueError("unknown configure key " + key)
        self.car.init()
        plant_params = dict(radius_mm=WHEEL_RADIUS_MM, half_span_mm=WHEEL_HALF_SPAN_MM,
                            pulses_per_rev=WHEEL_PULSES_PER_REV, signs=WHEEL_SIGNS)
        plant_params.update(plant_kwargs or {})
        if self._wheel_bus:
            plant_params["pulses_per_rev"] = 65536.0
        self.plant = Plant(**plant_params)
        self.plant.place_at_route_initial(ZONE_INITIAL.get(zone, ZONE_INITIAL[1]))
        if wheel_radius_mm is not None:
            self.plant.radius_mm = float(wheel_radius_mm)
        dx, dy, dyaw = (float(v) for v in start_offset)
        if dx or dy or dyaw:
            self.plant.x_mm += dx
            self.plant.y_mm += dy
            self.plant.yaw_rad = math.remainder(self.plant.yaw_rad + math.radians(dyaw),
                                                2.0 * math.pi)
        self.imu_model = imu
        self.peer = RadarPeer(grids=[3] if grids is None else grids,
                              silent=radar_silent, **(radar or {}))
        if fault in ("misaligned", "stale-projection", "stale-feedback", "limit",
                     "no-contact", "slip", "no-placement", "arm-stuck"):
            if not self.car.workcell_fault(fault):
                raise ValueError("unknown workcell fault " + fault)
        if fault == "stalled":
            self.plant.stalled = True
        self.buttons = {"start": 0, "estop": 0, "zone": zone}
        self.wheels_on = True
        self.imu_on = True
        self.rpm = [0.0, 0.0, 0.0, 0.0]
        self._rpm_written = False   # whether the Car_Step that produced self.rpm wrote wheels_set_rpm
        self._pending_ms = 0
        self.waypoints = 0
        self._prev_stage = 0
        self._prev_wp = 0
        self.trace = []
        self.truth_hist = []               # (now_ms, x_mm, y_mm, yaw_deg), ~2 s window
        self.k230_to_f407 = bytearray()   # V/A/K frames, K230 -> car
        self.f407_to_k230 = bytearray()   # C/M frames, car -> K230
        self.on_tick = None               # optional callback(rig, status)
        self.stop_when = None             # optional predicate(status) -> bool
        self.telemetry_sink = None        # optional callable(bytes) per Car_Step
        self.estop_at_transfer = 2 if fault == "link-loss" else None
        self._estop_done = False
        self._done = False
        self._term_at = None             # DONE/FAULT seen; keep stepping to flush M frames
        self.camera = _Camera(self.clock)
        self.site = dict(site or {})
        self.detector = _Detector(fault, task, self.site, self.plant.truth)
        self.features = _Features()
        self.transport = _Transport(self)
        uart = UartAdapter(dict(enabled=True, pins_verified=True, uart_id=2,
                                tx_pin=11, rx_pin=12, heartbeat_ms=1000),
                           transport=self.transport, clock_ms=lambda: self.clock[0])
        self.uart = uart
        self.k230_config = {"DEFAULT_MODE": "IDLE", "CONFIG_ID": config_id or ROOT_CONFIG_ID,
                            "LOOP_YIELD_MS": 20, "REPORT_INTERVAL_MS": 1000}
        self.emitted = []

    # -- virtual time ---------------------------------------------------------
    def _tick(self):
        self.clock[0] += STEP_MS
        now = self.clock[0]
        self.car.set_clock(now)
        st = self.car.status()
        if self.estop_at_transfer is not None and not self._estop_done \
                and st["transfer"] and st["transfer"][0] >= self.estop_at_transfer:
            self.buttons["estop"] = 1
            self._estop_done = True
        self.car.set_buttons(self.buttons["start"], self.buttons["estop"],
                             self.buttons["zone"])
        # The plant always steps on the last rpm command; wheels_on/imu_on only gate
        # whether the samples reach the car (encoder/IMU drop-out vs. stalled wheels).
        # With the wheel bus on, the plant integrates the model's actual motor
        # speed (wire sign convention -> command domain) and feedback reaches the
        # car only through bytes the driver parsed, so set_wheels/wheel_move are
        # bypassed here; dropouts are driven via zdt.silent_address.
        if self._wheel_bus:
            wire = self.car.bus_rpm() or [0.0] * 4
            rpm = [wire[i] * self.plant.signs[i] for i in range(4)]
        else:
            rpm = self.rpm
            move = self.car.wheel_move()
            if move is not None:
                self.plant.start_move(*move)
        pulses, yaw_rate = self.plant.step(rpm, STEP_MS / 1000.0, now,
                                           rpm_written=self._rpm_written
                                           and not self._wheel_bus)
        self.truth_hist.append((now,) + self.plant.truth())
        if len(self.truth_hist) > 240:
            del self.truth_hist[:len(self.truth_hist) - 240]
        if self.wheels_on and not self._wheel_bus:
            self.car.set_wheels(now, pulses, self.plant.move_id,
                                1 if self.plant.move_done else 0)
        if self.imu_on:
            imu_rate = yaw_rate
            if self.imu_model is not None:
                imu_rate = self.imu_model.sample(yaw_rate, st.get("round_id", 0) != 0)
            self.car.push_imu(now, 0.0, 0.0, imu_rate, 1 if self.plant.still() else 0)
        self.car.step()
        if self.telemetry_sink is not None:
            # Drain every step: an undrained FIFO makes the port refuse and
            # the record gains X frames that were not in the scenario. The
            # sink sees b"" on silent steps so per-step byte series stay aligned.
            self.telemetry_sink(self.car.take_telemetry())
        st = self.car.status()
        # Waypoints count every index gained inside a stage, however large the step.
        if st["stage"] == self._prev_stage and st["waypoint"] > self._prev_wp:
            self.waypoints += st["waypoint"] - self._prev_wp
        self._prev_stage, self._prev_wp = st["stage"], st["waypoint"]
        self.rpm, rpm_fresh = self.car.wheel_rpm()
        self._rpm_written = rpm_fresh
        self.trace.append((st["loc"], st["speed_limit_mm_s"],
                           max(abs(v) for v in self.rpm) if rpm_fresh else 0.0,
                           st["mission"], st["state"]))
        vision = self.car.take_vision()
        if vision:
            self.f407_to_k230 += vision
            self.transport.incoming += vision
        radar = self.car.take_radar()
        self.peer.feed(radar)
        answer = self.peer.poll(now)
        if answer:
            self.car.feed_radar(answer)
        if self.on_tick is not None:
            self.on_tick(self, st)
        if st["state"] in ("DONE", "FAULT"):
            if self._term_at is None:
                self._term_at = now
            elif now - self._term_at >= 600:
                self._done = True

    def advance(self, ms):
        self._pending_ms += ms
        while self._pending_ms >= STEP_MS and not self._done:
            self._pending_ms -= STEP_MS
            self._tick()

    # -- K230 runtime ---------------------------------------------------------
    def _exitpoint(self):
        if self._done or (self.stop_when is not None and self.stop_when(self.car.status())):
            raise _Done()

    def run(self, max_iterations=24000, display=None):
        try:
            run_loop(self.camera, self.detector, self.uart, self.k230_config,
                     clock_ms=lambda: self.clock[0], exitpoint=self._exitpoint,
                     sleep_ms=self.advance, emit=lambda event: self.emitted.append(event),
                     max_iterations=max_iterations, features=self.features,
                     display=display)
        except _Done:
            pass
        return self.car.status()

    # -- helpers --------------------------------------------------------------
    def status(self):
        return self.car.status()

    def counts(self):
        return self.car.workcell_counts()

    def set_button(self, name, value):
        self.buttons[name] = 1 if value else 0

    def press_start(self, value=True):
        self.set_button("start", value)

    def truth(self):
        return self.plant.truth()


def fault_tuple(status, counts):
    """(mission_fault, grip_fault, may_hold, picks, places) from a final status."""
    mission_fault = {"LINK": 0, "POSE": 1, "TIMEOUT": 2, "TOOL": 3, "INVENTORY": 4}.get(
        status["mission_fault"] or "-", 0)
    grip_fault = {"TIMEOUT": 1, "INTERLOCK": 2, "UNEXPECTED_LOAD": 3,
                  "NO_CONTACT": 4, "LOAD_LOST": 5}.get(status["grip_fault"], 0)
    return (mission_fault, grip_fault, int(status["may_hold"]), counts[0], counts[1])


def buffer_expected(task=TASK):
    """First-batch colors ordered by buffer slot, as the frozen mission assigns them."""
    colors = [int(task[i]) for i in (0, 1, 2)]
    slots = [int(task[i]) for i in (4, 5, 6)]
    out = [0, 0, 0]
    for color, slot in zip(colors, slots):
        out[slot - 1] = color
    return out
