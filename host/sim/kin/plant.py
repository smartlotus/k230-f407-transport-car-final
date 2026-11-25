"""Mecanum plant for the kin rig with nominal actuator dynamics.

Wheel order and motor-sign convention match firmware/core/motion/mecanum.c:
front-left, front-right, rear-left, rear-right; body +X right, +Y forward,
yaw counter-clockwise. One 10 ms step per call.

Dynamics (all configurable, defaults are the "nominal" values):
- wheel rpm commands reach the wheels after `command_delay_ms`;
- actual wheel rpm slews toward the command at `rpm_slew_per_s`;
- command rpm is rounded to `rpm_quantum` rpm first (the ZDT speed frame carries
  integer rpm; 1.0 models that, 0 disables quantization);
- a relative move (Host_WheelMove) runs each wheel proportionally at up to
  `move_rpm`, synchronised so all wheels finish together, then reports
  move_done through the wheel sample;
- contract (ports.h): while a relative move is active the core writes no rpm;
  a step flagged rpm_written aborts the move at once — remaining pulses are
  dropped and the move reports not-done.
"""
import math

TWO_PI = 2.0 * math.pi


class Plant:
    def __init__(self, radius_mm=34.0, half_span_mm=221.0, pulses_per_rev=3200.0,
                 signs=(1, -1, 1, -1), command_delay_ms=20.0, rpm_slew_per_s=3000.0,
                 move_rpm=30.0, rpm_quantum=1.0,
                 radius_scale=(1.0, 1.0, 1.0, 1.0), half_span_scale=1.0,
                 forward_eff=1.0, lateral_eff=1.0, yaw_eff=1.0):
        self.radius_mm = float(radius_mm)
        self.half_span_mm = float(half_span_mm)
        self.pulses_per_rev = float(pulses_per_rev)
        self.signs = tuple(signs)
        self.command_delay_ms = float(command_delay_ms)
        self.rpm_slew_per_s = float(rpm_slew_per_s)
        self.move_rpm = float(move_rpm)
        self.rpm_quantum = float(rpm_quantum)
        self.radius_scale = tuple(float(v) for v in radius_scale)
        if len(self.radius_scale) != 4:
            raise ValueError("radius_scale needs four wheel factors")
        self.half_span_scale = float(half_span_scale)
        self.forward_eff = float(forward_eff)
        self.lateral_eff = float(lateral_eff)
        self.yaw_eff = float(yaw_eff)
        self.x_mm = 0.0
        self.y_mm = 0.0
        self.yaw_rad = 0.0
        self.pulse_acc = [0.0, 0.0, 0.0, 0.0]
        self.stalled = False
        self._last_rpm = [0.0, 0.0, 0.0, 0.0]
        self._cmd_log = []            # (enqueue_ms, rpm[4])
        self._actual_rpm = [0.0] * 4
        self._now_ms = 0.0
        self.move_remaining = None
        self.move_id = 0
        self.move_done = False
        self.move_active = False

    def reset_pose(self, x_mm, y_mm, yaw_deg):
        self.x_mm, self.y_mm = float(x_mm), float(y_mm)
        self.yaw_rad = math.radians(float(yaw_deg))

    def place_at_route_initial(self, initial):
        self.reset_pose(initial[0], initial[1], initial[2])

    def start_move(self, pulses, move_id):
        """Accept a relative pulse move; wheels run proportionally until done."""
        self.move_remaining = [float(p) for p in pulses]
        self.move_id = int(move_id)
        self.move_done = False
        self.move_active = any(abs(p) > 0.0 for p in self.move_remaining)

    def _effective_command(self):
        cutoff = self._now_ms - self.command_delay_ms
        cmd = [0.0] * 4
        for ts, rpm in self._cmd_log:
            if ts <= cutoff:
                cmd = rpm
            else:
                break
        self._cmd_log = [(t, r) for t, r in self._cmd_log if t > cutoff - 5000.0]
        return cmd

    def _slew(self, target, dt):
        step = self.rpm_slew_per_s * dt
        for i in range(4):
            d = target[i] - self._actual_rpm[i]
            self._actual_rpm[i] += max(-step, min(step, d))
        return list(self._actual_rpm)

    def _move_rpm(self, dt):
        """Proportional wheel rpm for the active relative move; integrates pulses."""
        rem = self.move_remaining
        peak = max(abs(r) for r in rem)
        if peak <= 0.0:
            self.move_active = False
            self.move_done = True
            return [0.0] * 4
        out = []
        for r in rem:
            speed = self.move_rpm * abs(r) / peak if r else 0.0
            out.append(math.copysign(speed, r))
        for i in range(4):
            travelled = out[i] / 60.0 * self.pulses_per_rev * dt
            rem[i] = 0.0 if abs(travelled) >= abs(rem[i]) else rem[i] - travelled
        if all(abs(r) < 0.5 for r in rem):
            self.move_active = False
            self.move_done = True
        return out

    def _quantize(self, rpm):
        """Round command rpm to the frame resolution (half away from zero, like Zdt_EncodeSpeed)."""
        q = self.rpm_quantum
        return [math.copysign(math.floor(abs(v) / q + 0.5) * q, v) for v in rpm]

    def step(self, rpm, dt=0.01, now_ms=None, rpm_written=False):
        """Advance one step; returns (pulses, yaw_rate).

        rpm_written marks that the core called wheels_set_rpm for this command:
        an active relative move is aborted (not done) and the rpm path takes over.
        """
        self._now_ms = float(now_ms) if now_ms is not None else self._now_ms + dt * 1000.0
        cmd = self._quantize(rpm) if self.rpm_quantum else list(rpm)
        self._cmd_log.append((self._now_ms, cmd))
        if self.move_active and rpm_written:
            self.move_active = False
            self.move_done = False
        if self.stalled:
            return self.report(), 0.0
        wheel_rpm = self._slew(self._effective_command(), dt)
        if self.move_active:
            wheel_rpm = self._move_rpm(dt)
        self._last_rpm = list(wheel_rpm)
        # Rolling speed of each wheel in mm/s (motor sign applied). The true
        # rolling radius and span carry their own error factors; pulses stay
        # rev-based and unaffected.
        wheels = [self.signs[i] * wheel_rpm[i] * TWO_PI * self.radius_mm
                  * self.radius_scale[i] / 60.0 for i in range(4)]
        forward = sum(wheels) / 4.0
        left = (-wheels[0] + wheels[1] + wheels[2] - wheels[3]) / 4.0
        yaw_rate = (-wheels[0] + wheels[1] - wheels[2] + wheels[3]) / \
            (4.0 * self.half_span_mm * self.half_span_scale)
        # Body-frame displacement this step, integrated at the midpoint heading.
        dx_b = -left * dt * self.lateral_eff
        dy_b = forward * dt * self.forward_eff
        yaw_step = yaw_rate * self.yaw_eff * dt
        mid = self.yaw_rad + 0.5 * yaw_step
        c, s = math.cos(mid), math.sin(mid)
        self.x_mm += c * dx_b - s * dy_b
        self.y_mm += s * dx_b + c * dy_b
        self.yaw_rad = math.remainder(self.yaw_rad + yaw_step, TWO_PI)
        for i in range(4):
            self.pulse_acc[i] += wheel_rpm[i] / 60.0 * self.pulses_per_rev * dt
        return self.report(), yaw_rate * self.yaw_eff

    def report(self):
        """Cumulative motor pulses, rounded for the wire."""
        return [int(round(v)) for v in self.pulse_acc]

    def truth(self):
        return self.x_mm, self.y_mm, math.degrees(self.yaw_rad)

    def still(self, rate_limit=0.01, rpm_limit=1.0):
        return all(abs(r) < rpm_limit for r in self._last_rpm)
