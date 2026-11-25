"""Gyro model for the kin rig: bias, residual bias, scale and white noise.

bias_dps is present from power-up and the localizer can learn it while
stationary; residual_bias_dps only appears once the run has started
(`started`), modelling drift the stillness learner cannot remove. Angles are
handled in rad/s at the port; the dps parameters are degrees per second.
"""
import math


class ImuModel:
    def __init__(self, rng, bias_dps=0.0, residual_bias_dps=0.0, scale=1.0,
                 noise_dps=0.0):
        self.rng = rng
        self.bias = math.radians(float(bias_dps))
        self.residual = math.radians(float(residual_bias_dps))
        self.scale = float(scale)
        self.noise = math.radians(float(noise_dps))

    def sample(self, true_rate_rad_s, started):
        out = float(true_rate_rad_s) * self.scale + self.bias
        if started:
            out += self.residual
        if self.noise:
            out += self.rng.gauss(0.0, self.noise)
        return out
