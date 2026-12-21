#!/usr/bin/env python3
"""Hexapod gait styles (Strategy pattern).

A GaitStyle is one parameter set of the tripod gait in trajectory_handler: step time, half stride,
foot lift and body height. GaitStyleSelector holds the active style and a pending request; the gait
loop calls `apply_pending()` only at a gait-cycle boundary (tau == 0), so a style never changes in
the middle of a step. `normal` is the behaviour the gait had before styles existed (same numbers).

The selector is pure Python (no rospy) so it can be unit tested; trajectory_handler wires it to the
`/gait_style` std_msgs/String topic.
"""
from math import pi


class GaitStyle(object):
    """One gait parameter set. Lengths in mm, times in s, speeds in m/s."""

    def __init__(self, name, step_time, stride_half_mm, z_raise_mm, body_dz_mm=0.,
                 turn_half_rad=pi / 20, nominal_speed=None, swing_profile='sine', lift_share=0.25):
        if step_time <= 0 or stride_half_mm <= 0 or z_raise_mm < 0:
            raise ValueError('bad gait style %s' % name)
        if swing_profile not in ('sine', 'box') or not 0. < lift_share < 0.5:
            raise ValueError('bad swing profile for %s' % name)
        self.swing_profile = swing_profile           # 'sine': lift and move together | 'box': up, across, down
        self.lift_share = float(lift_share)          # 'box': share of the step spent going up (and down)
        self.name = name
        self.step_time = float(step_time)            # one tripod support phase
        self.stride_half_mm = float(stride_half_mm)  # stance foot travels 2 x this per step at full command
        self.z_raise_mm = float(z_raise_mm)          # swing foot apex above the stance height
        self.body_dz_mm = float(body_dz_mm)          # body raised (+) / lowered (-) w.r.t. normal
        self.turn_half_rad = float(turn_half_rad)
        # speed the measurement harness commands for this style (<= max_linear_mps)
        self.nominal_speed = min(nominal_speed, self.max_linear_mps) if nominal_speed else self.max_linear_mps

    @property
    def max_linear_mps(self):
        return 2 * self.stride_half_mm / (1000. * self.step_time)

    @property
    def max_yaw_rad_s(self):
        return 2 * self.turn_half_rad / self.step_time

    def speed_fractions(self, vx, vy, wz):
        """Body command (m/s, m/s, rad/s) -> fractions of this style's full stride (x, y, yaw),
        scaled down together if the command exceeds what the style can do."""
        fx = vx / self.max_linear_mps
        fy = vy / self.max_linear_mps
        fw = wz / self.max_yaw_rad_s
        scale = max(1., (fx * fx + fy * fy) ** 0.5 + abs(fw))
        return fx / scale, fy / scale, fw / scale

    # short keys accepted on /gait_style for tuning, e.g. "careful lift=80 profile=box"
    KEYS = {'T': 'step_time', 'stride': 'stride_half_mm', 'lift': 'z_raise_mm', 'dz': 'body_dz_mm',
            'v': 'nominal_speed', 'profile': 'swing_profile', 'share': 'lift_share'}

    def with_changes(self, **changes):
        """A copy with some parameters changed (keys: constructor names or KEYS); same name."""
        kw = dict(step_time=self.step_time, stride_half_mm=self.stride_half_mm, z_raise_mm=self.z_raise_mm,
                  body_dz_mm=self.body_dz_mm, turn_half_rad=self.turn_half_rad, nominal_speed=self.nominal_speed,
                  swing_profile=self.swing_profile, lift_share=self.lift_share)
        for k, v in changes.items():
            k = self.KEYS.get(k, k)
            if k not in kw:
                raise ValueError('unknown gait parameter %s' % k)
            kw[k] = v if k == 'swing_profile' else float(v)
        if 'nominal_speed' not in changes and 'v' not in changes:
            kw['nominal_speed'] = None if self.nominal_speed >= self.max_linear_mps - 1e-12 else self.nominal_speed
        return GaitStyle(self.name, **kw)

    def __repr__(self):
        return ('GaitStyle(%s: T=%.2fs stride=+-%.0fmm lift=%.0fmm (%s) dz=%+.0fmm vmax=%.3fm/s v=%.3fm/s)'
                % (self.name, self.step_time, self.stride_half_mm, self.z_raise_mm, self.swing_profile,
                   self.body_dz_mm, self.max_linear_mps, self.nominal_speed))


# normal = the gait before styles (kinematic_laws GAIT_STEP_TIME 1.0, STRIDE_HALF_MM 30, Z_STEP_RAISE 30)
STYLES = {
    'fast':    GaitStyle('fast',    step_time=0.6, stride_half_mm=33., z_raise_mm=25., nominal_speed=0.10),
    'normal':  GaitStyle('normal',  step_time=1.0, stride_half_mm=30., z_raise_mm=30., nominal_speed=0.05),
    'steady':  GaitStyle('steady',  step_time=1.2, stride_half_mm=25., z_raise_mm=45., nominal_speed=0.04),
    'careful': GaitStyle('careful', step_time=1.6, stride_half_mm=20., z_raise_mm=60., body_dz_mm=15.,
                         nominal_speed=0.025),
}
STYLE_ORDER = ['fast', 'normal', 'steady', 'careful']


class GaitStyleSelector(object):
    """Active style + pending request; the switch happens only when the gait calls apply_pending()."""

    def __init__(self, styles=None, initial='normal'):
        self.styles = dict(styles or STYLES)
        self.active = self.styles[initial]
        self.pending = None

    def request(self, text):
        """Ask for a style by name, optionally with parameter changes ("careful lift=80 profile=box").
        Returns False (and changes nothing) for an unknown name or a bad parameter."""
        words = text.strip().split()
        if not words or words[0].lower() not in self.styles:
            return False
        style = self.styles[words[0].lower()]
        if len(words) > 1:
            try:
                style = style.with_changes(**dict(w.split('=', 1) for w in words[1:]))
            except ValueError:
                return False
        self.pending = None if style is self.active else style
        return True

    def apply_pending(self):
        """Call at a gait-cycle boundary. Returns the new style if it changed, else None."""
        if self.pending is None:
            return None
        self.active, self.pending = self.pending, None
        return self.active
