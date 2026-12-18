# Host-only interpreter for laser previews. Never dispatch input to Klipper.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, re

WORD = re.compile(r'([A-Z])\s*([+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+))')
COMMENT = re.compile(r'\([^()]*\)')
PARAMS = {'M3': 'S', 'M4': 'S', 'M5': '', 'M2': '', 'M30': '',
          'G0': 'XYFS', 'G1': 'XYFS', 'G90': '', 'G91': '', 'G92': 'XY',
          'G54': '', 'G92.1': '',
          'G17': '', 'G21': '', 'G94': '', 'S': 'S', 'F': 'F'}

def parse_line(line, error):
    # Parse the original text so duplicate words and malformed numbers
    # cannot disappear during conversion to Klipper's parameter dictionary.
    line = COMMENT.sub(' ', line.split(';', 1)[0]).strip().upper()
    cmd = None
    params = {}
    while line:
        match = WORD.match(line)
        if match is None:
            raise error("Malformed laser G-code: %s" % line[:80])
        key, raw = match.groups()
        line = line[match.end():].lstrip()
        if cmd is None:
            if key == 'G' and raw == '92.1':
                cmd = 'G92.1'
                continue
            if key in ('G', 'M') and raw.isdigit():
                cmd = key + (raw.lstrip('0') or '0')
                if cmd not in PARAMS:
                    raise error("Unsupported laser command %s" % cmd)
                continue
            cmd = key
        if key not in PARAMS.get(cmd, '') or key in params:
            raise error("Unexpected or duplicate %s in %s" % (key, cmd))
        value = float(raw)
        if not abs(value) < float('inf'):
            raise error("Invalid laser G-code number")
        params[key] = value
    return cmd, params

class LaserProgram:
    def __init__(self, config, error):
        self.error = error
        self.s_max = config.getfloat('s_max', 1000.)
        self.min_effective_pwm = config.getfloat('min_effective_pwm', .10)
        if not 0. <= self.min_effective_pwm <= 1.:
            raise config.error("Expected 0 <= min_effective_pwm <= 1")
        self.min_pwm_strategy = config.getchoice(
            'min_pwm_strategy', ['clamp', 'linear'], 'linear')
        printer = config.getsection('printer')
        self.velocity = printer.getfloat('max_velocity', 300.)
        self.accel = printer.getfloat('max_accel', 2000.)
        if not 0. < self.s_max < float('inf'):
            raise config.error("s_max must be positive and finite")
        self.g54_origin = (0., 0.)
        self.reset()
    def reset(self):
        # Keep endpoints in machine space, including during a paused move.
        self.work_origin = self.g92_offset = (0., 0.)
        self.absolute = True
        self.position = (0., 0.)
        self.feed = 1500.
        self.mode = 'off'
        self.s = self.duration = 0.
        self.moves = 0
        self.last_move = None
        self.ended = False
    def process(self, line):
        cmd, params = parse_line(line, self.error)
        if cmd is None:
            return None
        if self.ended:
            raise self.error("Command after laser program end")
        if 'S' in params:
            if not 0. <= params['S'] <= self.s_max:
                raise self.error("Expected 0 <= S <= %g" % self.s_max)
            self.s = params['S']
        if 'F' in params:
            if params['F'] / 60. <= 0.:
                raise self.error("Laser feed rate must be positive")
            self.feed = params['F']
        if cmd in ('M3', 'M4'):
            self.mode = 'constant' if cmd == 'M3' else 'dynamic'
        elif cmd in ('M5', 'M2', 'M30'):
            self.mode = 'off'
            self.s = 0.
            self.ended = cmd != 'M5'
        elif cmd in ('G90', 'G91'):
            self.absolute = cmd == 'G90'
        elif cmd == 'G54':
            self.work_origin = self.g54_origin
        elif cmd == 'G92.1':
            self.g92_offset = (0., 0.)
        elif cmd == 'G92':
            if not params:
                raise self.error("Expected X or Y on G92")
            offset = list(self.g92_offset)
            for i, axis in enumerate('XY'):
                if axis in params:
                    offset[i] = (self.position[i] - self.work_origin[i]
                                 - params[axis])
                    if not abs(offset[i]) < float('inf'):
                        raise self.error("Invalid laser coordinate offset")
            self.g92_offset = tuple(offset)
        elif cmd in ('G0', 'G1'):
            self._move(cmd, params)
        return cmd
    def dynamic_duty(self, power, ratio):
        if ratio <= 0. or not power:
            return 0.
        if ratio >= 1.:
            return power
        minimum = min(power, self.min_effective_pwm)
        if self.min_pwm_strategy == 'linear':
            return minimum + (power - minimum) * ratio
        return max(minimum, power * ratio)
    def _mean_dynamic_duty(self, power, peak_speed, mean_speed, duration):
        feed = self.feed / 60.
        if self.min_pwm_strategy == 'linear':
            return self.dynamic_duty(power, mean_speed / feed)
        # Clamping the mean speed would miss the extra duty on both ramps.
        # Each ramp adds a triangle up to the time it crosses the floor.
        minimum = min(power, self.min_effective_pwm)
        peak = power * (peak_speed / feed)
        if peak <= minimum:
            return minimum
        crossing = (peak_speed / self.accel) * (minimum / peak)
        return power * (mean_speed / feed) + minimum * (crossing / duration)
    def _move(self, cmd, params):
        target = list(self.position)
        for i, axis in enumerate('XY'):
            if axis in params:
                base = (self.work_origin[i] + self.g92_offset[i]
                        if self.absolute else self.position[i])
                target[i] = base + params[axis]
        distance = math.hypot(target[0] - self.position[0],
                              target[1] - self.position[1])
        # Independent rest-to-rest trapezoid (triangle for short moves).
        # This is an estimate, with no junction blending or MCU timing.
        speed = min(self.velocity, self.feed / 60.,
                    math.sqrt(distance * self.accel))
        duration = 0.
        if distance:
            if not speed:
                raise self.error("Invalid laser preview speed")
            duration = distance / speed + speed / self.accel
            if not 0. < duration + self.duration < float('inf'):
                raise self.error("Invalid laser preview duration")
        mean_speed = distance / duration if duration else 0.
        power = 0.
        if cmd == 'G1' and distance and self.mode != 'off':
            power = self.s / self.s_max
            if self.mode == 'dynamic':
                power = self._mean_dynamic_duty(power, speed, mean_speed,
                                                duration)
        self.position = tuple(target)
        self.moves += int(bool(distance))
        self.duration += duration
        self.last_move = {'command': cmd, 'position': self.position,
                          'duration': duration, 'speed': mean_speed,
                          'power': power, 'mode': self.mode}
    def current_speed(self, remaining):
        if not self.last_move or remaining <= 0.:
            return 0.
        elapsed = self.last_move['duration'] - remaining
        return max(0., min(self.velocity, self.feed / 60.,
                           self.accel * min(elapsed, remaining)))
