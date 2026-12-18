# XY motion using Klipper's queued PWM and planner clock.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import bisect, math
from collections import deque

# Keep file lookahead short enough for a controlled feed hold. These are
# planner targets, not emergency stop timing guarantees.
FILE_SLICE = .100
# Keep a lead over motion_queuing's 700 ms background step generation.
# Otherwise the background flush can force a stop between slices.
FILE_AHEAD = .750
FILE_POLL = .025
FILE_STOPS = ('G54', 'G92', 'G92.1', 'M2', 'M30')

def file_slices(move):
    return max(1, int(math.ceil(move.min_move_t / FILE_SLICE)))

def file_points(pos, target, count):
    for i in range(1, count):
        point = list(pos)
        for axis in (0, 1):
            point[axis] += (target[axis] - pos[axis]) * i / count
        yield point
    yield target

# Limit queue growth on long ramps. Group complete PWM periods because
# loading a new software PWM setting restarts the pulse on the MCU.
def dynamic_updates(move, duration, cycle, feed, power, dynamic_duty):
    ramp = max(move.accel_t, move.decel_t)
    stride = int(math.ceil(max(.005, ramp / 64.) / cycle))
    refresh = int(.250 / cycle)
    count = int(duration / cycle)
    boundaries = (int(math.ceil(move.accel_t / cycle)),
                  int((move.accel_t + move.cruise_t) / cycle))
    # Integrate the planned velocity over each interval. The missing area
    # below cruise speed consists of the two triangular ramp portions.
    def distance(t):
        accel_left = max(0., move.accel_t - t)
        decel_done = max(0., t - move.accel_t - move.cruise_t)
        return (move.cruise_v * t - .5 * move.accel
                * (move.accel_t**2 - accel_left**2 + decel_done**2))
    index = 0
    while index < count:
        if index < boundaries[0]:
            limit = min(index + stride, boundaries[0])
        elif index < boundaries[1]:
            limit = boundaries[1]
        else:
            limit = index + stride
        limit = min(limit, count, index + refresh)
        start, end = index * cycle, limit * cycle
        speed = (distance(end) - distance(start)) / (end - start)
        yield start, dynamic_duty(power, speed / feed)
        index = limit
    # A fractional final period still starts with a full-width pulse.
    # Compensate only the moving interval, then shorten the pulse so the
    # minimum cannot extend its on-time beyond the remaining travel.
    start = count * cycle
    remaining = duration - start
    if remaining > 1.e-8:
        speed = (distance(duration) - distance(start)) / remaining
        yield start, dynamic_duty(power, speed / feed) * (remaining / cycle)

class LaserMotion:
    def __init__(self, laser, continuous):
        self.laser = laser
        self.printer = laser.printer
        self.pwm = laser.pwm
        self.planning = False
        self.continuous = continuous
        self.streaming = False
        self._pending_duties = deque()
        self.powered_until = 0.
        self.start = self.end = self.duty = 0.
        self.updates = []
        self.pausing = False
        self.paused_position = None
        self.partial_line = None
    @property
    def pending(self):
        return len(self._pending_duties)
    def clock(self, now):
        return self.pwm.mcu.estimated_print_time(now)
    def busy(self, now):
        return self.end > self.clock(now)
    def duty_at(self, clock):
        index = bisect.bisect_right(self.updates, (clock, float('inf')))
        return self.updates[index-1][1] if index else 0.
    def check_axes(self):
        th = self.printer.lookup_object('toolhead')
        kin = th.get_kinematics()
        now = self.laser.reactor.monotonic()
        axes = kin.get_status(now)['homed_axes']
        if 'x' not in axes or 'y' not in axes:
            raise self.laser.gcode.error("Home X and Y before laser motion")
        for name in ('input_shaper', 'dual_carriage'):
            if self.printer.lookup_object(name, None) is not None:
                raise self.laser.gcode.error(
                    "Laser motion incompatible with [%s]" % name)
        return th
    def begin(self):
        th = self.check_axes()
        self.laser.program.position = tuple(th.get_position()[:2])
    def check_resume(self):
        th = self.check_axes()
        if tuple(th.get_position()) != self.paused_position:
            raise self.laser.gcode.error("Toolhead moved during laser pause")
    def clear_pause(self):
        self.pausing = False
        self.paused_position = self.partial_line = None
    def drain(self):
        # Flush the remaining lookahead before waiting. Keep the SD worker
        # active until the final off event so cancellation still reaches us.
        th = self.printer.lookup_object('toolhead')
        self.planning = True
        try:
            th.get_last_move_time()
        finally:
            self.planning = False
        if self.pending:
            self.printer.invoke_shutdown("Missing laser timing callback")
            raise self.laser.gcode.error("Incomplete laser motion queue")
        reactor = self.laser.reactor
        now = reactor.monotonic()
        while self.streaming and self.busy(now):
            now = reactor.pause(now + FILE_POLL)
        self.streaming = False
    def _queue(self, th, target, feed, duty, dynamic):
        # Snapshot modal state now. Lookahead may resolve the move many
        # lines later, including from a background step flush.
        def planned(move, end):
            if not self.laser.motion_armed or self.printer.is_shutdown():
                return
            if not self.pending or self._pending_duties.popleft() != duty:
                self.printer.invoke_shutdown("Laser motion queue mismatch")
                raise self.laser.gcode.error("Unexpected laser timing callback")
            self._schedule(move, end, feed, duty, dynamic)
            self.laser.refresh_motion()
        if not self.streaming:
            th.dwell(0.)
            if (not self.laser.motion_armed or self.printer.is_shutdown()
                or self.pausing):
                return
            self.streaming = True
        self._pending_duties.append(duty)
        try:
            th.move(target, feed, timing_callback=planned)
        except self.laser.gcode.error:
            # Kinematics can reject the target before it enters lookahead.
            if not self.printer.is_shutdown():
                self._pending_duties.pop()
            raise
        self.printer.send_event('toolhead:manual_move')
    def _file_move(self, th, pos, target, feed, duty, dynamic):
        # Validate the entire destination before submitting any part of it.
        from toolhead import Move
        move = Move(th, pos, target, feed)
        # ToolHead.move ignores collapsed travel without a timing callback.
        if not move.move_d:
            return
        th.get_kinematics().check_move(move)
        count = file_slices(move)
        if count > 1 and duty:
            # Do not synthesize powered segments shorter than one step.
            if not self._enough_steps(th, pos, target, count):
                raise self.laser.gcode.error("Laser feed too low for pause")
        reactor = self.laser.reactor
        for point in file_points(pos, target, count):
            now = reactor.monotonic()
            while (not self.pausing and self.laser.motion_armed
                   and self.end > self.clock(now) + FILE_AHEAD):
                now = reactor.pause(now + FILE_POLL)
            if self.pausing or not self.laser.motion_armed:
                return
            self._queue(th, point, feed, duty, dynamic)
        if self.streaming and not self.continuous:
            self.drain()
    def _enough_steps(self, th, pos, target, count):
        return any(abs(s.calc_position_from_coord(target)
                       - s.calc_position_from_coord(pos))
                   >= count * s.get_step_dist()
                   for s in th.get_kinematics().get_steppers())
    def process(self, cmd):
        p = self.laser.program
        error = self.laser.gcode.error
        # If the background flush consumed the queue during a file read,
        # its final off event is committed. Start a new run after that stop.
        if self.streaming and (not self.pending or cmd in FILE_STOPS):
            self.drain()
            if not self.laser.motion_armed:
                return
        if cmd not in ('G0', 'G1'):
            return
        th = self.check_axes()
        pos = th.get_position()
        target = list(pos)
        for i in (0, 1):
            target[i] = p.position[i]
        if not p.last_move['duration'] or target == pos:
            return
        # The preview's mean power uses estimated timing. Start from the
        # unscaled S request and apply the actual planner limits once.
        duty = p.s / p.s_max if cmd == 'G1' and p.mode != 'off' else 0.
        if duty and not self._enough_steps(th, pos, target, 1):
            raise error("Powered move shorter than one step")
        # Bound the number of watchdog refreshes generated in one callback.
        if p.last_move['duration'] > 60.:
            raise error("Split laser moves longer than 60 seconds")
        self.planning = True
        try:
            if self.laser.source == 'file':
                self._file_move(th, pos, target, p.feed / 60., duty,
                                p.mode == 'dynamic')
                return
            # Prime a fresh queue, then flush just this one move. Read the
            # actual trapezoid after lookahead applies the kinematic limits.
            th.dwell(0.)
            if not self.laser.motion_armed or self.printer.is_shutdown():
                raise error("Laser planning interrupted")
            th.move(target, p.feed / 60.)
            move = th.lookahead.get_last()
            if move is None:
                self.printer.invoke_shutdown("Missing laser planner segment")
                raise error("Missing laser move in planner")
            times = []
            th.register_lookahead_callback(times.append)
            th.get_last_move_time()
            self.printer.send_event('toolhead:manual_move')
        finally:
            self.planning = False
        if not self.laser.motion_armed or self.printer.is_shutdown():
            raise error("Laser planning interrupted")
        if len(times) != 1:
            self.printer.invoke_shutdown("Missing laser timing callback")
            raise error("Missing laser timing callback")
        self._schedule(move, times[0], p.feed / 60., duty, p.mode == 'dynamic')
    def _schedule(self, move, end, feed, duty, dynamic):
        error = self.laser.gcode.error
        duration = move.accel_t + move.cruise_t + move.decel_t
        if not 0. < duration <= 60.:
            self.printer.invoke_shutdown("Invalid laser planner timing")
            raise error("Invalid planned laser move duration")
        start = end - duration
        now = self.laser.reactor.monotonic()
        if not self.streaming or self.end <= self.clock(now):
            self.start = start
            self.updates = []
        elif self.updates:
            # Retain only the current duty and future transitions.
            index = bisect.bisect_right(self.updates,
                                        (self.clock(now), float('inf')))
            if index > 1:
                del self.updates[:index-1]
        self.end = end
        self.duty = duty
        if duty:
            if start < self.clock(now + self.pwm.mcu.min_schedule_time()):
                self.duty = 0.
                self.printer.invoke_shutdown("Missed laser scheduling window")
                raise error("Too late to schedule laser PWM")
            try:
                if dynamic:
                    profile = dynamic_updates(
                        move, duration, self.pwm.cycle, feed, duty,
                        self.laser.program.dynamic_duty)
                    updates = [(start + t, v) for t, v in profile]
                elif self.updates and self.updates[-1][1] == duty:
                    updates = []
                else:
                    updates = [(start, duty)]
                # Queue off with the burn itself. A lazy flush can leave
                # the following travel in lookahead until a later callback.
                if not self.pending or not self._pending_duties[0]:
                    updates.append((end, 0.))
                self.powered_until = end
                for when, value in updates:
                    self.pwm.pin.set_pwm(when, value)
                self.updates.extend(updates)
            except Exception:
                self.printer.invoke_shutdown("Laser PWM scheduling failed")
                raise
    def stop(self):
        # A queued rising edge cannot be recalled with another set_pwm().
        # The last scheduled move can be travel while a burn is still live.
        powered = self.pending or (self.powered_until and
            self.powered_until > self.clock(self.laser.reactor.monotonic()))
        self._pending_duties.clear()
        self.powered_until = 0.
        self.streaming = False
        self.duty = self.start = self.end = 0.
        self.updates = []
        if powered and not self.printer.is_shutdown():
            self.printer.invoke_shutdown("Interrupted powered laser motion")
