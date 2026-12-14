# Single-segment XY motion using Klipper's queued PWM and planner clock.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

class LaserMotion:
    def __init__(self, laser):
        self.laser = laser
        self.printer = laser.printer
        self.pwm = laser.pwm
        self.planning = False
        self.start = self.end = self.duty = 0.
        self.offset = (0., 0.)
    def clock(self, now):
        return self.pwm.mcu.estimated_print_time(now)
    def busy(self, now):
        return self.end > self.clock(now)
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
        self.offset = (0., 0.)
        self.laser.program.position = tuple(th.get_position()[:2])
    def process(self, cmd):
        p = self.laser.program
        error = self.laser.gcode.error
        if cmd == 'M4':
            raise error("M4 is only available in simulation")
        if cmd == 'G92':
            pos = self.check_axes().get_position()
            self.offset = tuple(pos[i] - p.position[i] for i in (0, 1))
        if cmd not in ('G0', 'G1'):
            return
        th = self.check_axes()
        pos = th.get_position()
        target = list(pos)
        for i in (0, 1):
            target[i] = p.position[i] + self.offset[i]
        if not p.last_move['duration'] or target == pos:
            return
        duty = p.last_move['power']
        if duty:
            # A nonzero geometric move may still round to zero steps.
            steppers = th.get_kinematics().get_steppers()
            if not any(abs(s.calc_position_from_coord(target)
                           - s.calc_position_from_coord(pos))
                       >= s.get_step_dist() for s in steppers):
                raise error("Powered move shorter than one step")
        # Bound the number of watchdog refreshes generated in one callback.
        if p.last_move['duration'] > 60.:
            raise error("Split laser moves longer than 60 seconds")
        self.planning = True
        try:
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
        duration = move.accel_t + move.cruise_t + move.decel_t
        if len(times) != 1 or not 0. < duration <= 60.:
            self.printer.invoke_shutdown("Invalid laser planner timing")
            raise error("Invalid planned laser move duration")
        self.end = times[0]
        self.start = self.end - duration
        self.duty = duty
        if duty:
            now = self.laser.reactor.monotonic()
            if self.start < self.clock(now + self.pwm.mcu.min_schedule_time()):
                self.duty = 0.
                self.printer.invoke_shutdown("Missed laser scheduling window")
                raise error("Too late to schedule laser PWM")
            try:
                self.pwm.pin.set_pwm(self.start, duty)
                self.pwm.pin.set_pwm(self.end, 0.)
            except Exception:
                self.printer.invoke_shutdown("Laser PWM scheduling failed")
                raise
    def stop(self):
        # A queued rising edge cannot be recalled with another set_pwm().
        powered = self.duty and self.busy(self.laser.reactor.monotonic())
        self.duty = self.start = self.end = 0.
        if powered and not self.printer.is_shutdown():
            self.printer.invoke_shutdown("Interrupted powered laser motion")
