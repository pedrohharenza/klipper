# Plan a laser file without dispatching commands or touching the live queue.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
from . import laser_motion


class FileEstimate:
    def __init__(self, th, continuous):
        import toolhead
        # Move only needs these planner settings for XY motion.
        self.max_velocity = th.max_velocity
        self.max_accel = th.max_accel
        self.junction_deviation = th.junction_deviation
        self.mcr_pseudo_accel = th.mcr_pseudo_accel
        self.extra_axes = ()
        self.continuous = continuous
        self.position = tuple(th.get_position()[:2]) + (0., 0.)
        self.queue = toolhead.LookAheadQueue()
        self.seconds = self.run_time = 0.
        self.runs = 0

    def _flush(self, lazy):
        for move in self.queue.flush(lazy):
            self.run_time += move.accel_t + move.cruise_t + move.decel_t

    def drain(self):
        if not self.run_time:
            return
        self._flush(False)
        # The file worker checks for completion at FILE_POLL intervals.
        poll = laser_motion.FILE_POLL
        self.seconds += math.ceil(self.run_time / poll - 1.e-9) * poll
        self.run_time = 0.

    def process(self, cmd, program):
        import toolhead
        if cmd in laser_motion.FILE_STOPS:
            self.drain()
        if cmd not in ('G0', 'G1'):
            return
        start = self.position
        end = program.position + (0., 0.)
        speed = program.feed / 60.
        move = toolhead.Move(self, start, end, speed)
        if not move.move_d:
            return
        if program.last_move['duration'] > 60.:
            raise program.error("Split laser moves longer than 60 seconds")
        if not self.run_time:
            self.runs += 1
            self.run_time = toolhead.BUFFER_TIME_START
            self.queue.set_flush_time(toolhead.BUFFER_TIME_HIGH)
        count = laser_motion.file_slices(move)
        for point in laser_motion.file_points(start, end, count):
            if count > 1:
                move = toolhead.Move(self, self.position, point, speed)
            if not move.move_d:
                continue
            if self.queue.add_move(move):
                self._flush(True)
            self.position = move.end_pos
        if not self.continuous:
            self.drain()
