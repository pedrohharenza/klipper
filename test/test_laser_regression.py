# Integrated virtual SD, lookahead, queued PWM and heartbeat regressions.
import os
import time
import tracemalloc
from unittest.mock import patch

from test_laser_motion import MotionFixture
from test_machine_mode_switching import gcode
from extras import pwm_tool


class LaserJobTest(MotionFixture):
    laser_options = ('continuous_motion: True\ninterlock_pin: PA1\n'
                     's_max: 255\n')
    job = ('; integrated job\nG21\nG90\nG92 X0 Y0\nG0 X5 Y5\n'
           'M3 S51\nG1 X15 F600\nG1 Y15\nM5\nG0 X20\n'
           'M4 S204\nG1 Y5 F1200\nG1 X5\nM5\nM2')

    def setUp(self):
        super().setUp()
        self.output = self.queued_pin()
        self.guard = self.laser.watchdog
        self.laser._interlock_changed(100., True)
        self.guard.timer = object()
        self.next_tick = self.reactor.NEVER
        self.now = self.reactor.monotonic()
        self.reactor.monotonic = lambda: self.now
        self.reactor.pause = self.advance_job
        self.reactor.update_timer = self.update
        self.reactor.register_async_callback = lambda cb: cb(self.now)
        self.reply_limit = None
        self.beats = 0
        self.guard.command.send = self.heartbeat

    def heartbeat(self, params):
        self.beats += 1
        if self.reply_limit is None or self.beats <= self.reply_limit:
            self.guard._response({'clock': params[1]})

    def update(self, timer, when):
        if timer is self.guard.timer:
            self.next_tick = when

    def advance_job(self, when):
        # A single planner pause may span multiple heartbeat intervals.
        while self.next_tick <= when and self.next_tick < self.reactor.NEVER:
            self.now = max(self.now, self.next_tick)
            self.next_tick = self.guard._tick(self.now)
        self.now = max(self.now, when)
        return self.now

    def events(self):
        return [(call.args[2][2], call.args[2][3]) for call in
                self.output._syncemitter_queue_msg.call_args_list]

    def check_complete(self):
        self.assertEqual(self.sd.print_stats.state, 'complete')
        self.assertEqual(self.sd.progress(), 1.)
        self.assertIsNone(self.sd.current_file)
        self.assertFalse(self.sd.is_active())
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.laser.state, 'idle')
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.guard.status(), 'idle')
        self.assertEqual(self.next_tick, self.reactor.NEVER)
        self.assertEqual(self.laser.motion.pending, 0)
        self.assertEqual(self.laser.motion.updates, [])
        self.assertTrue(self.th.lookahead.is_empty())
        self.assertEqual(self.output._last_value, 0)
        self.printer.invoke_shutdown.assert_not_called()

    def test_preview_then_motion_then_printer(self):
        self.run_file(self.job, 'LASER_ARM')
        self.check_complete()
        self.assertEqual(self.beats, 0)
        self.assertFalse(self.events())
        self.th.trapq_append.assert_not_called()
        self.run_file(self.job)
        self.check_complete()
        self.assertGreater(self.beats, 30)
        self.assertEqual(self.th.get_position(), [15., 25., 3., 0.])
        moves = self.file_spans((10, 20), (15, 25), (25, 25), (25, 35),
                                (30, 35), (30, 25))
        events = self.events()
        self.assertEqual(events[0], (round(moves[1][0] * 1.e6), 200))
        self.assertEqual(max(v for t, v in events), 800)
        stops = [t for t, v in events if not v]
        self.assertEqual(stops, [round(moves[i][1] * 1.e6) for i in (2, 5)])
        for (t, v), (later, _) in zip(events, events[1:]):
            self.assertLess(t, later)
            if v:
                self.assertLessEqual(later - t, 500000)
        self.run_cmd('PRINTER_MODE')
        self.assertEqual(self.mode.pending_mode, 'printer')
        self.boot()
        self.assertEqual(self.mode.mode, 'printer')
        self.assertIsNone(self.objects['laser'].watchdog)
        self.assertNotIn('M4', self.gc.ready_gcode_handlers)
        self.assertIsNone(self.objects['virtual_sdcard'].preview)
        self.objects['pins'].setup_pin('pwm', 'PC0')
        self.run_cmd('G1 X10 E2 F600')
        self.th.move.assert_called_once_with([10., 0., 0., 2.], 10.)
        self.run_cmd('LASER_MODE')
        with patch.object(pwm_tool, 'MCU_queued_pwm'):
            self.boot()
        laser = self.objects['laser']
        self.assertEqual(laser.state, 'idle')
        self.assertEqual(laser.interlock, 'unknown')
        self.assertEqual(laser.watchdog.status(), 'idle')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('LASER_ARM MOTION=1')

    def test_repeated_jobs_clear_modal_state(self):
        self.run_file('G91\nM4 S255\nG1 X10 F1200')
        self.check_complete()
        events = self.events()
        beats = self.beats
        self.run_file('G1 X35 F600\nM3\nG1 X40')
        self.check_complete()
        self.assertEqual(self.events(), events)
        self.assertEqual(self.th.get_position()[0], 40.)
        self.assertGreater(self.beats, beats)

    def test_file_error_then_recovery(self):
        with self.assertRaisesRegex(gcode.CommandError, 'preflight line 4'):
            self.run_file('M3 S51\nG1 X12\nM5\nG1 X13 E1\nM3 S255\nG1 X40')
        self.assertEqual(self.laser.state, 'idle')
        self.assertEqual(self.th.get_position()[0], 10.)
        self.assertFalse(self.events())
        self.assertEqual(self.guard.status(), 'idle')
        self.printer.invoke_shutdown.assert_not_called()
        self.run_file('M3 S102\nG1 X14')
        self.check_complete()
        self.assertEqual(self.events()[-2][1], 400)

    def test_reply_loss_after_successful_renewals(self):
        self.reply_limit = 3
        self.run_file('M4 S150\nG1 X40 F600\nG1 X50\nM5\nG0 X70')
        self.assertEqual(self.beats, 4)
        self.assertEqual(self.sd.print_stats.state, 'error')
        self.assertEqual(self.laser.fault, 'Laser heartbeat response timeout')
        self.assertEqual(self.guard.status(), 'idle')
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.motion.pending, 0)
        self.assertNotEqual(self.th.get_position()[0], 70.)
        self.printer.invoke_shutdown.assert_called_once()

    def test_split_line_and_unterminated_eof(self):
        # Split the S word at the SD reader's 8192 character boundary.
        prefix = ';' + 'a' * 8185 + '\nM3 S1'
        self.assertEqual(len(prefix), 8192)
        self.run_file(prefix + '02\nG1 X12 F600')
        self.check_complete()
        self.assertEqual([v for t, v in self.events()], [400, 0])

    def test_read_failure_with_buffered_motion(self):
        prefix = 'M3 S102\nG91\nF600\n' + 'G1 X1\n' * 40
        path = self.path.with_name('broken.gcode')
        path.write_text(prefix + 'G1 X100\n')
        self.run_cmd('LASER_ARM MOTION=1\n'
                     'SDCARD_PRINT_FILE FILENAME=broken.gcode')
        with patch.object(self.sd.current_file, 'read',
                          side_effect=[prefix, OSError('read failure')]):
            with self.assertLogs(level='ERROR'):
                self.sd.work_handler(self.now)
        self.assertTrue(self.events())
        self.assertEqual(self.th.get_position()[0], 50.)
        self.assertEqual(self.sd.print_stats.state, 'error')
        self.assertEqual(self.laser.state, 'fault')
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.motion.pending, 0)
        self.assertEqual(self.guard.status(), 'idle')
        self.printer.invoke_shutdown.assert_called_once()

    def test_continuous_hatch_returns_across_flushes(self):
        # Each row has one burn and one unpowered return. Span multiple
        # lookahead flushes and verify every transition on the MCU clock.
        rows = 80
        self.run_file('G91\n' + ('M4 S0\nG1 X0.5 F600 S204\nM5\n'
                                 'G1 X-0.5 Y0.05 F900 S0\n') * rows)
        self.check_complete()
        moves = [call.args for call in self.th.trapq_append.call_args_list]
        self.assertEqual(len(moves), 2 * rows)
        events = self.events()
        # A tiny final M4 pulse can also round to zero on this simulated
        # MCU. Check the explicit off edge at each travel boundary.
        off = {clock for clock, duty in events if not duty}
        for travel in moves[1::2]:
            self.assertIn(round(travel[1] * 1.e6), off)
        starts = [t for i, (t, duty) in enumerate(events)
                  if duty and (not i or not events[i-1][1])]
        self.assertEqual(starts, [round(m[1] * 1.e6) for m in moves[::2]])
        self.assertTrue(all(a[0] < b[0] for a, b in zip(events, events[1:])))
        self.assertTrue(all(m[11] > 0. for m in moves[1:]))

    def test_large_raster(self):
        # Alternate direction and power every row. Stream observations
        # instead of retaining a mock call history for every step and pulse.
        rows = int(os.getenv('KLIPPER_LASER_ROWS', '32'))
        self.assertGreaterEqual(rows, 32)
        path = self.path.with_name('raster.gcode')
        with path.open('w', newline='\n') as f:
            f.write('G91\nM4 S204\nF1200\n')
            for row in range(rows):
                direction = '-' if row % 2 else ''
                for column in range(128):
                    s = 102 if (column + row) % 2 else 204
                    f.write('G1 X%s0.125 S%d\n' % (direction, s))
                f.write('G1 Y0.125\n' if row % 2 == 0 else 'G1 Y-0.125\n')

        self.printer.is_shutdown = lambda: self.printer.invoke_shutdown.called
        self.printer.send_event = self.printer.send_event.side_effect
        self.printer.get_reactor = lambda: self.reactor
        self.gc.get_mutex().test = lambda: False
        for mcu in (self.mcu, self.guard.mcu):
            mcu.estimated_print_time = lambda t: t
            mcu.print_time_to_clock = lambda t: round(t * 1.e6)
            mcu.clock_to_print_time = lambda c: c / 1.e6
            mcu.min_schedule_time = lambda: .1
        self.th.motion_queuing.note_mcu_movequeue_activity = (
            lambda *a, **kw: None)
        for i, stepper in enumerate(self.th.kin.get_steppers()):
            stepper.calc_position_from_coord = lambda p, i=i: p[i]
            stepper.get_step_dist = lambda: .01
        counters = dict(moves=0, events=0, stops=0, pending=0, updates=0)
        last = [0, 0]

        def record_move(*args):
            counters['moves'] += 1
            motion = self.laser.motion
            for key, n in [('pending', motion.pending),
                           ('updates', len(motion.updates))]:
                counters[key] = max(counters[key], n)

        def record_output(emitter, clock, data, length):
            prev, power = last
            self.assertGreater(clock, prev)
            if power:
                self.assertLessEqual(clock - prev, 500000)
            self.assertTrue(0 <= data[3] <= 800)
            counters['events'] += 1
            counters['stops'] += int(data[3] == 0)
            last[:] = clock, data[3]

        self.th.trapq_append = record_move
        self.output._syncemitter_queue_msg = record_output
        profile = 'KLIPPER_LASER_ROWS' in os.environ
        if profile and not tracemalloc.is_tracing():
            tracemalloc.start()
            self.addCleanup(tracemalloc.stop)
        started = time.perf_counter()
        self.run_cmd('LASER_ARM MOTION=1\n'
                     'SDCARD_PRINT_FILE FILENAME=raster.gcode')
        self.sd.work_handler(self.now)
        elapsed = time.perf_counter() - started
        if profile:
            peak = tracemalloc.get_traced_memory()[1]
            print('Laser regression %s, %.3fs, %.2f MiB peak Python memory'
                  % (counters, elapsed, peak / 2**20))
        self.check_complete()
        self.assertEqual(counters['moves'], rows * 129)
        self.assertGreaterEqual(counters['events'], counters['moves'])
        self.assertEqual(counters['stops'], 1)
        self.assertLess(counters['pending'], 256)
        self.assertLess(counters['updates'], 1024)
        self.assertGreater(self.beats, rows * 7)
        self.assertEqual(last[1], 0)
        self.assertGreaterEqual(self.now * 1.e6, last[0])
        self.assertEqual(self.sd.file_position, path.stat().st_size)
