# Exercise synchronized XY moves through the real Python lookahead queue.
import sys
from unittest.mock import Mock, patch
from test_machine_mode import toolhead, cartesian, extruder
from test_machine_mode_switching import ModeFixture, configfile, gcode
from extras import pwm_tool


class MotionFixture(ModeFixture):
    laser_options = ''

    def setUp(self):
        super().setUp()
        # Reuse the planner imported without the Linux serial driver.
        planner = patch.dict(sys.modules, {'toolhead': toolhead})
        planner.start()
        self.addCleanup(planner.stop)
        self.data = self.path.read_text().replace(
            'mode: printer', 'mode: laser\nshared_fan_pin: PC0')
        self.data += ('[pause_resume]\n[virtual_sdcard]\npath: %s\n'
                      '[laser]\nenable_pwm: True\nenable_motion_sync: True\n'
                      % self.path.parent)
        self.path.write_text(self.data + self.laser_options)
        with patch.object(pwm_tool, 'MCU_queued_pwm') as driver:
            self.boot()
        self.pin = driver.return_value
        self.pin.get_mcu.return_value.estimated_print_time.side_effect = (
            lambda t: t)
        self.pin.get_mcu.return_value.min_schedule_time.return_value = .1
        self.laser = self.objects['laser']
        self.sd = self.objects['virtual_sdcard']
        self.addCleanup(self.close_file)
        self.reactor = self.printer.get_reactor()
        self.reactor.NEVER, self.reactor.NOW = 1.e16, 0.
        self.reactor.monotonic.return_value = 100.
        self.reactor.pause.side_effect = self.advance
        self.gc.get_mutex().test.return_value = False
        self.printer.invoke_shutdown.side_effect = self.shutdown
        th = self.objects['toolhead'] = self.th = toolhead.ToolHead.__new__(
            toolhead.ToolHead)
        th.printer, th.reactor, th.mcu = self.printer, self.reactor, self.mcu
        th.commanded_pos = [10., 20., 3., 0.]
        th.kin = cartesian.CartKinematics.__new__(cartesian.CartKinematics)
        th.kin.limits = [(0., 200.), (0., 200.), (1., -1.)]
        th.kin.axes_min = th.kin.axes_max = None
        steppers = [Mock(), Mock()]
        for i, stepper in enumerate(steppers):
            stepper.get_step_dist.return_value = .01
            stepper.calc_position_from_coord.side_effect = lambda p, i=i: p[i]
        th.kin.get_steppers = lambda: steppers
        th.extra_axes = [extruder.DummyExtruder(self.printer)]
        th.can_pause = True
        th.max_velocity, th.max_accel = 50., 500.
        th.mcr_pseudo_accel, th.junction_deviation = 250., .01
        th.lookahead = toolhead.LookAheadQueue()
        th.motion_queuing = Mock()
        th.motion_queuing.calc_step_gen_restart.return_value = 0.
        th.trapq, th.trapq_append = Mock(), Mock()
        th.special_queuing_state = 'NeedPrime'
        th.print_time, th.priming_timer = 0., None
        self.objects['gcode_move'].position_with_transform = th.get_position

    def shutdown(self, reason):
        self.printer.is_shutdown.return_value = True
        self.printer.send_event('klippy:shutdown')
        self.printer.send_event('klippy:analyze_shutdown', reason, {})

    def advance(self, when):
        now = max(self.reactor.monotonic(), when)
        self.reactor.monotonic.return_value = now
        return now

    def close_file(self):
        if self.sd.current_file:
            self.sd.current_file.close()

    def run_file(self, lines, arm='LASER_ARM MOTION=1'):
        self.path.with_name('xy.gcode').write_text(lines)
        self.run_cmd(arm + '\nSDCARD_PRINT_FILE FILENAME=xy.gcode')
        self.sd.work_handler(100.)

    def file_spans(self, *starts):
        # Group planner slices by the original G-code waypoints. There
        # must be no stop or timing gap within an uninterrupted line.
        moves = [c.args for c in self.th.trapq_append.call_args_list]
        groups = []
        for move in moves:
            if len(groups) < len(starts) and move[5:7] == starts[len(groups)]:
                groups.append([])
            else:
                self.assertAlmostEqual(move[1], sum(groups[-1][-1][1:5]))
                self.assertGreater(move[11], 0.)
            groups[-1].append(move)
        self.assertEqual(len(groups), len(starts))
        return [(g[0][1], sum(g[-1][1:5]), g[0][11]) for g in groups]

    def queued_pin(self):
        # Run the real queued driver with a simulated sync emitter.
        pin = pwm_tool.MCU_queued_pwm.__new__(pwm_tool.MCU_queued_pwm)
        pin._mcu = self.mcu
        self.mcu.print_time_to_clock.side_effect = lambda t: round(t * 1.e6)
        self.mcu.clock_to_print_time.side_effect = lambda c: c / 1.e6
        pin._duration_ticks = 500000
        pin._pwm_max, pin._invert = 1000, False
        pin._last_clock = pin._last_value = pin._default_value = 0
        pin._set_cmd_tag, pin._oid = 1, 2
        pin._syncemitter, pin._syncemitter_queue_msg = Mock(), Mock()
        pin._motion_queuing = self.th.motion_queuing
        self.laser.pwm.pin = pin
        return pin


class EstimateTest(MotionFixture):
    def estimate(self, lines):
        self.path.with_name('xy.gcode').write_text(lines)
        self.run_cmd('LASER_ESTIMATE FILENAME=xy.gcode')
        return self.laser.get_status(100.)['file_estimate']

    def test_disarmed_estimate_preserves_state(self):
        self.laser.program.g54_origin = (10., 20.)
        result = self.estimate('G54\nG0 X0 Y0\nM4 S0\nG1 X0.34 F900 S200\n'
                               'G0 X0 Y0.05 S0\nM5\n')
        self.assertEqual(result['filename'], 'xy.gcode')
        self.assertEqual(result['moves'], 2)
        self.assertEqual(result['queue_starts'], 2)
        self.assertAlmostEqual(result['seconds'], .65)
        self.assertEqual(self.th.get_position(), [10., 20., 3., 0.])
        self.assertTrue(self.th.lookahead.is_empty())
        self.assertEqual(self.laser.program.moves, 0)
        self.assertEqual(self.laser.state, 'idle')
        self.assertIsNone(self.sd.current_file)
        self.assertIsNone(self.sd.work_timer)
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_hatch_estimate_matches_file(self):
        lines = 'G91\nM4 S0\n' + (
            'G1 X0.34 F900 S200\nG1 X-0.34 Y0.05 F900 S0\n' * 60)
        result = self.estimate(lines)
        self.assertEqual(result['queue_starts'], 120)
        self.run_file(lines)
        self.assertEqual(self.laser.file_estimate, result)
        self.assertAlmostEqual(result['seconds'],
                               self.reactor.monotonic() - 100., delta=.026)

    def test_continuous_estimate_matches_file(self):
        self.laser.motion.continuous = True
        lines = ('G91\nM4 S0\nG1 X10 F1200 S200\nG1 Y2 S100\n'
                 'G92 X0\n' + 'G1 X0.34 F900 S200\nG0 X-0.34 Y0.05 S0\n'
                 * 60 + 'M5\n')
        result = self.estimate(lines)
        self.assertEqual(result['queue_starts'], 2)
        self.run_file(lines)
        self.assertEqual(self.laser.file_estimate, result)
        self.assertAlmostEqual(result['seconds'],
                               self.reactor.monotonic() - 100., delta=.051)

    def test_limits_and_invalid_files(self):
        lines = 'G91\nG0 X10 F6000'
        fast = self.estimate(lines)
        self.th.max_velocity = 5.
        self.assertGreater(self.estimate(lines)['seconds'], fast['seconds'])
        for invalid in ('M112', 'G0 Y201'):
            with self.assertRaisesRegex(gcode.CommandError, 'line 2'):
                self.estimate('G90\n' + invalid)
            self.assertIsNone(self.laser.file_estimate)
        for name in ('../xy.gcode', 'missing.gcode', self.path.name):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_ESTIMATE FILENAME=' + name)
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()


class AimWithoutInterlockTest(MotionFixture):
    laser_options = 'enable_aim: True\n'

    def test_stationary_pulse(self):
        self.run_cmd('LASER_ARM MOTION=1\nLASER_AIM PERCENT=0.5 MOTION=1')
        self.assertEqual(self.laser.interlock, 'unconfigured')
        sends = self.laser.pwm.output_cmd.send.call_args_list
        self.assertEqual([c.args[0] for c in sends],
                         [[7, 100100000, 5], [7, 100350000, 0]])
        self.th.trapq_append.assert_not_called()


class AimTest(MotionFixture):
    laser_options = 'enable_aim: True\ninterlock_pin: PA1\n'

    def setUp(self):
        super().setUp()
        self.laser._interlock_changed(100., True)

    def test_preview_timeout(self):
        self.run_cmd('LASER_ARM\nLASER_AIM PERCENT=0.25 MOTION=0')
        self.reactor.update_timer.assert_called_with(self.laser.timer, 105.)
        self.assertEqual(self.laser.get_status(100.)['simulated_power'], .0025)
        self.laser.pwm.output_cmd.send.assert_not_called()
        self.laser._expire(105.)
        self.assertEqual(self.laser.state, 'idle')
        self.assertEqual(self.laser.power, 0.)

    def test_ordered_edges_and_release(self):
        self.run_cmd('LASER_ARM MOTION=1\nLASER_AIM PERCENT=0.5 MOTION=1')
        pwm = self.laser.pwm
        self.assertEqual([c.args[0] for c in pwm.output_cmd.send.call_args_list],
                         [[7, 100100000, 5], [7, 100350000, 0]])
        self.assertEqual(self.laser.get_status(100.)['requested_power'], .005)
        self.th.trapq_append.assert_not_called()
        self.run_cmd('LASER_OFF')
        pwm.cancel_cmd.send.assert_called_once()
        self.assertEqual(self.laser.state, 'stopping')
        pwm._ack(1)
        self.assertEqual(self.laser.state, 'idle')

    def test_pwm_timeout_without_release(self):
        self.run_cmd('LASER_ARM MOTION=1\nLASER_AIM PERCENT=0.25 MOTION=1')
        self.reactor.update_timer.assert_called_with(self.laser.timer, 100.35)
        self.laser._expire(100.35)
        self.laser.pwm.cancel_cmd.send.assert_called_once()
        self.laser.pwm._ack(1)
        self.assertEqual(self.laser.pwm.duty, 0.)
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('LASER_AIM PERCENT=0.25 MOTION=1')

    def test_interlock_loss_during_pwm(self):
        self.run_cmd('LASER_ARM MOTION=1\nLASER_AIM PERCENT=0.25 MOTION=1')
        self.laser._interlock_changed(100.15, False)
        self.laser.pwm.cancel_cmd.send.assert_called_once()
        self.assertTrue(self.printer.is_shutdown())
        self.assertEqual(self.laser.state, 'fault')

    def test_preview_arm_cannot_authorize_pwm(self):
        self.run_cmd('LASER_ARM')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('LASER_AIM PERCENT=0.25 MOTION=1')
        self.laser.pwm.output_cmd.send.assert_not_called()

    def test_no_jog_while_aiming(self):
        self.run_cmd('LASER_ARM\nLASER_AIM PERCENT=0.25 MOTION=0')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('G1 X40 F1000')
        self.th.trapq_append.assert_not_called()

    def test_invalid_power(self):
        for power in (0.1, 1, 2):
            self.run_cmd('LASER_ARM MOTION=1')
            with self.assertRaisesRegex(gcode.CommandError, 'Expected PERCENT'):
                self.run_cmd('LASER_AIM PERCENT=%s MOTION=1' % power)
        self.laser.pwm.output_cmd.send.assert_not_called()


class MotionTest(MotionFixture):
    def test_aim_disabled_by_default(self):
        self.run_cmd('LASER_ARM MOTION=1')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('LASER_AIM PERCENT=0.25 MOTION=1')

    def test_actual_planner_timing(self):
        self.run_cmd('LASER_ARM MOTION=1\nM3 S500')
        self.pin.set_pwm.assert_not_called()
        self.run_cmd('G1 X20 F6000 S250')
        args = self.th.trapq_append.call_args.args
        start = args[1]
        end = start + sum(args[2:5])
        self.assertAlmostEqual(start, 100.25)
        self.assertAlmostEqual(end, 100.55)
        on, off = self.pin.set_pwm.call_args_list
        self.assertAlmostEqual(on.args[0], start)
        self.assertEqual(on.args[1], .25)
        self.assertAlmostEqual(off.args[0], end)
        self.assertEqual(off.args[1], 0.)
        for when, duty in [(100., 0.), (100.3, .25), (101., 0.)]:
            status = self.laser.get_status(when)
            self.assertEqual(status['pwm_duty'], duty)
            self.assertFalse(status['simulation'])
        self.advance(101.)
        self.run_cmd('M5')
        self.printer.invoke_shutdown.assert_not_called()
        self.assertEqual(self.laser.state, 'idle')

    def test_work_origin_in_motion_file(self):
        self.th.kin.axes_min = (0., 0.)
        self.th.kin.axes_max = (200., 200.)
        self.run_cmd('LASER_SET_G54 X=40 Y=30')
        self.run_file('G54\nG0 X10 Y5\nG92 X0\nG1 X3\nG92.1\nG1 X3')
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.th.get_position(), [43., 35., 3., 0.])
        self.assertEqual(self.laser.program.moves, 3)

    def test_file_modal_power_and_travel(self):
        self.run_file('G92 X0 Y0\nM3 S400\nG0 X5\nG1 X5\nG91\n'
                      'G1 Y10 F600\nS0\nG1 X5\nM5\nG1 Y5 S900')
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.th.get_position(), [20., 35., 3., 0.])
        self.assertEqual(self.objects['gcode_move'].last_position,
                         self.th.get_position())
        spans = self.file_spans((10., 20.), (15., 20.), (15., 30.), (20., 30.))
        on, off = self.pin.set_pwm.call_args_list
        self.assertAlmostEqual(on.args[0], spans[1][0])
        self.assertEqual(on.args[1], .4)
        self.assertAlmostEqual(off.args[0], spans[1][1])
        self.assertEqual(off.args[1], 0.)
        self.assertFalse(self.laser.motion_armed)
        self.printer.invoke_shutdown.assert_not_called()

    def test_default_still_dry(self):
        self.run_file('M3 S500\nG1 X20 F600\nM4 S100\nG1 X30', 'LASER_ARM')
        self.assertEqual(self.laser.file_state, 'complete')
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()
        with self.assertRaisesRegex(gcode.CommandError, 'Stationary'):
            self.run_cmd('LASER_ARM PWM=1')

    def test_unhomed_or_invalid_config(self):
        self.th.kin.limits[0] = (1., -1.)
        with self.assertRaisesRegex(gcode.CommandError, 'Home X and Y'):
            self.run_cmd('LASER_ARM MOTION=1')
        self.path.write_text(self.data.replace('enable_pwm: True', ''))
        with self.assertRaisesRegex(configfile.error, 'enable_pwm'):
            self.boot()

    def test_invalid_motion(self):
        for line in ('G1 X300', 'G1 X10.001', 'M4 S1001', 'G1 Z0', 'G1 E1',
                     'G1 Y30 F1'):
            self.run_cmd('LASER_ARM MOTION=1\nM3 S500')
            with self.assertRaises(gcode.CommandError, msg=line):
                self.run_cmd(line)
            self.assertEqual(self.laser.state, 'fault')
            self.advance(self.reactor.monotonic() + 1.)
            self.run_cmd('RESET_MACHINE_FAULT')
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_dynamic_speed_limit_and_status(self):
        self.run_cmd('LASER_ARM MOTION=1\nM04 S800')
        self.pin.set_pwm.assert_not_called()
        self.run_cmd('G1 X20 F6000')
        events = [c.args for c in self.pin.set_pwm.call_args_list]
        start = self.th.trapq_append.call_args.args[1]
        self.assertAlmostEqual(events[0][0], start)
        self.assertAlmostEqual(events[-1][0], start + .3)
        self.assertEqual(events[-1][1], 0.)
        # The planner limits 100 mm/s to 50 mm/s. Linear duty at cruise
        # is .05 + (.8 - .05) * .5. The first interval averages 1.25 mm/s.
        self.assertAlmostEqual(max(v for t, v in events), .425)
        area = 0.
        for (t, value), (next_t, _) in zip(events, events[1:]):
            self.assertGreater(next_t, t)
            area += (next_t - t) * value
            status = self.laser.get_status((t + next_t) / 2.)
            self.assertEqual(status['pwm_duty'], value)
            self.assertEqual(status['power_mode'], 'dynamic')
            self.assertEqual(status['simulated_power'], 0.)
        self.assertAlmostEqual(area, .05 * .3 + .75 * 10. / 100.)
        for t, duty in ((-.1, 0.), (.002, .059375), (.15, .425),
                        (.298, .059375), (.31, 0.)):
            self.assertAlmostEqual(self.laser.get_status(start+t)['pwm_duty'],
                                   duty)

    def test_dynamic_file_switches(self):
        self.run_file('M4 S500\nG0 X15\nG1 X15\nG1 X20 S0\nS800\n'
                      'G1 X30 F600\nM5\nG1 X40 S900\nM3 S200\nG1 X50')
        self.assertEqual(self.laser.file_state, 'complete')
        moves = self.file_spans(*[(x, 20.) for x in (10, 15, 20, 30, 40)])
        events = [c.args for c in self.pin.set_pwm.call_args_list]
        self.assertAlmostEqual(events[0][0], moves[2][0])
        self.assertAlmostEqual(max(v for t, v in events), .8)
        self.assertAlmostEqual(events[-3][0], moves[2][1])
        self.assertEqual(events[-3][1], 0.)
        self.assertAlmostEqual(events[-2][0], moves[4][0])
        self.assertEqual(events[-2][1], .2)
        self.assertEqual(events[-1][1], 0.)

    def test_dynamic_shorter_than_cycle(self):
        self.laser.pwm.cycle = .025
        self.run_cmd('LASER_ARM MOTION=1\nM4 S500\nG1 X10.02 F600')
        on, off = self.pin.set_pwm.call_args_list
        elapsed = off.args[0] - on.args[0]
        self.assertLess(elapsed, .025)
        self.assertAlmostEqual(on.args[1] * .025,
                               .05 * elapsed + .45 * .02 / 10.)
        self.assertEqual(off.args[1], 0.)

    def test_zero_minimum_triangular_profile(self):
        self.laser.program.min_effective_pwm = 0.
        # Disable minimum cruise distance. This move never reaches its
        # requested feed and ends part way through the final PWM period.
        self.th.mcr_pseudo_accel = self.th.max_accel
        self.run_cmd('LASER_ARM MOTION=1\nM4 S600\nG1 X11 F3000')
        args = self.th.trapq_append.call_args.args
        self.assertAlmostEqual(args[3], 0.)
        events = [c.args for c in self.pin.set_pwm.call_args_list]
        self.assertAlmostEqual(events[-1][0], sum(args[1:5]))
        self.assertEqual(events[-1][1], 0.)
        self.assertLess(max(v for t, v in events), .6)
        cycle = self.laser.pwm.cycle
        self.assertLess(events[-1][0] - events[-2][0], cycle)
        area = sum(value * max(cycle, end - start)
                   for (start, value), (end, _) in zip(events, events[1:]))
        self.assertAlmostEqual(area, .6 / 50.)

    def test_dynamic_interrupt(self):
        self.run_cmd('LASER_ARM MOTION=1\nM4 S500\nG1 X20 F6000')
        self.advance(100.3)
        self.laser._interlock_changed(100.3, False)
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.state, 'fault')
        self.assertEqual(self.laser.get_status(100.3)['pwm_duty'], 0.)

    def test_mid_move_stop(self):
        self.run_cmd('LASER_ARM MOTION=1\nM3 S500\nG1 X20\nM5')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.state, 'fault')
        self.assertFalse(self.laser.motion_armed)

    def test_cancel_before_start(self):
        self.run_cmd('LASER_ARM MOTION=1\nM3 S400\nG1 Y30\nCANCEL_PRINT')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.state, 'fault')

    def test_pause_during_travel_keeps_file(self):
        def interrupt(when):
            if self.laser.motion.end:
                self.printer.send_event('pause_resume:pause')
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S400\nG0 X25\nG1 X35')
        self.assertEqual(self.laser.file_state, 'paused')
        self.assertTrue(10. < self.th.get_position()[0] <= 25.)
        self.pin.set_pwm.assert_not_called()
        self.reactor.pause.side_effect = self.advance
        self.run_cmd('LASER_ARM MOTION=1\nM24')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.th.get_position()[0], 35.)
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.laser.program.moves, 2)
        self.printer.invoke_shutdown.assert_not_called()

    def queued_events(self, program):
        pin = self.queued_pin()
        self.run_file(program)
        return [call.args[2] for call in
                pin._syncemitter_queue_msg.call_args_list]

    def test_dynamic_watchdog_refresh(self):
        events = self.queued_events('M4 S300\nG1 X30 F600')
        self.assertEqual(events[0][2], 100250000)
        self.assertEqual(events[-1][2], 102270000)
        self.assertEqual(events[-1][3], 0)
        self.assertEqual(max(e[3] for e in events), 300)
        self.assertLess(events[0][3], 300)
        self.assertLess(events[-2][3], 300)
        for prev, cur in zip(events, events[1:]):
            self.assertGreater(cur[2], prev[2])
            self.assertLessEqual(cur[2] - prev[2], 500000)

    def test_queued_watchdog_refresh(self):
        events = self.queued_events('M3 S300\nG1 X30 F600')
        self.assertEqual([e[3] for e in events], [300] * 5 + [0])
        self.assertEqual(events[0][2], 100250000)
        self.assertEqual(events[-1][2], 102270000)
        for prev, cur in zip(events, events[1:]):
            self.assertLessEqual(cur[2] - prev[2], 500000)

    def test_interlock_interrupts_file(self):
        def interrupt(when):
            if self.laser.motion.duty:
                self.laser._interlock_changed(when, False)
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S500\nG1 X20\nG1 X30')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.file_state, 'error')
        self.assertTrue(10. < self.th.get_position()[0] <= 20.)

    def test_queue_failure(self):
        self.pin.set_pwm.side_effect = [None, IOError('lost connection')]
        self.run_file('M3 S250\nG1 X20\nG1 X30')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.state, 'fault')
        self.assertTrue(10. < self.th.get_position()[0] <= 20.)

    def test_missed_schedule(self):
        self.th.trapq_append.side_effect = lambda *args: self.advance(100.2)
        self.run_file('M3 S250\nG1 X20\nG1 X30')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.state, 'fault')
        self.pin.set_pwm.assert_not_called()

    def test_continuous_config(self):
        self.assertFalse(self.laser.get_status(100.)['continuous_motion'])
        data = self.data + 'continuous_motion: True\n'
        self.path.write_text(data)
        with patch.object(pwm_tool, 'MCU_queued_pwm'):
            self.boot()
        self.assertTrue(self.objects['laser'].get_status(100.)[
            'continuous_motion'])
        self.path.write_text(data.replace('enable_motion_sync: True', ''))
        with self.assertRaisesRegex(configfile.error, 'enable_motion_sync'):
            self.boot()

    def test_continuous_straight_and_corner(self):
        self.laser.motion.continuous = True
        self.run_file('M3 S300\nG1 X15 F1200\nG1 X20\nG1 Y25')
        self.assertEqual(self.laser.file_state, 'complete')
        a, b, c = self.file_spans((10., 20.), (15., 20.), (20., 20.))
        self.assertAlmostEqual(a[1], b[0])
        self.assertAlmostEqual(b[1], c[0])
        self.assertAlmostEqual(b[2], 20.)
        self.assertGreater(c[2], 0.)
        self.assertLess(c[2], 20.)
        on, off = self.pin.set_pwm.call_args_list
        self.assertAlmostEqual(on.args[0], a[0])
        self.assertEqual(on.args[1], .3)
        self.assertAlmostEqual(off.args[0], c[1])
        self.assertEqual(off.args[1], 0.)
        self.assertGreaterEqual(self.reactor.monotonic(), off.args[0])
        self.printer.invoke_shutdown.assert_not_called()

    def test_continuous_modal_power(self):
        self.laser.motion.continuous = True
        self.run_file('M3 S200\nG1 X15 F600\nS400\nG1 X20\n'
                      'M4 S600\nG1 X25 F1200\nG1 X30\nM5')
        self.assertEqual(self.laser.file_state, 'complete')
        moves = self.file_spans(*[(x, 20.) for x in (10, 15, 20, 25)])
        events = [e.args for e in self.pin.set_pwm.call_args_list]
        for i, duty in enumerate((.2, .4)):
            self.assertAlmostEqual(events[i][0], moves[i][0])
            self.assertEqual(events[i][1], duty)
        self.assertAlmostEqual(events[2][0], moves[2][0])
        self.assertGreater(events[2][1], .3)
        self.assertLess(events[2][1], .6)
        self.assertTrue(all(d > 0. for t, d in events[:-1]))
        self.assertAlmostEqual(events[-1][0], moves[-1][1])
        self.assertEqual(events[-1][1], 0.)

    def test_continuous_travel_and_off(self):
        self.laser.motion.continuous = True
        self.run_file('M3 S500\nG1 X12\nG0 X15\nG1 X18\nG1 X19 S0\n'
                      'G1 X22 S200\nM5\nG1 X25')
        self.assertEqual(self.laser.file_state, 'complete')
        moves = self.file_spans(*[(x, 20.) for x in (10, 12, 15, 18, 19, 22)])
        events = [e.args for e in self.pin.set_pwm.call_args_list]
        self.assertEqual([d for t, d in events], [.5, 0., .5, 0., .2, 0.])
        for i in (0, 2, 4):
            self.assertAlmostEqual(events[i][0], moves[i][0])
            self.assertAlmostEqual(events[i+1][0], moves[i][1])
        for previous, current in zip(moves, moves[1:]):
            self.assertAlmostEqual(previous[1], current[0])
            self.assertGreater(current[2], 0.)

    def test_continuous_dynamic_off_boundaries(self):
        self.laser.motion.continuous = True
        events = self.queued_events(
            'M4 S400\nG1 X11 F600\nS0\nG1 X12\nG1 X13 S400\n'
            'M4 S0\nG1 X14\nG1 X15 S400\nM5\nG1 X16 S0\n'
            'M4 S0\nG1 X17 S400')
        self.assertEqual(self.laser.file_state, 'complete')
        moves = self.file_spans(*[(x, 20.) for x in range(10, 17)])
        for previous, current in zip(moves, moves[1:]):
            self.assertAlmostEqual(previous[1], current[0])
            self.assertAlmostEqual(current[2], 10.)
        # Check the actual queued MCU clocks, including the final off edge.
        edges = [(clock, ticks) for _, _, clock, ticks in events]
        self.assertEqual([t for t, v in edges if not v],
                         [round(end * 1.e6) for _, end, _ in moves[::2]])
        for start, end, _ in moves[1::2]:
            first, last = round(start * 1.e6), round(end * 1.e6)
            self.assertFalse(any(first <= t < last and v for t, v in edges))
            self.assertIn((last, 400), edges)

    def test_continuous_hatch_return(self):
        self.laser.motion.continuous = True
        self.run_file('M4 S0\nG1 X11 F600 S300\nM5\nG1 X10 Y20.05 F600 S0\n'
                      'M4 S0\nG1 X11 F600 S300\nM5')
        self.assertEqual(self.laser.file_state, 'complete')
        first, travel, last = self.file_spans((10., 20.), (11., 20.),
                                               (10., 20.05))
        self.assertAlmostEqual(first[1], travel[0])
        self.assertAlmostEqual(travel[1], last[0])
        self.assertGreater(travel[2], 0.)
        self.assertGreater(last[2], 0.)
        events = [e.args for e in self.pin.set_pwm.call_args_list]
        off = next(i for i, (_, value) in enumerate(events) if not value)
        self.assertAlmostEqual(events[off][0], first[1])
        self.assertAlmostEqual(events[off+1][0], last[0])
        self.assertGreater(events[off+1][1], 0.)
        self.assertEqual(events[-1][1], 0.)

    def test_continuous_interlock_with_trailing_travel(self):
        self.laser.motion.continuous = True
        def interrupt(when):
            motion = self.laser.motion
            if not motion.pending and motion.start <= when < motion.end:
                self.assertEqual(motion.duty, 0.)
                self.assertEqual(self.laser.get_status(when)['pwm_duty'], .3)
                self.laser._interlock_changed(when, False)
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S300\nG1 X11 F600\nG1 X12 S0')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertEqual(self.laser.file_state, 'error')
        self.assertFalse(self.laser.motion_armed)

    def test_continuous_reversal_still_reaches_zero(self):
        self.laser.motion.continuous = True
        self.run_file('M3 S300\nG1 X11 F600\nG1 X10 S0')
        self.assertEqual(self.laser.file_state, 'complete')
        burn, travel = self.file_spans((10., 20.), (11., 20.))
        self.assertAlmostEqual(burn[1], travel[0])
        self.assertEqual(travel[2], 0.)
        off_time, duty = self.pin.set_pwm.call_args.args
        self.assertAlmostEqual(off_time, burn[1])
        self.assertEqual(duty, 0.)

    def test_continuous_pause_in_laser_off_return(self):
        self.laser.motion.continuous = True
        def interrupt(when):
            if 100.5 < when and not self.laser.motion.pausing:
                self.assertEqual(self.laser.get_status(when)['pwm_duty'], 0.)
                self.printer.send_event('pause_resume:pause')
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S300\nG1 X11 F600\nM5\nG1 X50 S0\nM3 S200\nG1 X51')
        self.assertEqual(self.laser.file_state, 'paused')
        self.assertTrue(11. < self.th.get_position()[0] < 50.)
        self.assertEqual([c.args[1] for c in self.pin.set_pwm.call_args_list],
                         [.3, 0.])
        self.reactor.pause.side_effect = self.advance
        self.run_cmd('LASER_ARM MOTION=1\nM24')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual([c.args[1] for c in self.pin.set_pwm.call_args_list],
                         [.3, 0., .2, 0.])
        self.assertAlmostEqual(self.pin.set_pwm.call_args_list[2].args[0],
                               self.th.trapq_append.call_args.args[1])
        self.printer.invoke_shutdown.assert_not_called()

    def test_default_travel_still_stops(self):
        self.run_file('M3 S300\nG1 X11 F600\nG1 X12 S0\nG1 X13 S300')
        self.assertEqual(self.laser.file_state, 'complete')
        moves = self.file_spans((10., 20.), (11., 20.), (12., 20.))
        for previous, current in zip(moves, moves[1:]):
            self.assertLess(previous[1], current[0])
            self.assertEqual(current[2], 0.)

    def test_continuous_lazy_flush(self):
        self.laser.motion.continuous = True
        self.run_file('M3 S350\nG91\nF600\n' + 'G1 X0.1\n' * 400)
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.th.trapq_append.call_count, 400)
        self.assertEqual(self.pin.set_pwm.call_count, 2)
        self.assertAlmostEqual(self.th.get_position()[0], 50.)
        self.assertAlmostEqual(self.pin.set_pwm.call_args.args[0], 104.27)
        self.printer.invoke_shutdown.assert_not_called()

    def test_preflight_checks_travel_after_engraving(self):
        self.laser.program.g54_origin = (25., 10.)
        with self.assertRaisesRegex(gcode.CommandError, 'line 8: X=201'):
            self.run_file('G54\nG0 X0 Y0\nM3 S100\nG1 X10\nM5\n'
                          'G92 X0\nG92.1\nG0 X176')
        self.assertIsNone(self.sd.work_timer)
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()
        self.assertFalse(self.laser.motion_armed)

    def test_preflight_relative_from_toolhead(self):
        with self.assertRaisesRegex(gcode.CommandError, 'line 3: Y=-1'):
            self.run_file('G91\nG1 Y1\nG0 Y-22')
        self.th.trapq_append.assert_not_called()

    def test_preflight_does_not_extend_arming(self):
        def expire(when):
            return self.advance(self.laser.arm_deadline)
        self.reactor.pause.side_effect = expire
        with self.assertRaisesRegex(gcode.CommandError, 'arming expired'):
            self.run_file('; comment\n' * 256 + 'G1 X30')
        self.assertFalse(self.laser.motion_armed)
        self.assertIsNone(self.sd.work_timer)
        self.th.trapq_append.assert_not_called()

    def test_preflight_requires_snapshot(self):
        with patch('tempfile.TemporaryFile', side_effect=OSError('disk full')):
            with self.assertRaisesRegex(gcode.CommandError, 'disk full'):
                self.run_file('G1 X30')
        self.assertFalse(self.laser.motion_armed)
        self.assertIsNone(self.sd.work_timer)
        self.th.trapq_append.assert_not_called()

    def test_preflight_executes_checked_copy(self):
        path = self.path.with_name('xy.gcode')
        path.write_text('G0 X0 Y200 F1200')
        self.run_cmd('LASER_ARM MOTION=1\nSDCARD_PRINT_FILE FILENAME=xy.gcode')
        path.write_text('G0 X45 Y50 F1200')
        self.sd.work_handler(100.)
        self.assertEqual(self.th.get_position()[:2], [0., 200.])

    def test_continuous_invalid_late_line(self):
        self.laser.motion.continuous = True
        with self.assertRaisesRegex(gcode.CommandError, 'preflight line 3'):
            self.run_file('M3 S300\nG1 X11\nG1 Z1')
        self.assertEqual(self.laser.file_state, 'error')
        self.th.trapq_append.assert_not_called()
        self.printer.invoke_shutdown.assert_not_called()
        self.assertFalse(self.laser.motion_armed)
        self.pin.set_pwm.assert_not_called()

    def test_continuous_invalid_first_target(self):
        self.laser.motion.continuous = True
        with self.assertRaisesRegex(gcode.CommandError, 'line 2: X=300'):
            self.run_file('M3 S300\nG1 X300')
        self.assertEqual(self.laser.file_state, 'error')
        self.assertEqual(self.laser.motion.pending, 0)
        self.printer.invoke_shutdown.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_continuous_dynamic_corner(self):
        self.laser.motion.continuous = True
        events = self.queued_events('M4 S600\nG1 X20 F1200\nG1 Y30')
        corner = next(c.args for c in self.th.trapq_append.call_args_list
                      if c.args[5:7] == (20., 20.))
        self.assertTrue(0. < corner[11] < 20.)
        clock = round(corner[1] * 1.e6)
        index = next(i for i, e in enumerate(events) if e[2] == clock)
        self.assertTrue(0 < events[index-1][3] < 600)
        self.assertTrue(0 < events[index][3] < 600)
        self.assertEqual(events[-1][3], 0)
        for prev, cur in zip(events, events[1:]):
            self.assertTrue(0 < cur[2] - prev[2] <= 500000)

    def test_continuous_pause_during_final_drain(self):
        self.laser.motion.continuous = True
        def interrupt(when):
            if self.laser.motion.busy(self.reactor.monotonic()):
                self.printer.send_event('pause_resume:pause')
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S500\nG1 X12\nG1 X14')
        self.printer.invoke_shutdown.assert_not_called()
        self.assertEqual(self.laser.state, 'idle')
        self.assertEqual(self.laser.file_state, 'paused')
        self.assertEqual(self.pin.set_pwm.call_args.args[1], 0.)
        self.assertEqual(self.sd.file_position, self.sd.file_size)

    def test_continuous_background_flush(self):
        self.laser.motion.continuous = True
        self.path.with_name('xy.gcode').write_text('M3 S500\n')
        self.run_cmd('LASER_ARM MOTION=1\nSDCARD_PRINT_FILE FILENAME=xy.gcode')
        self.laser.preview_line('M3 S500')
        self.laser.preview_line('G1 X11')
        self.th._flush_lookahead(is_runout=True)
        self.assertTrue(self.laser.motion_armed)
        self.assertEqual(self.pin.set_pwm.call_args.args[1], 0.)
        self.laser.preview_line('G1 X12')
        self.laser.finish_moves()
        on, off, again, end = self.pin.set_pwm.call_args_list
        self.assertGreater(again.args[0], off.args[0])
        self.assertEqual(end.args[1], 0.)
        self.printer.invoke_shutdown.assert_not_called()

    def test_continuous_interlock_during_lazy_flush(self):
        self.laser.motion.continuous = True
        def interrupt(when):
            if self.laser.motion.pending and self.laser.motion.duty:
                self.laser._interlock_changed(when, False)
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S300\nG91\nF600\n' + 'G1 X1\n' * 80)
        self.assertEqual(self.laser.file_state, 'error')
        self.printer.invoke_shutdown.assert_called_once()
        self.assertLess(self.th.trapq_append.call_count, 80)
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.motion.pending, 0)

    def test_heartbeat_loss_with_buffered_moves(self):
        self.laser.motion.continuous = True
        guard = self.laser.watchdog
        def lose_reply(when):
            now = self.advance(when)
            if now >= 100.4 and self.laser.motion_armed:
                self.assertTrue(self.laser.motion.busy(now))
                guard._tick(now)
            return now
        self.reactor.pause.side_effect = lose_reply
        self.run_file('M3 S300\nG91\nF600\n' + 'G1 X1\n' * 80)
        self.assertEqual(self.laser.fault, 'Laser heartbeat response timeout')
        self.assertEqual(self.laser.file_state, 'error')
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.motion.pending, 0)
        self.assertEqual(self.laser.motion.updates, [])
        self.assertEqual(guard.command.send.call_count, 1)
        self.printer.invoke_shutdown.assert_called_once()

    def test_continuous_preview_and_console_still_isolated(self):
        self.laser.motion.continuous = True
        self.run_file('M4 S500\nG1 X12\nG1 X14', 'LASER_ARM')
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()
        self.run_cmd('LASER_ARM MOTION=1\nM3 S500\nG1 X12')
        self.assertEqual(self.pin.set_pwm.call_count, 2)
        self.assertFalse(self.laser.motion.streaming)


class ClampMotionTest(MotionFixture):
    laser_options = 'min_pwm_strategy: clamp\nmin_effective_pwm: 0.10\n'

    def test_clamp_speed_limit(self):
        self.run_cmd('LASER_ARM MOTION=1\nM4 S800\nG1 X20 F6000')
        events = [c.args for c in self.pin.set_pwm.call_args_list]
        self.assertAlmostEqual(events[0][1], .1)
        self.assertAlmostEqual(max(v for t, v in events), .4)
        self.assertEqual(events[-1][1], 0.)

    def test_clamp_partial_pulse(self):
        self.laser.pwm.cycle = .025
        self.run_cmd('LASER_ARM MOTION=1\nM4 S500\nG1 X10.02 F600')
        on, off = self.pin.set_pwm.call_args_list
        elapsed = off.args[0] - on.args[0]
        self.assertAlmostEqual(on.args[1] * .025, .1 * elapsed)
        self.assertEqual(off.args[1], 0.)

    def test_low_request_and_travel(self):
        self.run_file('M4 S50\nG1 X20 F6000\nG0 X25\nG1 X30 S0\nM5')
        duties = [c.args[1] for c in self.pin.set_pwm.call_args_list]
        self.assertAlmostEqual(max(duties), .05)
        self.assertEqual(duties[-1], 0.)
