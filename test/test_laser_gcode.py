# Laser G-code previews with the real command dispatcher and virtual SD.
import unittest
from unittest.mock import Mock
from test_machine_mode_switching import ModeFixture, configfile, gcode


class PreviewTest(ModeFixture):
    def setUp(self):
        super().setUp()
        self.data = self.path.read_text().replace('mode: printer',
                                                  'mode: laser')
        self.data += ('[pause_resume]\n[virtual_sdcard]\npath: %s\n[laser]\n'
                      % self.path.parent)
        self.configure(self.data)

    def configure(self, data):
        self.path.write_text(data)
        self.boot()
        self.laser = self.objects['laser']
        self.sd = self.objects['virtual_sdcard']
        self.addCleanup(self.close_file, self.sd)
        self.gc.get_mutex().test.return_value = False
        self.reactor = self.printer.get_reactor()
        self.reactor.monotonic.return_value = 100.
        self.reactor.NOW, self.reactor.NEVER = 0., 1.e16
        self.reactor.pause.side_effect = self.advance

    def close_file(self, sd):
        if sd.current_file:
            sd.current_file.close()

    def advance(self, when):
        now = max(self.reactor.monotonic(), when)
        self.reactor.monotonic.return_value = now
        return now

    def status(self):
        return self.laser.get_status(self.reactor.monotonic())

    def test_work_origin_and_temporary_offsets(self):
        kin = self.th.get_kinematics.return_value
        kin.get_status.return_value = dict(homed_axes='xy',
            axis_minimum=(0., 0.), axis_maximum=(200., 200.))
        self.th.get_position.return_value = [40., 30., 0., 0.]
        self.run_cmd('LASER_SET_G54')
        self.assertEqual(self.status()['g54_origin'], (40., 30.))
        self.run_cmd('LASER_ARM\nG54\nG0 X10 Y5\nG92 X0\nG54\nG1 X3')
        self.assertEqual(self.status()['preview_position'], (53., 35.))
        self.run_cmd('G92.1')
        self.assertEqual(self.status()['move_count'], 2)
        self.assertEqual(self.status()['preview_position'], (53., 35.))
        self.run_cmd('G1 X3\nG91\nG1 Y2')
        self.assertEqual(self.status()['preview_position'], (43., 37.))
        self.run_cmd('M5\nLASER_ARM\nG0 X1 Y2')
        self.assertEqual(self.status()['preview_position'], (1., 2.))
        self.run_cmd('M5\nLASER_SET_G54 X=10 Y=20')
        self.assertEqual(self.status()['g54_origin'], (10., 20.))
        self.th.move.assert_not_called()

    def test_invalid_work_origin(self):
        kin = self.th.get_kinematics.return_value
        kin.get_status.return_value = dict(homed_axes='x',
            axis_minimum=(0., 0.), axis_maximum=(200., 200.))
        with self.assertRaisesRegex(gcode.CommandError, 'Home X'):
            self.run_cmd('LASER_SET_G54')
        kin.get_status.return_value['homed_axes'] = 'xy'
        for args in ('X=5', 'X=201 Y=2', 'X=nan Y=5', 'Z=1'):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_SET_G54 ' + args)
        self.run_cmd('LASER_ARM')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('LASER_SET_G54 X=1 Y=1')
        self.assertEqual(self.status()['g54_origin'], (0., 0.))

    def test_constant_power_and_stop(self):
        self.run_cmd('LASER_ARM\nm03s500 ; comment')
        self.assertEqual(self.status()['power_mode'], 'constant')
        self.assertEqual(self.status()['simulated_power'], .5)
        self.run_cmd('S250')
        self.assertEqual(self.status()['simulated_power'], .25)
        self.run_cmd('G00 X5')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.run_cmd('G01X10Y10F600S750')
        self.assertEqual(self.status()['simulated_power'], .75)
        self.run_cmd('M05')
        self.assertEqual(self.status()['state'], 'idle')
        self.assertEqual(self.status()['s_value'], 0.)
        self.run_cmd('M5')
        self.run_cmd('LASER_ARM\nM3')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.th.move.assert_not_called()

    def test_dynamic_speed_and_stationary(self):
        self.configure(self.data + 's_max: 255\nmin_pwm_strategy: clamp\n')
        self.run_cmd('LASER_ARM\nM4 S255')
        self.assertEqual(self.status()['power_mode'], 'dynamic')
        self.assertEqual(self.status()['simulated_power'], 0.)
        # A 5mm segment at 100mm/s and 2000mm/s^2 takes 0.1s from
        # rest to rest. The 5% clamp adds .00125 to the mean duty.
        self.run_cmd('G1 X5 F6000')
        self.assertEqual(self.status()['min_pwm_strategy'], 'clamp')
        self.assertEqual(self.status()['min_effective_pwm'], .05)
        self.assertAlmostEqual(self.status()['last_move']['power'], .50125)
        self.advance(100.001)
        self.assertAlmostEqual(self.status()['simulated_power'], .05)
        self.advance(100.025)
        self.assertAlmostEqual(self.status()['simulated_power'], .5)
        self.assertTrue(self.status()['moving'])
        self.advance(100.05)
        self.assertAlmostEqual(self.status()['simulated_power'], 1.)
        self.advance(100.09)
        self.assertAlmostEqual(self.status()['simulated_power'], .2)
        self.advance(101.)
        self.assertFalse(self.status()['moving'])
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.run_cmd('G1 X5')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.run_cmd('G1 X10 S0')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.th.move.assert_not_called()

    def test_default_linear_preview(self):
        self.configure(self.data + 'min_effective_pwm: 0.2\n')
        self.run_cmd('LASER_ARM\nM4 S600\nG1 X5 F6000')
        self.assertEqual(self.status()['min_pwm_strategy'], 'linear')
        self.assertEqual(self.status()['requested_power'], .6)
        self.assertAlmostEqual(self.status()['last_move']['power'], .4)
        self.advance(100.025)
        self.assertAlmostEqual(self.status()['simulated_power'], .4)
        self.advance(101.)
        self.assertEqual(self.status()['simulated_power'], 0.)

    def test_ten_percent_request_scales_with_default_minimum(self):
        self.run_cmd('LASER_ARM\nM4 S100\nG1 X5 F6000')
        self.advance(100.025)
        self.assertAlmostEqual(self.status()['simulated_power'], .075)

    def test_minimum_never_exceeds_request_or_energizes_travel(self):
        for strategy in ('clamp', 'linear'):
            self.configure(self.data + 'min_pwm_strategy: %s\n' % strategy)
            self.run_cmd('LASER_ARM\nM4 S25\nG1 X5 F6000')
            self.advance(100.001)
            self.assertEqual(self.status()['simulated_power'], .025)
            self.assertEqual(self.status()['last_move']['power'], .025)
            self.advance(101.)
            self.run_cmd('G0 X10')
            self.advance(101.025)
            self.assertEqual(self.status()['simulated_power'], 0.)
            self.advance(102.)
            self.run_cmd('G1 X15 S0')
            self.advance(102.025)
            self.assertEqual(self.status()['simulated_power'], 0.)

    def test_invalid_pwm_settings(self):
        for value in ('-0.1', '1.01', 'nan', 'inf'):
            with self.assertRaisesRegex(configfile.error, 'min_effective_pwm'):
                self.configure(self.data + 'min_effective_pwm: %s\n' % value)
        with self.assertRaisesRegex(configfile.error, 'min_pwm_strategy'):
            self.configure(self.data + 'min_pwm_strategy: invalid\n')

    def test_invalid_scale(self):
        for value in ('0', '-1', 'nan', 'inf'):
            with self.assertRaisesRegex(configfile.error, 's_max'):
                self.configure(self.data + 's_max: %s\n' % value)

    def test_reject_unarmed(self):
        for line in ('M3', 'M4 S100', 'S100', 'G1 X10 S100'):
            with self.assertRaisesRegex(gcode.CommandError, 'armed'):
                self.run_cmd(line)
        self.th.move.assert_not_called()

    def test_validation_and_fault(self):
        for line in ('M3 S-1', 'M4 S1001', 'M4 Snan', 'M3 S1 S2', 'M3 P1',
                     'G1 X1 S', 'G1 X1 F0', 'G1 Z1', 'G1 X1 E1', 'G2 X1',
                     'G54 X2', 'G92.1 X1', 'G92.2'):
            with self.subTest(line=line):
                self.run_cmd('LASER_ARM\nM3 S500')
                with self.assertRaises(gcode.CommandError):
                    self.run_cmd(line)
                self.run_cmd('M5')
                self.assertEqual(self.status()['state'], 'fault')
                self.assertEqual(self.status()['simulated_power'], 0.)
                self.run_cmd('RESET_MACHINE_FAULT')
        self.th.move.assert_not_called()

    def test_inactivity(self):
        self.run_cmd('LASER_ARM\nM4 S100')
        self.advance(161.)
        with self.assertRaisesRegex(gcode.CommandError, 'expired'):
            self.run_cmd('G1 X5')
        self.assertEqual(self.status()['state'], 'idle')
        self.th.move.assert_not_called()

    def load_file(self, text):
        self.path.with_name('example.gcode').write_bytes(text.encode())
        self.run_cmd('SDCARD_PRINT_FILE FILENAME=example.gcode')

    def test_file_preview(self):
        self.run_cmd('LASER_ARM')
        self.load_file('; preview\nG21\nG90\nG0X5\nM3S900\nG1X10F600\nM5\n'
                       'G91\nM4 S500\nG1 X5 F6000 (final move)')
        self.assertEqual(self.status()['file_state'], 'running')
        self.sd.work_handler(100.)
        self.assertEqual(self.sd.progress(), 1.)
        self.assertEqual(self.sd.print_stats.state, 'complete')
        status = self.status()
        self.assertEqual(status['file_state'], 'complete')
        self.assertEqual(status['state'], 'idle')
        self.assertEqual(status['simulated_power'], 0.)
        self.assertEqual(status['move_count'], 3)
        self.assertEqual(status['preview_position'], (15., 0.))
        self.assertAlmostEqual(status['last_move']['power'], .275)
        self.assertTrue(self.objects['gcode_move'].absolute_coord)
        self.th.move.assert_not_called()

    def test_file_cannot_arm_or_dispatch_macros(self):
        with self.assertRaisesRegex(gcode.CommandError, 'armed'):
            self.load_file('LASER_ARM\nM3 S500')
        self.assertFalse(self.sd.is_active())
        callback = Mock()
        self.gc.register_command('RUN_MACRO', callback)
        self.run_cmd('LASER_ARM')
        self.load_file('M3 S500\nRUN_MACRO\nG1 X10\n')
        self.sd.work_handler(100.)
        callback.assert_not_called()
        self.assertEqual(self.sd.print_stats.state, 'error')
        self.assertEqual(self.status()['file_state'], 'error')
        self.assertEqual(self.status()['state'], 'fault')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.th.move.assert_not_called()

    def test_pause_rearm_and_resume(self):
        self.run_cmd('LASER_ARM')
        self.load_file('G91\nM3 S100\nG1 X5\nG1 X3\n')
        def pause_at_move(when):
            if self.status()['moving']:
                self.printer.send_event('pause_resume:pause')
                self.sd.must_pause_work = True
            return self.advance(when)
        self.reactor.pause.side_effect = pause_at_move
        self.sd.work_handler(100.)
        self.assertEqual(self.status()['file_state'], 'paused')
        self.assertEqual(self.status()['simulated_power'], 0.)
        self.assertEqual(self.sd.print_stats.state, 'paused')
        with self.assertRaisesRegex(gcode.CommandError, 'armed'):
            self.run_cmd('M24')
        self.reactor.pause.side_effect = self.advance
        self.run_cmd('LASER_ARM\nM24')
        self.sd.work_handler(101.)
        self.assertEqual(self.status()['preview_position'], (8., 0.))
        self.assertEqual(self.status()['last_move']['power'], .1)
        self.th.move.assert_not_called()

    def test_resume_remaining_time_on_last_move(self):
        self.run_cmd('LASER_ARM')
        self.load_file('G91\nM4 S500\nG1 X20 F120\n')
        def pause_during_move(when):
            now = self.advance(when)
            if self.status()['moving'] and now >= deadline:
                self.printer.send_event('pause_resume:pause')
                self.sd.must_pause_work = True
            return now
        self.reactor.pause.side_effect = pause_during_move
        remaining = 10.001
        for seconds in (3., 2.):
            start = self.reactor.monotonic()
            deadline = start + seconds
            self.sd.work_handler(start)
            remaining -= self.reactor.monotonic() - start
            self.assertEqual(self.status()['file_state'], 'paused')
            self.assertAlmostEqual(self.status()['preview_resume_remaining'],
                                   remaining)
            self.assertEqual(self.status()['simulated_power'], 0.)
            self.assertEqual(self.sd.file_position, self.sd.file_size)
            self.advance(self.reactor.monotonic() + 80.)
            self.run_cmd('LASER_ARM\nM24')
            self.assertTrue(self.status()['moving'])
            self.assertAlmostEqual(self.status()['simulated_power'], .5)
        self.reactor.pause.side_effect = self.advance
        start = self.reactor.monotonic()
        self.sd.work_handler(start)
        self.assertAlmostEqual(self.reactor.monotonic() - start, remaining)
        self.assertEqual(self.status()['file_state'], 'complete')
        self.assertIsNone(self.status()['preview_resume_remaining'])
        self.assertEqual(self.status()['preview_position'], (20., 0.))
        self.assertEqual(self.status()['move_count'], 1)
        self.th.move.assert_not_called()

    def test_mainsail_resume_and_cancel(self):
        self.run_cmd('LASER_ARM')
        self.load_file('M3 S100\nG1 X5\n')
        # Yield to the worker when do_pause waits for it to stop.
        self.reactor.pause.side_effect = self.sd.work_handler
        self.run_cmd('PAUSE')
        self.assertTrue(self.status()['simulation'])
        with self.assertRaisesRegex(gcode.CommandError, 'armed'):
            self.run_cmd('RESUME')
        self.run_cmd('LASER_ARM\nRESUME')
        self.assertTrue(self.sd.is_active())
        self.run_cmd('CANCEL_PRINT')
        self.assertEqual(self.status()['file_state'], 'cancelled')
        self.assertEqual(self.status()['state'], 'idle')
        self.assertEqual(self.sd.print_stats.state, 'cancelled')
        self.th.move.assert_not_called()

    def test_cancel_waits_for_preview_close(self):
        self.run_cmd('LASER_ARM')
        self.load_file('M3 S100\nG1 X5\n')
        # The executor can yield during close. A waiting do_cancel must
        # still see the worker as active until the file has been cleared.
        stream = self.sd.current_file
        self.sd.current_file = Mock(wraps=stream)
        active_during_close = []
        def close():
            active_during_close.append(self.sd.is_active())
            stream.close()
        self.sd.current_file.close.side_effect = close
        self.reactor.pause.side_effect = self.sd.work_handler
        self.run_cmd('CANCEL_PRINT')
        self.assertEqual(active_during_close, [True])
        self.assertFalse(self.sd.is_active())
        self.assertIsNone(self.sd.current_file)
        self.assertEqual(self.sd.print_stats.state, 'cancelled')

    def test_file_interlock_fault(self):
        self.configure(self.data + 'interlock_pin: input\n')
        buttons = self.objects['buttons']
        changed = buttons.register_buttons.call_args[0][1]
        changed(100., True)
        self.run_cmd('LASER_ARM')
        self.load_file('M4 S200\nG1 X10\nG1 X20\n')
        def interrupt(when):
            if self.status()['moving']:
                changed(when, False)
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.sd.work_handler(100.)
        self.assertEqual(self.status()['state'], 'fault')
        self.assertEqual(self.sd.print_stats.state, 'error')
        self.assertEqual(self.status()['move_count'], 1)
        self.assertEqual(self.status()['simulated_power'], 0.)
        changed(101., True)
        self.run_cmd('RESET_MACHINE_FAULT')
        self.assertEqual(self.status()['state'], 'idle')
        self.th.move.assert_not_called()

    def test_external_off_during_file(self):
        self.run_cmd('LASER_ARM')
        self.load_file('M3 S100\nG1 X5\n')
        self.run_cmd('M5')
        self.sd.work_handler(100.)
        self.assertEqual(self.sd.print_stats.state, 'cancelled')
        self.assertEqual(self.status()['file_state'], 'cancelled')
        self.assertIsNone(self.sd.current_file)
        self.assertEqual(self.status()['state'], 'idle')
        self.th.move.assert_not_called()

    def test_sd_pause_and_cancel(self):
        self.run_cmd('LASER_ARM')
        self.load_file('M4 S100\nG1 X1\n')
        self.reactor.pause.side_effect = self.sd.work_handler
        self.run_cmd('M25')
        self.assertEqual(self.status()['file_state'], 'paused')
        self.run_cmd('CANCEL_PRINT')
        self.assertEqual(self.sd.print_stats.state, 'cancelled')
        self.assertIsNone(self.sd.current_file)
        self.run_cmd('LASER_ARM')
        self.th.move.assert_not_called()

    def test_normal_motion_outside_preview(self):
        self.run_cmd('LASER_ARM\nG91\nM4 S100\nG1 X1 F600\nM5')
        self.th.move.assert_not_called()
        self.run_cmd('G1 X2 F600')
        self.th.move.assert_called_once_with([2., 0., 0., 0.], 10.)

    def test_file_rejects_unsupported_lines(self):
        for line in ('G2 X5', 'G1 X10 Z1', 'M104 S170', 'LASER_ARM',
                     'M4 S9999', 'G1 X1 X2', 'M30\nG1 X10'):
            with self.subTest(line=line):
                self.run_cmd('LASER_ARM')
                self.load_file('M4 S500\n' + line)
                self.sd.work_handler(100.)
                self.assertEqual(self.status()['state'], 'fault')
                self.assertEqual(self.sd.print_stats.state, 'error')
                self.assertEqual(self.status()['simulated_power'], 0.)
                self.run_cmd('RESET_MACHINE_FAULT')
        self.th.move.assert_not_called()
        self.nozzle.set_temp.assert_not_called()

    def test_printer_dispatch_unchanged(self):
        self.configure(self.data.replace('mode: laser', 'mode: printer'))
        for cmd in ('M3', 'M4', 'M5', 'LASER_ESTIMATE'):
            self.assertNotIn(cmd, self.gc.ready_gcode_handlers)
        self.assertIsNone(self.sd.preview)
        self.gc.run_script = self.run_cmd
        self.load_file('G1 X10 F600\n')
        self.sd.work_handler(100.)
        self.th.move.assert_called_once_with([10., 0., 0., 0.], 10.)


if __name__ == '__main__':
    unittest.main()
