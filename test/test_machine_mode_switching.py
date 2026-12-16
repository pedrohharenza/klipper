# Exercise the Klipper command, macro and autosave paths without hardware.
from contextlib import nullcontext
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'klippy'))
import configfile, gcode, pins, webhooks
from extras import gcode_macro, heaters, laser, machine_mode, pause_resume
from extras import gcode_move, print_stats, virtual_sdcard


class ModeFixture(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / 'printer.cfg'
        sample = ROOT / 'config' / 'sample-machine-mode.cfg'
        self.path.with_name(sample.name).write_bytes(sample.read_bytes())
        self.path.write_text('[printer]\nkinematics: cartesian\n'
                             '[machine_mode]\nmode: printer\n'
                             'laser_z_mode: relative\n'
                             '[include sample-machine-mode.cfg]\n')
        self.boot()

    def boot(self):
        printer = self.printer = Mock(command_error=gcode.CommandError)
        printer.config_error = configfile.error
        printer.is_shutdown.return_value = False
        printer.get_start_args.return_value = {'config_file': str(self.path)}
        printer.get_reactor().assert_no_pause = nullcontext
        events = {}
        def register(name, callback):
            events.setdefault(name, []).append(callback)
        def send(name, *args):
            for callback in events.get(name, []):
                callback(*args)
        printer.register_event_handler.side_effect = register
        printer.send_event.side_effect = send
        self.th = Mock()
        self.th.check_busy.return_value = (0., 1., True)
        self.th.get_position.return_value = [0.] * 4
        self.objects = {'toolhead': self.th, 'stepper_enable': Mock(),
                        'fan': Mock(), 'buttons': Mock()}
        ppins = self.objects['pins'] = pins.PrinterPins()
        self.mcu = Mock()
        self.pin = self.mcu.setup_pin.return_value
        self.pin.get_mcu.return_value = self.mcu
        self.mcu.min_schedule_time.return_value = .1
        self.mcu.estimated_print_time.side_effect = lambda t: t
        ppins.register_chip('mcu', self.mcu)
        printer.lookup_object = self.objects.get
        printer.lookup_objects.side_effect = self.objects.items
        printer.load_object.side_effect = lambda cfg, key: self.objects[key]
        self.gc = self.objects['gcode'] = gcode.GCodeDispatch(printer)
        self.config = configfile.PrinterConfig(printer)
        self.objects['configfile'] = self.config
        cfg = self.config.read_main_config()
        manager = self.objects['heaters'] = heaters.PrinterHeaters(cfg)
        self.nozzle = manager.heaters['extruder'] = Mock()
        self.mode = self.objects['machine_mode'] = machine_mode.load_config(
            cfg.getsection('machine_mode'))
        self.objects['gcode_macro'] = gcode_macro.load_config(cfg)
        if cfg.has_section('virtual_sdcard'):
            # Exercise the real SD worker, with synchronous local test I/O.
            aio = self.objects['aio_executor'] = Mock()
            executor = aio.allocate_executor.return_value
            executor.submit.side_effect = lambda fn, *a, **kw: fn(*a, **kw)
            executor.wrap_obj.side_effect = lambda f: f
            self.objects['gcode_move'] = gcode_move.load_config(cfg)
            self.objects['print_stats'] = print_stats.load_config(cfg)
            self.objects['virtual_sdcard'] = virtual_sdcard.load_config(
                cfg.getsection('virtual_sdcard'))
        if cfg.has_section('laser'):
            self.objects['laser'] = laser.load_config(cfg.getsection('laser'))
        if cfg.has_section('pause_resume'):
            self.objects['webhooks'] = Mock()
            self.objects['pause_resume'] = pause_resume.load_config(
                cfg.getsection('pause_resume'))
        for section in cfg.get_prefix_sections('gcode_macro '):
            macro = gcode_macro.load_config_prefix(section)
            self.objects[section.get_name()] = macro
        self.config.check_unused_options(cfg)
        laser_obj = self.objects.get('laser')
        if laser_obj and laser_obj.watchdog:
            pin = laser_obj.pwm.pin
            pin.get_oid.return_value = 7
            mcu = pin.get_mcu()
            mcu.print_time_to_clock.side_effect = lambda t: round(t * 1.e6)
            mcu.seconds_to_clock.side_effect = mcu.print_time_to_clock.side_effect
            mcu.lookup_command.side_effect = lambda fmt, cq: Mock()
            mcu.register_config_callback.call_args.args[0]()
        send('klippy:connect')
        send('klippy:ready')
        self.run_cmd = self.gc.run_script_from_command


class SwitchTest(ModeFixture):
    def test_conditional_simulator_round_trip(self):
        self.path.with_name('sim.cfg').write_text('[laser]\n')
        self.path.write_text(self.path.read_text()
                             + '[include_if laser sim.cfg]\n')
        self.boot()
        for action, mode in ((None, 'printer'), ('LASER_MODE', 'laser'),
                             ('PRINTER_MODE', 'printer')):
            if action:
                self.run_cmd(action)
                self.assertEqual(self.mode.pending_mode, mode)
                self.boot()
            self.assertEqual(self.mode.mode, mode)
            self.assertIsNone(self.mode.pending_mode)
            self.assertEqual('laser' in self.objects, mode == 'laser')
            for cmd in ('LASER_ARM', 'LASER_SIMULATE', 'GET_MACHINE_SAFETY'):
                self.assertEqual(cmd in self.gc.ready_gcode_handlers,
                                 mode == 'laser')
            if mode == 'laser':
                self.assertEqual(self.objects['laser'].state, 'idle')

    def test_shutdown_during_prepare(self):
        original = self.path.read_bytes()
        self.printer.is_shutdown.return_value = True
        with self.assertRaisesRegex(gcode.CommandError, 'Shutdown'):
            self.run_cmd('LASER_MODE')
        self.th.wait_moves.assert_called_once_with()
        self.assertIsNone(self.mode.pending_mode)
        self.assertEqual(self.path.read_bytes(), original)

    def test_restore_backup_on_install_failure(self):
        original = self.path.read_bytes()
        rename = os.rename
        def fail_install(src, dst):
            if str(src).endswith('_autosave.cfg'):
                raise OSError('simulated install failure')
            rename(src, dst)
        with patch('configfile.os.rename', side_effect=fail_install):
            with self.assertRaisesRegex(gcode.CommandError, 'Unable to write'):
                self.run_cmd('LASER_MODE')
        self.assertEqual(self.path.read_bytes(), original)
        self.assertIsNone(self.mode.pending_mode)
        self.boot()
        self.assertEqual(self.mode.mode, 'printer')

    def check_buttons(self, focus):
        self.objects['webhooks'] = Mock()
        request = Mock()
        webhooks.QueryStatusHelper(self.printer)._handle_list(request)
        names = request.send.call_args[0][0]['objects']
        buttons = {name.split()[1] for name in names
                   if name.startswith('gcode_macro ')}
        expected = {'PRINTER_MODE', 'LASER_MODE', 'MACHINE_MODE_STATUS',
                    'CANCEL_MODE_CHANGE'}
        jogs = {'FOCUS_UP', 'FOCUS_DOWN', 'FOCUS_UP_FINE', 'FOCUS_DOWN_FINE'}
        self.assertEqual(buttons, expected | jogs if focus else expected)
        self.assertEqual(jogs.intersection(self.gc.ready_gcode_handlers),
                         jogs if focus else set())

    def test_disabled_focus_buttons(self):
        self.path.write_text(self.path.read_text().replace('mode: printer',
                                                           'mode: laser')
                             .replace('laser_z_mode: relative\n', ''))
        self.boot()
        self.check_buttons(False)

    def test_buttons_round_trip(self):
        self.assertNotIn('LASER_SIMULATE', self.gc.ready_gcode_handlers)
        self.check_buttons(False)
        self.run_cmd('LASER_MODE')
        self.assertEqual(self.mode.mode, 'printer')
        self.nozzle.set_temp.assert_called_once_with(0.)
        self.objects['stepper_enable'].motor_off.assert_called_once_with()
        fan = self.objects['fan'].fan
        fan.set_speed_from_command.assert_called_once_with(0.)
        self.printer.request_exit.assert_not_called()
        self.assertEqual(self.mode.get_status(0.)['pending_mode'], 'laser')
        self.assertTrue(self.mode.get_status(0.)['tool_change_pending'])
        self.boot()
        self.assertEqual(self.mode.mode, 'laser')
        self.assertIsNone(self.mode.get_status(0.)['pending_mode'])
        self.assertFalse(self.mode.get_status(0.)['tool_change_pending'])
        self.check_buttons(True)
        self.gc.respond_info = Mock()
        self.run_cmd('MACHINE_MODE_STATUS')
        self.assertIn('mode=laser', self.gc.respond_info.call_args[0][0])
        for button, amount in [('FOCUS_DOWN', -1.), ('FOCUS_UP', 1.),
                               ('FOCUS_DOWN_FINE', -.1), ('FOCUS_UP_FINE', .1)]:
            self.th.get_position.return_value = [0.] * 4
            self.run_cmd(button)
            self.th.move.assert_called_with([0., 0., amount, 0.], 1.,
                                            focus=True)
        self.run_cmd('PRINTER_MODE')
        self.assertEqual(self.mode.pending_mode, 'printer')
        self.assertEqual(self.mode.mode, 'laser')
        self.printer.request_exit.assert_not_called()
        self.boot()
        self.assertEqual(self.mode.mode, 'printer')
        self.assertNotIn('LASER_FOCUS', self.gc.ready_gcode_handlers)
        self.check_buttons(False)

    def test_pending_lock_and_cancel(self):
        move = Mock()
        self.gc.register_command('G1', move)
        self.gc.respond_info = Mock()
        self.run_cmd('LASER_MODE')
        self.run_cmd('LASER_MODE')
        self.run_cmd('MACHINE_MODE_STATUS')
        report = self.gc.respond_info.call_args[0][0]
        self.assertIn('pending_mode=laser', report)
        for cmd in ('G1 X30', 'G28', 'M104 S180',
                    'SDCARD_PRINT_FILE FILENAME=x',
                    'SAVE_CONFIG', 'FORCE_MOVE STEPPER=stepper_x DISTANCE=1'):
            with self.assertRaisesRegex(gcode.CommandError,
                                        'Tool change pending'):
                self.run_cmd(cmd)
        move.assert_not_called()
        self.run_cmd('TURN_OFF_HEATERS')
        self.run_cmd('CANCEL_MODE_CHANGE')
        self.assertIsNone(self.mode.pending_mode)
        self.run_cmd('G1 X30')
        move.assert_called_once()
        self.printer.request_exit.assert_not_called()
        self.boot()
        self.assertEqual(self.mode.mode, 'printer')

    def test_pending_emergency_stop(self):
        self.run_cmd('LASER_MODE')
        self.run_cmd('M112')
        self.printer.invoke_shutdown.assert_called_once()

    def test_failed_save_or_cancel(self):
        original = self.path.read_bytes()
        with patch('configfile.os.rename', side_effect=OSError('write failed')):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_MODE')
        self.assertEqual(self.path.read_bytes(), original)
        self.assertIsNone(self.mode.pending_mode)
        self.run_cmd('LASER_MODE')
        with patch('configfile.os.rename', side_effect=OSError('write failed')):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('CANCEL_TOOL_CHANGE')
        self.assertEqual(self.mode.pending_mode, 'laser')
        self.boot()
        self.assertEqual(self.mode.mode, 'laser')

    def test_normal_save_still_restarts(self):
        self.config.set('probe', 'z_offset', '1.5')
        self.run_cmd('SAVE_CONFIG')
        self.printer.request_exit.assert_called_once_with('restart')

    def test_rejected_switches(self):
        original = self.path.read_bytes()
        self.run_cmd('PRINTER_MODE')
        for cmd in ('SET_MACHINE_MODE MODE=cnc', 'SET_MACHINE_MODE'):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd(cmd)
        for name, status in [('print_stats', {'state': 'paused'}),
                             ('print_stats', {'state': 'printing'}),
                             ('idle_timeout', {'state': 'Printing'}),
                             ('pause_resume', {'is_paused': True}),
                             ('virtual_sdcard', {})]:
            self.objects[name] = Mock(is_active=lambda: True,
                                      get_status=lambda now: status)
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_MODE')
            del self.objects[name]
        for busy in [(1., 0., True), (0., 1., False)]:
            self.th.check_busy.return_value = busy
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_MODE')
        self.th.check_busy.return_value = (0., 1., True)
        self.config.set('probe', 'z_offset', '1.5')
        with self.assertRaisesRegex(gcode.CommandError, 'pending'):
            self.run_cmd('LASER_MODE')
        pending = self.config.get_status(0.)['save_config_pending_items']
        self.assertEqual(pending,
                         {'probe': {'z_offset': '1.5'}})
        self.assertEqual(self.path.read_bytes(), original)
        self.nozzle.set_temp.assert_not_called()
        self.printer.request_exit.assert_not_called()

    def test_unsupported_focus_before_save(self):
        original = self.path.read_text().replace('cartesian', 'delta')
        self.path.write_text(original)
        self.boot()
        with self.assertRaisesRegex(gcode.CommandError, 'kinematics'):
            self.run_cmd('LASER_MODE')
        self.assertEqual(self.path.read_text(), original)
        self.printer.request_exit.assert_not_called()

    def test_included_mode_conflict(self):
        self.path.with_name('other.cfg').write_text(
            '[machine_mode]\nmode: printer\n')
        original = self.path.read_text() + '[include other.cfg]\n'
        self.path.write_text(original)
        self.boot()
        with self.assertRaisesRegex(gcode.CommandError, 'conflicts'):
            self.run_cmd('LASER_MODE')
        self.assertFalse(self.config.get_status(0.)['save_config_pending'])
        self.assertEqual(self.path.read_text(), original)
        self.printer.request_exit.assert_not_called()


class LaserTest(ModeFixture):
    def setUp(self):
        super().setUp()
        data = self.path.read_text().replace('mode: printer', 'mode: laser')
        self.path.write_text(data + '\n[laser]\n[pause_resume]\n')
        self.boot()
        self.reactor = self.printer.get_reactor()
        self.reactor.monotonic.return_value = 100.
        self.reactor.NEVER = 1.e16
        self.th.get_position.return_value = [0.] * 4

    def check_state(self, state, power=0.):
        status = self.objects['laser'].get_status(100.)
        self.assertTrue(status['simulation'])
        self.assertEqual(status['state'], state)
        self.assertEqual(status['armed'], state in ('armed', 'active'))
        self.assertEqual(status['simulated_power'], power)
        self.assertEqual(bool(status['fault']), state == 'fault')

    def test_arm_blocked_during_jobs_and_motion(self):
        self.objects['virtual_sdcard'] = Mock(is_active=lambda: True)
        with self.assertRaisesRegex(gcode.CommandError, 'job'):
            self.run_cmd('LASER_ARM')
        del self.objects['virtual_sdcard']
        self.th.check_busy.return_value = (0., 1., False)
        with self.assertRaisesRegex(gcode.CommandError, 'movement'):
            self.run_cmd('LASER_ARM')
        self.check_state('idle')

    def test_arm_interrupted_before_simulation(self):
        for event in ('virtual_sdcard:reset_file', 'virtual_sdcard:start',
                      'pause_resume:pause', 'pause_resume:cancel',
                      'homing:homing_move_begin', 'machine_mode:focus',
                      'toolhead:sync_print_time', 'idle_timeout:idle'):
            with self.subTest(event=event):
                self.run_cmd('LASER_ARM')
                self.printer.send_event(event)
                self.check_state('idle')
                with self.assertRaisesRegex(gcode.CommandError, 'armed'):
                    self.run_cmd('LASER_SIMULATE POWER=1')

    def test_fault_survives_mode_change_cancellation(self):
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        self.printer.send_event('gcode:command_error')
        self.run_cmd('PRINTER_MODE')
        self.run_cmd('CANCEL_MODE_CHANGE')
        self.check_state('fault')
        with self.assertRaisesRegex(gcode.CommandError, 'fault'):
            self.run_cmd('LASER_ARM')
        self.run_cmd('RESET_MACHINE_FAULT')
        self.check_state('idle')

    def test_failed_switch_disarms(self):
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        with patch('configfile.os.rename', side_effect=OSError('failed')):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('PRINTER_MODE')
        self.check_state('idle')
        self.assertIsNone(self.mode.pending_mode)
        self.assertEqual(self.mode.mode, 'laser')

    def test_timed_simulation(self):
        self.check_state('idle')
        with self.assertRaisesRegex(gcode.CommandError, 'armed'):
            self.run_cmd('LASER_SIMULATE POWER=1')
        self.run_cmd('LASER_ARM')
        self.check_state('armed')
        self.run_cmd('LASER_SIMULATE POWER=0.25 DURATION=2')
        self.check_state('active', .25)
        timer = self.reactor.register_timer.return_value
        self.reactor.update_timer.assert_called_with(timer, 102.)
        self.gc.respond_info = Mock()
        self.run_cmd('GET_LASER_STATUS')
        self.assertIn('simulation=true', self.gc.respond_info.call_args[0][0])
        expire = self.reactor.register_timer.call_args[0][0]
        self.assertEqual(expire(102.), self.reactor.NEVER)
        self.check_state('idle')
        self.th.move.assert_not_called()

    def test_reject_invalid_or_busy(self):
        for params in ('POWER=0', 'POWER=-1', 'POWER=1.1', 'POWER=nan',
                       'POWER=1 DURATION=inf', 'POWER=1 DURATION=11',
                       'POWER=1 DURATION=0', 'DURATION=1'):
            self.run_cmd('LASER_ARM')
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_SIMULATE ' + params)
            self.check_state('idle')
        self.run_cmd('LASER_ARM')
        self.th.check_busy.return_value = (2., 1., True)
        with self.assertRaisesRegex(gcode.CommandError, 'movement'):
            self.run_cmd('LASER_SIMULATE POWER=1')
        self.check_state('idle')

    def test_interruptions(self):
        for cmd in ('LASER_OFF', 'LASER_DISARM', 'CANCEL_PRINT', 'FOCUS_UP'):
            self.run_cmd('LASER_ARM')
            self.run_cmd('LASER_SIMULATE POWER=1')
            self.run_cmd(cmd)
            self.check_state('idle')
        for event in ('homing:homing_move_begin', 'virtual_sdcard:start',
                      'toolhead:sync_print_time', 'idle_timeout:idle'):
            self.run_cmd('LASER_ARM')
            self.run_cmd('LASER_SIMULATE POWER=1')
            self.printer.send_event(event)
            self.check_state('idle')
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        self.objects['pause_resume'].send_pause_command()
        self.check_state('idle')

    def test_command_fault(self):
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('SET_MACHINE_MODE MODE=invalid')
        self.run_cmd('LASER_OFF')
        self.check_state('fault')
        with self.assertRaisesRegex(gcode.CommandError, 'fault'):
            self.run_cmd('LASER_SIMULATE POWER=1')
        self.run_cmd('RESET_MACHINE_FAULT')
        self.check_state('idle')

    def test_shutdown(self):
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        self.printer.send_event('klippy:shutdown')
        self.printer.send_event('klippy:disconnect')
        self.check_state('fault')

    def test_pending_change_and_cancel(self):
        self.run_cmd('LASER_ARM')
        self.run_cmd('LASER_SIMULATE POWER=1')
        self.run_cmd('PRINTER_MODE')
        self.check_state('disabled')
        self.run_cmd('GET_MACHINE_SAFETY')
        self.run_cmd('LASER_DISARM')
        with self.assertRaisesRegex(gcode.CommandError, 'Tool change pending'):
            self.run_cmd('LASER_ARM')
        with self.assertRaisesRegex(gcode.CommandError, 'Tool change pending'):
            self.run_cmd('FOCUS_UP')
        self.run_cmd('CANCEL_TOOL_CHANGE')
        self.check_state('idle')

    def test_printer_mode(self):
        self.run_cmd('PRINTER_MODE')
        self.boot()
        with self.assertRaisesRegex(gcode.CommandError, 'disabled'):
            self.run_cmd('LASER_ARM')
        with self.assertRaisesRegex(gcode.CommandError, 'disabled'):
            self.run_cmd('LASER_SIMULATE POWER=1')
        self.check_state('disabled')

    def test_safety_macros(self):
        sample = ROOT / 'config/ender3-s1-pro-modes/laser-mode.cfg'
        macros = sample.read_text().split('[laser]', 1)[1]
        self.path.write_text(self.path.read_text().replace(
            '[laser]', '[laser]' + macros))
        self.boot()
        self.printer.get_reactor().monotonic.return_value = 100.
        self.run_cmd('ARM_LASER')
        self.check_state('armed')
        self.gc.respond_info = Mock()
        self.run_cmd('SAFETY_STATUS')
        self.assertIn('state=armed', self.gc.respond_info.call_args[0][0])
        self.run_cmd('DISARM_LASER')
        self.check_state('idle')

    def test_arm_timeout(self):
        self.run_cmd('LASER_ARM')
        timer = self.reactor.register_timer.return_value
        self.reactor.update_timer.assert_called_with(timer, 160.)
        expire = self.reactor.register_timer.call_args[0][0]
        self.assertEqual(expire(160.), self.reactor.NEVER)
        self.check_state('idle')
        self.run_cmd('LASER_ARM')
        self.reactor.monotonic.return_value = 160.
        with self.assertRaisesRegex(gcode.CommandError, 'expired'):
            self.run_cmd('LASER_SIMULATE POWER=1')
        self.check_state('idle')

    def test_invalid_arm_timeout(self):
        data = self.path.read_text()
        for value in ('0', '-1', 'nan', 'inf'):
            self.path.write_text(data.replace(
                '[laser]', '[laser]\narm_timeout: ' + value))
            with self.assertRaisesRegex(configfile.error, 'arm_timeout'):
                self.boot()

    def test_disarm_on_restart(self):
        self.run_cmd('LASER_ARM')
        self.printer.send_event('gcode:request_restart', 100.)
        self.check_state('disabled')
        self.boot()
        self.check_state('idle')

    def test_interlock(self):
        self.path.write_text(self.path.read_text().replace(
            '[laser]', '[laser]\ninterlock_pin: test_input'))
        self.boot()
        self.printer.get_reactor().monotonic.return_value = 100.
        args = self.objects['buttons'].register_buttons.call_args[0]
        self.assertEqual(args[0], ['test_input'])
        changed = args[1]
        with self.assertRaisesRegex(gcode.CommandError, 'unknown'):
            self.run_cmd('LASER_ARM')
        changed(100., True)
        for active in (False, True):
            self.run_cmd('LASER_ARM')
            if active:
                self.run_cmd('LASER_SIMULATE POWER=1')
            changed(101., False)
            self.check_state('fault')
            with self.assertRaisesRegex(gcode.CommandError, 'open'):
                self.run_cmd('RESET_MACHINE_FAULT')
            changed(102., True)
            self.check_state('fault')
            self.run_cmd('RESET_MACHINE_FAULT')
            self.check_state('idle')

    def test_reject_physical_pin(self):
        self.path.write_text(self.path.read_text().replace(
            '[laser]', '[laser]\npin: PC0'))
        with self.assertRaisesRegex(configfile.error, 'pin'):
            self.boot()


if __name__ == '__main__':
    unittest.main()
