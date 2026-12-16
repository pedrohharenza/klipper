# Test the PWM path through the command dispatcher with a simulated MCU.
from test_machine_mode_switching import ModeFixture, configfile, gcode, pins
from unittest.mock import call


class PWMTest(ModeFixture):
    def setUp(self):
        super().setUp()
        self.data = self.path.read_text().replace(
            'mode: printer', 'mode: laser\nshared_fan_pin: PC0')
        self.data += ('[virtual_sdcard]\npath: %s\n[laser]\n'
                      's_max: 255\nenable_pwm: True\n' % self.path.parent)
        self.configure(self.data)

    def configure(self, data):
        self.path.write_text(data)
        self.boot()
        self.laser = self.objects['laser']
        self.pwm = self.laser.pwm
        self.reactor = self.printer.get_reactor()
        self.reactor.monotonic.return_value = 100.
        self.reactor.NEVER = 1.e16

    def test_setup_and_exclusive_pin(self):
        kind, params = self.mcu.setup_pin.call_args[0]
        self.assertEqual((kind, params['pin'], params['invert']),
                         ('pwm', 'PC0', 0))
        self.pin.setup_start_value.assert_called_once_with(0., 0.)
        self.pin.setup_max_duration.assert_called_once_with(.5)
        self.pin.setup_cycle_time.assert_called_once_with(.001)
        self.pin.set_pwm.assert_not_called()
        ppins = self.objects['pins']
        resolver = ppins.get_pin_resolver('mcu')
        cmd = 'config_digital_out oid=1 pin=PC0'
        self.assertEqual(resolver.update_command(cmd), cmd)
        ppins.allow_multi_use_pin('PC0')
        resolver.alias_pin('FAN', 'PC0')
        for pin in ('PC0', 'FAN'):
            with self.assertRaises(pins.error):
                resolver.update_command('config_pwm_out pin=' + pin)

    def test_remapped_pin(self):
        resolver = self.objects['pins'].get_pin_resolver('mcu')
        resolver.alias_pin('PC0', 'PC1')
        with self.assertRaises(pins.error):
            resolver.update_command('config_digital_out pin=PC0')

    def test_default_and_printer(self):
        with self.assertRaisesRegex(gcode.CommandError, 'motion sync'):
            self.run_cmd('LASER_ARM MOTION=1')
        self.configure(self.data.replace('enable_pwm: True', ''))
        self.mcu.setup_pin.assert_not_called()
        with self.assertRaisesRegex(gcode.CommandError, 'disabled'):
            self.run_cmd('LASER_ARM PWM=1')
        self.configure(self.data.replace('mode: laser', 'mode: printer')
                       + 'enable_motion_sync: True\n')
        self.mcu.setup_pin.assert_not_called()
        self.assertNotIn('M3', self.gc.ready_gcode_handlers)
        self.objects['pins'].setup_pin('pwm', 'PC0')

    def test_config_validation(self):
        with self.assertRaisesRegex(configfile.error, 'shared_fan_pin'):
            self.configure(self.data.replace('shared_fan_pin: PC0', ''))
        for cycle in ('0', 'nan', 'inf', '.026'):
            with self.assertRaisesRegex(configfile.error, 'pwm_cycle_time'):
                self.configure(self.data + 'pwm_cycle_time: %s\n' % cycle)

    def test_preview_isolation(self):
        self.run_cmd('LASER_ARM\nM3 S255\nM4 S100\nG1 X1\nM5')
        self.run_cmd('LASER_ARM\nLASER_SIMULATE POWER=1\nLASER_OFF')
        self.path.with_name('test.gcode').write_text('M3 S255\nM5\n')
        sd = self.objects['virtual_sdcard']
        self.gc.get_mutex().test.return_value = False
        self.run_cmd('LASER_ARM\nSDCARD_PRINT_FILE FILENAME=test.gcode')
        sd.work_handler(100.)
        self.assertEqual(self.laser.file_state, 'complete')
        self.pwm.output_cmd.send.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_rejected_commands(self):
        for line in ('M3', 'M3 S256', 'M3 S-1', 'M3 S1 S2', 'M4 S255',
                     'S255', 'G1 X1', 'LASER_SIMULATE POWER=1',
                     'SDCARD_PRINT_FILE FILENAME=test.gcode'):
            self.run_cmd('LASER_ARM PWM=1')
            with self.assertRaises(gcode.CommandError, msg=line):
                self.run_cmd(line)
            self.assertEqual(self.laser.state, 'idle')
        self.run_cmd('LASER_ARM PWM=1\nM3 S0')
        self.pwm.output_cmd.send.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_timeout_and_scale(self):
        self.run_cmd('LASER_ARM PWM=1\nM03S51')
        self.assertEqual(self.pwm.output_cmd.send.call_args_list, [
            call([7, 100100000, 200]), call([7, 100350000, 0])])
        status = self.laser.get_status(100.)
        self.assertFalse(status['simulation'])
        self.assertEqual(status['pwm_duty'], .2)
        self.reactor.update_timer.assert_called_with(self.laser.timer, 100.35)
        self.reactor.monotonic.return_value = 100.35
        self.laser._expire(100.35)
        self.pwm.cancel_cmd.send.assert_called_once_with([7, 1])
        self.pwm._ack(1)
        self.assertEqual(self.laser.state, 'idle')
        self.assertEqual(self.laser.get_status(101.)['pwm_duty'], 0.)

    def test_early_stop(self):
        for stop in ('M5', 'M05', 'LASER_OFF', 'LASER_DISARM'):
            self.run_cmd('LASER_ARM PWM=1\nM3 S255\n' + stop)
            token = self.pwm.token
            self.pwm.cancel_cmd.send.assert_called_with([7, token])
            self.pwm._ack(token - 1)
            self.assertEqual(self.laser.state, 'stopping')
            self.assertFalse(self.laser.get_status(100.)['simulation'])
            self.assertEqual(self.pwm.duty, 1.)
            with self.assertRaises(gcode.CommandError):
                self.run_cmd('LASER_ARM PWM=1')
            self.pwm._response({'token': token})
            self.reactor.register_async_callback.call_args.args[0](100.01)
            self.assertEqual(self.laser.state, 'idle')
            self.assertEqual(self.pwm.duty, 0.)
            self.reactor.monotonic.return_value += 1.

    def test_missing_confirmation(self):
        self.run_cmd('LASER_ARM PWM=1\nM3 S255\nM5\nM5')
        self.pwm.cancel_cmd.send.assert_called_once_with([7, 1])
        self.pwm._timeout(100.5)
        self.printer.invoke_shutdown.assert_called_once_with(
            'Laser stop not confirmed')

    def test_failed_end_schedule(self):
        def shutdown(reason):
            self.printer.is_shutdown.return_value = True
            self.printer.send_event('klippy:shutdown')
        self.printer.invoke_shutdown.side_effect = shutdown
        self.pwm.output_cmd.send.side_effect = [None, IOError('failed')]
        with self.assertRaisesRegex(gcode.CommandError, 'schedule'):
            self.run_cmd('LASER_ARM PWM=1\nM3 S128')
        self.assertEqual(self.laser.state, 'fault')
        self.printer.invoke_shutdown.assert_called_once_with(
            'Unable to schedule laser PWM')

    def test_ordered_queue_and_old_firmware(self):
        commands = self.mcu.lookup_command.call_args_list
        self.assertEqual(len(commands), 3)
        self.assertTrue(all(c.kwargs['cq'] is commands[0].kwargs['cq']
                            for c in commands))
        self.mcu.try_lookup_command.return_value = None
        with self.assertRaisesRegex(configfile.error, 'laser_cancel'):
            self.pwm.build_commands(7, None)

    def test_expired_or_busy(self):
        self.run_cmd('LASER_ARM PWM=1')
        self.reactor.monotonic.return_value += 61.
        with self.assertRaisesRegex(gcode.CommandError, 'expired'):
            self.run_cmd('M3 S255')
        self.run_cmd('LASER_ARM PWM=1')
        self.th.check_busy.return_value = (2., 1., True)
        with self.assertRaisesRegex(gcode.CommandError, 'movement'):
            self.run_cmd('M3 S255')
        self.pwm.output_cmd.send.assert_not_called()
        self.pin.set_pwm.assert_not_called()

    def test_failed_stop_requests_shutdown(self):
        self.run_cmd('LASER_ARM PWM=1\nM3 S255')
        self.pwm.cancel_cmd.send.side_effect = IOError('output failure')
        self.run_cmd('M5')
        self.printer.invoke_shutdown.assert_called_once_with(
            'Unable to stop laser PWM')

    def test_interruptions(self):
        for event in ('pause_resume:pause', 'pause_resume:cancel',
                      'machine_mode:prepare_change', 'gcode:request_restart',
                      'klippy:disconnect', 'gcode:command_error'):
            self.configure(self.data)
            self.run_cmd('LASER_ARM PWM=1\nM3 S255')
            self.printer.send_event(event)
            self.pwm.cancel_cmd.send.assert_called_once_with([7, 1])
            self.assertFalse(self.laser.pwm_armed)

    def test_interlock_and_shutdown(self):
        self.configure(self.data + 'interlock_pin: PA1\n')
        with self.assertRaisesRegex(gcode.CommandError, 'interlock'):
            self.run_cmd('LASER_ARM PWM=1')
        self.laser._interlock_changed(100., True)
        self.run_cmd('LASER_ARM PWM=1\nM3 S255')
        self.laser._interlock_changed(100., False)
        self.pwm.cancel_cmd.send.assert_called_once_with([7, 1])
        self.assertEqual(self.laser.state, 'fault')
        self.configure(self.data)
        self.run_cmd('LASER_ARM PWM=1\nM3 S255')
        self.printer.is_shutdown.return_value = True
        self.printer.send_event('klippy:shutdown')
        self.assertEqual(self.laser.state, 'fault')
        self.assertEqual(self.laser.pwm.duty, 0.)
        self.pwm.cancel_cmd.send.assert_not_called()
