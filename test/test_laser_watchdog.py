# Host fault injection and native tests of the GPIO command handlers.
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import Mock

from test_machine_mode_switching import ModeFixture, configfile, gcode


class HeartbeatTest(ModeFixture):
    def setUp(self):
        super().setUp()
        data = self.path.read_text().replace(
            'mode: printer', 'mode: laser\nshared_fan_pin: PC0')
        self.path.write_text(data + '[laser]\nenable_pwm: True\n')
        self.boot()
        self.laser = self.objects['laser']
        self.guard = self.laser.watchdog
        self.send = self.guard.command.send
        self.reactor = self.printer.get_reactor()
        self.reactor.NEVER = 1.e16
        self.reactor.monotonic.return_value = 100.
        self.printer.invoke_shutdown.side_effect = self.shutdown

    def shutdown(self, reason, details=None):
        self.printer.is_shutdown.return_value = True
        self.printer.send_event('klippy:shutdown')
        self.printer.send_event('klippy:analyze_shutdown', reason,
                                details or {})

    def tick(self, now):
        self.reactor.monotonic.return_value = now
        return self.guard._tick(now)

    def test_requires_matching_firmware(self):
        self.mcu.add_config_cmd.assert_called_once_with(
            'config_laser_watchdog oid=7')
        self.mcu.register_serial_response.assert_any_call(
            self.guard._response, 'laser_heartbeat_state oid=%c clock=%u', 7)
        self.mcu.try_lookup_command.return_value = None
        with self.assertRaisesRegex(configfile.error, 'WANT_LASER_WATCHDOG'):
            self.guard._build_config()

    def test_simulation_and_disarm(self):
        self.run_cmd('LASER_ARM\nM4 S500\nM5')
        self.send.assert_not_called()
        self.run_cmd('LASER_ARM PWM=1')
        self.send.assert_called_once_with([7, 100500000])
        self.run_cmd('LASER_DISARM')
        self.guard._ack(100500000)
        self.assertEqual(self.guard.status(), 'idle')
        self.assertEqual(self.tick(101.), self.reactor.NEVER)
        self.assertEqual(self.send.call_count, 1)

    def test_renewal_and_stale_ack(self):
        self.run_cmd('LASER_ARM PWM=1')
        self.guard._response({'clock': 100500000})
        self.reactor.register_async_callback.call_args.args[0](100.01)
        self.assertEqual(self.guard.status(), 'confirmed')
        self.tick(100.1)
        self.send.assert_called_with([7, 100600000])
        self.guard._ack(100500000)
        self.tick(100.2)
        self.assertEqual(self.send.call_count, 2)
        self.assertEqual(self.guard.status(), 'waiting')
        self.tick(100.51)
        self.assertEqual(self.laser.fault, 'Laser heartbeat response timeout')
        self.assertFalse(self.laser.pwm_armed)
        self.assertEqual(self.tick(101.), self.reactor.NEVER)

    def test_host_stall(self):
        self.run_cmd('LASER_ARM PWM=1')
        self.guard._ack(100500000)
        self.tick(101.)
        self.assertEqual(self.laser.fault, 'Laser host heartbeat delayed')
        self.assertEqual(self.send.call_count, 1)
        self.pin.set_pwm.assert_not_called()

    def test_stale_arm_before_tick(self):
        self.run_cmd('LASER_ARM PWM=1')
        self.reactor.monotonic.return_value = 101.
        with self.assertRaisesRegex(gcode.CommandError, 'watchdog'):
            self.run_cmd('M3 S100')
        self.pin.set_pwm.assert_not_called()

    def test_send_failure(self):
        self.send.side_effect = IOError('connection failure')
        with self.assertRaisesRegex(gcode.CommandError, 'heartbeat'):
            self.run_cmd('LASER_ARM PWM=1')
        self.assertEqual(self.laser.state, 'fault')
        self.assertFalse(self.laser.pwm_armed)
        self.assertEqual(self.guard.status(), 'idle')

    def test_emergency_stop_and_fresh_start(self):
        self.run_cmd('LASER_ARM PWM=1\nM3 S100\nM112')
        self.assertIn('M112', self.laser.fault)
        self.assertEqual(self.tick(100.1), self.reactor.NEVER)
        self.boot()
        laser = self.objects['laser']
        self.assertEqual(laser.state, 'idle')
        self.assertFalse(laser.pwm_armed)
        self.assertEqual(laser.watchdog.status(), 'idle')
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('M3 S100')
        self.pin.set_pwm.assert_not_called()

    def test_status_after_shutdown(self):
        self.run_cmd('LASER_ARM PWM=1\nM3 S100')
        self.shutdown('MCU shutdown', {'reason': 'Laser host watchdog expired'})
        self.gc.respond_info = Mock()
        for query in ('GET_MACHINE_SAFETY', 'GET_LASER_STATUS'):
            self.run_cmd(query)
            msg = self.gc.respond_info.call_args.args[0]
            self.assertIn('Laser host watchdog expired', msg)
            self.assertIn('host_watchdog=idle', msg)
        self.assertNotIn('LASER_ARM', self.gc.gcode_handlers)
        self.assertNotIn('RESET_MACHINE_FAULT', self.gc.gcode_handlers)
        self.assertEqual(self.laser.pwm.duty, 0.)

    def test_interlock_during_stop_latency(self):
        self.run_cmd('LASER_ARM PWM=1\nM3 S200\nM5')
        self.laser._interlock_changed(100.05, False)
        self.printer.invoke_shutdown.assert_called_once_with('Interlock opened')
        self.assertEqual(self.laser.fault, 'Interlock opened')


class NativeWatchdogTest(unittest.TestCase):
    def test_gpio_watchdog(self):
        source = Path(__file__).resolve().with_name('laser_watchdog.c')
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / 'board').mkdir()
            for name in ('gpio.h', 'irq.h', 'misc.h'):
                (root / 'board' / name).touch()
            (root / 'autoconf.h').write_text(
                '#define CONFIG_WANT_LASER_WATCHDOG 1\n')
            if os.name == 'nt' and shutil.which('cl') and os.getenv('INCLUDE'):
                command = ['cl', '/nologo', '/std:c11', '/I.', str(source)]
                program = root / 'laser_watchdog.exe'
            elif shutil.which('cc'):
                program = root / 'laser_watchdog.exe'
                command = ['cc', '-std=c11', '-I.', str(source),
                           '-o', str(program)]
            else:
                self.skipTest('Requires cc or a Visual Studio developer shell')
            subprocess.run(command, cwd=tmp, check=True)
            subprocess.run([str(program)], cwd=tmp, check=True)
