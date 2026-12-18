# Host-side regression tests for conditional includes and SAVE_CONFIG.
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'klippy'))
import configfile, gcode, pins, stepper
from extras import machine_mode


class ConditionalTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.path = self.root / 'printer.cfg'
        self.printer = Mock(command_error=gcode.CommandError)
        self.printer.get_start_args.return_value = {
            'config_file': str(self.path)}
        self.gc = Mock()
        self.objects = {'gcode': self.gc}
        self.printer.lookup_object = self.objects.get
        self.gcmd = Mock(error=gcode.CommandError)

    def read(self):
        self.cfg = configfile.PrinterConfig(self.printer)
        return self.cfg.read_main_config()

    def select(self, mode):
        self.cfg.save_startup_option(self.gcmd, 'machine_mode', 'mode', mode)
        self.gc.request_restart.assert_not_called()
        self.gc.reset_mock()
        return self.read()

    def test_s1_profiles_and_calibration(self):
        for path in (ROOT / 'config/ender3-s1-pro-modes').glob('*.cfg'):
            shutil.copy(path, self.root)
        with self.path.open('a') as f:
            f.write(configfile.AUTOSAVE_HEADER + '#*# [bed_mesh default]\n'
                    '#*# version = 1\n#*# [extruder]\n'
                    '#*# pressure_advance = 0.04\n')
        printer = self.read()
        stock = self.cfg.read_config(str(
            ROOT / 'config/printer-creality-ender3-s1-2021.cfg'))
        for section in stock.fileconfig.sections():
            for key, value in stock.fileconfig.items(section):
                if (section, key) == ('printer', 'max_accel'):
                    continue
                self.assertEqual(printer.fileconfig.get(section, key), value)
        self.assertEqual(printer.getsection('printer').getfloat('max_accel'),
                         500.)
        self.assertFalse(printer.has_section('laser'))
        ppins = self.objects['pins'] = pins.PrinterPins()
        ppins.register_chip('mcu', Mock())
        machine_mode.load_config(printer.getsection('machine_mode'))
        fan = printer.getsection('heater_fan hotend_fan').get('pin')
        cmd = 'config_pwm_out pin=' + fan
        self.assertEqual(ppins.get_pin_resolver('mcu').update_command(cmd), cmd)
        self.assertFalse(printer.has_section('gcode_macro ARM_LASER'))
        laser = self.select('laser')
        self.assertEqual(laser.getsection('printer').getfloat('max_accel'),
                         500.)
        self.assertEqual(set(laser.fileconfig.sections()), {
            'printer', 'machine_mode', 'mcu', 'stepper_x', 'stepper_y',
            'stepper_z', 'pause_resume', 'laser', 'gcode_macro ARM_LASER',
            'gcode_macro DISARM_LASER', 'gcode_macro SAFETY_STATUS'})
        for name in (fan, 'FAN'):
            ppins = self.objects['pins'] = pins.PrinterPins()
            ppins.register_chip('mcu', Mock())
            resolver = ppins.get_pin_resolver('mcu')
            mode = machine_mode.load_config(laser.getsection('machine_mode'))
            ppins.allow_multi_use_pin(fan)
            resolver.alias_pin('FAN', fan)
            with self.assertRaisesRegex(pins.error, 'reserved'):
                resolver.update_command('config_pwm_out pin=' + name)
        self.objects['machine_mode'] = mode
        self.assertEqual(mode.mode, 'laser')
        with patch.object(stepper, 'PrinterStepper', return_value=Mock()):
            rail = stepper.LookupMultiRail(laser.getsection('stepper_z'))
        self.assertEqual(rail.get_endstops(), [])
        self.assertEqual(rail.get_range(), (-4., 270.))
        with self.assertRaises(gcode.CommandError):
            rail.get_homing_info()
        self.printer.load_object.assert_not_called()
        restored = self.select('printer')
        self.assertTrue(restored.has_section('bed_mesh default'))
        self.assertEqual(restored.getsection('extruder').getfloat(
            'pressure_advance'), .04)
        self.assertEqual(restored.getsection('stepper_z').get('endstop_pin'),
                         'probe:z_virtual_endstop')
        self.assertFalse(restored.has_section('laser'))

    def test_mode_precedence_before_conditional_include(self):
        (self.root / 'print.cfg').write_text('[printer]\n')
        (self.root / 'sim.cfg').write_text('[laser]\n')
        includes = ('[include_if printer print.cfg]\n'
                    '[include_if laser sim.cfg]\n[machine_mode]\n')
        for explicit, saved, expected in (
                (None, None, 'printer'), (None, 'laser', 'laser'),
                ('printer', 'laser', 'printer'),
                ('laser', 'printer', 'laser')):
            with self.subTest(explicit=explicit, saved=saved):
                data = includes
                if explicit:
                    data += 'mode: %s\n' % explicit
                if saved:
                    data += configfile.AUTOSAVE_HEADER
                    data += '#*# [machine_mode]\n#*# mode = %s\n' % saved
                self.path.write_text(data)
                cfg = self.read()
                self.assertEqual(cfg.has_section('laser'), expected == 'laser')
                self.assertEqual(cfg.has_section('printer'),
                                 expected == 'printer')
        self.path.write_text(includes + 'mode: invalid\n')
        with self.assertRaises(configfile.error):
            self.read()

    def test_pwm_fixture_uses_laser_profile(self):
        path = ROOT / 'test/klippy/laser_pwm.cfg'
        self.printer.get_start_args.return_value = {'config_file': str(path)}
        cfg = self.read()
        self.assertTrue(cfg.getsection('laser').getboolean('enable_pwm'))
        self.assertEqual(cfg.getsection('machine_mode').get('shared_fan_pin'),
                         'PC0')
        self.assertFalse(cfg.has_section('heater_fan hotend_fan'))

    def test_motion_fixture(self):
        path = ROOT / 'test/klippy/laser_motion.cfg'
        self.printer.get_start_args.return_value = {'config_file': str(path)}
        cfg = self.read()
        laser = cfg.getsection('laser')
        self.assertTrue(laser.getboolean('enable_pwm'))
        self.assertTrue(laser.getboolean('enable_motion_sync'))
        self.assertTrue(laser.getboolean('continuous_motion'))
        self.assertEqual(cfg.getsection('machine_mode').get('mode'), 'laser')
        self.assertFalse(cfg.has_section('heater_fan hotend_fan'))

    def test_conflict_fixture_rejects_fan_pin(self):
        # SHOULD_FAIL in the native runner accepts any startup failure.
        # Check that the fixture parses and exercises the intended conflict.
        path = ROOT / 'test/klippy/conditional_laser_conflict.cfg'
        self.printer.get_start_args.return_value = {'config_file': str(path)}
        cfg = self.read()
        ppins = self.objects['pins'] = pins.PrinterPins()
        ppins.register_chip('mcu', Mock())
        mode = machine_mode.load_config(cfg.getsection('machine_mode'))
        self.assertEqual(mode.mode, 'laser')
        self.assertTrue(cfg.has_section('laser'))
        fan = cfg.getsection('fan').get('pin')
        with self.assertRaisesRegex(pins.error, 'PC0 is reserved'):
            ppins.get_pin_resolver('mcu').update_command(
                'config_pwm_out pin=' + fan)

    def test_shared_pin_scope_without_simulator(self):
        self.path.write_text('[machine_mode]\nmode: laser\n'
                             'shared_fan_pin: PC0\n[printer]\n'
                             'kinematics: cartesian\n')
        ppins = self.objects['pins'] = pins.PrinterPins()
        for chip in ('mcu', 'aux'):
            ppins.register_chip(chip, Mock())
        machine_mode.load_config(self.read().getsection('machine_mode'))
        cmd = 'config_digital_out pin=PC0'
        with self.assertRaisesRegex(pins.error, 'reserved'):
            ppins.get_pin_resolver('mcu').update_command(cmd)
        self.assertEqual(ppins.get_pin_resolver('aux').update_command(cmd),
                         cmd)

    def test_nested_glob_order_and_inactive_paths(self):
        self.path.write_text('[include common.cfg]\n[machine_mode]\n')
        (self.root / 'common.cfg').write_text(
            '[include_if laser missing.cfg]\n[include_if laser printer.cfg]\n'
            '[include_if printer parts/*.cfg]\n')
        parts = self.root / 'parts'
        parts.mkdir()
        (parts / 'b.cfg').write_text('[printer]\nmax_velocity: 200\n')
        (parts / 'a.cfg').write_text('[printer]\nmax_velocity: 100\n')
        self.assertEqual(self.read().getint('max_velocity'), 200)
        before = self.path.read_bytes()
        with self.assertRaisesRegex(gcode.CommandError, 'missing.cfg'):
            self.select('laser')
        self.assertEqual(self.path.read_bytes(), before)
        self.gc.request_restart.assert_not_called()

    def test_invalid_includes(self):
        (self.root / 'override.cfg').write_text('[machine_mode]\nmode: laser\n')
        for header in ('include_if', 'include_if laser', 'include_if cnc x.cfg',
                       'include_if printer printer.cfg',
                       'include_if printer override.cfg'):
            self.path.write_text('[machine_mode]\n[%s]\n' % header)
            with self.assertRaises(configfile.error, msg=header):
                self.read()
        self.path.write_text('[include_if laser no.cfg]\n')
        with self.assertRaisesRegex(configfile.error, 'machine_mode'):
            self.read()

    def test_none_endstop_requires_laser_z(self):
        for mode, axis, kin in [('printer', 'z', 'cartesian'),
                                ('laser', 'x', 'cartesian'),
                                ('laser', 'z', 'delta')]:
            self.path.write_text('[printer]\nkinematics: %s\n[machine_mode]\n'
                                 'mode: %s\n[stepper_%s]\nendstop_pin: none\n'
                                 'position_max: 100\n' % (kin, mode, axis))
            cfg = self.read()
            self.objects['machine_mode'] = machine_mode.load_config(
                cfg.getsection('machine_mode'))
            with self.assertRaisesRegex(configfile.error, 'endstop_pin'):
                stepper.GenericPrinterRail(cfg.getsection('stepper_' + axis))


if __name__ == '__main__':
    unittest.main()
