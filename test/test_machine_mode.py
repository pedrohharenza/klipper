# Host-side checks without an MCU or a running printer.
import configparser
import os
import sys
import threading
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'klippy'))
import configfile, gcode
from extras import force_move, gcode_move, heater_bed, heaters, homing
from extras import homing_override
from extras import machine_mode, pid_calibrate, safe_z_home
from kinematics import cartesian, corexy, extruder

# Exercise the real motion planner without loading the Linux serial driver.
with patch.dict(sys.modules, {'mcu': Mock()}):
    import toolhead


def command(name, **params):
    return gcode.GCodeCommand(Mock(), name, name, params, False)


class ModeTest(unittest.TestCase):
    def setUp(self):
        self.printer = Mock(command_error=gcode.CommandError)
        self.printer.is_shutdown.return_value = False
        self.toolhead = Mock()
        self.objects = {'toolhead': self.toolhead, 'stepper_enable': Mock(),
                        'gcode': Mock()}
        self.printer.lookup_object = self.objects.get
        self.home = self.component(homing.PrinterHoming).cmd_G28
        self.kin = self.toolhead.get_kinematics()
        self.heater = self.component(heaters.Heater)
        self.heater.lock = threading.Lock()
        self.heater.min_temp, self.heater.max_temp = 0., 250.
        self.heater.target_temp = 0.

    def component(self, cls):
        obj = cls.__new__(cls)
        obj.printer = self.printer
        return obj

    def configure(self, mode, kin='cartesian', **options):
        parser = configparser.RawConfigParser()
        parser.add_section('printer')
        parser.set('printer', 'kinematics', kin)
        parser.add_section('machine_mode')
        for key, value in options.items():
            parser.set('machine_mode', key, value)
        if mode is not None:
            parser.set('machine_mode', 'mode', mode)
        cfg = configfile.ConfigWrapper(self.printer, parser, {}, 'machine_mode')
        self.objects['machine_mode'] = machine_mode.load_config(cfg)
        return self.objects['machine_mode']

    def planner(self, kin_class=cartesian.CartKinematics):
        th = self.component(toolhead.ToolHead)
        self.objects['toolhead'] = th
        th.kin = self.component(kin_class)
        th.kin.limits = [(0., 200.), (0., 200.), (1., -1.)]
        th.kin.max_z_velocity, th.kin.max_z_accel = 2., 10.
        th.commanded_pos = [10., 20., 0., 0.]
        th.extra_axes = [Mock()]
        th.max_velocity, th.max_accel = 100., 500.
        th.mcr_pseudo_accel, th.junction_deviation = 250., .01
        th.print_time, th.need_check_pause = 0., 1.
        th.mcu = Mock()
        th.mcu.estimated_print_time.return_value = 1.
        th.lookahead = toolhead.LookAheadQueue()
        th.wait_moves = Mock(side_effect=th.lookahead.reset)
        return th

    def test_z_disabled(self):
        th = self.planner()
        mode = self.configure('laser')
        self.assertEqual(mode.get_status(0.)['laser_z_mode'], 'disabled')
        registered = self.objects['gcode'].register_command.call_args_list
        self.assertNotIn('LASER_FOCUS', [call[0][0] for call in registered])
        th.kin.limits[2] = (0., 200.)
        with self.assertRaisesRegex(gcode.CommandError, 'Z movement'):
            th.move([10., 20., 1., 0.], 5.)
        self.configure('printer')
        th.move([10., 20., 1., 0.], 5.)
        self.assertEqual(th.get_position()[2], 1.)

    def test_relative_focus(self):
        for name, cls in [('cartesian', cartesian.CartKinematics),
                          ('corexy', corexy.CoreXYKinematics)]:
            th = self.planner(cls)
            mode = self.configure('laser', name, laser_z_mode='relative',
                                  laser_z_max_travel='2', laser_z_speed='3')
            handler = self.objects['gcode'].register_command.call_args[0][1]
            def drain():
                move = th.lookahead.get_last()
                self.assertEqual(move.max_cruise_v2, 4.)
                self.assertEqual(move.accel, 10.)
                th.lookahead.reset()
            th.wait_moves.side_effect = drain
            handler(command('LASER_FOCUS', Z='1.5'))
            for distance in ('0.6', '-2.1', 'nan', 'inf', '0'):
                with self.assertRaises(gcode.CommandError):
                    handler(command('LASER_FOCUS', Z=distance))
            handler(command('LASER_FOCUS', Z='-2'))
            self.assertEqual(mode.get_status(0.)['laser_z_offset'], -.5)
            self.assertEqual(th.get_position(), [10., 20., -.5, 0.])
            self.assertEqual(th.kin.limits[2], (1., -1.))
            with self.assertRaisesRegex(gcode.CommandError, 'Z movement'):
                th.move([10., 20., 0., 0.], 1.)
            th.move([15., 20., -.5, 0.], 5.)
            with self.assertRaisesRegex(gcode.CommandError, 'Wait'):
                handler(command('LASER_FOCUS', Z='1'))
            self.assertEqual(mode.z_offset, -.5)

    def test_focus_configuration_and_sd_job(self):
        for options in [dict(laser_z_mode='normal'), dict(laser_z_speed='0'),
                        dict(laser_z_max_travel='nan'),
                        dict(kin='delta', laser_z_mode='relative')]:
            with self.assertRaises(configparser.Error):
                self.configure('laser', **options)
        mode = self.configure('laser', laser_z_mode='relative')
        self.objects['virtual_sdcard'] = Mock(is_active=lambda: True)
        with self.assertRaisesRegex(gcode.CommandError, 'virtual SD'):
            mode.cmd_LASER_FOCUS(command('LASER_FOCUS', Z='1'))
        self.toolhead.move.assert_not_called()

    def test_printer_defaults(self):
        for mode in ('absent', None, 'printer'):
            if mode != 'absent':
                self.configure(mode)
                status = self.objects['machine_mode'].get_status(0.)
                self.assertEqual(status['mode'], 'printer')
            self.home(command('G28'))
            state = self.kin.home.call_args[0][0]
            self.assertEqual(state.get_axes(), [0, 1, 2])
            self.heater.set_temp(180.)
            self.assertEqual(self.heater.target_temp, 180.)
            self.heater.set_temp(0.)
            tool = self.component(extruder.PrinterExtruder)
            tool.heater = Mock(can_extrude=True)
            tool.max_extrude_ratio = .5
            tool.check_move(Mock(axes_d=[10., 0., 0., 1.],
                                 axes_r=[1., 0., 0., .1]), 3)
        with self.assertRaises(configparser.Error):
            self.configure('invalid')

    def test_printer_combined_move_and_retraction(self):
        for mode in ('absent', None, 'printer'):
            with self.subTest(mode=mode):
                if mode != 'absent':
                    self.configure(mode)
                move = self.component(gcode_move.GCodeMove)
                move.axis_map = {'X': 0, 'Z': 2, 'E': 3}
                move.last_position = [0.] * 4
                move.absolute_coord = move.allow_absolute_extrude = False
                move.extrude_factor = 1.
                move.speed = 5.
                move.move_with_transform = Mock()
                move.cmd_G1(command('G1', X='10', Z='1', E='2'))
                move.move_with_transform.assert_called_once_with(
                    [10., 0., 1., 2.], 5.)
                move.cmd_G1(command('G1', E='-1'))
                move.move_with_transform.assert_called_with(
                    [10., 0., 1., 1.], 5.)

    def test_laser_homing(self):
        self.configure('laser')
        safe = self.component(safe_z_home.SafeZHoming)
        safe.prev_G28, safe.z_hop = self.home, 5.
        override = self.component(homing_override.HomingOverride)
        override.prev_G28, override.in_script = self.home, False
        for handler in (self.home, safe.cmd_G28, override.cmd_G28):
            for axes, expected in [('', [0, 1]), ('X', [0]), ('Y', [1])]:
                self.kin.home.reset_mock()
                handler(command('G28', **dict.fromkeys(axes, '')))
                self.kin.home.assert_called_once()
                self.assertEqual(self.kin.home.call_args[0][0].get_axes(),
                                 expected)
            for axes in ('Z', 'XZ', 'XYZ'):
                self.kin.home.reset_mock()
                with self.assertRaisesRegex(gcode.CommandError, 'Z homing'):
                    handler(command('G28', **dict.fromkeys(axes, '0')))
                self.kin.home.assert_not_called()
        self.toolhead.set_position.assert_not_called()
        self.toolhead.manual_move.assert_not_called()
        self.toolhead.get_position.return_value = [0.] * 4
        force = self.component(force_move.ForceMove)
        with self.assertRaisesRegex(gcode.CommandError, 'Z homing'):
            force.cmd_SET_KINEMATIC_POSITION(command('SET_KINEMATIC_POSITION'))
        self.toolhead.set_position.assert_not_called()

    def test_coupled_homing(self):
        self.configure('laser')
        self.kin.home.side_effect = lambda state: state.set_axes([0, 1, 2])
        with self.assertRaisesRegex(gcode.CommandError, 'Z homing'):
            self.home(command('G28', X=''))

    def test_heaters(self):
        self.configure('laser')
        manager = self.component(heaters.PrinterHeaters)
        manager.heaters = {'heater_bed': self.heater}
        self.objects['heaters'] = manager
        with self.assertRaisesRegex(gcode.CommandError, 'Heating'):
            self.heater.cmd_SET_HEATER_TEMPERATURE(
                command('SET_HEATER_TEMPERATURE', TARGET='60'))
        self.assertEqual(self.heater.target_temp, 0.)
        pid = self.component(pid_calibrate.PIDCalibrate)
        with self.assertRaisesRegex(gcode.CommandError, 'Heating'):
            pid.cmd_PID_CALIBRATE(command('PID_CALIBRATE', TARGET='60'))
        self.heater.target_temp = 60.
        manager.cmd_TURN_OFF_HEATERS(command('TURN_OFF_HEATERS'))
        self.assertEqual(self.heater.target_temp, 0.)

    def test_nozzle_and_bed_commands(self):
        self.configure('laser')
        self.objects['heaters'] = self.component(heaters.PrinterHeaters)
        tool = self.component(extruder.PrinterExtruder)
        self.toolhead.get_extruder.return_value = tool
        bed = self.component(heater_bed.PrinterHeaterBed)
        bed.heater = tool.heater = self.heater
        for name, handler in [('M104', tool.cmd_M104), ('M109', tool.cmd_M109),
                              ('M140', bed.cmd_M140), ('M190', bed.cmd_M190)]:
            with self.assertRaisesRegex(gcode.CommandError, 'Heating'):
                handler(command(name, S='60'))
            self.heater.target_temp = 60.
            handler(command(name, S='0'))
            self.assertEqual(self.heater.target_temp, 0.)

    def test_motion(self):
        self.configure('laser')
        move = self.component(gcode_move.GCodeMove)
        move.last_position = [0.] * 4
        move.axis_map = {'X': 0, 'E': 3}
        move.absolute_coord = False
        move.speed = 5.
        move.move_with_transform = Mock()
        for value in ('1', '-1', '0'):
            with self.assertRaisesRegex(gcode.CommandError, 'Extrusion'):
                move.cmd_G1(command('G1', X='10', E=value))
        move.move_with_transform.assert_not_called()
        move.cmd_G1(command('G1', X='5'))
        move.move_with_transform.assert_called_once_with([5., 0., 0., 0.], 5.)
        tool = self.component(extruder.PrinterExtruder)
        tool.heater = Mock(can_extrude=True)
        with self.assertRaisesRegex(gcode.CommandError, 'Extrusion'):
            tool.check_move(Mock(), 3)
        force = self.component(force_move.ForceMove)
        with self.assertRaisesRegex(gcode.CommandError, 'Extrusion'):
            force._force_enable(Mock(get_name=lambda: 'extruder1'))


if __name__ == '__main__':
    unittest.main()
