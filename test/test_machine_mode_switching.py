# Exercise the Klipper command, macro and autosave paths without hardware.
from contextlib import nullcontext
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'klippy'))
import configfile, gcode, webhooks
from extras import gcode_macro, heaters, machine_mode


class SwitchTest(unittest.TestCase):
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
        self.objects = {'toolhead': self.th}
        printer.lookup_object = self.objects.get
        printer.lookup_objects.side_effect = self.objects.items
        printer.load_object.side_effect = lambda cfg, key: self.objects[key]
        self.gc = self.objects['gcode'] = gcode.GCodeDispatch(printer)
        self.config = self.objects['configfile'] = configfile.PrinterConfig(printer)
        cfg = self.config.read_main_config()
        manager = self.objects['heaters'] = heaters.PrinterHeaters(cfg)
        self.nozzle = manager.heaters['extruder'] = Mock()
        self.mode = self.objects['machine_mode'] = machine_mode.load_config(
            cfg.getsection('machine_mode'))
        self.objects['gcode_macro'] = gcode_macro.load_config(cfg)
        for section in cfg.get_prefix_sections('gcode_macro '):
            self.objects[section.get_name()] = gcode_macro.load_config_prefix(section)
        self.config.check_unused_options(cfg)
        self.gc._handle_ready()
        self.run_cmd = self.gc.run_script_from_command

    def check_buttons(self, focus):
        self.objects['webhooks'] = Mock()
        request = Mock()
        webhooks.QueryStatusHelper(self.printer)._handle_list(request)
        names = request.send.call_args[0][0]['objects']
        buttons = {name.split()[1] for name in names
                   if name.startswith('gcode_macro ')}
        expected = {'PRINTER_MODE', 'LASER_MODE', 'MACHINE_MODE_STATUS'}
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
        self.check_buttons(False)
        self.run_cmd('LASER_MODE')
        self.assertEqual(self.mode.mode, 'printer')
        self.nozzle.set_temp.assert_called_once_with(0.)
        self.printer.send_event.assert_any_call('gcode:request_restart',
                                                self.th.get_last_move_time())
        self.printer.request_exit.assert_called_once_with('restart')
        # Windows cannot rename a second backup over the first in one second.
        next(self.path.parent.glob('printer-*.cfg')).rename(
            self.path.with_name('first-backup.cfg'))
        self.boot()
        self.assertEqual(self.mode.mode, 'laser')
        self.check_buttons(True)
        self.gc.respond_info = Mock()
        self.run_cmd('MACHINE_MODE_STATUS')
        self.assertIn('mode=laser', self.gc.respond_info.call_args[0][0])
        for button, amount in [('FOCUS_DOWN', -1.), ('FOCUS_UP', 1.),
                               ('FOCUS_DOWN_FINE', -.1), ('FOCUS_UP_FINE', .1)]:
            self.th.get_position.return_value = [0.] * 4
            self.run_cmd(button)
            self.th.move.assert_called_with([0., 0., amount, 0.], 1., focus=True)
        self.run_cmd('PRINTER_MODE')
        self.boot()
        self.assertEqual(self.mode.mode, 'printer')
        self.assertNotIn('LASER_FOCUS', self.gc.ready_gcode_handlers)
        self.check_buttons(False)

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
        self.assertEqual(self.config.get_status(0.)['save_config_pending_items'],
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
        self.path.with_name('other.cfg').write_text('[machine_mode]\nmode: printer\n')
        original = self.path.read_text() + '[include other.cfg]\n'
        self.path.write_text(original)
        self.boot()
        with self.assertRaisesRegex(gcode.CommandError, 'conflicts'):
            self.run_cmd('LASER_MODE')
        self.assertFalse(self.config.get_status(0.)['save_config_pending'])
        self.assertEqual(self.path.read_text(), original)
        self.printer.request_exit.assert_not_called()


if __name__ == '__main__':
    unittest.main()
