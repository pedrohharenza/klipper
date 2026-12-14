# Startup machine mode selection
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import math

RESTRICTIONS = {
    'printer': (),
    'laser': ('Heating', 'Extrusion', 'Z homing', 'Z movement'),
}

def allows(printer, operation):
    mode = printer.lookup_object('machine_mode', None)
    return mode is None or operation not in RESTRICTIONS[mode.mode]

def require(printer, operation):
    if not allows(printer, operation):
        mode = printer.lookup_object('machine_mode')
        raise printer.command_error("%s is disabled in %s mode"
                                    % (operation, mode.mode))

class MachineMode:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.mode = config.getchoice('mode', list(RESTRICTIONS), 'printer')
        self.z_mode = config.getchoice('laser_z_mode',
                                       ['disabled', 'relative'], 'disabled')
        self.z_speed = config.getfloat('laser_z_speed', 1., above=0.)
        self.z_limit = config.getfloat('laser_z_max_travel', 5., above=0.)
        if any(math.isnan(v) or math.isinf(v)
               for v in (self.z_speed, self.z_limit)):
            raise config.error("Laser Z speed and travel must be finite")
        self.z_offset = 0.
        if self.mode == 'laser' and self.z_mode == 'relative':
            kin = config.getsection('printer').get('kinematics')
            if kin not in ('cartesian', 'corexy'):
                raise config.error("Relative laser focus requires cartesian"
                                   " or corexy kinematics")
            gcode = self.printer.lookup_object('gcode')
            gcode.register_command('LASER_FOCUS', self.cmd_LASER_FOCUS,
                                   desc=self.cmd_LASER_FOCUS_help)
    def check_focus_move(self, move):
        if self.mode != 'laser' or self.z_mode != 'relative':
            raise move.move_error("Relative laser focus is disabled")
        if not move.axes_d[2] or any(move.axes_d[:2] + move.axes_d[3:]):
            raise move.move_error("Expected a Z-only focus adjustment")
        distance = move.axes_d[2]
        if not (abs(distance) <= self.z_limit
                and abs(self.z_offset + distance) <= self.z_limit):
            raise move.move_error("Laser focus exceeds laser_z_max_travel")
        kin = move.toolhead.get_kinematics()
        move.limit_speed(min(self.z_speed, kin.max_z_velocity), kin.max_z_accel)
    cmd_LASER_FOCUS_help = "Jog unhomed Z by a signed distance in mm"
    def cmd_LASER_FOCUS(self, gcmd):
        distance = gcmd.get_float('Z')
        if not 1.e-9 <= abs(distance) <= self.z_limit:
            raise gcmd.error("Expected nonzero Z within laser_z_max_travel")
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if sd is not None and sd.is_active():
            raise gcmd.error("Cannot adjust focus during a virtual SD job")
        toolhead = self.printer.lookup_object('toolhead')
        now = self.printer.get_reactor().monotonic()
        print_time, estimated, empty = toolhead.check_busy(now)
        if not empty or print_time > estimated:
            raise gcmd.error("Wait for movement to finish before adjusting focus")
        pos = toolhead.get_position()
        pos[2] += distance
        toolhead.move(pos, self.z_speed, focus=True)
        self.z_offset += distance
        self.printer.send_event("toolhead:manual_move")
        toolhead.wait_moves()
    def get_status(self, eventtime):
        return {'mode': self.mode, 'laser_z_mode': self.z_mode,
                'laser_z_offset': self.z_offset}

def load_config(config):
    return MachineMode(config)
