# Startup machine mode selection
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import math

RESTRICTIONS = {
    'printer': (),
    'laser': ('Heating', 'Extrusion', 'Z homing', 'Z movement'),
}

# Nested macro commands go through the same check as console commands.
PENDING_COMMANDS = frozenset((
    '', 'M105', 'M110', 'M112', 'M114', 'M115', 'M18', 'M84', 'M107',
    'STATUS', 'HELP', 'GET_POSITION', 'QUERY_ENDSTOPS', 'TURN_OFF_HEATERS',
    'LASER_OFF', 'GET_LASER_STATUS', 'GET_MACHINE_MODE', 'MACHINE_MODE_STATUS',
    'LASER_DISARM', 'GET_MACHINE_SAFETY', 'DISARM_LASER', 'SAFETY_STATUS',
    'SET_MACHINE_MODE', 'PRINTER_MODE', 'LASER_MODE', 'CANCEL_TOOL_CHANGE',
    'CANCEL_MODE_CHANGE', 'RESTART', 'FIRMWARE_RESTART',
))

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
        self.pending_mode = None
        self.shared = shared = config.get('shared_fan_pin', None)
        if shared is not None and self.mode == 'laser':
            # Reserve the physical name at MCU command resolution so even
            # aliases and duplicate_pin_override cannot assign this output.
            pins = self.printer.lookup_object('pins')
            pin = pins.parse_pin(shared)
            if not pin['pin']:
                raise config.error("Expected a physical shared_fan_pin")
            resolver = pins.get_pin_resolver(pin['chip_name'])
            self.reservation = 'laser mode (shared fan output)'
            resolver.reserve_pin(pin['pin'], self.reservation)
        self.z_mode = config.getchoice('laser_z_mode',
                                       ['disabled', 'relative'], 'disabled')
        self.z_speed = config.getfloat('laser_z_speed', 1., above=0.)
        self.z_limit = config.getfloat('laser_z_max_travel', 5., above=0.)
        if any(math.isnan(v) or math.isinf(v)
               for v in (self.z_speed, self.z_limit)):
            raise config.error("Laser Z speed and travel must be finite")
        self.z_offset = 0.
        self.kin = config.getsection('printer').get('kinematics')
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('GET_MACHINE_MODE', self.cmd_GET_MACHINE_MODE,
                               desc=self.cmd_GET_MACHINE_MODE_help)
        gcode.register_command('SET_MACHINE_MODE', self.cmd_SET_MACHINE_MODE,
                               desc=self.cmd_SET_MACHINE_MODE_help)
        gcode.register_command('CANCEL_TOOL_CHANGE',
                               self.cmd_CANCEL_TOOL_CHANGE,
                               desc=self.cmd_CANCEL_TOOL_CHANGE_help)
        if self.focus_enabled():
            self._check_kinematics(config.error)
            gcode.register_command('LASER_FOCUS', self.cmd_LASER_FOCUS,
                                   desc=self.cmd_LASER_FOCUS_help)
    def setup_laser_pwm(self, config, queued=False):
        if self.mode != 'laser' or not self.shared:
            raise config.error("Laser PWM requires laser mode and"
                               " shared_fan_pin")
        pins = self.printer.lookup_object('pins')
        pin = pins.parse_pin(self.shared)
        resolver = pins.get_pin_resolver(pin['chip_name'])
        # Only the PWM configuration may use this physical pin, even
        # with duplicate_pin_override or an alias in another section.
        if queued:
            from . import pwm_tool
            output = pwm_tool.MCU_queued_pwm(config,
                                             pins.lookup_pin(self.shared))
        else:
            output = pins.setup_pin('pwm', self.shared)
        resolver.allow_one_assignment(pin['pin'], self.reservation)
        return output
    def focus_enabled(self):
        return self.mode == 'laser' and self.z_mode == 'relative'
    def _check_kinematics(self, error):
        if self.kin not in ('cartesian', 'corexy'):
            raise error("Relative laser focus requires cartesian"
                        " or corexy kinematics")
    cmd_GET_MACHINE_MODE_help = "Report active machine mode and focus settings"
    def cmd_GET_MACHINE_MODE(self, gcmd):
        gcmd.respond_info("mode=%s pending_mode=%s tool_change_pending=%s"
                          " laser_z_mode=%s laser_z_offset=%.3f"
                          " laser_z_speed=%g laser_z_max_travel=%g"
                          % (self.mode, self.pending_mode or 'none',
                             self.pending_mode is not None,
                             self.z_mode, self.z_offset,
                             self.z_speed, self.z_limit))
    def check_pending_command(self, gcmd):
        if gcmd.get_command() not in PENDING_COMMANDS:
            raise gcmd.error("Tool change pending for %s. Complete the swap"
                             " or run CANCEL_TOOL_CHANGE before swapping."
                             % self.pending_mode)
    def check_idle(self, gcmd, allow_paused=False):
        lookup = self.printer.lookup_object
        now = self.printer.get_reactor().monotonic()
        sd = lookup('virtual_sdcard', None)
        stats = lookup('print_stats', None)
        pause = lookup('pause_resume', None)
        idle = lookup('idle_timeout', None)
        state = stats.get_status(now)['state'] if stats else None
        if ((sd and sd.is_active()) or state == 'printing'
            or (not allow_paused and (state == 'paused'
                or (pause and pause.get_status(now)['is_paused'])))
            or (idle and idle.get_status(now)['state'] == 'Printing')):
            raise gcmd.error("Finish or cancel the current job first")
        print_time, estimated, empty = lookup('toolhead').check_busy(now)
        if not empty or print_time > estimated:
            raise gcmd.error("Wait for movement to finish first")
    def _prepare_change(self):
        lookup = self.printer.lookup_object
        heaters = lookup('heaters', None)
        if heaters is not None:
            heaters.turn_off_all_heaters()
        fan = lookup('fan', None)
        if fan is not None:
            fan.fan.set_speed_from_command(0.)
        # Automatic heater fans must keep cooling until the hotend is cold.
        self.printer.send_event('machine_mode:prepare_change')
        steppers = lookup('stepper_enable', None)
        if steppers is not None:
            steppers.motor_off()
        lookup('toolhead').wait_moves()
        if self.printer.is_shutdown():
            raise self.printer.command_error("Shutdown during tool change")
    cmd_SET_MACHINE_MODE_help = "Prepare a tool change for the next startup"
    def cmd_SET_MACHINE_MODE(self, gcmd):
        mode = gcmd.get('MODE').lower()
        if mode not in RESTRICTIONS:
            raise gcmd.error("MODE must be printer or laser")
        if self.pending_mode is not None or mode == self.mode:
            self.cmd_GET_MACHINE_MODE(gcmd)
            if self.pending_mode is not None:
                gcmd.respond_info("Use CANCEL_TOOL_CHANGE to cancel before"
                                  " exchanging tools.")
            return
        if mode == 'laser' and self.z_mode == 'relative':
            self._check_kinematics(gcmd.error)
        self.check_idle(gcmd)
        config = self.printer.lookup_object('configfile')
        try:
            config.save_startup_option(gcmd, 'machine_mode', 'mode', mode,
                                       self._prepare_change)
        except self.printer.command_error:
            if not self.printer.is_shutdown():
                self.printer.send_event('machine_mode:cancel_change')
            raise
        self.pending_mode = mode
        gcmd.respond_info(
            "Tool change pending: %s -> %s. Wait for cooldown, power off"
            " before changing toolhead wiring, then power on and home again."
            " Any Klipper restart loads the saved mode. Keep the laser"
            " disconnected (simulation only)." % (self.mode, mode))
    cmd_CANCEL_TOOL_CHANGE_help = ("Cancel a pending change before"
                                   " swapping tools")
    def cmd_CANCEL_TOOL_CHANGE(self, gcmd):
        if self.pending_mode is None:
            gcmd.respond_info("No tool change pending")
            return
        config = self.printer.lookup_object('configfile')
        config.save_startup_option(gcmd, 'machine_mode', 'mode', self.mode)
        self.pending_mode = None
        self.printer.send_event('machine_mode:cancel_change')
        gcmd.respond_info("Tool change cancelled. Outputs remain off."
                          " Home again before moving.")
    def check_focus_move(self, move):
        if not self.focus_enabled():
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
            raise gcmd.error("Wait for movement to finish before"
                             " adjusting focus")
        pos = toolhead.get_position()
        pos[2] += distance
        self.printer.send_event('machine_mode:focus')
        toolhead.move(pos, self.z_speed, focus=True)
        self.z_offset += distance
        self.printer.send_event("toolhead:manual_move")
        toolhead.wait_moves()
    def get_status(self, eventtime):
        return {'mode': self.mode, 'pending_mode': self.pending_mode,
                'tool_change_pending': self.pending_mode is not None,
                'laser_z_mode': self.z_mode,
                'laser_z_offset': self.z_offset}

def load_config(config):
    return MachineMode(config)
