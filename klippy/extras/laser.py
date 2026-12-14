# Simulated laser output. This module does not claim an MCU pin.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

class Laser:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        if not config.has_section('machine_mode'):
            raise config.error("[laser] requires [machine_mode]")
        self.machine = printer.load_object(config, 'machine_mode')
        self.reactor = printer.get_reactor()
        self.timer = self.reactor.register_timer(self._expire)
        self.state = 'disabled'
        self.power = 0.
        self.fault = None
        printer.register_event_handler('klippy:ready', self._ready)
        printer.register_event_handler('klippy:shutdown', self._shutdown)
        printer.register_event_handler('klippy:disconnect', self._disable)
        printer.register_event_handler('gcode:request_restart', self._disable)
        printer.register_event_handler('machine_mode:prepare_change', self._disable)
        printer.register_event_handler('machine_mode:cancel_change', self._ready)
        printer.register_event_handler('gcode:command_error', self._error)
        for event in ('homing:homing_move_begin', 'toolhead:sync_print_time',
                      'virtual_sdcard:reset_file', 'virtual_sdcard:start',
                      'pause_resume:pause', 'pause_resume:cancel',
                      'machine_mode:focus', 'idle_timeout:idle'):
            printer.register_event_handler(event, self._stop)
        gcode = printer.lookup_object('gcode')
        for cmd in ('LASER_SIMULATE', 'LASER_OFF', 'GET_LASER_STATUS'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd),
                                   desc=getattr(self, 'cmd_' + cmd + '_help'))
    def _ready(self):
        if self.machine.mode == 'laser' and self.state == 'disabled':
            self.state = 'idle'
    def _stop(self, *args):
        if self.state == 'active':
            self.power = 0.
            self.state = 'idle'
            self.reactor.update_timer(self.timer, self.reactor.NEVER)
    def _expire(self, eventtime):
        self._stop()
        return self.reactor.NEVER
    def _disable(self, *args):
        self._stop()
        if self.state != 'fault':
            self.state = 'disabled'
    def _set_fault(self, reason):
        self._stop()
        self.fault = reason
        self.state = 'fault'
    def _shutdown(self):
        if self.state in ('active', 'idle'):
            self._set_fault('Klipper shutdown')
    def _error(self):
        if self.state == 'active':
            self._set_fault('Command error during simulation')
    def get_status(self, eventtime):
        return {'state': self.state, 'simulated_power': self.power,
                'simulation': True, 'fault': self.fault}
    cmd_LASER_SIMULATE_help = "Simulate a timed output without driving a pin"
    def cmd_LASER_SIMULATE(self, gcmd):
        if self.state != 'idle':
            raise gcmd.error("Laser simulation requires idle laser mode"
                             " (state: %s)" % self.state)
        power = gcmd.get_float('POWER')
        duration = gcmd.get_float('DURATION', 1.)
        # Positive comparisons also reject NaN.
        if not 0. < power <= 1. or not 0. < duration <= 10.:
            raise gcmd.error("Expected 0 < POWER <= 1 and 0 < DURATION <= 10")
        self.machine.check_idle(gcmd)
        self.reactor.update_timer(self.timer, self.reactor.monotonic() + duration)
        self.power = power
        self.state = 'active'
        self.cmd_GET_LASER_STATUS(gcmd)
    cmd_LASER_OFF_help = "Stop the laser simulation"
    def cmd_LASER_OFF(self, gcmd):
        self._stop()
    cmd_GET_LASER_STATUS_help = "Report simulated laser output and faults"
    def cmd_GET_LASER_STATUS(self, gcmd):
        gcmd.respond_info("simulation=true state=%s simulated_power=%g fault=%s"
                          % (self.state, self.power, self.fault or 'none'))

def load_config(config):
    return Laser(config)
