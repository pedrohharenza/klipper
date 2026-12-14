# Simulated laser output with optional interlock input. No output pin.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

class Laser:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        if not config.has_section('machine_mode'):
            raise config.error("[laser] requires [machine_mode]")
        self.machine = printer.load_object(config, 'machine_mode')
        self.arm_timeout = config.getfloat('arm_timeout', 60.)
        if not 0. < self.arm_timeout < float('inf'):
            raise config.error("arm_timeout must be positive and finite")
        self.arm_deadline = None
        self.interlock = 'unconfigured'
        pin = config.get('interlock_pin', None)
        if pin is not None:
            self.interlock = 'unknown'
            if self.machine.mode == 'laser':
                buttons = printer.load_object(config, 'buttons')
                buttons.register_buttons([pin], self._interlock_changed)
        self.reactor = printer.get_reactor()
        self.timer = self.reactor.register_timer(self._expire)
        self.state = 'disabled'
        self.power = 0.
        self.fault = None
        printer.register_event_handler('klippy:ready', self._ready)
        printer.register_event_handler('klippy:shutdown', self._shutdown)
        printer.register_event_handler('klippy:disconnect', self._disable)
        printer.register_event_handler('gcode:request_restart', self._disable)
        printer.register_event_handler('machine_mode:prepare_change',
                                       self._disable)
        printer.register_event_handler('machine_mode:cancel_change',
                                       self._ready)
        printer.register_event_handler('gcode:command_error', self._error)
        for event in ('homing:homing_move_begin', 'toolhead:sync_print_time',
                      'virtual_sdcard:reset_file', 'virtual_sdcard:start',
                      'pause_resume:pause', 'pause_resume:cancel',
                      'machine_mode:focus', 'idle_timeout:idle'):
            printer.register_event_handler(event, self._stop)
        gcode = printer.lookup_object('gcode')
        for cmd in ('LASER_SIMULATE', 'LASER_OFF', 'GET_LASER_STATUS',
                    'LASER_ARM', 'LASER_DISARM', 'GET_MACHINE_SAFETY',
                    'RESET_MACHINE_FAULT'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd),
                                   desc=getattr(self, 'cmd_' + cmd + '_help'))
    def _ready(self):
        if self.machine.mode == 'laser' and self.state == 'disabled':
            self.state = 'idle'
    def _stop(self, *args):
        if self.state in ('armed', 'active'):
            self.arm_deadline = None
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
        if self.state in ('active', 'armed', 'idle'):
            self._set_fault('Klipper shutdown')
    def _error(self):
        if self.state == 'active':
            self._set_fault('Command error during simulation')
        elif self.state == 'armed':
            self._stop()
    def _interlock_changed(self, eventtime, closed):
        self.interlock = 'closed' if closed else 'open'
        if not closed and self.state in ('armed', 'active'):
            self._set_fault('Interlock opened')
    def _check_ready(self, gcmd, required):
        if (self.state != required or self.machine.mode != 'laser'
            or self.machine.pending_mode is not None
            or self.printer.is_shutdown()):
            raise gcmd.error("Expected %s laser simulator (state: %s)"
                             % (required, self.state))
        if self.interlock in ('unknown', 'open'):
            raise gcmd.error("Laser interlock is %s" % self.interlock)
        self.machine.check_idle(gcmd)
    cmd_LASER_ARM_help = "Authorize one timed laser simulation"
    def cmd_LASER_ARM(self, gcmd):
        self._check_ready(gcmd, 'idle')
        self.arm_deadline = self.reactor.monotonic() + self.arm_timeout
        self.reactor.update_timer(self.timer, self.arm_deadline)
        self.state = 'armed'
        self.cmd_GET_MACHINE_SAFETY(gcmd)
    cmd_LASER_DISARM_help = "Stop and disarm the laser simulator"
    def cmd_LASER_DISARM(self, gcmd):
        self._stop()
    cmd_RESET_MACHINE_FAULT_help = "Clear a simulator fault without arming"
    def cmd_RESET_MACHINE_FAULT(self, gcmd):
        self._check_ready(gcmd, 'fault')
        self.fault = None
        self.state = 'idle'
        self.cmd_GET_MACHINE_SAFETY(gcmd)
    cmd_GET_MACHINE_SAFETY_help = "Report laser simulator safety status"
    def cmd_GET_MACHINE_SAFETY(self, gcmd):
        gcmd.respond_info("simulation=true mode=%s state=%s interlock=%s"
                          " arm_timeout=%g fault=%s"
                          % (self.machine.mode, self.state, self.interlock,
                             self.arm_timeout, self.fault or 'none'))
    def get_status(self, eventtime):
        return {'state': self.state, 'simulated_power': self.power,
                'armed': self.state in ('armed', 'active'),
                'arm_timeout': self.arm_timeout, 'interlock': self.interlock,
                'simulation': True, 'fault': self.fault}
    cmd_LASER_SIMULATE_help = "Simulate a timed output without driving a pin"
    def cmd_LASER_SIMULATE(self, gcmd):
        self._check_ready(gcmd, 'armed')
        power = gcmd.get_float('POWER')
        duration = gcmd.get_float('DURATION', 1.)
        # Positive comparisons also reject NaN.
        if not 0. < power <= 1. or not 0. < duration <= 10.:
            raise gcmd.error("Expected 0 < POWER <= 1 and 0 < DURATION <= 10")
        # The reactor may still be processing commands when the timer is due.
        now = self.reactor.monotonic()
        if now >= self.arm_deadline:
            self._stop()
            raise gcmd.error("Laser arming expired")
        self.arm_deadline = None
        self.reactor.update_timer(self.timer, now + duration)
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
