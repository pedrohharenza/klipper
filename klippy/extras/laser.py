# Laser simulation, stationary PWM testing and synchronized XY motion
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import laser_gcode, laser_motion, laser_watchdog

PWM_DURATION = .250
PWM_WATCHDOG = .500

class LaserPWM:
    def __init__(self, config, machine, cycle, queued):
        self.cycle = cycle
        self.pin = machine.setup_laser_pwm(config, queued)
        self.pin.setup_cycle_time(cycle)
        self.pin.setup_start_value(0., 0.)
        self.pin.setup_max_duration(PWM_WATCHDOG)
        self.mcu = self.pin.get_mcu()
        self.next_time = self.duty = self.off_time = 0.
    def set_duty(self, now, duty):
        delay = self.mcu.min_schedule_time()
        when = max(self.next_time, self.mcu.estimated_print_time(now + delay))
        self.next_time = when + delay
        self.duty = duty
        if not duty:
            self.off_time = when
        self.pin.set_pwm(when, duty)
    def test_pending(self, now):
        return self.duty or self.off_time > self.mcu.estimated_print_time(now)

class Laser:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        if not config.has_section('machine_mode'):
            raise config.error("[laser] requires [machine_mode]")
        self.machine = printer.load_object(config, 'machine_mode')
        self.gcode = gcode = printer.lookup_object('gcode')
        self.program = laser_gcode.LaserProgram(config, gcode.error)
        self.source = self.sd = None
        self.file_state = 'idle'
        self.move_end = 0.
        self.resume_remaining = None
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
        self.pwm = None
        self.watchdog = None
        self.pwm_armed = False
        self.motion = None
        self.motion_armed = False
        cycle = config.getfloat('pwm_cycle_time', .001)
        if not .001 <= cycle <= .025:
            raise config.error("Expected 0.001 <= pwm_cycle_time <= 0.025")
        enabled = config.getboolean('enable_pwm', False)
        sync = config.getboolean('enable_motion_sync', False)
        continuous = config.getboolean('continuous_motion', False)
        if continuous and not sync:
            raise config.error("continuous_motion requires enable_motion_sync")
        if sync and not enabled:
            raise config.error("enable_motion_sync requires enable_pwm")
        if enabled and self.machine.mode == 'laser':
            self.pwm = LaserPWM(config, self.machine, cycle, sync)
            self.watchdog = laser_watchdog.LaserWatchdog(printer, self.pwm.pin)
            if sync:
                if self.machine.kin not in ('cartesian', 'corexy'):
                    raise config.error("Laser motion requires cartesian"
                                       " or corexy kinematics")
                self.motion = laser_motion.LaserMotion(self, continuous)
        self.timer = self.reactor.register_timer(self._expire)
        self.state = 'disabled'
        self.power = 0.
        self.fault = None
        printer.register_event_handler('klippy:ready', self._ready)
        printer.register_event_handler('klippy:shutdown', self._shutdown)
        printer.register_event_handler('klippy:analyze_shutdown',
                                       self._analyze_shutdown)
        printer.register_event_handler('klippy:disconnect', self._disable)
        printer.register_event_handler('gcode:request_restart', self._disable)
        printer.register_event_handler('machine_mode:prepare_change',
                                       self._disable)
        printer.register_event_handler('machine_mode:cancel_change',
                                       self._ready)
        printer.register_event_handler('gcode:command_error', self._error)
        if self.machine.mode == 'laser':
            for cmd in ('M3', 'M4', 'M5', 'M03', 'M04', 'M05'):
                gcode.register_command(cmd, self._console)
        if (self.machine.mode == 'laser'
            and config.has_section('virtual_sdcard')):
            self.sd = printer.load_object(config, 'virtual_sdcard')
            self.sd.preview = self
        else:
            for event in ('virtual_sdcard:reset_file', 'virtual_sdcard:start'):
                printer.register_event_handler(event, self._stop)
        printer.register_event_handler('pause_resume:pause', self.pause_file)
        printer.register_event_handler('pause_resume:cancel', self.cancel_file)
        printer.register_event_handler('toolhead:sync_print_time', self._sync)
        for event in ('homing:homing_move_begin',
                      'machine_mode:focus', 'idle_timeout:idle'):
            printer.register_event_handler(event, self._stop)
        for cmd in ('LASER_SIMULATE', 'LASER_OFF', 'GET_LASER_STATUS',
                    'LASER_ARM', 'LASER_DISARM', 'GET_MACHINE_SAFETY',
                    'RESET_MACHINE_FAULT'):
            gcode.register_command(cmd, getattr(self, 'cmd_' + cmd),
                                   when_not_ready=cmd in ('GET_MACHINE_SAFETY',
                                                          'GET_LASER_STATUS'),
                                   desc=getattr(self, 'cmd_' + cmd + '_help'))
    def _ready(self):
        if self.machine.mode == 'laser' and self.state == 'disabled':
            self.state = 'idle'
    def _sync(self, *args):
        if not (self.motion_armed and (self.motion.planning
                                      or self.motion.pending)):
            self._stop()
    def _stop(self, *args):
        if self.watchdog:
            self.watchdog.stop()
        if self.motion_armed:
            self.motion_armed = False
            self.motion.stop()
        self.pwm_armed = False
        if self.pwm and self.pwm.duty:
            # MCU shutdown already forces the configured default.
            if self.printer.is_shutdown():
                self.pwm.duty = 0.
            else:
                try:
                    self.pwm.set_duty(self.reactor.monotonic(), 0.)
                except Exception:
                    self.printer.invoke_shutdown("Unable to stop laser PWM")
                    return
        if self.file_state == 'running':
            self.file_state = 'cancelled'
            self.sd.must_pause_work = True
        if self.file_state != 'paused':
            self.resume_remaining = None
        self.source = None
        self.move_end = 0.
        if self.state in ('armed', 'active'):
            self.arm_deadline = None
            self.power = 0.
            self.state = 'idle'
            self.reactor.update_timer(self.timer, self.reactor.NEVER)
    def _expire(self, eventtime):
        self._stop()
        return self.reactor.NEVER
    def pause_file(self):
        if self.file_state == 'running' and not self.motion_armed:
            remaining = self.move_end - self.reactor.monotonic()
            self.resume_remaining = max(0., remaining)
            self.file_state = 'paused'
        self._stop()
    def cancel_file(self):
        if self.file_state == 'paused':
            self.file_state = 'cancelled'
        self._stop()
    def _disable(self, *args):
        self._stop()
        if self.state != 'fault':
            self.state = 'disabled'
    def _set_fault(self, reason):
        if self.file_state in ('running', 'paused'):
            self.file_state = 'error'
            self.sd.must_pause_work = True
        self._stop()
        self.fault = reason
        self.state = 'fault'
        if (self.pwm and not self.printer.is_shutdown()
            and self.pwm.test_pending(self.reactor.monotonic())):
            self.printer.invoke_shutdown(reason)
    def _shutdown(self):
        if self.state in ('active', 'armed', 'idle'):
            self._set_fault('Klipper shutdown')
    def _analyze_shutdown(self, msg, details):
        if self.fault == 'Klipper shutdown':
            self.fault = details.get('reason') or msg
    def _error(self):
        if self.state == 'active':
            self._set_fault('Command error during laser operation')
        elif self.state == 'armed':
            self._stop()
    def _interlock_changed(self, eventtime, closed):
        self.interlock = 'closed' if closed else 'open'
        if not closed and (self.state in ('armed', 'active')
                           or (self.pwm and self.pwm.test_pending(eventtime))):
            self._set_fault('Interlock opened')
    def _check_ready(self, gcmd, required, allow_paused=False):
        if (self.state != required or self.machine.mode != 'laser'
            or self.machine.pending_mode is not None
            or self.printer.is_shutdown()):
            raise gcmd.error("Expected %s laser (state: %s)"
                             % (required, self.state))
        if self.interlock in ('unknown', 'open'):
            raise gcmd.error("Laser interlock is %s" % self.interlock)
        self.machine.check_idle(gcmd, allow_paused)
        if required == 'armed':
            self._check_deadline(gcmd)
            if ((self.pwm_armed or self.motion_armed)
                and not self.watchdog.check(self.reactor.monotonic())):
                raise gcmd.error("Laser host watchdog expired")
    def _check_deadline(self, gcmd):
        if self.reactor.monotonic() >= self.arm_deadline:
            self._stop()
            raise gcmd.error("Laser arming expired")
    # Preview coordinates stay independent of the physical G-code position.
    def _begin(self, source, resume=False):
        if self.pwm_armed:
            self._stop()
            raise self.gcode.error("Disarm PWM before previewing")
        self._check_ready(self.gcode, 'armed', resume)
        if not resume:
            self.resume_remaining = None
            self.program.reset()
            if self.motion_armed:
                self.motion.begin()
        self.source = source
        self.state = 'active'
        self._refresh(0.)
    def _refresh(self, duration):
        now = self.reactor.monotonic()
        self.move_end = now + duration if duration else 0.
        # Only the file worker actually waits for the estimated move.
        base = now + duration if self.source == 'file' else now
        self.arm_deadline = base + self.arm_timeout
        self.reactor.update_timer(self.timer, self.arm_deadline)
    def refresh_motion(self):
        now = self.reactor.monotonic()
        delay = max(0., self.motion.end - self.motion.clock(now))
        self.arm_deadline = now + delay + self.arm_timeout
        self.reactor.update_timer(self.timer, self.arm_deadline)
    def _process(self, line):
        self._check_deadline(self.gcode)
        p = self.program
        cmd = p.process(line)
        if cmd is None:
            return
        duration = 0.
        self.power = 0.
        if self.motion_armed:
            self.motion.process(cmd)
            if self.motion_armed:
                self.refresh_motion()
            return cmd
        if cmd in ('G0', 'G1'):
            duration = p.last_move['duration']
            self.power = p.last_move['power']
        elif p.mode == 'constant':
            self.power = p.s / p.s_max
        self._refresh(duration)
        return cmd
    def console_handler(self, gcmd, handler):
        # Klipper tokenizes a standalone S word as a command (e.g. S250).
        cmd = gcmd.get_command()
        if self.motion_armed:
            if cmd in ('PAUSE', 'M25', 'CANCEL_PRINT'):
                # Stop even if pause_resume is absent or a macro replaces it.
                self._stop()
                return handler
            if cmd in ('', 'M5', 'M05', 'LASER_OFF', 'LASER_DISARM',
                       'DISARM_LASER', 'GET_MACHINE_SAFETY', 'SAFETY_STATUS',
                       'GET_LASER_STATUS', 'GET_MACHINE_MODE', 'STATUS',
                       'M105', 'M112', 'M114', 'M27',
                       'RESTART', 'FIRMWARE_RESTART'):
                return handler
            if self.source is None and cmd in ('SDCARD_PRINT_FILE', 'M24'):
                return handler
            if self.source == 'file':
                raise gcmd.error("Laser motion file in progress")
            if self.motion.busy(self.reactor.monotonic()):
                raise gcmd.error("Wait for laser move to finish")
            return self._console
        if self.pwm_armed:
            if cmd in ('M3', 'M03'):
                return self._pwm_test
            if cmd not in ('', 'M5', 'M05', 'LASER_OFF', 'LASER_DISARM',
                           'DISARM_LASER', 'GET_MACHINE_SAFETY',
                           'GET_LASER_STATUS', 'M105', 'M112', 'M114',
                           'RESTART', 'FIRMWARE_RESTART', 'PAUSE',
                           'CANCEL_PRINT', 'SET_MACHINE_MODE'):
                raise gcmd.error("Disarm laser PWM first")
            return handler
        if (cmd[:1] in ('S', 'F')
            and (len(cmd) == 1 or cmd[1] in '0123456789+-.')):
            return self._console
        if cmd in ('G0', 'G1', 'G00', 'G01'):
            raw = gcmd.get_commandline().split(';', 1)[0].upper()
            if 'S' in raw or self.source or self.state == 'armed':
                return self._console
        if self.source or self.state == 'armed':
            if cmd in laser_gcode.PARAMS and cmd not in ('M3', 'M4', 'M5'):
                return self._console
            if (cmd[:1] in ('G', 'M') and cmd[1:2].isdigit()
                and cmd not in ('G28', 'M3', 'M4', 'M5', 'M03', 'M04',
                                'M05', 'M18', 'M20', 'M21', 'M23', 'M24',
                                'M25', 'M26', 'M27', 'M84', 'M104', 'M105',
                                'M107', 'M110', 'M112', 'M114', 'M115',
                                'M140')):
                raise gcmd.error("Unsupported laser command %s" % cmd)
        return handler
    def _pwm_test(self, gcmd):
        self._check_ready(gcmd, 'armed')
        cmd, params = laser_gcode.parse_line(gcmd.get_commandline(), gcmd.error)
        if cmd != 'M3' or not 0. <= params.get('S', -1.) <= self.program.s_max:
            raise gcmd.error("PWM test requires M3 with an explicit valid S")
        if not params['S']:
            self._stop()
            return
        now = self.reactor.monotonic()
        if self.pwm.mcu.estimated_print_time(now) < self.pwm.next_time:
            raise gcmd.error("Wait for the previous PWM test to finish")
        self.state = 'active'
        self.reactor.update_timer(self.timer, now + PWM_DURATION)
        self.pwm.set_duty(now, params['S'] / self.program.s_max)
    def _console(self, gcmd):
        if gcmd.get_command() in ('M5', 'M05'):
            self._stop()
            laser_gcode.parse_line(gcmd.get_commandline(), gcmd.error)
            return
        if self.source != 'console':
            self._begin('console')
        self._process(gcmd.get_commandline())
        if self.program.ended:
            self._stop()
    # Virtual SD owns file selection, progress and pause/cancel handling.
    def reset_file(self, starting):
        if not starting or self.state != 'armed':
            self.cancel_file()
        self.file_state = 'idle'
    def start_file(self):
        if self.sd.current_file is None:
            raise self.gcode.error("No laser file selected")
        resume = self.file_state == 'paused'
        if self.sd.file_position and not resume:
            raise self.gcode.error("Start a new laser file from byte zero")
        self._begin('file', resume)
        self.file_state = 'running'
        if resume and self.resume_remaining:
            self.power = self.program.last_move['power']
            self._refresh(self.resume_remaining)
    def wait_preview_move(self):
        # This is virtual time only. Never replay a line or queue motion.
        now = self.reactor.monotonic()
        while now < self.move_end and not self.sd.must_pause_work:
            now = self.reactor.pause(min(self.move_end, now + .05))
    def preview_line(self, line):
        if self.source != 'file':
            raise self.gcode.error("Laser preview interrupted")
        self.resume_remaining = None
        try:
            self._process(line)
        except self.gcode.error as e:
            self._set_fault(str(e))
            raise
        if self.motion_armed:
            if self.motion.streaming:
                return
            now = self.reactor.monotonic()
            while self.motion.busy(now) and not self.sd.must_pause_work:
                now = self.reactor.pause(now + .025)
            return
        self.wait_preview_move()
    def finish_moves(self):
        if self.motion_armed and self.motion.streaming:
            self.motion.drain()
    def end_file(self):
        if self.file_state == 'running':
            if self.sd.current_file is not None:
                self._set_fault("Laser preview interrupted")
                return
            self.file_state = 'complete'
            self._stop()
    cmd_LASER_ARM_help = "Authorize simulation, a PWM test or laser motion"
    def cmd_LASER_ARM(self, gcmd):
        pwm = gcmd.get_int('PWM', 0, minval=0, maxval=1)
        motion = gcmd.get_int('MOTION', 0, minval=0, maxval=1)
        resume = not (pwm or motion) and self.file_state == 'paused'
        self._check_ready(gcmd, 'idle', resume)
        if pwm and not self.pwm:
            raise gcmd.error("Laser PWM is disabled")
        if pwm and self.motion:
            raise gcmd.error("Stationary PWM unavailable with motion sync")
        if motion:
            if not self.motion:
                raise gcmd.error("Laser motion sync is disabled")
            self.motion.check_axes()
        if pwm or motion:
            self.watchdog.start()
        self.motion_armed = bool(motion)
        self.pwm_armed = bool(pwm)
        self.arm_deadline = self.reactor.monotonic() + self.arm_timeout
        self.reactor.update_timer(self.timer, self.arm_deadline)
        self.state = 'armed'
        self.cmd_GET_MACHINE_SAFETY(gcmd)
    cmd_LASER_DISARM_help = "Stop and disarm the laser"
    def cmd_LASER_DISARM(self, gcmd):
        self._stop()
    cmd_RESET_MACHINE_FAULT_help = "Clear a laser fault without arming"
    def cmd_RESET_MACHINE_FAULT(self, gcmd):
        self._check_ready(gcmd, 'fault')
        self.fault = None
        self.state = 'idle'
        self.cmd_GET_MACHINE_SAFETY(gcmd)
    cmd_GET_MACHINE_SAFETY_help = "Report laser safety status"
    def cmd_GET_MACHINE_SAFETY(self, gcmd):
        simulation = not (self.pwm_armed or self.motion_armed)
        gcmd.respond_info("simulation=%s motion_armed=%s"
                          " mode=%s state=%s interlock=%s"
                          " arm_timeout=%g host_watchdog=%s fault=%s"
                          % (str(simulation).lower(), self.motion_armed,
                             self.machine.mode, self.state, self.interlock,
                             self.arm_timeout, self._watchdog_status(),
                             self.fault or 'none'))
    def _watchdog_status(self):
        return self.watchdog.status() if self.watchdog else 'unconfigured'
    def get_status(self, eventtime):
        p = self.program
        moving = bool(self.source and eventtime < self.move_end)
        speed = p.current_speed(self.move_end - eventtime) if moving else 0.
        requested = p.s / p.s_max if self.source else 0.
        power = self.power
        if self.source and p.mode == 'dynamic':
            power = (requested * (speed / (p.feed / 60.))
                     if moving and p.last_move['command'] == 'G1' else 0.)
        duty = self.pwm.duty if self.pwm else 0.
        if self.motion_armed:
            clock = self.motion.clock(eventtime)
            moving = self.motion.start <= clock < self.motion.end
            duty = self.motion.duty_at(clock) if moving else 0.
        return {'state': self.state, 'simulated_power': power,
                'source': self.source, 'file_state': self.file_state,
                'power_mode': p.mode if self.source else 'off',
                's_value': p.s if self.source else 0., 's_max': p.s_max,
                'requested_power': requested, 'preview_speed': speed,
                'moving': moving, 'preview_position': p.position,
                'preview_resume_remaining': self.resume_remaining,
                'move_count': p.moves, 'preview_duration': p.duration,
                'last_move': p.last_move,
                'armed': self.state in ('armed', 'active'),
                'arm_timeout': self.arm_timeout, 'interlock': self.interlock,
                'host_watchdog': self._watchdog_status(),
                'simulation': not (self.pwm_armed or self.motion_armed),
                'motion_sync_enabled': self.motion is not None,
                'continuous_motion': bool(self.motion and
                                          self.motion.continuous),
                'motion_armed': self.motion_armed, 'fault': self.fault,
                'pwm_enabled': self.pwm is not None,
                'pwm_duty': duty}
    cmd_LASER_SIMULATE_help = "Simulate a timed output without driving a pin"
    def cmd_LASER_SIMULATE(self, gcmd):
        self._check_ready(gcmd, 'armed')
        power = gcmd.get_float('POWER')
        duration = gcmd.get_float('DURATION', 1.)
        # Positive comparisons also reject NaN.
        if not 0. < power <= 1. or not 0. < duration <= 10.:
            raise gcmd.error("Expected 0 < POWER <= 1 and 0 < DURATION <= 10")
        self.arm_deadline = None
        self.reactor.update_timer(self.timer,
                                  self.reactor.monotonic() + duration)
        self.power = power
        self.state = 'active'
        self.cmd_GET_LASER_STATUS(gcmd)
    cmd_LASER_OFF_help = "Stop simulation, PWM testing or laser motion"
    def cmd_LASER_OFF(self, gcmd):
        self._stop()
    cmd_GET_LASER_STATUS_help = "Report laser simulation, PWM and faults"
    def cmd_GET_LASER_STATUS(self, gcmd):
        status = self.get_status(self.reactor.monotonic())
        status['simulation'] = str(status['simulation']).lower()
        gcmd.respond_info("simulation=%(simulation)s state=%(state)s"
                          " pwm_enabled=%(pwm_enabled)s pwm_duty=%(pwm_duty)g"
                          " motion_sync_enabled=%(motion_sync_enabled)s"
                          " continuous_motion=%(continuous_motion)s"
                          " motion_armed=%(motion_armed)s"
                          " host_watchdog=%(host_watchdog)s"
                          " simulated_power=%(simulated_power)g"
                          " power_mode=%(power_mode)s S=%(s_value)g"
                          " moving=%(moving)s file_state=%(file_state)s"
                          " moves=%(move_count)d seconds=%(preview_duration)g"
                          " fault=%(fault)s" % status)

def load_config(config):
    return Laser(config)
