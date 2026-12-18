# Laser simulation, stationary PWM testing and synchronized XY motion
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import copy, io, os, tempfile
from . import laser_estimate, laser_gcode, laser_motion, laser_watchdog


class CheckedLaserFile(io.TextIOWrapper):
    # Preserve the selected filename for virtual SD status and recovery.
    @property
    def name(self):
        return self.source_name


AIM_PREVIEW_DURATION = 5.
PWM_DURATION = .250
PWM_WATCHDOG = .500
PAUSE_TIMEOUT = 2.

class LaserPWM:
    def __init__(self, config, machine, cycle, queued, laser):
        self.laser = laser
        self.cycle = cycle
        self.pin = machine.setup_laser_pwm(config, queued)
        self.pin.setup_cycle_time(cycle)
        self.pin.setup_start_value(0., 0.)
        self.pin.setup_max_duration(PWM_WATCHDOG)
        self.mcu = self.pin.get_mcu()
        self.duty = 0.
        self.token = 0
        self.stopping = False
    def build_commands(self, oid, queue):
        fmt = "laser_cancel oid=%c token=%u"
        if self.mcu.try_lookup_command(fmt) is None:
            raise self.laser.printer.config_error(
                "Stationary PWM requires MCU firmware with laser_cancel")
        self.oid = oid
        # The PWM pin already reserves one slot. We queue two edges.
        self.mcu.request_move_queue_slot()
        self.cancel_cmd = self.mcu.lookup_command(fmt, cq=queue)
        self.output_cmd = self.mcu.lookup_command(
            "queue_digital_out oid=%c clock=%u on_ticks=%u", cq=queue)
        self.mcu.register_serial_response(
            self._response, "laser_cancelled oid=%c token=%u", oid)
        self.timeout = self.laser.reactor.register_timer(self._timeout)
    def start(self, now, duty):
        # Send both edges up front. No future minclock may hold a cancel
        # behind the scheduled start or end of the pulse.
        delay = self.mcu.min_schedule_time()
        when = self.mcu.estimated_print_time(now + delay)
        start = self.mcu.print_time_to_clock(when)
        ticks = int(self.mcu.seconds_to_clock(self.cycle) * duty + .5)
        end = start + self.mcu.seconds_to_clock(PWM_DURATION)
        self.duty = duty
        self.output_cmd.send([self.oid, start, ticks])
        self.output_cmd.send([self.oid, end, 0])
        return now + delay + PWM_DURATION
    def cancel(self):
        if self.stopping:
            return
        self.stopping = True
        self.token = (self.token + 1) & 0xffffffff
        reactor = self.laser.reactor
        reactor.update_timer(self.timeout, reactor.monotonic() + PWM_WATCHDOG)
        self.cancel_cmd.send([self.oid, self.token])
    def _response(self, params):
        token = params['token']
        self.laser.reactor.register_async_callback(
            lambda eventtime: self._ack(token))
    def _ack(self, token):
        if not self.stopping or token != self.token:
            return
        self.stopping = False
        self.duty = 0.
        reactor = self.laser.reactor
        reactor.update_timer(self.timeout, reactor.NEVER)
        if self.laser.state == 'stopping':
            self.laser.state = 'idle'
    def _timeout(self, eventtime):
        if self.stopping:
            self.laser.printer.invoke_shutdown("Laser stop not confirmed")
        return self.laser.reactor.NEVER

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
        self.file_estimate = None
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
        self.enable_aim = config.getboolean('enable_aim', False)
        if self.enable_aim and (not sync or pin is None):
            raise config.error("enable_aim requires enable_motion_sync"
                               " and interlock_pin")
        if continuous and not sync:
            raise config.error("continuous_motion requires enable_motion_sync")
        if sync and not enabled:
            raise config.error("enable_motion_sync requires enable_pwm")
        if enabled and self.machine.mode == 'laser':
            self.pwm = LaserPWM(config, self.machine, cycle, sync, self)
            self.watchdog = laser_watchdog.LaserWatchdog(
                printer, self.pwm.pin,
                self.pwm if not sync or self.enable_aim else None)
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
            gcode.register_command('LASER_AIM', self.cmd_LASER_AIM,
                                   desc=self.cmd_LASER_AIM_help)
            gcode.register_command('LASER_SET_G54', self.cmd_LASER_SET_G54,
                                   desc=self.cmd_LASER_SET_G54_help)
            for cmd in ('M3', 'M4', 'M5', 'M03', 'M04', 'M05'):
                gcode.register_command(cmd, self._console)
        if (self.machine.mode == 'laser'
            and config.has_section('virtual_sdcard')):
            self.sd = printer.load_object(config, 'virtual_sdcard')
            self.sd.preview = self
            gcode.register_command('LASER_ESTIMATE', self.cmd_LASER_ESTIMATE,
                                   desc=self.cmd_LASER_ESTIMATE_help)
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
            self.state = self._disarmed_state()
    def _disarmed_state(self):
        return 'stopping' if self.pwm and self.pwm.stopping else 'idle'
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
                self.pwm.stopping = False
            else:
                try:
                    self.pwm.cancel()
                except Exception:
                    self.printer.invoke_shutdown("Unable to stop laser PWM")
                    return
        if self.file_state == 'running':
            self.file_state = 'cancelled'
            self.sd.must_pause_work = True
        if self.file_state != 'paused':
            self.resume_remaining = None
            if self.motion:
                self.motion.clear_pause()
        self.source = None
        self.move_end = 0.
        if self.state in ('armed', 'active'):
            self.arm_deadline = None
            self.power = 0.
            self.state = self._disarmed_state()
            self.reactor.update_timer(self.timer, self.reactor.NEVER)
    def _expire(self, eventtime):
        if self.motion and self.motion.pausing:
            self.printer.invoke_shutdown("Laser motion pause timed out")
            return self.reactor.NEVER
        self._stop()
        return self.reactor.NEVER
    def pause_file(self):
        if self.motion_armed and self.file_state == 'running':
            # Let the SD worker finish only the already submitted trajectory.
            # Keep the watchdog and fault handlers live until PWM ends.
            if not self.motion.pausing:
                self.motion.pausing = True
                deadline = self.reactor.monotonic() + PAUSE_TIMEOUT
                self.reactor.update_timer(self.timer,
                                          min(deadline, self.arm_deadline))
            self.sd.must_pause_work = True
            return
        if self.file_state == 'running':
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
            and self.pwm.duty):
            self.printer.invoke_shutdown(reason)
    def _shutdown(self):
        if self.state in ('active', 'armed', 'idle', 'stopping'):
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
                           or (self.pwm and self.pwm.duty)):
            self._set_fault('Interlock opened')
    def _check_ready(self, gcmd, required, allow_paused=False):
        if (self.state != required or self.machine.mode != 'laser'
            or (self.pwm and self.pwm.stopping)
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
        if self._motion_paused():
            if not resume or not self.motion_armed:
                raise self.gcode.error(
                    "Rearm paused file with LASER_ARM MOTION=1")
            self.motion.check_resume()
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
        if self.motion.pausing:
            # Lookahead callbacks must not extend the pause deadline.
            return
        now = self.reactor.monotonic()
        delay = max(0., self.motion.end - self.motion.clock(now))
        self.arm_deadline = now + delay + self.arm_timeout
        self.reactor.update_timer(self.timer, self.arm_deadline)
    def _process(self, line):
        self._check_deadline(self.gcode)
        p = self.program
        if self.motion_armed and self.motion.partial_line is not None:
            # The parser already applied this line. Parsing it again in
            # G91 mode would add the relative displacement a second time.
            if self.motion.partial_line != line:
                raise self.gcode.error("Paused laser file changed")
            self.motion.partial_line = None
            cmd = p.last_move['command']
        else:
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
    def _motion_paused(self):
        return (self.motion is not None
                and self.motion.paused_position is not None)
    def _file_control(self, cmd):
        # Printer macros may park, retract or restore a position. Only the
        # native SD pause/resume protocol is appropriate for physical XY.
        pr = self.printer.lookup_object('pause_resume', None)
        if cmd in ('PAUSE', 'PAUSE_BASE', 'M25'):
            if self._motion_paused():
                return self.cmd_LASER_DISARM
            return pr.cmd_PAUSE if pr else self.sd.cmd_M25
        if self._motion_paused() and cmd in ('RESUME', 'RESUME_BASE', 'M24'):
            if pr and pr.sd_paused:
                return pr.cmd_RESUME
            return self.sd.cmd_M24
        if cmd in ('CANCEL_PRINT', 'CANCEL_PRINT_BASE'):
            if pr:
                return pr.cmd_CANCEL_PRINT
            return lambda gcmd: self.sd.do_cancel()
    def console_handler(self, gcmd, handler):
        # Klipper tokenizes a standalone S word as a command (e.g. S250).
        cmd = gcmd.get_command()
        if self.source == 'aim' or (self.enable_aim and self.pwm
                                    and self.pwm.stopping):
            if cmd in ('', 'LASER_OFF', 'LASER_DISARM', 'DISARM_LASER',
                       'M5', 'M05', 'M112', 'M105', 'M114', 'M27', 'STATUS',
                       'GET_MACHINE_SAFETY', 'GET_LASER_STATUS',
                       'GET_MACHINE_MODE', 'RESTART', 'FIRMWARE_RESTART'):
                return handler
            raise gcmd.error("Stop laser aiming before other commands")
        if (self._motion_paused()
            or (self.motion_armed and self.source == 'file')):
            control = self._file_control(cmd)
            if control is not None:
                return control
            if self._motion_paused():
                if cmd in ('LASER_ARM', 'LASER_DISARM', 'LASER_OFF',
                           'M5', 'M05', 'M112', 'M105', 'M114', 'M27',
                           'M18', 'M84', 'TURN_OFF_HEATERS', 'GET_POSITION',
                           'STATUS', 'GET_MACHINE_MODE', 'GET_MACHINE_SAFETY',
                           'GET_LASER_STATUS', 'RESTART', 'FIRMWARE_RESTART',
                           'SAVE_GCODE_STATE', 'DISARM_LASER', 'SAFETY_STATUS',
                           ''):
                    return handler
                raise gcmd.error("Resume or cancel the paused laser file first")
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
            if self.source is None and cmd in ('SDCARD_PRINT_FILE', 'M24',
                                               'LASER_AIM'):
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
        self._start_pulse(gcmd, params['S'] / self.program.s_max)
    def _start_pulse(self, gcmd, duty):
        now = self.reactor.monotonic()
        self.state = 'active'
        try:
            end = self.pwm.start(now, duty)
        except Exception:
            self.printer.invoke_shutdown("Unable to schedule laser PWM")
            raise gcmd.error("Unable to schedule laser PWM")
        self.reactor.update_timer(self.timer, end)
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
    cmd_LASER_ESTIMATE_help = "Estimate synchronized laser file time while idle"
    def cmd_LASER_ESTIMATE(self, gcmd):
        from .virtual_sdcard import VALID_GCODE_EXTS
        self._check_ready(gcmd, 'idle')
        if self.machine.kin not in ('cartesian', 'corexy'):
            raise gcmd.error("Laser estimates require cartesian or corexy")
        self.file_estimate = None
        filename = gcmd.get('FILENAME').lstrip('/')
        root = os.path.realpath(self.sd.sdcard_dirname)
        try:
            path = os.path.realpath(os.path.join(root, filename))
            if (os.path.commonpath([root, path]) != root
                or path.rsplit('.', 1)[-1] not in VALID_GCODE_EXTS
                or not os.path.isfile(path)):
                raise gcmd.error("Expected a virtual SD G-code file")
            th = self.printer.lookup_object('toolhead')
            limits = th.get_kinematics().limits[:2]
            if any(low > high for low, high in limits):
                # Unhomed axes have no usable bounds for a dry run.
                limits = None
            executor = self.sd.executor
            raw = executor.submit(io.open, path, 'rb', buffering=0)
            stream = io.BufferedReader(executor.wrap_obj(raw))
            with io.TextIOWrapper(stream, encoding='utf-8', newline='') as f:
                result = self._check_file(f, None, th, limits, filename)
        except (OSError, ValueError) as e:
            raise gcmd.error("Unable to estimate laser file: %s" % e)
        self._check_ready(gcmd, 'idle')
        self.file_estimate = result
        gcmd.respond_info("Estimated laser motion: %.3f seconds (%d moves,"
                          " %d queue starts, continuous_motion=%s)"
                          % (result['seconds'], result['moves'],
                             result['queue_starts'], result['continuous']))
    def _check_file(self, source, snapshot, th, limits, filename):
        estimate = laser_estimate.FileEstimate(
            th, bool(self.motion and self.motion.continuous))
        program = copy.copy(self.program)
        program.reset()
        start = program.position = estimate.position[:2]
        source.seek(0)
        for number, line in enumerate(source, 1):
            try:
                # The SD worker splits on LF only.
                if line.endswith('\r'):
                    raise self.gcode.error("Expected LF or CRLF")
                if snapshot is not None:
                    snapshot.write(line)
                cmd = program.process(line)
                if limits is not None and cmd in ('G0', 'G1'):
                    for i, axis in enumerate('XY'):
                        pos = program.position[i]
                        low, high = limits[i]
                        if not low <= pos <= high:
                            raise self.gcode.error(
                                "%s=%.9g outside [%.9g, %.9g] mm"
                                % (axis, pos, low, high))
                estimate.process(cmd, program)
            except self.gcode.error as e:
                raise self.gcode.error("Laser preflight line %d: %s"
                                       % (number, e))
            if not number % 256:
                self.reactor.pause(self.reactor.NOW)
                state = 'armed' if snapshot is not None else 'idle'
                self._check_ready(self.gcode, state)
        estimate.drain()
        return {'filename': filename,
                'seconds': round(estimate.seconds, 6), 'moves': program.moves,
                'start_position': start,
                'queue_starts': estimate.runs, 'continuous': estimate.continuous,
                'g54_origin': program.g54_origin}
    def _preflight(self):
        self._check_ready(self.gcode, 'armed')
        th = self.motion.check_axes()
        start = tuple(th.get_position()[:2])
        limits = th.get_kinematics().limits[:2]
        self.file_estimate = None
        source = self.sd.current_file
        # Use the SD executor for disk access. Execute only the checked
        # bytes, even if the original changes during a pause.
        executor = self.sd.executor
        raw = executor.submit(tempfile.TemporaryFile, buffering=0)
        snapshot = CheckedLaserFile(io.BufferedRandom(executor.wrap_obj(raw)),
                                    encoding='utf-8', newline='')
        snapshot.source_name = source.name
        try:
            filename = os.path.relpath(source.name, self.sd.sdcard_dirname)
            result = self._check_file(source, snapshot, th, limits, filename)
            snapshot.seek(0)
            if (not self.motion_armed or self.sd.current_file is not source
                or start != result['start_position']
                or self.program.g54_origin != result['g54_origin']
                or tuple(th.get_position()[:2]) != start
                or th.get_kinematics().limits[:2] != limits):
                raise self.gcode.error("Laser setup changed during preflight")
            self.sd.current_file = snapshot
            self.file_estimate = result
        finally:
            if self.sd.current_file is not snapshot:
                snapshot.close()
        source.close()
    def start_file(self):
        if self.sd.current_file is None:
            raise self.gcode.error("No laser file selected")
        resume = self.file_state == 'paused'
        if self.sd.file_position and not resume:
            raise self.gcode.error("Start a new laser file from byte zero")
        if self.motion_armed and not resume:
            try:
                self._preflight()
            except Exception as e:
                self._stop()
                self.file_state = 'error'
                if isinstance(e, self.gcode.error):
                    raise
                raise self.gcode.error("Laser preflight failed: %s" % e)
        self._begin('file', resume)
        if self.motion_armed:
            self.motion.paused_position = None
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
            cmd = self._process(line)
            if (self.motion_armed and self.motion.pausing
                and cmd in ('G0', 'G1')):
                pos = self.motion.check_axes().get_position()
                if any(pos[i] != self.program.position[i]
                       for i in (0, 1)):
                    # Keep the SD cursor on the incomplete source line.
                    self.motion.partial_line = line
                    self.sd.set_file_position(self.sd.file_position)
        except self.gcode.error as e:
            self._set_fault(str(e))
            raise
        if self.motion_armed:
            return
        self.wait_preview_move()
    def finish_moves(self):
        if self.motion_armed and self.motion.streaming:
            self.motion.drain()
    def end_file(self):
        if (self.motion_armed and self.motion.pausing
            and self.sd.current_file is not None):
            try:
                self.finish_moves()
                if not self.motion_armed:
                    return
                th = self.motion.check_axes()
                self.motion.paused_position = tuple(th.get_position())
                self.motion.pausing = False
                self.file_state = 'paused'
                self._stop()
                self.gcode.respond_info(
                    "Laser file paused and disarmed. To continue, use "
                    "LASER_ARM MOTION=1 then RESUME.")
            except Exception:
                self._set_fault("Unable to pause laser motion")
            return
        if self.file_state == 'running':
            if self.sd.current_file is not None:
                self._set_fault("Laser preview interrupted")
                return
            self.file_state = 'complete'
            self._stop()
    cmd_LASER_SET_G54_help = "Set G54 XY origin here or at machine X and Y"
    def cmd_LASER_SET_G54(self, gcmd):
        self._check_ready(gcmd, 'idle')
        if self.file_state in ('paused', 'pausing', 'running'):
            raise gcmd.error("Finish or cancel the laser file first")
        th = self.printer.lookup_object('toolhead')
        kin = th.get_kinematics().get_status(self.reactor.monotonic())
        if not all(a in kin['homed_axes'] for a in 'xy'):
            raise gcmd.error("Home X and Y before setting G54")
        params = gcmd.get_command_parameters()
        if not params:
            origin = tuple(th.get_position()[:2])
        elif set(params) == set('XY'):
            origin = tuple(gcmd.get_float(a) for a in 'XY')
        else:
            raise gcmd.error("Use LASER_SET_G54 alone or with X and Y")
        for i, value in enumerate(origin):
            if not (kin['axis_minimum'][i] <= value <= kin['axis_maximum'][i]):
                raise gcmd.error("G54 origin outside XY limits")
        self.program.g54_origin = origin
        gcmd.respond_info("G54 origin X%.6f Y%.6f" % origin)
    cmd_LASER_AIM_help = "Start one bounded stationary aim or preview"
    def cmd_LASER_AIM(self, gcmd):
        self._check_ready(gcmd, 'armed')
        if self.file_state in ('running', 'pausing', 'paused'):
            raise gcmd.error("Finish or cancel the file before aiming")
        if set(gcmd.get_command_parameters()) != {'PERCENT', 'MOTION'}:
            raise gcmd.error("Expected PERCENT and MOTION")
        percent = gcmd.get_float('PERCENT')
        motion = gcmd.get_int('MOTION', minval=0, maxval=1)
        if percent not in (.1, .5, 1.):
            raise gcmd.error("Expected PERCENT=0.1, 0.5 or 1")
        if self.pwm_armed or bool(motion) != self.motion_armed:
            raise gcmd.error("Aim mode does not match laser arming")
        th = self.printer.lookup_object('toolhead')
        kin = th.get_kinematics().get_status(self.reactor.monotonic())
        if not all(a in kin['homed_axes'] for a in 'xy'):
            raise gcmd.error("Home X and Y before aiming")
        duty = percent / 100.
        if motion:
            if not self.enable_aim or self.interlock != 'closed':
                raise gcmd.error("Aiming disabled or interlock not closed")
            self.motion.check_axes()
            # Consume the fresh motion arm. No trajectory may be queued
            # while the ordered stationary start/end/cancel path owns PWM.
            self.motion_armed = False
            self.pwm_armed = True
            self.source = 'aim'
            self._start_pulse(gcmd, duty)
        else:
            self.source = 'aim'
            self.state = 'active'
            self.power = duty
            self.reactor.update_timer(self.timer, self.reactor.monotonic()
                                      + AIM_PREVIEW_DURATION)
    cmd_LASER_ARM_help = "Authorize simulation, a PWM test or laser motion"
    def cmd_LASER_ARM(self, gcmd):
        pwm = gcmd.get_int('PWM', 0, minval=0, maxval=1)
        motion = gcmd.get_int('MOTION', 0, minval=0, maxval=1)
        resume = self.file_state == 'paused'
        if resume and (pwm or bool(motion) != self._motion_paused()):
            raise gcmd.error("Rearm with the same mode as the paused file")
        self._check_ready(gcmd, 'idle', resume)
        if pwm and not self.pwm:
            raise gcmd.error("Laser PWM is disabled")
        if pwm and self.motion:
            raise gcmd.error("Stationary PWM unavailable with motion sync")
        if motion:
            if not self.motion:
                raise gcmd.error("Laser motion sync is disabled")
            if resume:
                self.motion.check_resume()
            else:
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
    def _simulation(self):
        # Disarming a physical file does not turn its checkpoint into a
        # preview. Its parsed endpoint can be ahead of the stopped axes.
        return not (self.pwm_armed or self.motion_armed or self._motion_paused()
                    or (self.pwm and self.pwm.stopping))
    cmd_GET_MACHINE_SAFETY_help = "Report laser safety status"
    def cmd_GET_MACHINE_SAFETY(self, gcmd):
        simulation = self._simulation()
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
        if self.source in ('console', 'file') and p.mode == 'dynamic':
            power = (p.dynamic_duty(requested, speed / (p.feed / 60.))
                     if moving and p.last_move['command'] == 'G1' else 0.)
        duty = self.pwm.duty if self.pwm else 0.
        if self.motion_armed:
            clock = self.motion.clock(eventtime)
            moving = self.motion.start <= clock < self.motion.end
            duty = self.motion.duty_at(clock) if moving else 0.
        mode = p.mode if self.source else 'off'
        value = p.s if self.source else 0.
        if self.source == 'aim':
            requested = power if self._simulation() else duty
            mode, value = 'constant', requested * p.s_max
        file_state = self.file_state
        if self.motion and self.motion.pausing:
            file_state = 'pausing'
        return {'state': self.state, 'simulated_power': power,
                'source': self.source, 'file_state': file_state,
                'power_mode': mode,
                's_value': value, 's_max': p.s_max,
                'min_effective_pwm': p.min_effective_pwm,
                'min_pwm_strategy': p.min_pwm_strategy,
                'requested_power': requested, 'preview_speed': speed,
                'moving': moving, 'preview_position': p.position,
                'g54_origin': p.g54_origin,
                'aim_enabled': self.enable_aim,
                'aim_timeout': PWM_DURATION,
                'aim_preview_timeout': AIM_PREVIEW_DURATION,
                'preview_resume_remaining': self.resume_remaining,
                'move_count': p.moves, 'preview_duration': p.duration,
                'file_estimate': self.file_estimate,
                'last_move': p.last_move,
                'armed': self.state in ('armed', 'active'),
                'arm_timeout': self.arm_timeout, 'interlock': self.interlock,
                'host_watchdog': self._watchdog_status(),
                'simulation': self._simulation(),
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
        estimate = self.file_estimate
        status['estimated_seconds'] = (estimate['seconds']
                                       if estimate else None)
        gcmd.respond_info("simulation=%(simulation)s state=%(state)s"
                          " pwm_enabled=%(pwm_enabled)s pwm_duty=%(pwm_duty)g"
                          " motion_sync_enabled=%(motion_sync_enabled)s"
                          " continuous_motion=%(continuous_motion)s"
                          " motion_armed=%(motion_armed)s g54_origin=%(g54_origin)s"
                          " host_watchdog=%(host_watchdog)s"
                          " simulated_power=%(simulated_power)g"
                          " power_mode=%(power_mode)s S=%(s_value)g"
                          " min_effective_pwm=%(min_effective_pwm)g"
                          " min_pwm_strategy=%(min_pwm_strategy)s"
                          " moving=%(moving)s file_state=%(file_state)s"
                          " moves=%(move_count)d seconds=%(preview_duration)g"
                          " estimated_seconds=%(estimated_seconds)s"
                          " fault=%(fault)s" % status)

def load_config(config):
    return Laser(config)
