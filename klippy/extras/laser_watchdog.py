# Host liveness check independent of scheduled laser PWM transitions.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

INTERVAL = .100
HOST_TIMEOUT = .400
MCU_TIMEOUT = .500

class LaserWatchdog:
    def __init__(self, printer, pin, stationary=None):
        self.printer = printer
        self.pin = pin
        self.stationary = stationary
        self.reactor = printer.get_reactor()
        self.mcu = pin.get_mcu()
        self.command = self.pending = self.deadline = None
        self.timer = self.reactor.register_timer(self._tick)
        self.mcu.register_config_callback(self._build_config)
    def _build_config(self):
        # The pin config callback runs first and allocates the output oid.
        fmt = "laser_heartbeat oid=%c clock=%u"
        if self.mcu.try_lookup_command(fmt) is None:
            raise self.printer.config_error(
                "Physical laser PWM requires MCU firmware built with"
                " CONFIG_WANT_LASER_WATCHDOG")
        self.oid = self.pin.get_oid()
        self.mcu.add_config_cmd("config_laser_watchdog oid=%d" % self.oid)
        queue = self.mcu.alloc_command_queue()
        self.command = self.mcu.lookup_command(fmt, cq=queue)
        if self.stationary is not None:
            self.stationary.build_commands(self.oid, queue)
        self.mcu.register_serial_response(
            self._response, "laser_heartbeat_state oid=%c clock=%u", self.oid)
    def _response(self, params):
        clock = params['clock']
        self.reactor.register_async_callback(
            lambda eventtime: self._ack(clock))
    def _ack(self, clock):
        if clock == self.pending:
            self.pending = None
    def _send(self, now):
        # Absolute timestamps bound the lifetime of a delayed packet.
        expiry = self.mcu.estimated_print_time(now + MCU_TIMEOUT)
        clock = self.mcu.print_time_to_clock(expiry) & 0xffffffff
        self.pending = clock
        self.deadline = now + HOST_TIMEOUT
        self.command.send([self.oid, clock])
    def start(self):
        now = self.reactor.monotonic()
        try:
            self._send(now)
        except Exception:
            self.printer.invoke_shutdown("Laser heartbeat start failed")
            raise self.printer.command_error("Laser heartbeat start failed")
        self.reactor.update_timer(self.timer, now + INTERVAL)
    def stop(self):
        self.deadline = self.pending = None
        self.reactor.update_timer(self.timer, self.reactor.NEVER)
        # Never cancel the MCU timer. It expires quietly only when the
        # output is already off and its queue is empty.
    def check(self, now):
        if self.deadline is None or self.printer.is_shutdown():
            return False
        if now >= self.deadline:
            reason = "Laser host heartbeat delayed"
            if self.pending is not None:
                reason = "Laser heartbeat response timeout"
            self.printer.invoke_shutdown(reason)
            return False
        return True
    def _tick(self, eventtime):
        now = self.reactor.monotonic()
        if not self.check(now):
            return self.reactor.NEVER
        # Require a round trip before extending the MCU deadline.
        if self.pending is None:
            try:
                self._send(now)
            except Exception:
                self.printer.invoke_shutdown("Laser heartbeat send failed")
                return self.reactor.NEVER
        return min(now + INTERVAL, self.deadline)
    def status(self):
        if self.deadline is None:
            return 'idle'
        return 'waiting' if self.pending is not None else 'confirmed'
