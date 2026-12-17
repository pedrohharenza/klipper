# Physical file pause through the SD worker, planner and G-code dispatcher.
import threading
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock

from test_laser_motion import MotionFixture, gcode


class FilePauseTest(MotionFixture):
    def pause_job(self, program=None, pause='PAUSE'):
        if program is not None:
            self.path.with_name('hold.gcode').write_text(program)
            self.run_cmd('LASER_ARM MOTION=1\n'
                         'SDCARD_PRINT_FILE FILENAME=hold.gcode')
        # Alternate the two reactor tasks deterministically. The SD worker
        # yields during motion, and PAUSE yields while waiting for it to stop.
        moving = threading.Event()
        drain = threading.Event()
        control = threading.current_thread()
        def yield_task(when):
            if threading.current_thread() is control:
                self.assertEqual(self.laser.get_status(when)['file_state'],
                                 'pausing')
                drain.set()
                worker.result(timeout=5)
            elif (not moving.is_set() and self.laser.motion.duty
                  and self.laser.motion.start <= when < self.laser.motion.end):
                moving.set()
                if not drain.wait(5):
                    raise RuntimeError("Pause did not yield")
            return self.advance(when)
        self.reactor.pause.side_effect = yield_task
        with ThreadPoolExecutor(max_workers=1) as executor:
            worker = executor.submit(self.sd.work_handler,
                                     self.reactor.monotonic())
            try:
                self.assertTrue(moving.wait(5))
                self.run_cmd(pause)
            finally:
                drain.set()
            worker.result(timeout=5)
        self.reactor.pause.side_effect = self.advance
        self.assertTrue(self.objects['pause_resume'].is_paused)
        self.assertEqual(self.sd.print_stats.state, 'paused')
        self.assertFalse(self.sd.is_active())
        self.assertEqual(self.laser.file_state, 'paused')
        self.assertFalse(self.laser.get_status(self.reactor.monotonic())[
            'simulation'])
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.watchdog.status(), 'idle')
        self.assertTrue(self.th.lookahead.is_empty())
        end, value = self.pin.set_pwm.call_args.args
        self.assertEqual(value, 0.)
        self.assertGreaterEqual(self.reactor.monotonic(), end)
        self.printer.invoke_shutdown.assert_not_called()

    def test_repeated_pause_relative_move(self):
        # Even when Mainsail has replaced the commands, parking, retract
        # and position restoration must never run during a laser hold.
        park, restore = Mock(), Mock()
        self.gc.gcode_handlers.update(PAUSE=park, RESUME=restore)
        self.pause_job('G92 X0 Y0\nG91\nM4 S500\nG1 X100 F120\nG1 Y5')
        x = self.th.get_position()[0]
        self.assertTrue(10. < x < 110.)
        cursor = self.sd.file_position
        self.assertLess(cursor, self.sd.file_size)
        for cmd in ('RESUME', 'LASER_ARM', 'G1 X10', 'M3 S500',
                    'SDCARD_PRINT_FILE FILENAME=hold.gcode'):
            with self.assertRaises(gcode.CommandError):
                self.run_cmd(cmd)
        self.assertEqual(self.th.get_position()[0], x)
        self.run_cmd('LASER_ARM MOTION=1\nRESUME')
        self.pause_job()
        self.assertTrue(x < self.th.get_position()[0] < 110.)
        self.assertEqual(self.sd.file_position, cursor)
        self.assertEqual(self.laser.program.moves, 1)
        self.run_cmd('LASER_ARM MOTION=1\nRESUME')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.th.get_position()[:2], [110., 25.])
        self.assertEqual(self.laser.program.moves, 2)
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertFalse(self.objects['pause_resume'].is_paused)
        park.assert_not_called()
        restore.assert_not_called()
        self.printer.invoke_shutdown.assert_not_called()

    def test_resume_final_line_without_newline(self):
        self.laser.motion.continuous = True
        self.pause_job('M3 S250\nG1 X80 F600', 'M25')
        self.run_cmd('LASER_ARM MOTION=1\nM24')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.th.get_position()[0], 80.)
        self.assertEqual(self.laser.program.moves, 1)
        self.assertEqual(self.sd.print_stats.state, 'complete')
        self.assertEqual([c.args[1] for c in self.pin.set_pwm.call_args_list],
                         [.25, 0., .25, 0.])

    def test_cancel_while_paused(self):
        self.pause_job('M3 S300\nG1 Y90 F600')
        self.run_cmd('CANCEL_PRINT')
        self.assertFalse(self.objects['pause_resume'].is_paused)
        self.assertIsNone(self.sd.current_file)
        self.assertIsNone(self.laser.motion.partial_line)
        self.assertEqual(self.laser.file_state, 'cancelled')
        self.assertTrue(self.laser.get_status(self.reactor.monotonic())[
            'simulation'])
        self.assertEqual(self.sd.print_stats.state, 'cancelled')
        self.printer.invoke_shutdown.assert_not_called()

    def test_changed_partial_line_cannot_run(self):
        self.pause_job('M3 S250\nG1 X80 F600')
        self.path.with_name('hold.gcode').write_text('M3 S250\nG1 X90 F600')
        self.pin.set_pwm.reset_mock()
        self.run_cmd('LASER_ARM MOTION=1\nRESUME')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.laser.file_state, 'complete')
        self.assertEqual(self.th.get_position()[0], 80.)

    def test_pause_again_disarms_without_losing_progress(self):
        self.pause_job('M3 S250\nG1 X80 F600')
        cursor = self.sd.file_position
        self.run_cmd('LASER_ARM MOTION=1\nPAUSE')
        self.assertEqual(self.laser.state, 'idle')
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.sd.file_position, cursor)
        self.assertEqual(self.laser.file_state, 'paused')

    def test_resume_rechecks_position_and_homing(self):
        self.pause_job('M3 S300\nG1 Y90 F600')
        self.run_cmd('LASER_ARM MOTION=1')
        self.th.commanded_pos[0] += 1.
        with self.assertRaisesRegex(gcode.CommandError, 'moved'):
            self.run_cmd('RESUME')
        self.assertFalse(self.laser.motion_armed)
        self.th.kin.limits[0] = (1., -1.)
        with self.assertRaisesRegex(gcode.CommandError, 'Home X and Y'):
            self.run_cmd('LASER_ARM MOTION=1')
        self.assertEqual(self.laser.file_state, 'paused')
        self.assertFalse(self.sd.is_active())

    def test_rearm_timeout_preserves_checkpoint(self):
        self.pause_job('M3 S250\nG1 X90 F600')
        pos = self.laser.motion.paused_position
        self.run_cmd('LASER_ARM MOTION=1')
        self.laser._expire(self.advance(self.laser.arm_deadline))
        self.assertFalse(self.laser.motion_armed)
        self.assertEqual(self.laser.motion.paused_position, pos)
        with self.assertRaises(gcode.CommandError):
            self.run_cmd('RESUME')
        self.run_cmd('LASER_ARM MOTION=1\nRESUME')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.th.get_position()[0], 90.)
        self.assertEqual(self.laser.file_state, 'complete')

    def test_timeout_during_pause_requests_shutdown(self):
        def interrupt(when):
            if self.laser.motion.duty and not self.laser.motion.pausing:
                self.laser.pause_file()
                deadline = self.reactor.update_timer.call_args.args[1]
                self.laser.refresh_motion()
                self.reactor.update_timer.assert_called_with(
                    self.laser.timer, deadline)
                self.laser._expire(self.advance(deadline))
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M3 S500\nG1 X90 F600')
        self.printer.invoke_shutdown.assert_called_once_with(
            'Laser motion pause timed out')
        self.assertEqual(self.laser.file_state, 'error')
        self.assertFalse(self.laser.motion_armed)

    def test_pause_before_dispatch_and_resume_base(self):
        self.path.with_name('xy.gcode').write_text('M3 S500\nG1 X15')
        self.run_cmd('LASER_ARM MOTION=1\nSDCARD_PRINT_FILE FILENAME=xy.gcode')
        self.reactor.pause.side_effect = self.sd.work_handler
        self.run_cmd('PAUSE_BASE')
        self.assertEqual(self.sd.file_position, 0)
        self.assertEqual(self.laser.file_state, 'paused')
        self.pin.set_pwm.assert_not_called()
        self.reactor.pause.side_effect = self.advance
        self.run_cmd('LASER_ARM MOTION=1\nRESUME_BASE')
        self.sd.work_handler(self.reactor.monotonic())
        self.assertEqual(self.th.get_position()[0], 15.)
        self.assertEqual(self.laser.file_state, 'complete')

    def test_interlock_during_drain(self):
        def interrupt(when):
            if self.laser.motion.pausing:
                self.laser._interlock_changed(when, False)
            elif self.laser.motion.duty:
                self.laser.pause_file()
            return self.advance(when)
        self.reactor.pause.side_effect = interrupt
        self.run_file('M4 S100\nG1 X90 F600')
        self.assertEqual(self.laser.file_state, 'error')
        self.assertEqual(self.laser.state, 'fault')
        self.assertIsNone(self.laser.motion.paused_position)
        self.printer.invoke_shutdown.assert_called_once()

    def test_invalid_target_rejected_before_first_slice(self):
        with self.assertRaisesRegex(gcode.CommandError, 'line 2: X=201'):
            self.run_file('M3 S300\nG1 X201 F600')
        self.assertEqual(self.laser.file_state, 'error')
        self.th.trapq_append.assert_not_called()
        self.pin.set_pwm.assert_not_called()
