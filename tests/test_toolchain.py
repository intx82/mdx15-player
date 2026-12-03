"""Offline regression tests. All serial access and camera capture is mocked."""

import contextlib
from datetime import datetime, timezone
import importlib.util
import io
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import cameras
import g2r
import mdx
import player


class ConverterTests(unittest.TestCase):
    def convert(self, source, **options):
        return g2r.Converter(g2r.ConvertOptions(header=False, footer=False, **options)).convert_text(source)

    def test_fractional_feed_independent_of_coordinate_precision(self):
        for feed, expected in ((24, "V0.4;"), (30, "V0.5;"), (90, "V1.5;")):
            self.assertIn(expected, self.convert(f"G1 X1 F{feed}"))

    def test_modal_moves(self):
        output = self.convert("G1 X1 F60\nX2\nG91\nX1")
        self.assertIn("Z80,0,0;", output)
        self.assertIn("Z120,0,0;", output)

    def test_modal_feed_preserves_cut_rapid_transitions_without_duplicates(self):
        output = self.convert("G1 X1 F120\nX2\nG0 X3\nX4\nG1 X5\nX6")
        active_feed = None
        observed = []
        for record in mdx.records(output.encode("ascii")):
            if record.startswith(b"V"):
                active_feed = float(record[1:-1])
            elif record.startswith(b"Z"):
                observed.append(active_feed)
        self.assertEqual([2, 2, 10, 10, 2, 2], observed)
        self.assertEqual(3, sum(record.startswith(b"V") for record in mdx.records(output.encode("ascii"))))

    def test_modes_apply_before_motion_in_same_block(self):
        self.assertIn("Z40,0,0;", self.convert("G1 X1 G91"))
        output = self.convert("G1 X1 F60 G20", max_feed_mm_s=15)
        self.assertIn("V15;", output)  # 60 in/min = 25.4 mm/s, clamped
        self.assertIn("Z1016,0,0;", output)

    def test_spindle_starts_before_same_block_move(self):
        output = self.convert("G1 X1 M3", allow_spindle=True)
        self.assertLess(output.index("!MC1;"), output.index("Z40,0,0;"))

    def test_unsupported_commands_fail_instead_of_rounding_or_skipping(self):
        for source in ("G90.1", "G43 H1", "G92 X0", "G55", "M6", "M0", "G1 X1 garbage", "G1 X1 F0"):
            with self.subTest(source=source), self.assertRaises(ValueError):
                self.convert(source)

    def test_single_center_offset_and_exact_arc_endpoint(self):
        output = self.convert("G0 X1 Y0\nG3 X0 Y1 I-1")
        self.assertTrue(output.rstrip().endswith("Z0,40,0;"))

    def test_invalid_arc_fails(self):
        for source in ("G2 X1 R2", "G2 X10 I1", "G18\nG2 X1 I1"):
            with self.subTest(source=source), self.assertRaises(ValueError):
                self.convert(source)

    def test_program_end_stops_conversion(self):
        self.assertNotIn("Z80,0,0;", self.convert("G1 X1\nM2\nX2"))

    def test_reusing_converter_resets_modes_and_position(self):
        converter = g2r.Converter(g2r.ConvertOptions())
        first = converter.convert_text("G91 G1 X1")
        self.assertEqual(first, converter.convert_text("G91 G1 X1"))

    def test_invalid_conversion_preserves_existing_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, dest = Path(tmp) / "job.nc", Path(tmp) / "job.rml"
            source.write_text("G1 X1\nG90.1\n")
            dest.write_text("existing job")
            with contextlib.redirect_stderr(io.StringIO()):
                self.assertEqual(2, g2r.main([str(source), "-o", str(dest)]))
            self.assertEqual("existing job", dest.read_text())

    def test_nonfinite_options_rejected(self):
        for key in ("scale", "max_feed_mm_s", "z_offset_mm"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.convert("G1 X1", **{key: float("nan")})


class SenderTests(unittest.TestCase):
    def setUp(self):
        self.args = player.parse_args(["unused.rml"])

    def test_compact_offset_rewrites_every_move(self):
        output, count = player.apply_z_offset(b"V1;Z0,0,-40;Z40,0,-40;", 1, 40)
        self.assertEqual((b"V1;Z0,0,0;Z40,0,0;", 2), (output, count))

    def test_relative_offset_rejected(self):
        with self.assertRaises(ValueError):
            player.apply_z_offset(b"^PR;Z0,0,40;", 1, 40)

    def test_clear_offset_preserves_accumulated_physical_jog(self):
        state = player.SenderState(z_jog_mm=-1, z_offset_mm=-1)
        player.handle_key(ord("0"), Mock(), state, player.MotionState(), self.args, b"Z0,0,0;")
        self.assertEqual(-1, state.z_jog_mm)
        self.assertEqual(0, state.z_offset_mm)

    def test_compact_escape_record_boundary(self):
        payload = b"\x1b.K^IN;^PA;V0.5;Z40,0,-40;"
        output, _ = player.prepare_payload(payload, self.args)
        self.assertEqual([b"\x1b.K", b"^IN;", b"^PA;", b"V0.5;", b"Z40,0,-40;"], list(mdx.records(output)))

    def test_bad_rml_is_rejected_before_serial_open(self):
        for payload in (b"V0;", b"Z1,2;", b"^PR;Z0,0,1;", b"G1 X1", b"V1", b"!ZE1;", b"!MC1;"):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                player.prepare_payload(payload, self.args)

    def test_spindle_requires_explicit_flag(self):
        self.args.allow_spindle = True
        output, _ = player.prepare_payload(b"!MC1;!MC0;", self.args)
        self.assertIn(b"!MC1;", output)

    def test_long_move_wait_is_not_capped(self):
        motion = player.MotionState(target_known=True)
        self.assertGreaterEqual(player.estimate_op_delay(b"Z4000,0,0;", motion, self.args), 100)

    def test_cli_pause_applies_to_every_record_without_shortening_moves(self):
        args = player.parse_args(["unused.rml", "--op-delay", "1"])
        motion = player.MotionState(target_known=True)
        self.assertEqual(1, player.delay_after_op(b"V1;", motion, args))
        self.assertGreaterEqual(player.delay_after_op(b"Z4000,0,0;", motion, args), 100)

    def test_delay_uses_distance_active_feed_and_additive_pause(self):
        args = player.parse_args(["unused.rml", "--op-delay", "0.5", "--start-at-zero"])
        motion = player.MotionState(target_known=True)
        self.assertEqual(0.5, player.delay_after_op(b"V0.5;", motion, args))
        self.assertAlmostEqual(24.5, player.delay_after_op(b"Z400,0,0;", motion, args))
        self.assertEqual(0.5, player.delay_after_op(b"V10;", motion, args))
        self.assertAlmostEqual(1.7, player.delay_after_op(b"Z400,0,400;", motion, args))

    def test_delay_first_move_from_confirmed_zero(self):
        args = player.parse_args(["unused.rml", "--op-delay", "0.5", "--start-at-zero"])
        motion = player.MotionState(feed_mm_s=10, target_known=args.start_at_zero)
        self.assertAlmostEqual(6.758, player.delay_after_op(b"Z0,0,-2086;", motion, args))

    def test_short_move_pause_keeps_3d_travel_time_and_modal_feed(self):
        args = player.parse_args(["unused.rml", "--op-delay", "0.25",
                                  "--short-op-delay", "0.1", "--short-move-mm", "1"])
        motion = player.MotionState(feed_mm_s=5, target_known=True)
        self.assertAlmostEqual(0.16, player.delay_after_op(b"Z10,0,0;", motion, args))
        self.assertAlmostEqual(0.73, player.delay_after_op(b"Z90,0,0;", motion, args))
        self.assertEqual(0.25, player.delay_after_op(b"V1;", motion, args))
        # A 1 mm Z move uses the shorter pause, but retains all 1.2 s travel.
        self.assertAlmostEqual(1.3, player.delay_after_op(b"Z90,0,-40;", motion, args))
        # 1.025 mm is outside the cutoff and retains the base pause.
        self.assertAlmostEqual(1.48, player.delay_after_op(b"Z90,0,1;", motion, args))
        self.assertEqual(0.25, player.delay_after_op(b"!MC0;", motion, args))

    def test_unknown_position_never_uses_short_pause(self):
        args = player.parse_args(["unused.rml", "--short-op-delay", "0.1",
                                  "--short-move-mm", "1000"])
        fixed = player.parse_args(["unused.rml"])
        self.assertEqual(player.delay_after_op(b"Z0,0,0;", player.MotionState(), fixed),
                         player.delay_after_op(b"Z0,0,0;", player.MotionState(), args))

    def test_invalid_short_move_timing_rejected(self):
        options = [("--short-op-delay", value) for value in ("nan", "inf", "-0.1", "0.3")]
        options += [("--short-move-mm", value) for value in ("nan", "inf", "0", "-1")]
        for flag, value in options:
            with self.subTest(flag=flag, value=value), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                player.parse_args(["unused.rml", flag, value])

    def test_adaptive_playback_keeps_uart_records_and_respects_waits(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "job.rml"
            source.write_bytes(b"V5;Z10,0,0;Z90,0,0;Z100,0,0;")
            sent_by_mode = []
            for extra in ([], ["--short-op-delay", "0.1"]):
                args = player.parse_args([str(source), "--fresh-start", "--start-at-zero"] + extra)
                port = Mock(out_waiting=0)
                clock = [0.0]
                sent = []
                def write(command):
                    sent.append((command.strip(), clock[0]))
                    return len(command)
                port.write.side_effect = write
                screen = Mock()
                screen.getch.side_effect = iter([ord("p")] + [-1] * 500)
                with patch.object(player, "open_serial", return_value=port), patch.object(player, "draw"), patch.object(player.curses, "curs_set"), patch.object(player.curses, "use_default_colors"), patch.object(player.time, "monotonic", side_effect=lambda: clock[0]), patch.object(player.time, "sleep", side_effect=lambda duration: clock.__setitem__(0, clock[0] + duration)):
                    player.send_loop(screen, args)
                sent_by_mode.append([op for op, at in sent])
                timestamps = dict(sent)
                short_wait = timestamps[b"Z90,0,0;"] - timestamps[b"Z10,0,0;"]
                long_wait = timestamps[b"Z100,0,0;"] - timestamps[b"Z90,0,0;"]
                self.assertGreaterEqual(short_wait + 1e-9, 0.16 if extra else 0.31)
                self.assertLess(short_wait, 0.19 if extra else 0.34)
                self.assertGreaterEqual(long_wait + 1e-9, 0.73)
                port.close.assert_called_once()
            self.assertEqual(*sent_by_mode)

    def test_invalid_cli_pause_rejected(self):
        for value in ("nan", "inf", "-1"):
            with self.subTest(value=value), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                player.parse_args(["unused.rml", "--op-delay", value])

    def test_unknown_first_position_uses_conservative_wait(self):
        self.assertGreater(player.estimate_op_delay(b"Z0,0,0;", player.MotionState(), self.args), 100)

    def test_partial_write_stops_without_retry(self):
        port = Mock(out_waiting=0)
        port.write.return_value = 3
        state = player.SenderState(playing=True)
        self.assertEqual(0, player.write_chunk(port, state, b"Z40,0,0;", "send", False, 0))
        self.assertTrue(state.stopped)
        self.assertEqual(0, state.bytes_sent)
        port.write.assert_called_once()

    def test_timeout_stops_without_retry(self):
        port = Mock(out_waiting=0)
        port.write.side_effect = TimeoutError("possibly transmitted prefix")
        state = player.SenderState(playing=True)
        player.write_chunk(port, state, b"Z40,0,0;", "send", False, 0)
        self.assertTrue(state.stopped)
        port.write.assert_called_once()

    def test_abort_cancels_without_retract_and_prevents_resume(self):
        port = Mock(out_waiting=0)
        port.write.side_effect = lambda command: len(command)
        state = player.SenderState(playing=True)
        motion = player.MotionState(z_mm=-20)
        player.handle_key(ord("a"), port, state, motion, self.args, b"V1;")
        port.reset_output_buffer.assert_called_once()
        port.write.assert_called_once_with(mdx.ABORT)
        self.assertNotIn(b"Z", mdx.ABORT)
        self.assertNotIn(b"IN", mdx.ABORT)
        player.handle_key(ord("p"), port, state, motion, self.args, b"V1;")
        self.assertFalse(state.playing)

    def test_stop_and_quit_send_abort(self):
        for key in "sq":
            port = Mock(out_waiting=0)
            port.write.side_effect = lambda command: len(command)
            state = player.SenderState(playing=True)
            player.handle_key(ord(key), port, state, player.MotionState(), self.args, b"")
            self.assertTrue(state.stopped)
            port.write.assert_called_once_with(mdx.ABORT)

    def test_jog_restores_feed_and_busy_jogs_are_blocked(self):
        port = Mock(out_waiting=0)
        port.write.side_effect = lambda command: len(command)
        state = player.SenderState()
        motion = player.MotionState(feed_mm_s=0.4)
        player.handle_key(player.curses.KEY_RIGHT, port, state, motion, self.args, b"")
        self.assertTrue(port.write.call_args.args[0].endswith(b"^PA;V0.4;"))
        player.handle_key(player.curses.KEY_RIGHT, port, state, motion, self.args, b"")
        port.write.assert_called_once()

    def test_ui_can_abort_during_long_move(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "job.rml"
            source.write_bytes(b"^PA;V1;Z4000,0,0;Z0,0,0;")
            args = player.parse_args([str(source)])
            port = Mock(out_waiting=0)
            written = []
            port.write.side_effect = lambda command: written.append(command) or len(command)
            clock = [0.0]
            keys = [ord("p")]
            aborted = [False]

            def key():
                if keys:
                    return keys.pop(0)
                if b"Z4000,0,0;" in written and not aborted[0]:
                    aborted[0] = True
                    keys.extend([ord("p"), ord("q")])
                    return ord("a")
                return -1

            screen = Mock()
            screen.getch.side_effect = key
            with patch.object(player, "open_serial", return_value=port), patch.object(player, "draw"), patch.object(player.curses, "curs_set"), patch.object(player.curses, "use_default_colors"), patch.object(player.time, "monotonic", side_effect=lambda: clock[0]), patch.object(player.time, "sleep", side_effect=lambda duration: clock.__setitem__(0, clock[0] + duration)):
                player.send_loop(screen, args)
            self.assertTrue(aborted[0])
            self.assertLess(clock[0], 2)
            self.assertNotIn(b"Z0,0,0;", written)
            port.close.assert_called_once()

    def test_player_dry_run_never_opens_serial(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "job.rml"
            source.write_bytes(b"V0.5;Z40,0,0;")
            with patch.object(player, "open_serial") as opening, contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(0, player.main([str(source), "--dry-run"]))
            opening.assert_not_called()

    def test_confirmed_fresh_start_completes_without_initial_cancellation(self):
        with tempfile.TemporaryDirectory() as tmp:
            source = Path(tmp) / "job.rml"
            source.write_bytes(b"V1;Z0,0,0;")
            args = player.parse_args([str(source), "--fresh-start", "--start-at-zero"])
            port = Mock(out_waiting=0)
            written = []
            port.write.side_effect = lambda command: written.append(command) or len(command)
            clock = [0.0]
            screen = Mock()
            screen.getch.side_effect = iter([ord("p")] + [-1] * 500)
            with patch.object(player, "open_serial", return_value=port), patch.object(player, "draw"), patch.object(player.curses, "curs_set"), patch.object(player.curses, "use_default_colors"), patch.object(player.time, "monotonic", side_effect=lambda: clock[0]), patch.object(player.time, "sleep", side_effect=lambda duration: clock.__setitem__(0, clock[0] + duration)):
                player.send_loop(screen, args)
            self.assertEqual(b"!MC0;", written[0])
            self.assertIn(b"Z0,0,0;", written)
            self.assertFalse(any(b"\x1b.K" in command for command in written))
            port.close.assert_called_once()


class UtilityTests(unittest.TestCase):
    def test_timestamped_frames_never_overwrite_on_timestamp_collision(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            frame = folder / ".temporary.jpg"
            frame.write_bytes(b"first frame")
            stamp = datetime(2026, 11, 29, 12, 25, 12, 123456, tzinfo=timezone.utc)
            first = cameras.archive_frame(frame, folder, "right", stamp)
            frame.unlink()
            frame.write_bytes(b"second frame")
            second = cameras.archive_frame(frame, folder, "right", stamp)
            self.assertEqual("right_20261129T122512.123456Z.jpg", first.name)
            self.assertNotEqual(first, second)
            self.assertEqual(b"first frame", first.read_bytes())
            self.assertEqual(b"second frame", second.read_bytes())

    def test_connection_script_import_and_preview_do_not_open_serial(self):
        spec = importlib.util.spec_from_file_location("connection_test", Path(__file__).resolve().parents[1] / "src/test.py")
        module = importlib.util.module_from_spec(spec)
        with patch.object(mdx, "open_serial") as opening:
            spec.loader.exec_module(module)
            with contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(0, module.main(["--jog-x-mm", "1"]))
            opening.assert_not_called()

    def test_failed_camera_capture_does_not_replace_previous_image(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            output = folder / "head.jpg"
            output.write_bytes(b"previous frame")
            settings = {"device": str(output), "format": "yuyv422", "size": "640x480", "fps": 30}
            with patch.object(cameras.subprocess, "run", return_value=Mock(returncode=1, stderr="capture failed")):
                with self.assertRaises(ValueError):
                    cameras.capture("head", settings, folder)
            self.assertEqual(b"previous frame", output.read_bytes())
            self.assertEqual([output], list(folder.iterdir()))


if __name__ == "__main__":
    unittest.main()
