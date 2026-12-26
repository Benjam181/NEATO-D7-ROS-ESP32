import unittest

from motor_pid_tuner import (
    chart_window_bounds,
    format_rotate_command,
    parse_telemetry_line,
    rotation_completed,
)


class ParseTelemetryLineTests(unittest.TestCase):
    def test_parses_encoder_telemetry(self):
        telemetry = parse_telemetry_line(
            '{"left_pulses":123,"left_speed":42,'
            '"right_pulses":456,"right_speed":255}'
        )

        self.assertEqual(telemetry, {
            "left_pulses": 123,
            "left_speed": 42,
            "right_pulses": 456,
            "right_speed": 255,
        })

    def test_rejects_missing_or_out_of_range_values(self):
        with self.assertRaises(ValueError):
            parse_telemetry_line('{"left_pulses":1,"left_speed":0}')
        with self.assertRaises(ValueError):
            parse_telemetry_line(
                '{"left_pulses":1,"left_speed":256,'
                '"right_pulses":2,"right_speed":3}'
            )

    def test_rejects_boolean_speed(self):
        with self.assertRaises(ValueError):
            parse_telemetry_line(
                '{"left_pulses":1,"left_speed":true,'
                '"right_pulses":2,"right_speed":3}'
            )


class ChartWindowBoundsTests(unittest.TestCase):
    def setUp(self):
        self.samples = [
            (0.0, 0, 0, 0),
            (10.0, 100, 90, 95),
            (20.0, 100, 100, 100),
        ]

    def test_live_window_tracks_latest_sample(self):
        self.assertEqual(chart_window_bounds(self.samples, True, 0, 5), (15, 20))

    def test_paused_window_uses_selected_time(self):
        self.assertEqual(chart_window_bounds(self.samples, False, 12, 5), (7, 12))

    def test_paused_time_is_clamped_to_retained_history(self):
        self.assertEqual(
            chart_window_bounds(self.samples[1:], False, 0, 5),
            (10, 10),
        )


class RotateCommandTests(unittest.TestCase):
    def test_formats_signed_angles(self):
        self.assertEqual(format_rotate_command(-90), "ROTATE -90")
        self.assertEqual(format_rotate_command(0), "ROTATE 0")
        self.assertEqual(format_rotate_command(360), "ROTATE 360")

    def test_rejects_angles_outside_firmware_range(self):
        for angle in (-361, 361):
            with self.subTest(angle=angle), self.assertRaises(ValueError):
                format_rotate_command(angle)

    def test_detects_rotation_completion_from_average_encoder_progress(self):
        self.assertTrue(rotation_completed((100, 200), (112, 208), 10))
        self.assertFalse(rotation_completed((100, 200), (109, 207), 10))

    def test_handles_counter_wrap_and_missing_start_sample(self):
        self.assertTrue(rotation_completed((0xFFFFFFFE, 10), (1, 13), 3))
        self.assertFalse(rotation_completed(None, (1, 13), 3))


if __name__ == "__main__":
    unittest.main()
