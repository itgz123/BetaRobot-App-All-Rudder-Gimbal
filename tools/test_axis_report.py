import io
import unittest

import numpy as np

from axis_capture import PAYLOAD, TAIL, decode
from axis_report import load, report


class AxisReportTest(unittest.TestCase):
    def setUp(self):
        self.rows = np.zeros((500, 20))
        self.rows[:, 0] = np.arange(500) * 2000
        self.rows[:, 18] = (np.arange(500) + 2**24 - 5) % 2**24
        self.rows[:, 19] = 0xA11800

    def test_passive(self):
        self.rows[:, 2] = np.sin(self.rows[:, 0] * 2e-6 * np.pi * 17)
        stream = io.StringIO()
        np.savetxt(stream, self.rows, delimiter=",", header=",".join(f"I{index}" for index in range(20)), comments="")
        stream.seek(0)
        result = report(load(stream), True)
        self.assertEqual(result["missing_frames"], 0)
        self.assertAlmostEqual(result["speed_spectrum_peak_hz"], 17)
        self.rows[5, 13] = 0.1
        with self.assertRaises(ValueError):
            report(self.rows, True)

    def test_discontinuous(self):
        result = report(np.delete(self.rows, 7, axis=0))
        self.assertEqual(result["missing_frames"], 1)
        self.assertAlmostEqual(result["missing_percent"], 0.2)
        self.assertEqual(result["longest_run_frames"], 492)
        self.assertEqual(result["gap_count"], 1)
        self.assertNotIn("speed_spectrum_peak_hz", result)
        self.rows[8, 19] = 0
        with self.assertRaises(ValueError):
            report(self.rows)

    def test_zero_torque(self):
        with self.assertRaises(ValueError):
            report(self.rows, require_zero=True)
        self.rows[:, 19] = 0xA16000
        self.rows[:, 4:7] = 1
        self.rows[:, 10] = 1
        self.rows[:, 11] = self.rows[:, 17] = 1500
        self.rows[:, 16] = -1.2
        self.rows[:, 3] = 0.03
        result = report(self.rows, require_zero=True)
        self.assertEqual(result["axis"], "yaw")
        self.assertEqual(result["ready_frames"], len(self.rows))
        self.assertAlmostEqual(result["speed_bins"][0]["median_opposing_feedback_nm"], 0.03)
        with self.assertRaises(ValueError):
            report(self.rows, require_passive=True)
        for column, value in ((4, 0), (5, 8), (6, 0), (7, 0.01), (8, -0.1), (9, 0.1), (10, 2), (11, 10000), (13, 1), (17, -1), (19, 0xA16020)):
            invalid = self.rows.copy()
            invalid[4, column] = value
            with self.assertRaises(ValueError):
                report(invalid, require_zero=True)

    def test_serial_resync(self):
        frames = [PAYLOAD.pack(*row) + TAIL for row in self.rows[:8]]
        data = frames[0][13:] + frames[1] + frames[2][1:] + frames[3] + b"bad" + frames[4] + frames[5][:33]
        rows = decode(data)
        np.testing.assert_array_equal(rows, self.rows[[1, 3, 4]])
        self.assertEqual(report(rows, True)["missing_frames"], 1)
        with self.assertRaises(ValueError):
            decode(b"bad" + TAIL)

    def test_closed_loop(self):
        self.rows[:, 19] = 0xA1220D
        self.rows[:50, 19] += 2
        self.rows[:, 1] = np.pi - 0.1
        self.rows[:, 4] = -np.pi + 0.1
        with self.assertRaises(ValueError):
            report(self.rows, True)
        result = report(self.rows)["position"]
        self.assertAlmostEqual(result["error_rad"]["rms"], 0.2)
        self.assertAlmostEqual(result["saturation_ratio"], 0.1)


if __name__ == "__main__":
    unittest.main()
