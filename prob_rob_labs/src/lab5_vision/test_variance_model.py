import unittest

from variance_model import estimate_bias, estimate_variance, correct_measurement


class VarianceModelTests(unittest.TestCase):
    def test_measured_bin_and_bias_correction(self):
        d_var, b_var = estimate_variance(5.0, 0.2)
        self.assertGreaterEqual(d_var, .05**2)
        self.assertGreaterEqual(b_var, .002**2)
        d_bias, b_bias = estimate_bias(5.0, 0.2)
        corrected = correct_measurement(5.0, 0.2)
        self.assertAlmostEqual(corrected[0], 5.0-d_bias)
        self.assertAlmostEqual(corrected[1], 0.2-b_bias)

    def test_rejects_unmeasured_close_range(self):
        with self.assertRaises(ValueError):
            estimate_variance(0.5, 0.0)


if __name__ == '__main__':
    unittest.main()
