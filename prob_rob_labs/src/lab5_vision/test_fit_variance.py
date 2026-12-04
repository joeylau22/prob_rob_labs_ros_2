"""Check that a one-frame truth glitch is flagged without changing raw data."""

import unittest

from fit_variance import isolated_truth_spikes


class TruthSpikeTests(unittest.TestCase):
    def test_isolated_truth_jump_is_flagged(self):
        rows = [
            {'stamp_s': 1.00, 'true_bearing_rad': -.384,
             'measured_bearing_rad': -.383, 'true_distance_m': 9.41},
            {'stamp_s': 1.03, 'true_bearing_rad': -.326,
             'measured_bearing_rad': -.383, 'true_distance_m': 9.41},
            {'stamp_s': 1.06, 'true_bearing_rad': -.386,
             'measured_bearing_rad': -.385, 'true_distance_m': 9.41},
        ]
        self.assertEqual([1], [x['row_index'] for x in isolated_truth_spikes(rows)])
        self.assertEqual(-.326, rows[1]['true_bearing_rad'])

    def test_genuine_turn_and_large_time_gap_are_not_flagged(self):
        turning = [
            {'stamp_s': t, 'true_bearing_rad': b,
             'measured_bearing_rad': b+.001, 'true_distance_m': 4.0}
            for t, b in ((1.0, -.38), (1.03, -.32), (1.06, -.39))
        ]
        self.assertEqual([], isolated_truth_spikes(turning))
        turning[1]['measured_bearing_rad'] = -.38
        turning[2]['stamp_s'] = 1.30
        self.assertEqual([], isolated_truth_spikes(turning))


if __name__ == '__main__':
    unittest.main()
