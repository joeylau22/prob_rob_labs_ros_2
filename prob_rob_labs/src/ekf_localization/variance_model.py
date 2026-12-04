"""Lab 5 Assignment 4: empirical piecewise measurement-error variance.

Each bin contains sample variance around its measured mean error, plus a
conservative floor. Use estimate_bias to calibrate the measurement before
applying a zero-mean EKF noise model. The companion JSON is generated from
recorded simulation data.
"""

import json
from pathlib import Path


def _cell(distance_m, bearing_rad, model_path=None):
    """Select an empirical cell within the supported measurement region."""
    model_path = Path(model_path or Path(__file__).with_name('variance_model.json'))
    model = json.loads(model_path.read_text(encoding='utf-8'))
    if not (model['distance_data_min_m'] <= distance_m <= model['distance_data_max_m']
            and abs(bearing_rad) <= model['abs_bearing_data_max_rad']):
        raise ValueError('Measurement outside observed distance/bearing range')
    for cell in model['bins']:
        if (cell['distance_min'] <= distance_m < cell['distance_max'] and
                cell['abs_bearing_min'] <= abs(bearing_rad) < cell['abs_bearing_max']):
            return cell
    raise ValueError('No fitted bin for measurement')


def estimate_variance(distance_m, bearing_rad, model_path=None):
    """Return (distance variance in m^2, bearing variance in rad^2)."""
    cell = _cell(distance_m, bearing_rad, model_path)
    return cell['distance_variance_m2'], cell['bearing_variance_rad2']


def estimate_bias(distance_m, bearing_rad, model_path=None):
    """Return (mean distance error in m, mean bearing error in rad)."""
    cell = _cell(distance_m, bearing_rad, model_path)
    return cell['distance_mean_error_m'], cell['bearing_mean_error_rad']


def correct_measurement(distance_m, bearing_rad, model_path=None):
    """Remove the fitted mean error before using the variance in an EKF."""
    distance_bias, bearing_bias = estimate_bias(distance_m, bearing_rad, model_path)
    return distance_m - distance_bias, bearing_rad - bearing_bias
