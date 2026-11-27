"""Per-run randomization of the simulated environment (simulation only).

Everything the vehicle cannot choose and a real pool varies is drawn from the layout
seed with independent random streams, so adding these draws does not change the
props of a seed:

  water     water optics, light, camera exposure/white balance/noise (underwater_optics)
  imu       AHRS heading drift and tilt bias (imu_error_model)
  spawn_yaw hand placement of the vehicle in the start zone (+- start_yaw_error_deg)

The entry is stored in the private scenario file (`environment`) and read only by the
simulated camera chain, the IMU error model and the analysis tools.
"""
import math

import numpy as np

from .ahrs_model import sample_imu
from .scenario import QUAL_SPAWN
from .water_profiles import sample_water
from .vehicle import HULL_WIDTH, HULL_LENGTH


def apply_environment(layout, water='pool', imu='ahrs', start_yaw_error_deg=3.):
    """Add `environment` to the layout and set the hand-placement spawn yaw (in place)."""
    seed = int(layout['seed'])
    rng = np.random.default_rng([seed & 0xFFFFFFFF, 0x57A7])
    error = math.radians(float(rng.uniform(-1., 1.)) * float(start_yaw_error_deg))
    nominal = float(layout.get('nominal_yaw', 0.))
    yaw = nominal + error
    layout['spawn_yaw'] = yaw
    if layout.get('profile') == 'qualification':
        # Placed against the start wall (rear of the hull touching it, rule 8.1): keep the
        # rotated hull clear of the wall by moving it along the nominal heading.
        spawn = list(QUAL_SPAWN)
        shift = HULL_WIDTH / 2 * abs(math.sin(error)) - HULL_LENGTH / 2 * (1. - math.cos(error)) + .001
        spawn[0] += math.cos(nominal) * shift
        spawn[1] += math.sin(nominal) * shift
        layout['spawn'] = spawn
    layout['environment'] = {'water': sample_water(seed, water), 'imu': sample_imu(seed, imu),
                             'start_yaw_error_deg': float(start_yaw_error_deg), 'spawn_yaw_deg': math.degrees(yaw),
                             'hand_placement_error_deg': math.degrees(error)}
    # The vehicle's odometry frame is pool-aligned (floor-line heading correction);
    # evaluation and analysis compare against truth in that frame.
    layout['odom_frame'] = 'pool_aligned'
    return layout
