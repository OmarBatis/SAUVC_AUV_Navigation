"""Water / light / camera parameter ranges per profile and their per-run draw (simulation only).

Kept free of OpenCV: the launch file draws the run's environment (environment.py) before any
node starts. Importing OpenCV there leaked the pip opencv-python wheel's Qt plugin path
(QT_QPA_PLATFORM_PLUGIN_PATH) into Gazebo's GUI and RViz, which then aborted at start-up
("Could not load the Qt platform plugin xcb"). The camera model itself is underwater_optics.py.
"""
import math

import numpy as np


# Ranges [low, high] are drawn uniformly per run; scalars are fixed.
WATER_PROFILES = {
    # Clear, chlorinated competition pool (outdoor, daylight): absorption by water itself
    # dominates (camera red channel ~0.15-0.3 /m, green ~0.04-0.09 /m, blue ~0.03-0.06 /m incl.
    # a little scattering); the veiling light of a clean pool is a few % to ~10 % of a white
    # surface's radiance (backscatter / attenuation ratio). Large objects stay visible beyond
    # 10 m; red fades within ~5-8 m.
    'pool': {'beta': [[.15, .32], [.04, .09], [.025, .06]], 'veil': [[.005, .02], [.04, .09], [.06, .12]],
             'downwelling': [.7, 1.0], 'light': [.75, 1.25], 'shadow_probability': .4, 'shadow': [.25, .5],
             'caustics': [0., .10], 'forward_scatter': [.005, .02], 'particles': [20, 120],
             'particle_level': [.04, .15], 'bubble_rate': [.01, .06], 'sky': [.55, .9], 'read_noise': [.8, 2.2],
             'shot_noise': [.15, .45], 'vignetting': [.08, .28], 'defocus': [0., .6], 'auto_white_balance': .6,
             'wb_tint': .06, 'exposure_ms': 8., 'max_exposure_ms': 33., 'max_gain': 8., 'target_level': [.14, .22]},
    # Stress: suspended matter (scattering ~0.2-0.3 /m on every channel, visibility ~8-12 m), green veil.
    'turbid': {'beta': [[.40, .60], [.22, .35], [.20, .32]], 'veil': [[.02, .04], [.12, .20], [.12, .20]],
               'downwelling': [.8, 1.0], 'light': [.75, 1.1], 'shadow_probability': .3, 'shadow': [.25, .5],
               'caustics': [0., .03], 'forward_scatter': [.06, .12], 'particles': [200, 450],
               'particle_level': [.08, .22], 'bubble_rate': [.02, .08], 'sky': [.45, .7], 'read_noise': [1., 2.5],
               'shot_noise': [.2, .5], 'vignetting': [.1, .3], 'defocus': [.3, .9], 'auto_white_balance': .6,
               'wb_tint': .06, 'exposure_ms': 8., 'max_exposure_ms': 33., 'max_gain': 8., 'target_level': [.14, .22]},
    # Stress: overcast / dusk (light 30-45 % of nominal): long exposures, gain noise, blur.
    'dim': {'beta': [[.15, .32], [.04, .09], [.025, .06]], 'veil': [[.003, .01], [.02, .045], [.03, .06]],
            'downwelling': [.7, 1.0], 'light': [.30, .45], 'shadow_probability': .2, 'shadow': [.2, .4],
            'caustics': [0., .02], 'forward_scatter': [.005, .02], 'particles': [20, 120],
            'particle_level': [.02, .08], 'bubble_rate': [.01, .06], 'sky': [.25, .4], 'read_noise': [1.5, 3.],
            'shot_noise': [.3, .6], 'vignetting': [.15, .35], 'defocus': [0., .6], 'auto_white_balance': .6,
            'wb_tint': .06, 'exposure_ms': 8., 'max_exposure_ms': 33., 'max_gain': 8., 'target_level': [.13, .20]},
}


def sample_water(seed, profile='pool'):
    """Per-run water/light/camera parameters (JSON-serialisable) or None for 'clear'."""
    if profile in (None, '', 'clear', 'none'):
        return None
    if profile not in WATER_PROFILES:
        raise ValueError('water profile must be clear, ' + ', '.join(WATER_PROFILES))
    spec = WATER_PROFILES[profile]
    rng = np.random.default_rng([int(seed) & 0xFFFFFFFF, 0x5A17])
    u = lambda r: float(rng.uniform(r[0], r[1]))
    out = {'profile': profile,
           'beta': [u(r) for r in spec['beta']], 'veil': [u(r) for r in spec['veil']],
           'downwelling': u(spec['downwelling']), 'light': u(spec['light']),
           'caustics': u(spec['caustics']), 'forward_scatter': u(spec['forward_scatter']),
           'particles': int(round(u(spec['particles']))), 'particle_level': u(spec['particle_level']),
           'bubble_rate': u(spec['bubble_rate']), 'sky': u(spec['sky']), 'read_noise': u(spec['read_noise']),
           'shot_noise': u(spec['shot_noise']), 'vignetting': u(spec['vignetting']), 'defocus': u(spec['defocus']),
           'target_level': u(spec['target_level']), 'exposure_ms': spec['exposure_ms'],
           'max_exposure_ms': spec['max_exposure_ms'], 'max_gain': spec['max_gain'],
           'caustic_phase': [u([0., 2 * math.pi]) for _ in range(3)],
           'caustic_angle': u([0., math.pi])}
    out['auto_white_balance'] = bool(rng.random() < spec['auto_white_balance'])
    out['wb_gains'] = [1. + u([-spec['wb_tint'], spec['wb_tint']]) for _ in range(3)]
    if rng.random() < spec['shadow_probability']:
        angle = u([-math.pi, math.pi])
        out['shadow'] = {'strength': u(spec['shadow']), 'normal': [math.cos(angle), math.sin(angle)],
                         'offset': u([-6., 6.]), 'width': u([.5, 2.5])}
    else:
        out['shadow'] = None
    return out
