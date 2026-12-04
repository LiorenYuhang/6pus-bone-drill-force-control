"""Disjoint tuning, held-out and randomized Base/plant disturbance profiles."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from closed_loop import Model

START, STOP, END = 2., 10., 17.


@dataclass(frozen=True)
class Profile:
    seed: int
    mode: str
    rotation_deg: tuple
    translation_mm: tuple
    hz: tuple
    damping: float = 1050.
    mass: float = 22.
    tau_s: float = .018
    delay_cycles: int = 1
    load: float = 1.
    bias_deg_s: float = .12
    imu_skew_ms: float = 5.
    geometry: float = .7
    play: float = 1.1
    zero: float = .8
    mount_deg: float = .45
    heading_deg: float = 0.
    noise: float = .65

    def model(self):
        return Model(reflected_kg_per_slider=self.mass, damping_n_s_m=self.damping,
                     force_tau_s=self.tau_s, command_delay_cycles=self.delay_cycles, load_scale=self.load)


def base_motion(t, case):
    x = np.maximum(t-START, 0.)
    fraction = np.clip(x/(STOP-START), 0., 1.)
    env = np.sin(np.pi*fraction)**2
    rng = np.random.default_rng(case.seed+24)
    phase = 2*np.pi*x[:, None]*case.hz + rng.uniform(-np.pi,np.pi,3)
    if case.mode == 'chirp':
        phase = phase*.55 + 2*np.pi*x[:, None]**2*np.array([.08,.12,.15])
    signal = np.sin(phase)
    if case.mode == 'reverse':
        signal *= np.tanh(15*(.52-fraction))[:, None]
    rot = Rotation.from_rotvec(np.deg2rad(signal*np.asarray(case.rotation_deg)*env[:, None]))
    translation = np.sin(.77*phase[:, [1,2,0]]+.52)*np.asarray(case.translation_mm)*1.e-3*env[:, None]
    if case.mode == 'shift':
        # A smooth retained inertial translation, with no position aid given
        # to either estimated or oracle-relative feedback.
        smooth = fraction**3*(10-15*fraction+6*fraction**2)
        translation += smooth[:,None]*np.array([.004,-.002,.001])
    return rot, translation, env


TRAIN = {
    'train_yaw': Profile(8101,'sine',(0.,0.,5.),(.6,0.,0.),(.6,1.,1.1), damping=980.),
    'train_multiaxis': Profile(8102,'sine',(4.,3.5,7.),(1.8,1.4,1.2),(.8,1.05,1.3)),
    'train_sweep': Profile(8105,'chirp',(4.,4.,6.5),(1.6,1.3,1.6),(.68,.85,1.1),
                           damping=1400., mass=27., tau_s=.024, delay_cycles=2, load=1.35, imu_skew_ms=10.),
}
HELD = {
    'roll_055hz': Profile(8201,'sine',(6.,0.,0.),(0.,0.,0.),(.55,.9,1.1)),
    'yaw_150hz': Profile(8203,'sine',(0.,0.,9.),(0.,0.,0.),(.6,1.,1.5)),
    'xyz_only': Profile(8211,'sine',(0.,0.,0.),(3.5,2.5,3.),(.7,1.2,1.5)),
    'combined': Profile(8217,'sine',(5.,4.2,7.),(1.4,1.3,1.1),(.75,1.11,1.42), geometry=1., load=1.2),
    'reversal': Profile(8219,'reverse',(7.,4.,8.),(2.,1.3,1.7),(.9,1.15,1.55), play=1.8, imu_skew_ms=-7.),
    'chirp_delayed': Profile(8221,'chirp',(4.,4.,7.),(1.5,1.7,1.5),(.67,.8,1.1), damping=1250.,
                              mass=32., tau_s=.028, delay_cycles=2, imu_skew_ms=10.),
    'offset_payload': Profile(8233,'sine',(3.2,4.4,7.8),(1.7,1.8,2.1),(.56,1.22,1.4),
                               load=2.6, geometry=1.1, heading_deg=-.7, zero=1.6, imu_skew_ms=11.),
    'low_damping': Profile(8237,'sine',(4.,4.,7.),(1.5,1.9,1.4),(.68,1.05,1.3),
                            damping=470., mass=17., tau_s=.022, play=1.2),
    'retained_base_shift': Profile(8243,'shift',(2.,2.,2.),(1.,1.,1.),(.65,1.1,1.25), load=.4),
    'low_amplitude': Profile(8247,'sine',(.37,.45,.63),(.17,.15,.2),(.53,.9,1.2), play=1.5, noise=.8),
    'stroke_force_stress': Profile(8251,'reverse',(11.,9.,12.),(5.,4.,4.5),(.95,1.35,1.7),
                                    damping=570., mass=24., tau_s=.029, delay_cycles=2, load=2.5, imu_skew_ms=12.),
}


def random_profile(seed):
    rng = np.random.default_rng(seed)
    return Profile(seed, str(rng.choice(['sine','reverse','chirp'])),
                   tuple(rng.uniform([.8,.7,2.],[7.5,6.,10.])), tuple(rng.uniform(.3,3.1,3)),
                   tuple(rng.uniform([.53,.71,.8],[1.25,1.48,1.63])),
                   damping=rng.uniform(440.,1550.),mass=rng.uniform(16.,33.),
                   tau_s=rng.uniform(.014,.029),delay_cycles=int(rng.integers(0,3)),
                   load=rng.uniform(.35,2.0),bias_deg_s=rng.uniform(.04,.28),imu_skew_ms=rng.uniform(-10.,13.),
                   geometry=rng.uniform(.05,1.4),play=rng.uniform(.05,2.0),zero=rng.uniform(.05,2.),
                   mount_deg=rng.uniform(.08,.75),heading_deg=rng.uniform(-.8,.8),noise=rng.uniform(.4,1.))
