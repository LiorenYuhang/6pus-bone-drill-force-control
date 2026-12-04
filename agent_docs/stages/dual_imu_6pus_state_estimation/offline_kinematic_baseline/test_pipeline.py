"""Synthetic checks of timing, mechanics, missing data and public interfaces."""
import json
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from alignment import SixAxisAsynchronousAligner
from data_io import ImuTimeline, channel, load_jsonl
from interfaces import UnifiedState, StateQuality, VisualReference
from offline_kinematics import Analytical6PusKinematicsBaseline, quat_normalize, so3_exp, so3_log, SensorNoiseEstimator
from offline_kinematics import DualImuAttitudeProcessor


def joint_records():
    records = []
    for k in range(5):
        begin = 1_000_000_000+k*100_000_000
        rx = [begin+i*3_000_000 for i in range(6)]
        # Physical ramp sampled at each axis's individual receive time.
        steps = [1000+(t-1_000_000_000)/100_000_000 for t in rx]
        records.append(dict(sequence=k, monotonic_ns=begin+20_000_000, raw=dict(
            raw_steps=steps, per_axis_rx_done_monotonic_ns=rx,
            snapshot_start_monotonic_ns=begin-1_000_000,
            snapshot_end_monotonic_ns=begin+16_000_000, fault_codes=[0]*6)))
    return records


def imu(t, q=None, kind='complete'):
    raw = dict(header=dict(stamp=dict(sec=10, nanosec=t)),
        orientation=dict(zip('xyzw', q or [0., 0., 0., 1.])),
        angular_velocity=dict(zip('xyz', [.1, .2, .3])),
        linear_acceleration=dict(zip('xyz', [0., 0., 9.80665])),
        orientation_covariance=[0.]*9, angular_velocity_covariance=[0.]*9,
        linear_acceleration_covariance=[0.]*9)
    if kind == 'gyro_only':
        raw['orientation_covariance'][0] = -1
        raw['linear_acceleration_covariance'][0] = -1
        raw['orientation'] = dict(zip('xyzw', [0.]*4))
    return dict(monotonic_ns=t, raw=raw)


def test_time_models_no_hidden_future_and_scan_span():
    a = SixAxisAsynchronousAligner(joint_records())
    t = 1_110_000_000
    zoh = a.align(t, method='causal_zoh')
    assert zoh.is_valid
    assert np.all(zoh.source_available_ns <= t)
    assert np.all(zoh.left_stamps_ns <= t)
    assert np.all(zoh.source_sequences == 0)  # next scan is not published yet
    event = a.align(t, method='causal_zoh', knowledge='uart_event')
    assert event.source_sequences[0] == 1
    assert event.source_sequences[5] == 0
    offline = a.align(t)
    assert offline.noncausal and offline.is_valid
    assert np.any(offline.right_stamps_ns > t)
    np.testing.assert_allclose(offline.raw_steps_interp, [1001.1]*6)
    assert np.all(offline.source_scan_spans_ms == 15.)
    centers = list(a.scan_centers())
    assert centers[0].noncausal and np.min(centers[0].data_ages_ms) < 0
    assert len(a.events()) == 30


def test_empty_missing_faults_duplicates_and_limits():
    empty = SixAxisAsynchronousAligner([])
    assert not empty.align(100).is_valid
    assert np.isnan(empty.align(100).q_meters).all()
    records = joint_records()
    records[1]['raw']['fault_codes'][2] = 1
    records.insert(2, records[1])
    a = SixAxisAsynchronousAligner(records)
    assert a.rejected
    assert not a.align(1_150_000_000).axis_valid[2]
    assert not a.align(1_150_000_000, method='causal_zoh').axis_valid[2]
    assert not a.align(1_700_000_000, method='causal_zoh').is_valid
    assert not a.align(1).is_valid


def test_imu_partial_frames_rotation_and_no_boundary_fill(tmp_path):
    frames = [imu(10), imu(15, kind='gyro_only'), imu(20, [0., 0., np.sin(.1), np.cos(.1)])]
    path = tmp_path/'imu.jsonl'
    original = '\n'.join(json.dumps(r) for r in frames)+'\nnot JSON\n'
    path.write_text(original)
    rows, issues = load_jsonl(path)
    assert len(rows) == 3 and len(issues) == 1
    assert path.read_text() == original
    timeline = ImuTimeline(rows)
    assert len(timeline.records) == 3
    assert len(timeline.channels['angular_velocity'][0]) == 3
    assert len(timeline.channels['orientation'][0]) == 2
    assert not channel(rows[1], 'orientation')[1]
    sample = timeline.orientation(15)
    assert sample['noncausal'] and sample['left_ns'] == 10 and sample['right_ns'] == 20
    np.testing.assert_allclose(sample['R'], so3_exp([0, 0, .1]), atol=1e-10)
    assert timeline.orientation(9) is None
    assert timeline.orientation(21) is None
    assert timeline.orientation(15, max_gap_ns=5) is None


@pytest.mark.parametrize('q', [[0,0,0,0], [0,0,np.nan,1], [1,2,3], [0,0,np.inf,1]])
def test_invalid_quaternion(q):
    with pytest.raises(ValueError):
        quat_normalize(q)


def test_known_translation_fk_and_so3_pi():
    b = Analytical6PusKinematicsBaseline()
    target = [.001, -.0008, b.kin.nominal_height+.002, .015, -.01, .02]
    q = b.kin.inverse_kinematics(target)
    f = b.solve_and_analyze(q)
    assert f.converged
    np.testing.assert_allclose(f.pose, target, atol=1e-7)
    for axis in [np.array([1., 2., -3.]), np.array([-1., .1, .2])]:
        axis /= np.linalg.norm(axis)
        r = so3_exp(axis*(np.pi-1e-6))
        np.testing.assert_allclose(so3_exp(so3_log(r)[1]), r, atol=2e-6)


def test_noncommuting_relative_rotation_direction():
    rb = so3_exp([.3, -.1, .2])
    relative = so3_exp([-.1, .2, .15])
    rp = rb@relative
    result = DualImuAttitudeProcessor.process_pair(Rotation.from_matrix(rb).as_quat(),
                                                  Rotation.from_matrix(rp).as_quat())
    np.testing.assert_allclose(result['R_BP'], relative, atol=1e-12)
    v_p = np.array([.4, -.2, .6])
    np.testing.assert_allclose(rb@(result['R_BP']@v_p), rp@v_p)
    assert not np.allclose(rp@rb.T, relative)


def test_dimensionless_jacobian_is_invariant_to_mm_choice():
    b = Analytical6PusKinematicsBaseline()
    f = b.solve_and_analyze([.05]*6)
    j_mm = f.jacobian.copy()
    j_mm[:, 3:] *= 1000
    jbar_mm = j_mm@np.diag([1,1,1]+[1/(b.l_c*1000)]*3)
    np.testing.assert_allclose(jbar_mm, f.jacobian_nondim, atol=1e-12)
    assert not np.isclose(np.linalg.cond(j_mm), f.raw_condition_number)


def test_normalization_definition_and_sensitivity_finite_difference():
    b = Analytical6PusKinematicsBaseline()
    f = b.solve_and_analyze([.05]*6)
    twist = np.array([.001, -.002, .003, .1, -.2, .3])
    scaled = twist.copy(); scaled[3:] *= b.l_c
    np.testing.assert_allclose(f.jacobian@twist, f.jacobian_nondim@scaled, atol=1e-13)
    assert b.l_c == b.kin.geometry_config.platform_radius_m
    eps = 1e-7
    q0 = np.array([.05]*6)
    for i in range(6):
        dq = np.zeros(6); dq[i] = eps
        plus, minus = b.solve_and_analyze(q0+dq), b.solve_and_analyze(q0-dq)
        numerical_translation = (plus.position_m-minus.position_m)/(2*eps)
        numerical_rotation = so3_log(plus.rotation_matrix@minus.rotation_matrix.T)[1]/(2*eps)
        np.testing.assert_allclose(f.sensitivity_matrix[:, i], np.r_[numerical_translation, numerical_rotation], rtol=2e-3, atol=1e-3)


def test_sample_covariance_not_asserted_white_density():
    x = np.arange(30.).reshape(10,3)
    s = SensorNoiseEstimator.estimate_noise_statistics(x, 200.)
    np.testing.assert_allclose(s['covariance_discrete'], np.cov(x,rowvar=False,ddof=1))
    assert s['psd_continuous_Qc'] is None
    assert np.all(s['lag1_autocorrelation'] > 0)
    with pytest.raises(ValueError):
        SensorNoiseEstimator.estimate_noise_statistics(x, 0.)


@pytest.mark.parametrize('quality', list(StateQuality))
def test_unified_state_quality_and_optional_covariance(quality):
    state = UnifiedState(100, 200, np.zeros(3), np.eye(3), quality=quality,
                         measurement_validity={'fk': True})
    result = state.to_dict()
    assert result['state_stamp'] == 100 and result['quality'] == quality.value
    assert result['rdot_BP_m_s'] is None and result['covariance'] is None
    with pytest.raises(ValueError):
        UnifiedState(1,2,np.zeros(3),np.eye(3),covariance=-np.eye(12))


def test_independent_camera_reference_chain():
    cb, bp = np.eye(4), np.eye(4)
    cb[:3,:3] = so3_exp([.1, .2, -.3]); cb[:3,3] = [1,2,3]
    bp[:3,:3] = so3_exp([-.3, 0, .2]); bp[:3,3] = [.01, .02, .13]
    cp = cb@bp
    ref = VisualReference(1.5, 100, cb, cp, validity=True,
        reprojection_error={'base_px': .2, 'platform_px': .3},
        detection_quality={'family':'36h11','base_ids':[1,2],'platform_ids':[3,4]})
    np.testing.assert_allclose(ref.T_BP, bp, atol=1e-12)
    assert ref.to_dict()['reference_role'] == 'independent_evaluation_only'
    with pytest.raises(ValueError):
        VisualReference(1.5, 100, cb, cp, T_BP=np.eye(4), validity=True)
    assert VisualReference(1.5, 100, None, None).T_BP is None
