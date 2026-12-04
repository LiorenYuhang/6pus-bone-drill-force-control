"""Subscribe and record only. This module never starts drivers or opens serial ports."""
from collections import Counter
import json
import os
from pathlib import Path
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import Imu
from pus6_msgs.msg import TimedJointFeedback
from pus6_kinematics.geometry_config import default_geometry_config_path, load_geometry_config
import yaml

from .recording import AsyncJsonlWriter, event, new_session, save_json


TOPICS = dict(base_imu='/pus6/imu_base/data', platform_imu='/pus6/imu_platform/data',
              joint_feedback='/pus6/joint_feedback/timed')


def git_metadata(path):
    def read(*args):
        result = subprocess.run(['git', '-C', str(path), *args], capture_output=True,
                                text=True, timeout=5)
        return result.stdout.strip() if result.returncode == 0 else 'unavailable'
    return dict(commit=read('rev-parse', 'HEAD'), branch=read('branch', '--show-current'),
                status=read('status', '--short', '--untracked-files=no'))


class Collector(Node):
    def __init__(self):
        super().__init__('dual_imu_6pus_collector')
        defaults = dict(output_root=str(Path.cwd() / 'results/dual_imu_6pus_state_estimation'),
                        duration_s=60.0, queue_capacity=8192, experiment='e0',
                        session_dir='', data_source='unspecified', experiment_notes='',
                        geometry_config_path=str(default_geometry_config_path()),
                        repository_path=str(Path.cwd()), minimum_overlap_s=0.0,
                        driver_configuration_path='', **{k+'_topic': v for k, v in TOPICS.items()})
        self.parameters = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        p = self.parameters
        if p['duration_s'] <= 0 or p['minimum_overlap_s'] < 0:
            raise ValueError('duration_s must be positive and minimum_overlap_s nonnegative')
        if p['data_source'] not in ('mock', 'hardware', 'unspecified'):
            raise ValueError('data_source must be mock/hardware/unspecified')
        # Validate using the existing geometry loader, snapshot the exact configuration.
        g = load_geometry_config(p['geometry_config_path'])
        self.geometry = yaml.safe_load(g.path.read_text())
        if p.get('session_dir'):
            self.session = Path(p['session_dir']).resolve()
            self.session.mkdir(parents=True, exist_ok=True)
        else:
            self.session = new_session(p['output_root'], p['experiment'])
        self.counts = Counter()
        self.valid = {k: Counter() for k in ('base_imu', 'platform_imu')}
        self.first = {}
        self.last = {}
        self.previous = {}
        self.issues = Counter()
        self.motor_sources = Counter()
        self.maximum_gap_ns = Counter()
        self.start_ns = time.monotonic_ns()
        self.writer = AsyncJsonlWriter(self.session, p['queue_capacity'])
        self.subscriptions_owned = []
        for stream in TOPICS:
            cls = TimedJointFeedback if stream == 'joint_feedback' else Imu
            self.subscriptions_owned.append(self.create_subscription(
                cls, p[stream+'_topic'], lambda msg, stream=stream: self.receive(stream, msg),
                qos_profile_sensor_data))
        self.metadata = dict(schema_version=1, started_wall_time_ns=time.time_ns(),
            started_monotonic_ns=self.start_ns, git=git_metadata(p['repository_path']),
            parameters=p, node_parameters={k: self.get_parameter(k).value for k in self.list_parameters([], 10).names},
            geometry_path=str(g.path), geometry=self.geometry,
            driver_configuration=self.read_driver_configuration(p['driver_configuration_path']),
            environment={k: os.environ.get(k) for k in ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_DISTRO')},
            qos='SensorDataQoS-compatible best effort / volatile / keep last 5',
            timestamp_semantics=dict(header='publisher ROS clock', monotonic='local subscription callback',
                motor_per_axis='host status reception/drain completion, not hardware sampling'),
            data_source=p['data_source'], hardware_access=False,
            motor_register_write_count=0, driver_register_write_count='unavailable: not observed by subscriber',
            unavailable=['device_tid', 'device_sample_time', 'raw_serial_frame', 'per_axis_mode',
                         'independent_ground_truth', 'IMU_temperature_in_Imu_message'],
            legacy_warning='force_mode_confirmed/force_hold_valid are not verified mode readback; derive q only from raw_steps',
            nonfinite_encoding='raw nonfinite floats are objects {nonfinite: nan/inf/-inf}',
            publishers_at_start=self.publisher_info())
        save_json(self.session / 'metadata.json', self.metadata)
        self.get_logger().info('SESSION_DIRECTORY: ' + str(self.session))

    @staticmethod
    def read_driver_configuration(path):
        if not path:
            return 'unavailable: external drivers not configured by collector'
        return dict(path=str(Path(path).resolve()), contents=Path(path).read_text())

    def publisher_info(self):
        result = {}
        for stream in TOPICS:
            entries = self.get_publishers_info_by_topic(self.parameters[stream+'_topic'])
            result[stream] = [dict(node_name=e.node_name, node_namespace=e.node_namespace,
                topic_type=e.topic_type, endpoint_gid=list(e.endpoint_gid), qos=str(e.qos_profile)) for e in entries]
        return result

    def receive(self, stream, msg):
        mono, wall, ros = time.monotonic_ns(), time.time_ns(), self.get_clock().now().nanoseconds
        sequence = self.counts[stream]
        self.counts[stream] += 1
        self.first.setdefault(stream, mono)
        self.maximum_gap_ns[stream] = max(self.maximum_gap_ns[stream], mono-self.last.get(stream, mono))
        self.last[stream] = mono
        try:
            raw = message_to_ordereddict(msg)
            row = event(stream, raw, sequence, mono, wall, ros, self.geometry)
            if stream != 'joint_feedback':
                for channel, flags in row['derived']['channels'].items():
                    self.valid[stream][channel] += int(flags['valid'])
            else:
                self.motor_sources[str(raw['source'])] += 1
                if self.parameters['data_source'] == 'hardware' and raw['source'] != 2:
                    self.issues['hardware_session_nonhardware_motor_source'] += 1
                old = self.previous.get(stream)
                current = raw['uart_cycle_sequence']
                row['derived']['cycle_sequence_delta'] = None if old is None else current-old
                if old is not None and current <= old:
                    self.issues['motor_sequence_restart_or_nonincrease'] += 1
                self.previous[stream] = current
            self.writer.submit(row)
        except Exception as exc:
            self.issues['conversion_error'] += 1
            # Preserve every ROS payload even if a derived calculation fails.
            self.writer.submit(dict(stream=stream, sequence=sequence, monotonic_ns=mono,
                wall_time_ns=wall, ros_now_ns=ros, raw=message_to_ordereddict(msg),
                conversion_error=f'{type(exc).__name__}: {exc}'))

    def finish(self, reason):
        health = self.writer.close()
        streams = set(TOPICS)
        overlap = max(0, min(self.last.values())-max(self.first.values())) / 1e9 if streams <= self.first.keys() else 0
        driver_report_candidates = [self.session / 'driver_report.json',
                                    self.session / 'driver' / 'driver_report.json']
        driver_telemetry = None
        driver_write_count = 'unavailable: not observed by subscriber'
        for rep in driver_report_candidates:
            if rep.exists():
                try:
                    d_data = json.loads(rep.read_text())
                    driver_write_count = d_data.get('motor_register_write_count', 0)
                    driver_telemetry = d_data.get('bus_telemetry')
                    break
                except Exception:
                    pass
        summary = dict(reason=reason, received=dict(self.counts), valid_imu_channels={k: dict(v) for k, v in self.valid.items()},
            first_monotonic_ns=self.first, last_monotonic_ns=self.last, overlap_s=overlap,
            maximum_callback_gap_ns=dict(self.maximum_gap_ns), motor_sources=dict(self.motor_sources),
            issues=dict(self.issues), writer=health, motor_register_write_count=0,
            driver_register_write_count=driver_write_count, driver_telemetry=driver_telemetry,
            hardware_claim='collector does not access hardware; source label is operator-provided',
            publishers_at_end=self.publisher_info(), ended_wall_time_ns=time.time_ns())
        summary['recording_complete'] = (streams <= self.counts.keys() and not self.issues
            and health['closed'] and health['error'] is None and not sum(health['dropped'].values())
            and dict(self.counts) == health['written'] and overlap >= self.parameters['minimum_overlap_s']
            and all(all(v.get(c, 0) > 0 for c in ('orientation', 'angular_velocity', 'linear_acceleration'))
                    for v in self.valid.values()))
        save_json(self.session / 'summary.json', summary)
        self.get_logger().info(json.dumps(summary, ensure_ascii=False))
        return summary


def main(args=None):
    rclpy.init(args=args)
    node = None
    reason = 'duration_elapsed'
    try:
        node = Collector()
        end = time.monotonic() + node.parameters['duration_s']
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.1, max(0., end-time.monotonic())))
            if node.writer.error:
                reason = 'writer_error'
                break
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        reason = 'interrupted'
    except Exception:
        reason = 'error'
        raise
    finally:
        summary = node.finish(reason) if node else None
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if summary and summary['recording_complete'] and reason == 'duration_elapsed' else 2
