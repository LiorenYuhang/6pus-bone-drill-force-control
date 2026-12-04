from collections import Counter
from types import SimpleNamespace

from pus6_msgs.msg import TimedJointFeedback

from pus6_abe_shadow.feedback_input import (
    FEEDBACK_TYPE, FORCE_BRIDGE, ForceFeedbackInput, unpack_feedback,
)


def endpoint(name=FORCE_BRIDGE, gid=1, namespace='/'):
    return SimpleNamespace(node_name=name, node_namespace=namespace,
        topic_type=FEEDBACK_TYPE, endpoint_gid=[gid]*16)


def test_selects_only_force_bridge_and_pins_writer():
    ingress=ForceFeedbackInput()
    legacy=endpoint('pus6_motor_driver_node')
    bridge=endpoint()
    assert ingress.accept([])=='joint_unverified_force_publisher'
    assert ingress.accept([legacy])=='joint_unverified_force_publisher'
    assert ingress.accept([bridge,legacy])=='joint_unverified_force_publisher'
    assert ingress.accept([bridge]) is None
    assert ingress.accept([endpoint(gid=2)])=='joint_force_publisher_changed'
    assert ingress.accept([bridge]) is None
    ingress.fault='child fault'
    assert ingress.accept([bridge])=='joint_after_force_fault'


def test_loss_accounting_preserves_original_cycle_order():
    ingress=ForceFeedbackInput()
    counters=Counter()
    for cycle in (200,201,204,204,203,205):
        ingress.count_cycle(cycle,counters)
    assert counters=={'joint_cycle_gap':2,'joint_duplicate_cycle':1,'joint_out_of_order_cycle':1}
    assert ingress.last_cycle==205


def test_unpack_retains_per_axis_rx_batches_and_distinct_force_validity():
    msg=TimedJointFeedback()
    msg.header.stamp.sec=19
    msg.header.stamp.nanosec=3
    msg.header.frame_id='pus6_base'
    # A physical drain can stamp several responses together, while the
    # bridge's cycle metadata is populated after the actual drain.
    msg.snapshot_start_monotonic_ns=21_000_000
    msg.snapshot_end_monotonic_ns=21_000_000
    msg.per_axis_rx_done_monotonic_ns=[10_000_000]*4+[12_100_000]*2
    msg.raw_steps=[991,992,993,994,995,996]
    msg.positions_meters=[.05]*6
    msg.uart_cycle_sequence=4097
    msg.fault_codes=[0,0,4,0,0,0]
    msg.source=msg.SOURCE_HARDWARE
    msg.force_valid=[True,True,False,True,True,False]
    row=unpack_feedback(msg,25_000_000,19_000_700_003)
    assert row['now_ns']==25_000_000
    assert row['header_ros_ns']==19_000_000_003
    assert row['receiver_ros_ns']==19_000_700_003
    assert row['actual_positions_steps']==list(msg.raw_steps)
    assert row['per_axis_rx_done_monotonic_ns']==list(msg.per_axis_rx_done_monotonic_ns)
    assert row['snapshot_start_monotonic_ns']==21_000_000
    assert row['snapshot_end_monotonic_ns']==21_000_000
    assert row['uart_cycle_sequence']==4097
    assert row['fault_codes']==[0,0,4,0,0,0]
    assert row['source']==msg.SOURCE_HARDWARE
    assert row['force_valid']==[True,True,False,True,True,False]
