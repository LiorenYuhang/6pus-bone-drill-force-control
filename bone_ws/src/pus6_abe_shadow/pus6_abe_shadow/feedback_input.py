"""Copy the existing Force bridge DDS feedback without resampling it."""


FORCE_BRIDGE = 'pus6_feedback_bridge_node'
FEEDBACK_TYPE = 'pus6_msgs/msg/TimedJointFeedback'
TRANSPORT_FAULT = '/pus6/force_control/transport_fault'


def ros_stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def unpack_feedback(msg, receipt_ns, receiver_ros_ns):
    """Retain the wire fields used by Shadow and the distinct force metadata."""
    return dict(
        now_ns=receipt_ns,
        receiver_ros_ns=receiver_ros_ns,
        header_ros_ns=ros_stamp_ns(msg.header.stamp),
        frame_id=msg.header.frame_id,
        uart_cycle_sequence=msg.uart_cycle_sequence,
        actual_positions_steps=list(msg.raw_steps),
        per_axis_rx_done_monotonic_ns=list(msg.per_axis_rx_done_monotonic_ns),
        snapshot_start_monotonic_ns=msg.snapshot_start_monotonic_ns,
        snapshot_end_monotonic_ns=msg.snapshot_end_monotonic_ns,
        positions_meters=list(msg.positions_meters),
        fault_codes=list(msg.fault_codes),
        source=msg.source,
        force_valid=list(msg.force_valid),
        force_mode_confirmed=msg.force_mode_confirmed,
        force_hold_valid=msg.force_hold_valid,
    )


class ForceFeedbackInput:
    """Select one discovered Force bridge writer for the recording session.

    Jazzy's Python callback metadata lacks publisher GID. Check that the
    discovered topic has only the expected writer, and pin the graph's GID
    so sequence numbers from different writer sessions cannot be combined.
    """

    def __init__(self):
        self.endpoint = None
        self.last_cycle = None
        self.fault = None

    @staticmethod
    def bridge_endpoint(publishers, message_type):
        if len(publishers) != 1:
            return None
        endpoint = publishers[0]
        if endpoint.node_name != FORCE_BRIDGE or endpoint.topic_type != message_type:
            return None
        return endpoint

    def accept(self, publishers):
        if self.fault is not None:
            return 'joint_after_force_fault'
        endpoint = self.bridge_endpoint(publishers, FEEDBACK_TYPE)
        if endpoint is None:
            return 'joint_unverified_force_publisher'
        identity = (endpoint.node_namespace, bytes(endpoint.endpoint_gid).hex())
        if self.endpoint is None:
            self.endpoint = identity
        elif self.endpoint != identity:
            return 'joint_force_publisher_changed'
        return None

    def count_cycle(self, cycle, counts):
        if self.last_cycle is not None:
            gap = cycle - self.last_cycle
            if gap > 1:
                counts['joint_cycle_gap'] += gap - 1
            elif gap == 0:
                counts['joint_duplicate_cycle'] += 1
            elif gap < 0:
                counts['joint_out_of_order_cycle'] += 1
        if self.last_cycle is None or cycle > self.last_cycle:
            self.last_cycle = cycle
