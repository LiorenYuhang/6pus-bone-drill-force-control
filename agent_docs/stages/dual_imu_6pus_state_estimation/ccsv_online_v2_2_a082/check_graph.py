"""Inspect the exact DDS topics without opening hardware."""
import json
import os

import rclpy
from rclpy.utilities import get_rmw_implementation_identifier


def inspect():
    rclpy.init(args=[])
    node = rclpy.create_node("ccsv_a082_graph", enable_rosout=False, start_parameter_services=False)
    try:
        for _ in range(25):
            rclpy.spin_once(node, timeout_sec=.10)
        topics = ("/pus6/imu_base/data", "/pus6/imu_platform/data",
                  "/pus6/joint_feedback/timed", "/pus6/ccsv_shadow_v22/state")
        return dict(domain=node.context.get_domain_id(), rmw=get_rmw_implementation_identifier(),
                    discovery=os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE"),
                    publishers={t: [dict(node=p.node_namespace.rstrip("/")+"/"+p.node_name, type=p.topic_type)
                                    for p in node.get_publishers_info_by_topic(t)] for t in topics})
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    print(json.dumps(inspect(), indent=2))
