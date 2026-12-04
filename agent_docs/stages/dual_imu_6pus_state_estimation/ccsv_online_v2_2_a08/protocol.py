"""The private Shadow interface and its consumer-side freshness contract."""
PERIOD_NS = 20_000_000
IMU_AGE_NS = 25_000_000
ENCODER_AGE_NS = 150_000_000
BASE = "/pus6/imu_base/data"
PLATFORM = "/pus6/imu_platform/data"
ENCODER = "/pus6/joint_feedback/timed"
STATE = "/pus6/ccsv_shadow_v22/state"
METHODS = ("encoder_cv", "dual_gyro", "ccsv")


def freshness(packet, now):
    if packet is None:
        return "no_snapshot"
    if not packet["state_valid"] or not packet["shadow_valid"]:
        if packet["invalid_reason"]:
            return packet["invalid_reason"]
        if packet.get("encoder_stale"):
            return "encoder_stale_at_estimator"
        if packet.get("imu_stale"):
            return packet["sensor_health"]
        return packet["mode"]
    stamp = packet["stamp_ns"]
    b, p = (packet["imu_source_ns"][side] for side in ("B", "P"))
    axis_stamps = packet["encoder_rx_ns"]
    if not (0 < b <= stamp <= now and 0 < p <= stamp and
            len(axis_stamps) == 6 and 0 < min(axis_stamps) <= max(axis_stamps) <= packet["anchor_ns"] <= stamp):
        return "invalid_source_time"
    if now - min(b, p) > IMU_AGE_NS:
        return "imu_stale_at_consume"
    if now - min(axis_stamps) > ENCODER_AGE_NS:
        return "encoder_stale_at_consume"
    return None
