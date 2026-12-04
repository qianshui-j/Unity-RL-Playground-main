"""Reliable, short image queues for Unity's reliable TCP/DDS publisher.

Best-effort large-image readers can starve on the localhost Fast DDS path even
while small camera-info messages arrive. Exact stamps and freshness checks still
govern consumption; reliability does not authorize buffered old images.
"""

from rclpy.qos import QoSProfile, ReliabilityPolicy


UNITY_IMAGE_QOS = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
