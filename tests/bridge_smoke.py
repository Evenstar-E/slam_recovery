"""Synthetic Driver 2 wire test. Run with only the project bridge and a test master."""

from io import BytesIO
from threading import Event
import time

import rospy
from livox_ros_driver.msg import CustomMsg, CustomPoint
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import read_points


class Driver2WireFixture(CustomMsg):
    # The official definitions have the same MD5. Give the fixture the
    # Driver 2 datatype on the wire without requiring a running device.
    _type = "livox_ros_driver2/CustomMsg"


def packed(message):
    message.header.seq = 0
    destination = BytesIO()
    message.serialize(destination)
    return destination.getvalue()


def main():
    rospy.init_node("field_bridge_smoke", disable_rostime=True)
    publisher = rospy.Publisher("/livox/lidar", Driver2WireFixture, queue_size=1)
    observed = {}
    ready = {key: Event() for key in ("legacy", "geometry")}

    def receive(message, key):
        observed[key] = message
        ready[key].set()

    subscribers = [
        rospy.Subscriber("/field/lidar_legacy", CustomMsg, receive, callback_args="legacy"),
        rospy.Subscriber("/field/lidar_geometry", PointCloud2, receive, callback_args="geometry"),
    ]
    deadline = time.monotonic() + 10
    while not (publisher.get_num_connections() and all(s.get_num_connections() for s in subscribers)):
        assert time.monotonic() < deadline
        time.sleep(.05)
    scan = Driver2WireFixture()
    scan.header.stamp = rospy.Time(1730000000, 987654321)
    scan.header.frame_id = "fixture_livox"
    scan.timebase = scan.header.stamp.to_nsec()
    scan.lidar_id = 7
    scan.points = [
        CustomPoint(offset_time=12, x=4.0, y=2.0, z=-0.5, reflectivity=63, tag=16, line=0),
        CustomPoint(offset_time=99999999, x=-5.0, y=6.0, z=0.75, reflectivity=120, tag=0, line=3),
    ]
    scan.point_num = len(scan.points)
    publisher.publish(scan)
    assert all(flag.wait(5) for flag in ready.values())
    assert packed(scan) == packed(observed["legacy"])
    cloud = observed["geometry"]
    assert cloud.header.stamp == scan.header.stamp and cloud.header.frame_id == scan.header.frame_id
    assert list(read_points(cloud, ("x", "y", "z", "ring"))) == [(4., 2., -.5, 0), (-5., 6., .75, 3)]
    print("Driver 2 wire fixture, full legacy payload and observation geometry match.")


if __name__ == "__main__":
    main()
