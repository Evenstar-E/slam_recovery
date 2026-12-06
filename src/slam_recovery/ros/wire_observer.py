"""Record wire identities and optionally raw messages from existing ROS publishers."""

import argparse
from contextlib import ExitStack
from hashlib import sha256
import json
from pathlib import Path
from threading import Lock
from time import monotonic_ns

from ..scan_gap import ScanGap


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", nargs=2, metavar=("NAME", "TYPE"),
                        action="append", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--record-bag", type=Path,
                        help="Also save exact subscribed message bytes in an LZ4 ROS bag")
    parser.add_argument("--scan-gap", nargs=2, metavar=("TOPIC", "EVENTS"),
                        help="Run the shared timestamp-gap detector on a subscribed LiDAR topic")
    parser.add_argument("--raw-geometry", nargs=2, metavar=("TOPIC", "EVIDENCE"),
                        help="Observe frozen raw geometry on a subscribed LiDAR topic")
    parser.add_argument("--return-loss", action="store_true",
                        help="Include the frozen return-count cue in raw geometry observations")
    args = parser.parse_args()
    if args.return_loss and not args.raw_geometry:
        parser.error("--return-loss requires --raw-geometry")

    import genpy
    import rospy
    from roslib.message import get_message_class
    from std_msgs.msg import Header

    routes = {}
    for name, type_name in args.topic:
        message_class = get_message_class(type_name)
        if message_class is None or not message_class._has_header:
            parser.error(f"{type_name} must be installed and start with a standard ROS Header")
        topic = rospy.resolve_name(name)
        if topic in routes:
            parser.error(f"Repeated topic {topic}")
        routes[topic] = message_class

    lock = Lock()
    failures = []
    with ExitStack() as files:
        gap_topic = None
        if args.scan_gap:
            topic, path = args.scan_gap
            gap_topic = rospy.resolve_name(topic)
            if gap_topic not in routes:
                parser.error("--scan-gap must name a subscribed topic")
            detector = ScanGap()
            events = files.enter_context(Path(path).open("x", encoding="utf-8", buffering=1))
        geometry_topic = None
        if args.raw_geometry:
            from .raw_lidar_health import RawLidarHealth

            topic, path = args.raw_geometry
            geometry_topic = rospy.resolve_name(topic)
            if geometry_topic not in routes or routes[geometry_topic]._type != "sensor_msgs/PointCloud2":
                parser.error("--raw-geometry must name a subscribed PointCloud2 topic")
            geometry = RawLidarHealth(return_loss=args.return_loss)
            geometry_log = files.enter_context(Path(path).open("x", encoding="utf-8", buffering=1))
        output = files.enter_context(args.output.open("x", encoding="utf-8", buffering=1))
        bag = None
        if args.record_bag is not None:
            from rosbag import Bag

            stream = files.enter_context(args.record_bag.open("x+b"))
            bag = files.enter_context(Bag(stream, "w", compression="lz4"))

        def record(message, topic):
            arrival_ns = monotonic_ns()
            message_class = routes[topic]
            metadata = message._connection_header
            try:
                if (metadata["type"], metadata["md5sum"]) != (
                        message_class._type, message_class._md5sum):
                    raise ValueError(f"{topic} published unexpected ROS type {metadata['type']}")
                payload = message._buff
                header = Header().deserialize(payload)
                row = {
                    "run_id": args.run_id,
                    "topic": topic,
                    "type": message_class._type,
                    "publisher": metadata["callerid"],
                    "stamp_ns": header.stamp.to_nsec(),
                    "frame_id": header.frame_id,
                    "arrival_monotonic_ns": arrival_ns,
                    "size_bytes": len(payload),
                    "sha256": sha256(payload).hexdigest(),
                }
                with lock:
                    if failures or output.closed:
                        return
                    if bag is not None:
                        raw = (message_class._type, payload, message_class._md5sum, message_class)
                        bag.write(topic, raw, t=header.stamp, raw=True)
                    output.write(json.dumps(row) + "\n")
                    if topic == geometry_topic:
                        observation = geometry.observe(message_class().deserialize(payload))
                        geometry_log.write(json.dumps(dict(
                            **observation, run_id=args.run_id, topic=topic, sha256=row["sha256"],
                            arrival_monotonic_ns=arrival_ns, decided_monotonic_ns=monotonic_ns(),
                        ), allow_nan=False) + "\n")
                    if topic == gap_topic:
                        armed = detector.period_ns is not None
                        alarm = detector.observe(row["stamp_ns"])
                        context = dict(run_id=args.run_id, topic=topic,
                                       trigger_sha256=row["sha256"],
                                       arrival_monotonic_ns=arrival_ns,
                                       decided_monotonic_ns=monotonic_ns())
                        if not armed and detector.period_ns is not None:
                            events.write(json.dumps(dict(context, event="armed", stamp_ns=row["stamp_ns"],
                                                         period_ns=detector.period_ns)) + "\n")
                        if alarm is not None:
                            events.write(json.dumps(dict(context, event="alarm", **alarm)) + "\n")
            except (genpy.DeserializationError, KeyError, OSError, ValueError) as exc:
                with lock:
                    failures.append(str(exc))
                rospy.signal_shutdown(str(exc))

        rospy.init_node("recovery_wire_observer", anonymous=True, disable_rosout=True,
                        disable_rostime=True)
        subscribers = [
            rospy.Subscriber(topic, rospy.AnyMsg, record, callback_args=topic)
            for topic in routes
        ]
        try:
            rospy.spin()
        finally:
            for subscriber in subscribers:
                subscriber.unregister()
            # A transport callback may already hold the writer lock.
            with lock:
                output.close()

    if failures:
        parser.exit(1, failures[0] + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
