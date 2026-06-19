#!/usr/bin/env python3

import time
import argparse

import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message

import rosbag2_py
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import PointField
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time


DEFAULT_BAG_PATH = "data/rosbag/emmen_localization_benchmark_2"


class BagRepublisher(Node):
    def __init__(
        self,
        bag_path: str,
        storage_id: str,
        cloud_mode: str,
        rate: float,
        start_offset: float,
        loop: bool,
        include_topics=None,
        exclude_topics=None,
    ):
        super().__init__("bag_republisher")

        self.bag_path = bag_path
        self.storage_id = storage_id
        self.rate = rate
        self.start_offset = start_offset
        self.loop = loop
        self.cloud_mode = cloud_mode

        self.include_topics = set(include_topics or [])
        self.exclude_topics = set(exclude_topics or [])
        self.last_stamp_by_topic = {}
        self.skipped_nonmonotonic = 0

        self.reader = None
        self.type_map = {}
        self.msg_types = {}
        self.topic_publishers = {}
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)

        self.open_reader()
        self.create_publishers()

    def open_reader(self):
        self.reader = rosbag2_py.SequentialReader()
        self.reader.open(
            rosbag2_py.StorageOptions(
                uri=self.bag_path,
                storage_id=self.storage_id,
            ),
            rosbag2_py.ConverterOptions(
                input_serialization_format="cdr",
                output_serialization_format="cdr",
            ),
        )

        topic_types = self.reader.get_all_topics_and_types()
        self.type_map = {topic.name: topic.type for topic in topic_types}

    def should_republish_topic(self, topic_name: str) -> bool:
        if self.include_topics and topic_name not in self.include_topics:
            return False

        if topic_name in self.exclude_topics:
            return False

        # Avoid republishing ROS internals unless explicitly included
        if topic_name in ["/parameter_events", "/rosout"]:
            return False

        return True

    def create_publishers(self):
        for topic_name, type_name in self.type_map.items():
            if not self.should_republish_topic(topic_name):
                continue

            try:
                msg_type = get_message(type_name)
                self.msg_types[topic_name] = msg_type
                self.topic_publishers[topic_name] = self.create_publisher(
                    msg_type,
                    topic_name,
                    10,
                )
                self.get_logger().info(f"Republishing {topic_name} [{type_name}]")

            except Exception as e:
                self.get_logger().warn(
                    f"Skipping {topic_name} [{type_name}] because type could not be loaded: {e}"
                )

    def publish_clock_from_nanoseconds(self, timestamp_ns: int):
        clock_msg = Clock()
        clock_msg.clock.sec = int(timestamp_ns // 1_000_000_000)
        clock_msg.clock.nanosec = int(timestamp_ns % 1_000_000_000)
        self.clock_pub.publish(clock_msg)

    def fix_livox_cloud_fields(self, msg):
        for field in msg.fields:
            if self.cloud_mode == "liosam":
                if field.name == "line":
                    field.name = "ring"

            elif self.cloud_mode == "fastlio2":
                # FAST-LIO2 expects the field to remain named 'line'
                pass

            if field.name == "timestamp":
                field.name = "time"

        return msg

    def run_once(self):
        start_bag_time = None
        start_wall_time = None
        published_count = 0
        skipped_until_offset = True if self.start_offset > 0 else False

        while rclpy.ok() and self.reader.has_next():
            topic, data, timestamp = self.reader.read_next()

            if topic not in self.topic_publishers:
                continue

            if start_bag_time is None:
                start_bag_time = timestamp
                start_wall_time = time.time()

            bag_elapsed_from_start = (timestamp - start_bag_time) * 1e-9

            if bag_elapsed_from_start < self.start_offset:
                continue

            if skipped_until_offset:
                self.get_logger().info(f"Started publishing after {self.start_offset:.1f}s offset")
                start_wall_time = time.time()
                start_bag_time = timestamp
                skipped_until_offset = False

            bag_elapsed = (timestamp - start_bag_time) * 1e-9 / self.rate
            wall_elapsed = time.time() - start_wall_time

            sleep_time = bag_elapsed - wall_elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

            try:
                msg = deserialize_message(data, self.msg_types[topic])

                if topic == "/livox/imu":
                    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                    last = self.last_stamp_by_topic.get(topic)

                    if last is not None and stamp <= last:
                        self.skipped_nonmonotonic += 1
                        continue

                    self.last_stamp_by_topic[topic] = stamp

                if topic == "/livox/lidar":
                    msg = self.fix_livox_cloud_fields(msg)

                self.publish_clock_from_nanoseconds(timestamp)

                self.topic_publishers[topic].publish(msg)
                published_count += 1

                if published_count % 10000 == 0:
                    self.get_logger().info(f"Published {published_count} messages")

            except Exception as e:
                self.get_logger().warn(f"Failed to publish message on {topic}: {e}")

            rclpy.spin_once(self, timeout_sec=0.0)

        self.get_logger().info(f"Finished pass. Published {published_count} messages.")

    def run(self):
        while rclpy.ok():
            self.run_once()

            if not self.loop:
                break

            self.get_logger().info("Looping bag from beginning...")
            self.open_reader()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", default=DEFAULT_BAG_PATH)
    parser.add_argument("--storage", default="mcap")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--start-offset", type=float, default=0.0)
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--include", nargs="*", default=[])
    parser.add_argument("--exclude", nargs="*", default=[])
    parser.add_argument(
        "--cloud-mode",
        choices=["liosam", "fastlio2", "raw"],
        default="liosam",
        help="How to rename Livox PointCloud2 fields: liosam=line->ring,timestamp->time; fastlio2=keep line,timestamp->time; raw=no renaming"
    )

    args = parser.parse_args()

    rclpy.init()
    node = BagRepublisher(
        bag_path=args.bag,
        storage_id=args.storage,
        rate=args.rate,
        start_offset=args.start_offset,
        loop=args.loop,
        cloud_mode=args.cloud_mode,
        include_topics=args.include,
        exclude_topics=args.exclude,
    )

    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
