#!/usr/bin/env python3
"""Extract a sensor_msgs/Image topic from a ROS 2 bag into JPEG files."""

import argparse
from pathlib import Path

import cv2
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path, help='ROS 2 bag directory')
    parser.add_argument('output', type=Path, help='Output image directory')
    parser.add_argument(
        '--topic',
        default='/stingray/topics/camera/front',
        help='sensor_msgs/Image topic to extract',
    )
    parser.add_argument(
        '--fps', type=float, default=3.0,
        help='Maximum output frame rate; use 0 to keep every frame',
    )
    parser.add_argument(
        '--quality', type=int, default=95,
        help='JPEG quality from 0 to 100',
    )
    return parser.parse_args()


def main():
    args = parse_args()
    if not args.bag.is_dir():
        raise SystemExit(f'Bag directory does not exist: {args.bag}')
    if args.fps < 0:
        raise SystemExit('--fps must be non-negative')
    if not 0 <= args.quality <= 100:
        raise SystemExit('--quality must be between 0 and 100')

    args.output.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(
            uri=str(args.bag), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr',
            output_serialization_format='cdr'),
    )

    topic_types = {
        topic.name: topic.type
        for topic in reader.get_all_topics_and_types()
    }
    if args.topic not in topic_types:
        available = '\n'.join(f'  {name}' for name in sorted(topic_types))
        raise SystemExit(
            f'Topic not found in bag: {args.topic}\nAvailable topics:\n{available}')

    message_type = get_message(topic_types[args.topic])
    bridge = CvBridge()
    minimum_interval_ns = (
        0 if args.fps == 0 else int(1_000_000_000 / args.fps))
    last_saved_ns = None
    saved = 0
    seen = 0

    while reader.has_next():
        topic, serialized, timestamp_ns = reader.read_next()
        if topic != args.topic:
            continue
        seen += 1
        if last_saved_ns is not None and \
                timestamp_ns - last_saved_ns < minimum_interval_ns:
            continue

        message = deserialize_message(serialized, message_type)
        image = bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        filename = args.output / f'frame_{timestamp_ns:019d}.jpg'
        if not cv2.imwrite(
                str(filename), image,
                [cv2.IMWRITE_JPEG_QUALITY, args.quality]):
            raise RuntimeError(f'Unable to write image: {filename}')
        last_saved_ns = timestamp_ns
        saved += 1

    print(f'Input frames: {seen}')
    print(f'Saved frames: {saved}')
    print(f'Output: {args.output.resolve()}')


if __name__ == '__main__':
    main()
