#!/usr/bin/env python3
"""Pi load / heat test: run the real marker tracker on the live camera (what stages 3 and 5 do)
for a few minutes without flying, and print frame rate, detections and Pi temperature.

On the Pi (drone disarmed, props off or on, nothing arms):
    cd ~/Drone_Navigation/robot && docker compose run --rm mission python3 /tools/bench/load_test.py 600

Pass: tracker keeps ~15 fps (the camera rate), temperature levels off under ~75 C and
`throttled` stays 0x0. Hold the marker in view to see detections and range.
"""
import sys
import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor

from drone_mission.flight_base import FlightNode
from drone_mission.marker_tracker import MarkerTracker


def pi_temp():
    try:
        return int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000.0
    except OSError:
        return float('nan')


def throttled():
    # bit field from the firmware; readable without vcgencmd on Pi OS kernels
    try:
        return open('/sys/devices/platform/soc/soc:firmware/get_throttled').read().strip()
    except OSError:
        return '?'


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 600.0
    rclpy.init()
    node = FlightNode('load_test')
    tracker = MarkerTracker(node, marker_id=0, marker_size=0.20, cam_offset=(0.14, 0.0, 0.0),
                            image_topic='/camera/image_raw', info_topic='/camera/camera_info')
    frames = [0]
    on_image = tracker._on_image

    def counting(msg):
        frames[0] += 1
        if node.pose is not None:      # the tracker needs the drone pose for marker positions
            on_image(msg)
    tracker._on_image = counting
    # the subscription already holds the old bound method: re-subscribe through the wrapper
    for sub in list(node.subscriptions):
        if sub.topic_name == '/camera/image_raw':
            node.destroy_subscription(sub)
    from sensor_msgs.msg import Image
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    node.create_subscription(Image, '/camera/image_raw', counting,
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                        history=HistoryPolicy.KEEP_LAST))

    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    t0 = time.time()
    last_t, last_f, last_d = t0, 0, 0
    peak = 0.0
    print(f'load test for {duration:.0f} s: tracker on /camera/image_raw', flush=True)
    try:
        while time.time() - t0 < duration:
            time.sleep(30)
            now, f, d = time.time(), frames[0], tracker.detections
            temp = pi_temp()
            peak = max(peak, temp)
            rng = f'{tracker.raw_range:.2f} m' if tracker.seen_within(2.0) else '-'
            print(f'{now - t0:5.0f} s  {(f - last_f) / (now - last_t):5.1f} fps  '
                  f'detections {d - last_d:4d}  range {rng:>7}  temp {temp:.1f} C  '
                  f'throttled {throttled()}', flush=True)
            last_t, last_f, last_d = now, f, d
    except KeyboardInterrupt:
        pass
    print(f'done: peak {peak:.1f} C, {frames[0]} frames, {tracker.detections} detections', flush=True)
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
