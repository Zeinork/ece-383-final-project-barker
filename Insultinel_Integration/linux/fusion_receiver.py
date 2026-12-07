"""Receive labeled bearing/range packets; optional ROS 2 JSON topic."""

import argparse
import copy
import json
import math
import socket
import threading
import time
from zone_policy import zone_target


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def checked(packet, now):
    if (not isinstance(packet, dict) or packet.get('v') != 1 or packet.get('type') != 'vision_range_fusion'
            or not isinstance(packet.get('people'), list) or not isinstance(packet.get('objects'), list)
            or not isinstance(packet.get('session'), str) or not isinstance(packet.get('seq'), int)):
        raise ValueError('bad_fusion_schema')
    json.dumps(packet, allow_nan=False)
    if packet.get('simulated') is not False:
        raise ValueError('simulated_or_unmarked_data_disabled')
    if packet.get('camera_source', 'live') != 'live':
        raise ValueError('recorded_camera_data_disabled')
    if not number(packet.get('captured_at')) or not -.05 <= now-packet['captured_at'] <= .5:
        raise ValueError('stale_camera_or_clock_mismatch')
    if packet.get('valid') is not True:
        raise ValueError('invalid_camera_frame')
    if len(packet['people']) > 200 or len(packet['objects']) > 200:
        raise ValueError('oversized_detection_list')
    for person in packet['people']:
        if not isinstance(person, dict) or not isinstance(person.get('id'), int):
            raise ValueError('bad_person')
        if not number(person.get('bearing_deg')) or person.get('range_verified') is not False:
            raise ValueError('bad_bearing_or_unsupported_verification')
        distance = person.get('distance_m')
        if distance is not None:
            if (not number(distance) or not .02 <= distance <= 4
                    or person.get('association') != 'tentative'
                    or not all(number(person.get(k)) for k in ('x_right_m', 'forward_m', 'range_captured_at'))):
                raise ValueError('bad_person_range')
    return packet


def expire_ranges(packet, now):
    row = copy.deepcopy(packet)
    for person in row['people']:
        stamp = person.get('range_captured_at')
        if person.get('distance_m') is not None and (not number(stamp) or not -.05 <= now-stamp <= .5):
            person.update(distance_m=None, x_right_m=None, forward_m=None,
                          range_captured_at=None, association='stale_range')
    sonar = row.get('ultrasonic', {})
    stamp = sonar.get('captured_at')
    if not number(stamp) or not -.05 <= now-stamp <= .5:
        sonar.update(distance_m=None, valid=False, reason='stale_range')
    row['zone_target'] = zone_target(row, now)
    return row


def range_message(target, message_class, now=None):
    message = message_class()
    stamp = target['range_captured_at'] if target['active'] else (time.time() if now is None else now)
    message.header.stamp.sec = int(stamp)
    message.header.stamp.nanosec = int((stamp-int(stamp))*1e9)
    message.header.frame_id = 'ultrasonic_link'
    message.radiation_type = message_class.ULTRASOUND
    message.field_of_view = math.radians(15)
    message.min_range, message.max_range = .02, 4.0
    message.range = float(target['distance_m']) if target['active'] else float('nan')
    return message


class FusionReader:
    def __init__(self, host='127.0.0.1', port=8767):
        self.host, self.port = host, port
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._latest, self._received, self._reason = None, None, 'not_connected'
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _clear(self, reason):
        with self._lock:
            self._latest, self._received, self._reason = None, None, reason

    def snapshot(self):
        with self._lock:
            packet, received, reason = self._latest, self._received, self._reason
        now = time.time()
        if packet is not None and (time.monotonic()-received > .5 or not -.05 <= now-packet['captured_at'] <= .5):
            packet, reason = None, 'stale_camera_or_clock_mismatch'
        if packet is None:
            empty = {'v': 1, 'type': 'vision_range_fusion', 'valid': False,
                    'simulated': False, 'captured_at': None, 'status': reason,
                    'frame_id': 'camera_sensor_approx_2d', 'people': [], 'objects': [],
                    'ultrasonic': {'valid': False, 'distance_m': None}}
            empty['zone_target'] = zone_target(empty, now)
            return empty
        return expire_ranges(packet, now)

    def zone_target(self):
        return self.snapshot()['zone_target']

    def get_zone_distance_m(self):
        target = self.zone_target()
        return target['distance_m'] if target['active'] else None

    def close(self):
        self._stop.set()
        self._thread.join(timeout=1)
        self._clear('closed')

    def _run(self):
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=.3) as connection:
                    connection.settimeout(.1)
                    buffered, previous = b'', None
                    self._clear('waiting_for_frame')
                    while not self._stop.is_set():
                        try:
                            chunk = connection.recv(65536)
                        except socket.timeout:
                            continue
                        if not chunk:
                            self._clear('disconnected')
                            break
                        buffered += chunk
                        lines = buffered.split(b'\n')
                        buffered = lines.pop()
                        if len(buffered) > 1048576 or any(len(line) > 1048576 for line in lines):
                            raise ValueError('oversized_packet')
                        for line in lines:
                            try:
                                packet = checked(json.loads(line), time.time())
                                identity = packet['session'], packet['seq']
                                if previous and identity[0] == previous[0] and identity[1] <= previous[1]:
                                    raise ValueError('repeated_or_out_of_order_frame')
                                previous = identity
                                with self._lock:
                                    self._latest, self._received = packet, time.monotonic()
                            except (ValueError, TypeError) as error:
                                self._clear(str(error))
            except (OSError, ValueError) as error:
                self._clear(str(error))
            self._stop.wait(.3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8767)
    parser.add_argument('--ros', action='store_true')
    parser.add_argument('--zone-only', action='store_true', help='console: print just the eligible non-Duke-cue distance record')
    args = parser.parse_args()
    reader = FusionReader(args.host, args.port)
    node = None
    try:
        if args.ros:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String
            from sensor_msgs.msg import Range
            rclpy.init()
            node = Node('guard_fusion_receiver')
            if node.get_parameter('use_sim_time').value:
                raise RuntimeError('physical sensor data requires synchronized real time')
            publisher = node.create_publisher(String, '/guard/fused_detections', 1)
            target_publisher = node.create_publisher(String, '/guard/non_duke_target', 1)
            range_publisher = node.create_publisher(Range, '/guard/non_duke_distance', 1)

            def publish():
                message = String()
                snapshot = reader.snapshot()
                target = snapshot['zone_target']
                message.data = json.dumps(snapshot, allow_nan=False)
                publisher.publish(message)
                target_message = String()
                target_message.data = json.dumps(target, allow_nan=False)
                target_publisher.publish(target_message)
                range_publisher.publish(range_message(target, Range))

            node.create_timer(.1, publish)
            rclpy.spin(node)
        else:
            while True:
                snapshot = reader.snapshot()
                print(json.dumps(snapshot['zone_target'] if args.zone_only else snapshot, allow_nan=False), flush=True)
                time.sleep(.1)
    except KeyboardInterrupt:
        pass
    finally:
        reader.close()
        if node is not None:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
