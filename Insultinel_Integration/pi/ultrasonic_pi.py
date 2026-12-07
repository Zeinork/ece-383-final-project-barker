"""HC-SR04 readings on Pi 3 B+; JSON meters, optional localhost TCP server."""

import argparse
from collections import deque
import json
import math
import socketserver
import statistics
import threading
import time
import uuid

MIN_RANGE = .02
MAX_RANGE = 4.0


def distance_from_pulse(pulse_us, temperature_c=20.0):
    if (not isinstance(pulse_us, (int, float)) or isinstance(pulse_us, bool)
            or not math.isfinite(pulse_us) or pulse_us <= 0):
        return None
    speed = 331.3 + .606 * temperature_c
    distance = pulse_us * 1e-6 * speed / 2
    return distance if MIN_RANGE <= distance <= MAX_RANGE else None


class HCSR04:
    def __init__(self, trigger=23, echo=24, timeout=.035):
        import pigpio

        self.pigpio, self.trigger, self.echo, self.timeout = pigpio, trigger, echo, timeout
        self.pi = pigpio.pi('127.0.0.1')
        if not self.pi.connected:
            self.pi.stop()
            raise RuntimeError('Cannot reach pigpio. On the Pi, start it with: sudo pigpiod -l')
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._active = False
        self._rise = self._width = self._trigger_tick = None
        self.pi.set_mode(trigger, pigpio.OUTPUT)
        self.pi.write(trigger, 0)
        self.pi.set_mode(echo, pigpio.INPUT)
        self.pi.set_pull_up_down(echo, pigpio.PUD_DOWN)
        self._callback = self.pi.callback(echo, pigpio.EITHER_EDGE, self._edge)
        time.sleep(.1)

    def _edge(self, gpio, level, tick):
        with self._lock:
            if not self._active or level not in (0, 1):
                return
            elapsed = self.pigpio.tickDiff(self._trigger_tick, tick)
            if elapsed > self.timeout * 1e6:
                return
            if level == 1 and self._rise is None:
                self._rise = tick
            elif level == 0 and self._rise is not None:
                self._width = self.pigpio.tickDiff(self._rise, tick)
                self._active = False
                self._done.set()

    def measure(self):
        if self.pi.read(self.echo):
            return None, 'echo_busy'
        with self._lock:
            self._done.clear()
            self._rise = self._width = None
            self._trigger_tick = self.pi.get_current_tick()
            self._active = True
        try:
            self.pi.gpio_trigger(self.trigger, 10, 1)
            self._done.wait(self.timeout)
            with self._lock:
                self._active = False
                width = self._width
            return (width, 'ok') if width is not None else (None, 'no_echo')
        except Exception:
            with self._lock:
                self._active = False
            raise

    def close(self):
        with self._lock:
            self._active = False
        self._callback.cancel()
        self.pi.write(self.trigger, 0)
        self.pi.stop()


class LGPIOHCSR04:
    def __init__(self, trigger=23, echo=24, chip=0, timeout=.035):
        import lgpio

        self.lgpio, self.trigger, self.echo, self.timeout = lgpio, trigger, echo, timeout
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._active = False
        self._rise = self._width = None
        self._armed_clocks = ()
        self.handle = lgpio.gpiochip_open(chip)
        try:
            lgpio.gpio_claim_output(self.handle, trigger, 0)
            lgpio.gpio_claim_alert(self.handle, echo, lgpio.BOTH_EDGES, lgpio.SET_PULL_DOWN)
            self._callback = lgpio.callback(self.handle, echo, lgpio.BOTH_EDGES, self._edge)
        except Exception:
            lgpio.gpiochip_close(self.handle)
            raise
        time.sleep(.1)

    def _edge(self, chip, gpio, level, timestamp):
        with self._lock:
            if not self._active or level not in (0, 1):
                return
            # lgpio kernels can report either boot-relative or epoch nanoseconds
            if not any(0 <= timestamp - start <= self.timeout * 1e9 for start in self._armed_clocks):
                return
            if level == 1 and self._rise is None:
                self._rise = timestamp
            elif level == 0 and self._rise is not None:
                self._width = (timestamp - self._rise) / 1000
                self._active = False
                self._done.set()

    def measure(self):
        if self.lgpio.gpio_read(self.handle, self.echo):
            return None, 'echo_busy'
        with self._lock:
            self._done.clear()
            self._rise = self._width = None
            self._armed_clocks = (time.monotonic_ns(), time.time_ns())
            self._active = True
        try:
            # trigger needs at least 10 us; echo width uses kernel edge timestamps
            self.lgpio.gpio_write(self.handle, self.trigger, 1)
            time.sleep(.00001)
            self.lgpio.gpio_write(self.handle, self.trigger, 0)
            self._done.wait(self.timeout)
            with self._lock:
                self._active = False
                width = self._width
            return (width, 'ok') if width is not None else (None, 'no_echo')
        finally:
            with self._lock:
                self._active = False

    def close(self):
        with self._lock:
            self._active = False
        self._callback.cancel()
        try:
            self.lgpio.gpio_write(self.handle, self.trigger, 0)
        finally:
            self.lgpio.gpiochip_close(self.handle)


class RangePackets:
    def __init__(self, window=3, simulated=False):
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.samples = deque(maxlen=window)
        self.window, self.simulated = window, simulated

    def make(self, raw_m, reason='ok', captured_at=None, monotonic_now=None):
        captured_at = time.time() if captured_at is None else captured_at
        now = time.monotonic() if monotonic_now is None else monotonic_now
        self.sequence += 1
        if (raw_m is None or not isinstance(raw_m, (int, float)) or isinstance(raw_m, bool) or not math.isfinite(raw_m)
                or not MIN_RANGE <= raw_m <= MAX_RANGE):
            self.samples.clear()
            raw_m = None
            reason = reason if reason != 'ok' else 'out_of_range'
        else:
            if self.samples and now - self.samples[-1][0] > .25:
                self.samples.clear()
            self.samples.append((now, raw_m))
            if len(self.samples) < self.window:
                reason = 'warming_up'
        valid = raw_m is not None and len(self.samples) == self.window
        distance = statistics.median(value for _, value in self.samples) if valid else None
        return {'v': 1, 'type': 'ultrasonic_range', 'sensor': 'HC-SR04', 'session': self.session,
                'seq': self.sequence, 'captured_at': captured_at, 'frame_id': 'ultrasonic_link',
                'distance_m': round(distance, 4) if valid else None,
                'raw_distance_m': round(raw_m, 4) if raw_m is not None else None,
                'valid': valid, 'reason': 'ok' if valid else reason,
                'filter_samples': len(self.samples),
                'filter_window_ms': round(1000 * (now - self.samples[0][0]), 1) if self.samples else 0,
                'simulated': self.simulated, 'target_associated': False}


class RangeHandler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(.3)
        last = None
        with self.server.condition:
            self.server.client_count += 1
        try:
            while not self.server.stopping.is_set():
                with self.server.condition:
                    self.server.condition.wait_for(lambda: self.server.packet is not last
                                                   or self.server.stopping.is_set(), timeout=.2)
                    packet = self.server.packet
                if self.server.stopping.is_set():
                    break
                if packet is not None and packet is not last:
                    self.request.sendall((json.dumps(packet, allow_nan=False) + '\n').encode())
                    with self.server.condition:
                        self.server.last_write_at = time.monotonic()
                        self.server.last_write_seq = packet.get('seq')
                        target = packet.get('zone_target', {})
                        self.server.last_write_target = {key: target.get(key) for key in ('active','person_id','distance_m')}
                    last = packet
        except OSError:
            pass
        finally:
            with self.server.condition:
                self.server.client_count -= 1


class RangeServer(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, host='127.0.0.1', port=8766):
        self.condition = threading.Condition()
        self.stopping = threading.Event()
        self.packet = None
        self.client_count = 0
        self.last_write_at = self.last_write_seq = None
        self.last_write_target = None
        super().__init__((host, port), RangeHandler)
        self.thread = threading.Thread(target=self.serve_forever, kwargs={'poll_interval': .1}, daemon=True)
        self.thread.start()

    def publish(self, packet):
        with self.condition:
            self.packet = packet
            self.condition.notify_all()

    def output_status(self):
        with self.condition:
            return {'clients': self.client_count, 'last_write_seq': self.last_write_seq,
                    'last_write_target': dict(self.last_write_target) if self.last_write_target else None,
                    'last_write_age_ms': round(1000*(time.monotonic()-self.last_write_at),1)
                                         if self.last_write_at is not None else None}

    def close(self):
        self.stopping.set()
        with self.condition:
            self.condition.notify_all()
        self.shutdown()
        self.server_close()
        self.thread.join(timeout=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trigger', type=int, default=23, help='BCM numbering')
    parser.add_argument('--echo', type=int, default=24, help='BCM numbering; use a voltage divider')
    parser.add_argument('--temperature-c', type=float, default=20.0)
    parser.add_argument('--backend', choices=('lgpio', 'pigpio'), default='lgpio')
    parser.add_argument('--chip', type=int, default=0, help='gpiochip index for lgpio; Pi 3 B+ normally uses 0')
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--port', type=int, default=8766)
    parser.add_argument('--simulate', action='store_true', help='test transport without GPIO; clearly tagged synthetic data')
    parser.add_argument('--samples', type=int, default=0, help='stop after this many pings; zero means continuous')
    args = parser.parse_args()
    if (args.trigger == args.echo or not all(2 <= pin <= 27 for pin in (args.trigger, args.echo))
            or not math.isfinite(args.temperature_c) or not -20 <= args.temperature_c <= 60
            or not 1 <= args.port <= 65535 or args.samples < 0 or args.chip < 0):
        parser.error('invalid GPIO, temperature, port, or sample count')
    sensor, server = None, None
    packets = RangePackets(simulated=args.simulate)
    try:
        if not args.simulate:
            sensor = (LGPIOHCSR04(args.trigger, args.echo, args.chip) if args.backend == 'lgpio'
                      else HCSR04(args.trigger, args.echo))
        if args.serve:
            server = RangeServer(port=args.port)
        count = 0
        while not args.samples or count < args.samples:
            start = time.monotonic()
            captured_at = time.time()
            if args.simulate:
                raw, reason = (.8, 'ok') if count % 20 < 15 else (None, 'no_echo')
            else:
                width, reason = sensor.measure()
                raw = distance_from_pulse(width, args.temperature_c)
                if width is not None and raw is None:
                    reason = 'out_of_range'
            packet = packets.make(raw, reason, captured_at, start)
            print(json.dumps(packet, allow_nan=False), flush=True)
            if server:
                server.publish(packet)
            count += 1
            time.sleep(max(0, .1 - (time.monotonic() - start)))
    except KeyboardInterrupt:
        pass
    finally:
        if server:
            server.close()
        if sensor:
            sensor.close()


if __name__ == '__main__':
    main()
