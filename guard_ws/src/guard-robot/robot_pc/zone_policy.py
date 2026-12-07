"""Fresh measured range for a no-Duke-cue target in the forward green zone."""

from dataclasses import asdict, dataclass
import math
import time


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


@dataclass
class GreenZone:
    radius_m: float = 4.0
    min_range_m: float = .5
    center_bearing_deg: float = 0.0
    half_angle_deg: float = 7.5

    def __post_init__(self):
        if (not all(number(v) for v in asdict(self).values())
                or not .02 <= self.min_range_m <= self.radius_m <= 4
                or not 0 < self.half_angle_deg <= 30 or abs(self.center_bearing_deg) > 75):
            raise ValueError('invalid green zone')

    def packet(self):
        return asdict(self)


def zone_target(packet, now=None):
    now = time.time() if now is None else now
    result = {'v': 1, 'type': 'non_duke_zone_range', 'active': False,
              'distance_m': None, 'person_id': None, 'apparel': None,
              'bearing_deg': None, 'range_captured_at': None,
              'captured_at': packet.get('captured_at'), 'session': packet.get('session'),
              'seq': packet.get('seq'), 'sensor_seq': None,
              'frame_id': 'ultrasonic_link', 'association': None, 'range_verified': False,
              'simulated': packet.get('simulated', False), 'reason': packet.get('status', 'no_target')}

    def reject(reason):
        result['reason'] = reason
        return result

    if packet.get('simulated') is not False:
        return reject('simulated_data_disabled')
    if packet.get('camera_source', 'live') != 'live':
        return reject('recorded_camera_data_disabled')
    if packet.get('valid') is not True:
        return reject(packet.get('status', 'invalid_camera'))
    camera_stamp = packet.get('captured_at')
    if not number(camera_stamp) or not -.05 <= now-camera_stamp <= .5:
        return reject('stale_camera_or_clock_mismatch')
    try:
        zone = GreenZone(**packet['green_zone'])
    except (KeyError, TypeError, ValueError):
        return reject('green_zone_not_configured')
    result['green_zone'] = zone.packet()
    if packet.get('alignment_confirmed') is not True:
        return reject('mount_alignment_unconfirmed')
    candidates = [p for p in packet.get('people', []) if number(p.get('distance_m'))
                  and p.get('association') == 'tentative']
    if len(candidates) != 1:
        return reject(packet.get('status', 'no_unique_matched_person'))
    person = candidates[0]
    if person.get('apparel') != 'no_duke_cue':
        return reject('duke_cue_detected' if person.get('apparel') == 'duke_merch' else 'apparel_uncertain')
    if packet.get('status') != 'tentative_person_range' or person.get('range_verified') is not False:
        return reject('unsupported_range_association')
    distance, bearing, stamp = person['distance_m'], person.get('bearing_deg'), person.get('range_captured_at')
    if (not number(stamp) or not -.05 <= now-stamp <= .5
            or abs(camera_stamp-stamp) > .15):
        return reject('stale_or_unmatched_ultrasonic_range')
    sonar = packet.get('ultrasonic', {})
    if (sonar.get('valid') is not True or not number(sonar.get('distance_m'))
            or not number(sonar.get('captured_at'))
            or abs(sonar['captured_at']-stamp) > .001
            or abs(sonar['distance_m']-distance) > .0002):
        return reject('range_is_not_the_matched_ultrasonic_measurement')
    if not number(bearing) or abs(bearing-zone.center_bearing_deg) > zone.half_angle_deg:
        return reject('person_outside_green_cone')
    if not zone.min_range_m <= distance <= zone.radius_m:
        return reject('person_outside_green_radius')
    result.update(active=True, distance_m=distance, person_id=person['id'],
                  apparel='no_duke_cue', bearing_deg=bearing, range_captured_at=stamp,
                  sensor_seq=sonar.get('seq'), association='tentative',
                  reason='no_duke_cue_in_green_zone')
    return result
