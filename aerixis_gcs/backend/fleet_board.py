"""Fleet board on the GCS (2026-12-03, cooperative swarm plan phase 1).

One table of every person the fleet geotagged, built from each drone's own reports (its geotags
and its package drops, both in the drone status): which drone tagged the person, where and when,
and which drone dropped a package there, when, with which package. The mission archive writes it
as geotags.csv / geotags.json / geotags.kml and fleet_events.csv; the drones keep the same table
onboard (aerixis fleet_board.py) with the same IDs: '<drone>-<n>' = the drone's n-th geotag.
"""
import math
import re
import time
from xml.sax.saxutils import escape

MATCH_M = 3.0
_COUNT = re.compile(r'-(\d+)$')


def tag_number(tag):
    match = _COUNT.search(str((tag or {}).get('id', '')))
    return int(match.group(1)) if match else None


def _num(value):
    return value if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) else None


def _clock(t):
    return time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(t)) if _num(t) else ''


def build(drones):
    """drones: [dict(drone_id, label, geotags=[...], deliveries=[...])] -> rows sorted by tag time.

    A delivery names its geotag by board ID ('tag'), by the drone's own geotag number
    ('own_tag'), or only by the place ('xy', plan frame): then the nearest geotag within MATCH_M.
    Two drops on one person (should not happen): the first one counts, the rest are listed in
    'also_delivered_by'."""
    rows, labels = {}, {}
    for d in drones:
        drone_id = d.get('drone_id')
        labels[drone_id] = d.get('label') or drone_id
        for tag in d.get('geotags') or []:
            n = tag_number(tag)
            if n is None:
                continue
            row_id = '%s-%d' % (drone_id, n)
            local = tag.get('local') or [None, None]
            rows[row_id] = dict(id=row_id, person=tag.get('label'), tagged_by=drone_id, tagged_by_label=labels[drone_id],
                                tagged_at=_num(tag.get('wall_time')) or _num(tag.get('stamp')),
                                latitude=_num(tag.get('latitude')), longitude=_num(tag.get('longitude')),
                                sigma_m=_num(tag.get('sigma_m')), x_m=_num(local[0]), y_m=_num(local[1]),
                                delivered_by=None, delivered_by_label=None, delivered_at=None, package=None,
                                also_delivered_by=[])
    drops = []
    for d in drones:
        for delivery in d.get('deliveries') or []:
            if isinstance(delivery, dict):
                drops.append((d.get('drone_id'), delivery))
    drops.sort(key=lambda item: _num(item[1].get('t')) or 0.0)
    for drone_id, delivery in drops:
        row = None
        if delivery.get('tag') in rows:
            row = rows[delivery['tag']]
        elif isinstance(delivery.get('own_tag'), int) and '%s-%d' % (drone_id, delivery['own_tag']) in rows:
            row = rows['%s-%d' % (drone_id, delivery['own_tag'])]
        else:
            xy = delivery.get('xy') or []
            if len(xy) >= 2 and _num(xy[0]) is not None and _num(xy[1]) is not None:
                near = [r for r in rows.values() if r['x_m'] is not None and r['y_m'] is not None]
                best = min(near, key=lambda r: math.hypot(r['x_m'] - xy[0], r['y_m'] - xy[1]), default=None)
                if best and math.hypot(best['x_m'] - xy[0], best['y_m'] - xy[1]) <= MATCH_M:
                    row = best
        if row is None:
            continue
        if row['delivered_by'] is None:
            row.update(delivered_by=drone_id, delivered_by_label=labels.get(drone_id, drone_id),
                       delivered_at=_num(delivery.get('t')), package=delivery.get('package'))
        elif drone_id != row['delivered_by'] or delivery.get('package') != row['package']:
            row['also_delivered_by'].append(drone_id)
    return sorted(rows.values(), key=lambda r: (r['tagged_at'] or 0.0, r['id']))


def summary(rows):
    delivered = sum(1 for r in rows if r['delivered_by'])
    return dict(people_geotagged=len(rows), people_with_package=delivered, people_without_package=len(rows) - delivered)


def events(rows):
    out = []
    for r in rows:
        out.append(dict(time=r['tagged_at'], event='geotag', id=r['id'], drone=r['tagged_by'], drone_label=r['tagged_by_label'],
                        latitude=r['latitude'], longitude=r['longitude'], package=''))
        if r['delivered_by']:
            out.append(dict(time=r['delivered_at'], event='package_dropped', id=r['id'], drone=r['delivered_by'],
                            drone_label=r['delivered_by_label'], latitude=r['latitude'], longitude=r['longitude'],
                            package=r['package'] or ''))
    return sorted(out, key=lambda e: (e['time'] or 0.0, e['id']))


CSV_FIELDS = ['id', 'person', 'tagged_by', 'tagged_by_label', 'tagged_time', 'latitude', 'longitude', 'sigma_m',
              'x_m', 'y_m', 'package_dropped', 'delivered_by', 'delivered_by_label', 'delivered_time', 'package',
              'also_delivered_by']


def csv_rows(rows):
    for r in rows:
        yield [r['id'], r['person'], r['tagged_by'], r['tagged_by_label'], _clock(r['tagged_at']), r['latitude'],
               r['longitude'], r['sigma_m'], r['x_m'], r['y_m'], 'yes' if r['delivered_by'] else 'no',
               r['delivered_by'] or '', r['delivered_by_label'] or '', _clock(r['delivered_at']), r['package'] or '',
               ' '.join(r['also_delivered_by'])]


def kml(rows, title='AERIXIS mission', area=None, tracks=None):
    """Google Earth file: the search area, every geotag as a pin (green = package dropped, red =
    no package yet) with who tagged and who dropped, and each drone's flown track.
    area: [[lat, lon], ...] ; tracks: {label: [[lat, lon, alt], ...]}"""
    out = ['<?xml version="1.0" encoding="UTF-8"?>', '<kml xmlns="http://www.opengis.net/kml/2.2"><Document>',
           '<name>%s</name>' % escape(title)]
    for style, colour in (('delivered', 'ff2fb34a'), ('open', 'ff2f2fe0')):
        out.append('<Style id="%s"><IconStyle><color>%s</color><scale>1.1</scale><Icon><href>'
                   'http://maps.google.com/mapfiles/kml/paddle/wht-blank.png</href></Icon></IconStyle></Style>' % (style, colour))
    out.append('<Style id="area"><LineStyle><color>ff00d7ff</color><width>2</width></LineStyle>'
               '<PolyStyle><color>2200d7ff</color></PolyStyle></Style>')
    out.append('<Style id="track"><LineStyle><color>ccffaa00</color><width>2</width></LineStyle></Style>')
    if area and len(area) >= 3:
        ring = list(area) + [area[0]]
        out.append('<Placemark><name>Search area</name><styleUrl>#area</styleUrl><Polygon><outerBoundaryIs><LinearRing>'
                   '<coordinates>%s</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>'
                   % ' '.join('%.7f,%.7f,0' % (lon, lat) for lat, lon in ring))
    out.append('<Folder><name>People geotagged</name>')
    for r in rows:
        if r['latitude'] is None or r['longitude'] is None:
            continue
        lines = ['Geotagged by %s (%s) at %s' % (r['tagged_by_label'], r['tagged_by'], _clock(r['tagged_at']))]
        if r['sigma_m'] is not None:
            lines.append('Accuracy &#177;%.1f m' % r['sigma_m'])
        lines.append('%.7f, %.7f' % (r['latitude'], r['longitude']))
        if r['delivered_by']:
            lines.append('Package dropped by %s (%s) at %s%s' % (r['delivered_by_label'], r['delivered_by'],
                         _clock(r['delivered_at']), ', package %s' % r['package'] if r['package'] else ''))
        else:
            lines.append('No package dropped')
        out.append('<Placemark><name>%s</name><description><![CDATA[%s]]></description><styleUrl>#%s</styleUrl>'
                   '<Point><coordinates>%.7f,%.7f,0</coordinates></Point></Placemark>'
                   % (escape(r['id']), '<br/>'.join(lines), 'delivered' if r['delivered_by'] else 'open',
                      r['longitude'], r['latitude']))
    out.append('</Folder>')
    if tracks:
        out.append('<Folder><name>Flown tracks</name>')
        for label, points in tracks.items():
            pts = [p for p in points if p and _num(p[0]) is not None and _num(p[1]) is not None]
            if len(pts) < 2:
                continue
            out.append('<Placemark><name>%s</name><styleUrl>#track</styleUrl><LineString><altitudeMode>absolute</altitudeMode>'
                       '<coordinates>%s</coordinates></LineString></Placemark>'
                       % (escape(str(label)), ' '.join('%.7f,%.7f,%.1f' % (p[1], p[0], _num(p[2]) or 0.0) for p in pts)))
        out.append('</Folder>')
    out.append('</Document></kml>')
    return '\n'.join(out) + '\n'


def area_latlon(route_bundle):
    """The search area outline of a staged route bundle as [[lat, lon], ...] (or None)."""
    try:
        origin = route_bundle['origin']
        shell = route_bundle['region']['shell']
        lat0, lon0 = float(origin['latitude']), float(origin['longitude'])
    except (KeyError, TypeError, ValueError):
        return None
    scale = 6378137.0 * math.cos(math.radians(lat0))
    try:
        return [[lat0 + math.degrees(float(n) / 6378137.0), lon0 + math.degrees(float(e) / scale)] for e, n in shell]
    except (TypeError, ValueError):
        return None
