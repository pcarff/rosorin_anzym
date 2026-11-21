"""Pure helpers for map and mission management (no ROS imports; unit tested).

Maps live in MAPS_DIR as <name>.yaml/.pgm (+ .posegraph/.data from slam_toolbox, needed to
extend a map). Missions for a map live next to it in <name>.missions.json:

    {"missions": [{"id": "m1", "name": "Patrol", "updated": "...",
                   "waypoints": [{"name": "Door", "x": 1.0, "y": 2.0, "theta": 0.0,
                                  "op": {"type": "photo"}}]}]}

Waypoint operations: none | wait {seconds; 0 = until the operator presses Continue} |
photo | command {name: an entry of the robot's mission_commands.yaml}.
"""
import datetime
import json
import math
import os
import re
import shlex

NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
OP_TYPES = ('none', 'wait', 'photo', 'command')
MAX_WAYPOINTS = 100


def valid_name(name) -> bool:
    return isinstance(name, str) and bool(NAME_RE.match(name))


def read_pgm_size(path: str):
    """(width, height) from a PGM header, or None."""
    try:
        with open(path, 'rb') as f:
            head = f.read(512)
    except OSError:
        return None
    tokens, i = [], 0
    while len(tokens) < 3 and i < len(head):
        if head[i:i + 1].isspace():
            i += 1
            continue
        if head[i:i + 1] == b'#':
            while i < len(head) and head[i:i + 1] != b'\n':
                i += 1
            continue
        j = i
        while j < len(head) and not head[j:j + 1].isspace():
            j += 1
        tokens.append(head[i:j])
        i = j
    if len(tokens) < 3 or tokens[0] not in (b'P5', b'P2'):
        return None
    return int(tokens[1]), int(tokens[2])


def read_map_yaml(path: str) -> dict:
    """Minimal parser for map_saver yaml (key: value lines; origin as a list)."""
    out = {}
    with open(path) as f:
        for line in f:
            if ':' not in line or line.lstrip().startswith('#'):
                continue
            key, val = line.split(':', 1)
            val = val.strip()
            if val.startswith('['):
                out[key.strip()] = [float(v) for v in val.strip('[]').split(',') if v.strip()]
            else:
                out[key.strip()] = val
    return out


def _iso(ts: float) -> str:
    return datetime.datetime.fromtimestamp(ts).isoformat(timespec='seconds')


def list_maps(maps_dir: str) -> list:
    """Saved maps with size, resolution, origin, modified time, extendability, missions."""
    maps = []
    try:
        names = sorted(f[:-5] for f in os.listdir(maps_dir) if f.endswith('.yaml'))
    except OSError:
        return maps
    for name in names:
        if not valid_name(name):
            continue
        base = os.path.join(maps_dir, name)
        try:
            meta = read_map_yaml(base + '.yaml')
            image = os.path.join(maps_dir, meta.get('image', name + '.pgm'))
            size = read_pgm_size(image)
            if not size:
                continue
            maps.append({
                'name': name,
                'width': size[0],
                'height': size[1],
                'resolution': float(meta.get('resolution', 0.05)),
                'origin': (meta.get('origin') or [0.0, 0.0, 0.0])[:3],
                'modified': _iso(os.path.getmtime(image)),
                'extendable': os.path.isfile(base + '.posegraph') and os.path.isfile(base + '.data'),
                'missions': load_missions(maps_dir, name),
                'saved_pose': load_pose(maps_dir, name),
            })
        except (OSError, ValueError):
            continue
    return maps


# ── last known pose per map (self-localisation on navigate) ─────────────
POSE_MAX_STD_XY = 0.30    # m: save only when AMCL is this sure of the position
POSE_MAX_STD_YAW = 0.35   # rad (~20 deg)


def pose_path(maps_dir: str, map_name: str) -> str:
    return os.path.join(maps_dir, map_name + '.pose.json')


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def pose_confident(covariance) -> bool:
    """True if a 6x6 row-major pose covariance is tight enough to be worth remembering."""
    try:
        var_xy = max(float(covariance[0]), float(covariance[7]))
        var_yaw = float(covariance[35])
    except (IndexError, TypeError, ValueError):
        return False
    if not (math.isfinite(var_xy) and math.isfinite(var_yaw)) or var_xy < 0 or var_yaw < 0:
        return False
    return math.sqrt(var_xy) <= POSE_MAX_STD_XY and math.sqrt(var_yaw) <= POSE_MAX_STD_YAW


def save_pose(maps_dir: str, map_name: str, x: float, y: float, yaw: float, ts=None) -> dict:
    """Write <map>.pose.json atomically; returns what was written."""
    vals = [float(v) for v in (x, y, yaw)]
    if not all(math.isfinite(v) for v in vals):
        raise ValueError('pose must be finite')
    data = {'x': round(vals[0], 3), 'y': round(vals[1], 3),
            'yaw': round(math.atan2(math.sin(vals[2]), math.cos(vals[2])), 3),
            'saved': _iso(ts if ts is not None else datetime.datetime.now().timestamp())}
    path = pose_path(maps_dir, map_name)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(data, f)
    os.replace(tmp, path)
    return data


def load_pose(maps_dir: str, map_name: str):
    """Saved pose dict {x, y, yaw, saved} for a map, or None if missing or unreadable."""
    try:
        with open(pose_path(maps_dir, map_name)) as f:
            data = json.load(f)
        vals = [float(data[k]) for k in ('x', 'y', 'yaw')]
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    return {'x': vals[0], 'y': vals[1], 'yaw': vals[2], 'saved': str(data.get('saved', ''))}


def parse_pose(text) -> tuple:
    """"x,y,yaw" -> floats; raises ValueError."""
    parts = str(text).split(',')
    if len(parts) != 3:
        raise ValueError('pose must be "x,y,yaw"')
    vals = tuple(float(p) for p in parts)
    if not all(math.isfinite(v) for v in vals):
        raise ValueError('pose must be finite')
    return vals


def format_pose(x: float, y: float, yaw: float) -> str:
    """"x,y,yaw" with a decimal point in every value (launch arguments are parsed as YAML,
    and AMCL rejects an integer for a double parameter)."""
    return '%.3f,%.3f,%.3f' % (x, y, yaw)


def missions_path(maps_dir: str, map_name: str) -> str:
    return os.path.join(maps_dir, map_name + '.missions.json')


def load_missions(maps_dir: str, map_name: str) -> list:
    try:
        with open(missions_path(maps_dir, map_name)) as f:
            return json.load(f).get('missions', [])
    except (OSError, ValueError):
        return []


def _num(v, what):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f'{what} must be a number')
    return float(v)


def validate_mission(mission: dict, commands=()) -> dict:
    """Return a cleaned copy of a mission or raise ValueError with a readable reason."""
    if not isinstance(mission, dict):
        raise ValueError('mission must be an object')
    mid = mission.get('id')
    if not valid_name(mid):
        raise ValueError('mission id must be 1-40 letters, digits, _ or -')
    name = str(mission.get('name') or mid).strip()[:60]
    wps = mission.get('waypoints')
    if not isinstance(wps, list) or not wps:
        raise ValueError('mission needs at least one waypoint')
    if len(wps) > MAX_WAYPOINTS:
        raise ValueError(f'at most {MAX_WAYPOINTS} waypoints')
    clean = []
    for i, wp in enumerate(wps, 1):
        if not isinstance(wp, dict):
            raise ValueError(f'waypoint {i} must be an object')
        op = wp.get('op') or {'type': 'none'}
        otype = op.get('type', 'none')
        if otype not in OP_TYPES:
            raise ValueError(f'waypoint {i}: unknown operation {otype!r}')
        cop = {'type': otype}
        if otype == 'wait':
            secs = _num(op.get('seconds', 0), f'waypoint {i} wait seconds')
            if not 0 <= secs <= 3600:
                raise ValueError(f'waypoint {i}: wait must be 0-3600 s (0 = until Continue)')
            cop['seconds'] = secs
        elif otype == 'command':
            cname = op.get('name')
            if cname not in commands:
                raise ValueError(f'waypoint {i}: unknown command {cname!r}')
            cop['name'] = cname
        clean.append({
            'name': str(wp.get('name') or f'Waypoint {i}').strip()[:40],
            'x': _num(wp.get('x'), f'waypoint {i} x'),
            'y': _num(wp.get('y'), f'waypoint {i} y'),
            'theta': math.atan2(math.sin(_num(wp.get('theta', 0.0), f'waypoint {i} theta')),
                                math.cos(_num(wp.get('theta', 0.0), f'waypoint {i} theta'))),
            'op': cop,
        })
    return {'id': mid, 'name': name, 'waypoints': clean,
            'updated': datetime.datetime.now().isoformat(timespec='seconds')}


def save_mission(maps_dir: str, map_name: str, mission: dict) -> list:
    """Add or replace a mission (by id) in the map's missions file."""
    missions = [m for m in load_missions(maps_dir, map_name) if m.get('id') != mission['id']]
    missions.append(mission)
    _write_missions(maps_dir, map_name, missions)
    return missions


def delete_mission(maps_dir: str, map_name: str, mission_id: str) -> list:
    missions = [m for m in load_missions(maps_dir, map_name) if m.get('id') != mission_id]
    _write_missions(maps_dir, map_name, missions)
    return missions


def _write_missions(maps_dir, map_name, missions):
    path = missions_path(maps_dir, map_name)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump({'missions': missions}, f, indent=2)
    os.replace(tmp, path)


def nav_mode_from_cmdline(cmdline: str):
    """(mode, map) for a running navigation.launch.py command line, else ('idle', None).

    mode: navigate (saved map + AMCL), new_map (slam, fresh), extend (slam on a pose graph).
    """
    if 'navigation.launch.py' not in cmdline:
        return 'idle', None
    try:
        args = shlex.split(cmdline)
    except ValueError:
        args = cmdline.split()
    kv = dict(a.split(':=', 1) for a in args if ':=' in a)
    if kv.get('slam', 'false').lower() == 'true':
        graph = kv.get('posegraph', '')
        if graph:
            return 'extend', os.path.basename(graph)
        return 'new_map', None
    map_yaml = kv.get('map', os.path.expanduser('~/anzym_robot_ws/maps/office.yaml'))
    return 'navigate', os.path.basename(map_yaml)[:-5] if map_yaml.endswith('.yaml') else map_yaml
