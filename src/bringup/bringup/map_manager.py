"""Map manager: create, select, extend, save and delete maps, and store their missions.

The GCS drives it over rosbridge with JSON on std_msgs/String:

  /map_manager/command   {"id": "...", "op": ..., ...}
      list | navigate {map, pose?: "x,y,yaw"} | new_map | extend {map, pose?: "x,y,yaw"} |
      save {map} | stop | delete {map} | get_image {map} | save_mission {map, mission} |
      delete_mission {map, mission_id} | find_me
  /map_manager/state     (transient local) {"mode", "map", "busy", "maps": [...],
                          "commands": [...], "last": {"id", "op", "ok", "message", "ts"}}
  /map_manager/map_image {"map", "modified", "png_b64", ...} on get_image

Mode changes run the scripts in ~/anzym_robot_ws/scripts (navigate.sh, new_map.sh,
extend_map.sh, save_map.sh, stop_navigation.sh) one at a time in a worker thread. The mode
is re-read from the running navigation.launch.py every few seconds, so starting it from a
terminal is reflected too.

Self-localisation: while navigating, every confident /amcl_pose (within 0.3 m / 20 deg) is
remembered and written to maps/<map>.pose.json (at most every 5 s, and on stop). navigate
starts AMCL from that pose, so after a stop, restart or reboot the robot knows where it is
unless it was carried elsewhere. find_me asks AMCL to spread its guesses over the whole map
(drive a few metres afterwards so it can settle).
"""
import base64
import datetime
import io
import json
import os
import shutil
import subprocess
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Empty

from bringup import fleet_ops
from bringup.mission_commands import load_commands

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SCRIPT_TIMEOUT = {'save': 60, 'stop': 30}
POSE_SAVE_PERIOD = 5.0   # s between writes of the remembered pose


class MapManager(Node):

    def __init__(self):
        super().__init__('map_manager')
        self.maps_dir = os.path.expanduser(self.declare_parameter(
            'maps_dir', '~/anzym_robot_ws/maps').value)
        self.scripts = os.path.expanduser(self.declare_parameter(
            'scripts_dir', '~/anzym_robot_ws/scripts').value)
        self.commands_file = os.path.expanduser(self.declare_parameter(
            'commands_file', '~/anzym_robot_ws/config/mission_commands.yaml').value)
        self.lock = threading.Lock()
        self.busy = None          # op being executed
        self.mode, self.map = 'idle', None
        self.last = None
        self.state_pub = self.create_publisher(String, '/map_manager/state', LATCHED)
        self.image_pub = self.create_publisher(String, '/map_manager/map_image', 10)
        self.create_subscription(String, '/map_manager/command', self.on_command, 10)
        # AMCL publishes /amcl_pose transient-local + reliable.
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose,
                                 LATCHED)
        self.global_loc = self.create_client(Empty, '/reinitialize_global_localization')
        self.pending_pose = None    # (map, x, y, yaw) not yet written
        self.last_pose_write = 0.0
        self.create_timer(5.0, self.refresh)
        self.refresh()

    # ── state ─────────────────────────────────────────────────────────
    def detect_mode(self):
        try:
            out = subprocess.run(['pgrep', '-af', '[n]avigation.launch.py'],
                                 capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.TimeoutExpired):
            return self.mode, self.map
        for line in out.splitlines():
            mode, name = fleet_ops.nav_mode_from_cmdline(line)
            if mode != 'idle':
                return mode, name
        return 'idle', None

    def mission_commands(self):
        return sorted(load_commands(self.commands_file))

    # ── remembered pose ───────────────────────────────────────────────
    def on_amcl_pose(self, msg):
        with self.lock:
            mode, name = self.mode, self.map
        if mode != 'navigate' or not name:
            return
        if not fleet_ops.pose_confident(msg.pose.covariance):
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pending_pose = (name, p.x, p.y, fleet_ops.yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if time.monotonic() - self.last_pose_write >= POSE_SAVE_PERIOD:
            self.write_pose()

    def write_pose(self):
        pending, self.pending_pose = self.pending_pose, None
        if not pending:
            return
        name, x, y, yaw = pending
        try:
            fleet_ops.save_pose(self.maps_dir, name, x, y, yaw)
            self.last_pose_write = time.monotonic()
        except (OSError, ValueError) as e:
            self.get_logger().warning(f'cannot save pose for {name}: {e}')

    def refresh(self):
        self.write_pose()   # flush the last pose after the robot stopped moving
        with self.lock:
            if not self.busy:
                self.mode, self.map = self.detect_mode()
            state = {
                'mode': self.mode, 'map': self.map, 'busy': self.busy,
                'maps': fleet_ops.list_maps(self.maps_dir),
                'commands': self.mission_commands(),
                'last': self.last,
            }
        self.state_pub.publish(String(data=json.dumps(state)))

    def finish(self, cmd, ok, message):
        with self.lock:
            self.busy = None
            self.last = {'id': cmd.get('id'), 'op': cmd.get('op'), 'ok': ok, 'message': message,
                         'ts': datetime.datetime.now().isoformat(timespec='seconds')}
        # rclpy forbids one call site logging at two severities, so keep them separate.
        if ok:
            self.get_logger().info(f"{cmd.get('op')}: {message}")
        else:
            self.get_logger().warning(f"{cmd.get('op')}: {message}")
        self.refresh()

    # ── commands ──────────────────────────────────────────────────────
    def on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
            op = cmd['op']
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning(f'bad command: {msg.data[:200]}')
            return
        if op == 'find_me':
            self.cmd_find_me(cmd)
            return
        quick = {'list': self.cmd_list, 'get_image': self.cmd_get_image,
                 'save_mission': self.cmd_save_mission, 'delete_mission': self.cmd_delete_mission}
        slow = {'navigate': self.cmd_navigate, 'new_map': self.cmd_new_map,
                'extend': self.cmd_extend, 'save': self.cmd_save, 'stop': self.cmd_stop,
                'delete': self.cmd_delete}
        if op in quick:
            try:
                ok, message = quick[op](cmd)
            except (ValueError, OSError) as e:
                ok, message = False, str(e)
            self.finish(cmd, ok, message)
        elif op in slow:
            with self.lock:
                if self.busy:
                    busy = self.busy
                else:
                    busy, self.busy = None, op
            if busy:
                self.finish_rejected(cmd, f'busy with {busy}; try again when it finishes')
                return
            self.refresh()
            threading.Thread(target=self.run_slow, args=(slow[op], cmd), daemon=True).start()
        else:
            self.finish_rejected(cmd, f'unknown op {op!r}')

    def finish_rejected(self, cmd, message):
        with self.lock:
            self.last = {'id': cmd.get('id'), 'op': cmd.get('op'), 'ok': False, 'message': message,
                         'ts': datetime.datetime.now().isoformat(timespec='seconds')}
        self.refresh()

    def run_slow(self, fn, cmd):
        try:
            ok, message = fn(cmd)
        except (ValueError, OSError, subprocess.SubprocessError) as e:
            ok, message = False, str(e)
        self.finish(cmd, ok, message)

    def script(self, name, *args, timeout=120):
        res = subprocess.run([os.path.join(self.scripts, name), *args], capture_output=True,
                             text=True, timeout=timeout)
        tail = (res.stdout + res.stderr).strip().splitlines()[-3:]
        return res.returncode == 0, ' | '.join(tail) or f'{name} exit {res.returncode}'

    def need_map(self, cmd, must_exist=True):
        name = cmd.get('map')
        if not fleet_ops.valid_name(name):
            raise ValueError('map name must be 1-40 letters, digits, _ or -')
        if must_exist and not os.path.isfile(os.path.join(self.maps_dir, name + '.yaml')):
            raise ValueError(f'no map named {name}')
        return name

    def cmd_list(self, cmd):
        return True, 'refreshed'

    def cmd_navigate(self, cmd):
        name = self.need_map(cmd)
        if cmd.get('pose'):
            pose, where = fleet_ops.parse_pose(cmd['pose']), 'the given pose'
        else:
            saved = fleet_ops.load_pose(self.maps_dir, name)
            pose = (saved['x'], saved['y'], saved['yaw']) if saved else None
            where = f"the pose saved {saved['saved']}" if saved else 'the map origin'
        args = [name] + ([fleet_ops.format_pose(*pose)] if pose else [])
        ok, message = self.script('navigate.sh', *args)
        return ok, f'Starting at {where}. {message}'

    def cmd_find_me(self, cmd):
        with self.lock:
            mode = self.mode
        if mode != 'navigate':
            self.finish_rejected(cmd, 'find_me needs navigation on a saved map (Navigate first)')
            return
        if not self.global_loc.service_is_ready():
            self.finish_rejected(cmd, 'AMCL global localisation service is not available')
            return
        self.pending_pose = None   # whatever was pending is suspect now
        future = self.global_loc.call_async(Empty.Request())
        future.add_done_callback(lambda f: self.finish(
            cmd, f.exception() is None,
            'Guesses spread over the whole map: drive a few metres (straight, then a turn) '
            'and watch the red scan settle onto the walls in Foxglove.'
            if f.exception() is None else f'global localisation failed: {f.exception()}'))

    def cmd_new_map(self, cmd):
        return self.script('new_map.sh')

    def cmd_extend(self, cmd):
        name = self.need_map(cmd)
        args = [name]
        if cmd.get('pose'):
            pose = str(cmd['pose'])
            parts = pose.split(',')
            if len(parts) != 3:
                raise ValueError('pose must be "x,y,yaw"')
            for p in parts:
                float(p)
            args.append(pose)
        return self.script('extend_map.sh', *args)

    def cmd_save(self, cmd):
        if self.mode not in ('new_map', 'extend'):
            raise ValueError('nothing to save: not mapping (start New map or Extend first)')
        name = self.need_map(cmd, must_exist=False)
        return self.script('save_map.sh', name, timeout=SCRIPT_TIMEOUT['save'])

    def cmd_stop(self, cmd):
        self.write_pose()
        return self.script('stop_navigation.sh', timeout=SCRIPT_TIMEOUT['stop'])

    def cmd_delete(self, cmd):
        name = self.need_map(cmd)
        if name == self.map and self.mode != 'idle':
            raise ValueError(f'{name} is in use; stop navigation first')
        backup = os.path.join(self.maps_dir, 'backup')
        os.makedirs(backup, exist_ok=True)
        stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        moved = []
        for ext in ('yaml', 'pgm', 'posegraph', 'data', 'missions.json', 'pose.json'):
            src = os.path.join(self.maps_dir, f'{name}.{ext}')
            if os.path.isfile(src):
                shutil.move(src, os.path.join(backup, f'{name}_deleted_{stamp}.{ext}'))
                moved.append(ext)
        return True, f'{name} moved to maps/backup ({", ".join(moved)})'

    def cmd_get_image(self, cmd):
        name = self.need_map(cmd)
        info = next((m for m in fleet_ops.list_maps(self.maps_dir) if m['name'] == name), None)
        if not info:
            raise ValueError(f'cannot read map {name}')
        meta = fleet_ops.read_map_yaml(os.path.join(self.maps_dir, name + '.yaml'))
        from PIL import Image
        img = Image.open(os.path.join(self.maps_dir, meta.get('image', name + '.pgm')))
        buf = io.BytesIO()
        img.save(buf, format='PNG')
        payload = {k: info[k] for k in ('width', 'height', 'resolution', 'origin', 'modified')}
        payload.update(map=name, png_b64=base64.b64encode(buf.getvalue()).decode())
        self.image_pub.publish(String(data=json.dumps(payload)))
        return True, f'image of {name} sent'

    def cmd_save_mission(self, cmd):
        name = self.need_map(cmd)
        mission = fleet_ops.validate_mission(cmd.get('mission'), self.mission_commands())
        fleet_ops.save_mission(self.maps_dir, name, mission)
        return True, f"mission {mission['name']} saved on {name}"

    def cmd_delete_mission(self, cmd):
        name = self.need_map(cmd)
        mid = cmd.get('mission_id')
        if not fleet_ops.valid_name(mid):
            raise ValueError('bad mission id')
        fleet_ops.delete_mission(self.maps_dir, name, mid)
        return True, f'mission {mid} deleted from {name}'


def main():
    rclpy.init()
    node = MapManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
