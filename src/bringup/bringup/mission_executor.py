"""Mission executor: drive a saved mission waypoint by waypoint, doing each waypoint's operation.

  /mission/command  std_msgs/String JSON:
      {"op": "start", "map": "office", "mission_id": "patrol"}
      {"op": "pause"} | {"op": "resume"} | {"op": "cancel"} | {"op": "continue"} |
      {"op": "skip"} | {"op": "retry"}
  /mission/state    (transient local) {"state", "map", "mission_id", "mission_name", "index",
                     "waypoints": [{"name", "status", "message"}], "message", "photos", "ts"}
  /mission/photo_request {"path"} -> /mission/photo {"path", "jpg_b64"}

States: idle, running, paused (by operator), waiting (wait-for-Continue operation),
failed (navigation failed twice: retry / skip / cancel), done, cancelled.

The mission must belong to the map navigation is running on (map_manager state). Missions
are read from the map's .missions.json when started. Photos go to
~/anzym_robot_ws/mission_photos/<mission>/<time>_<n>_<waypoint>.jpg (+ _depth.png).
"""
import base64
import datetime
import json
import math
import os
import re
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from bringup import fleet_ops
from bringup.mission_commands import load_commands

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
NAV_ATTEMPTS = 2


class Interrupted(Exception):
    """Raised inside the mission thread when the operator pauses or cancels."""


class MissionExecutor(Node):

    def __init__(self):
        super().__init__('mission_executor')
        self.maps_dir = os.path.expanduser(self.declare_parameter(
            'maps_dir', '~/anzym_robot_ws/maps').value)
        self.photos_dir = os.path.expanduser(self.declare_parameter(
            'photos_dir', '~/anzym_robot_ws/mission_photos').value)
        self.commands_file = os.path.expanduser(self.declare_parameter(
            'commands_file', '~/anzym_robot_ws/config/mission_commands.yaml').value)
        cb = ReentrantCallbackGroup()
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=cb)
        self.state_pub = self.create_publisher(String, '/mission/state', LATCHED)
        self.photo_pub = self.create_publisher(String, '/mission/photo', 10)
        self.buzzer_pub = None
        self.create_subscription(String, '/mission/command', self.on_command, 10, callback_group=cb)
        self.create_subscription(String, '/mission/photo_request', self.on_photo_request, 10,
                                 callback_group=cb)
        self.create_subscription(String, '/map_manager/state', self.on_map_state, LATCHED,
                                 callback_group=cb)
        self.create_subscription(Image, '/depth_cam/rgb0/image_raw', self.on_rgb,
                                 qos_profile_sensor_data, callback_group=cb)
        self.create_subscription(Image, '/depth_cam/depth0/image_raw', self.on_depth,
                                 qos_profile_sensor_data, callback_group=cb)
        self.lock = threading.Lock()
        self.wake = threading.Condition(self.lock)
        self.nav_map = (None, None)      # (mode, map) from map_manager
        self.rgb = self.depth = None
        self.mission = None
        self.thread = None
        self.request = None              # pause | cancel | continue | skip | retry | resume
        self.goal_handle = None
        self.st = {'state': 'idle', 'map': None, 'mission_id': None, 'mission_name': None,
                   'index': -1, 'waypoints': [], 'message': 'no mission', 'photos': []}
        self.publish()

    # ── inputs ────────────────────────────────────────────────────────
    def on_map_state(self, msg):
        try:
            s = json.loads(msg.data)
            self.nav_map = (s.get('mode'), s.get('map'))
        except ValueError:
            pass

    def on_rgb(self, msg):
        self.rgb = msg

    def on_depth(self, msg):
        self.depth = msg

    def publish(self, **changes):
        with self.lock:
            self.st.update(changes)
            self.st['ts'] = datetime.datetime.now().isoformat(timespec='seconds')
            data = json.dumps(self.st)
        self.state_pub.publish(String(data=data))

    def wp_status(self, i, status, message=''):
        with self.lock:
            self.st['waypoints'][i].update(status=status, message=message)
        self.publish()

    # ── commands ──────────────────────────────────────────────────────
    def on_command(self, msg):
        try:
            cmd = json.loads(msg.data)
            op = cmd['op']
        except (ValueError, KeyError, TypeError):
            return
        if op == 'start':
            self.start(cmd)
            return
        state = self.st['state']
        allowed = {
            'pause': ('running',), 'cancel': ('running', 'waiting', 'paused', 'failed'),
            'continue': ('waiting',), 'skip': ('paused', 'failed', 'waiting'),
            'retry': ('failed', 'paused'), 'resume': ('paused',),
        }
        if op not in allowed:
            self.publish(message=f'unknown op {op!r}')
            return
        if state not in allowed[op]:
            self.publish(message=f'cannot {op} while {state}')
            return
        with self.wake:
            self.request = op
            self.wake.notify_all()
        if op in ('pause', 'cancel'):
            self.cancel_nav()

    def start(self, cmd):
        if self.thread and self.thread.is_alive():
            self.publish(message='a mission is already active; cancel it first')
            return
        map_name, mid = cmd.get('map'), cmd.get('mission_id')
        mission = next((m for m in fleet_ops.load_missions(self.maps_dir, map_name or '')
                        if m.get('id') == mid), None) if fleet_ops.valid_name(map_name) else None
        if not mission:
            self.publish(message=f'mission {mid!r} not found on map {map_name!r}')
            return
        mode, active = self.nav_map
        if mode not in ('navigate', 'extend') or active != map_name:
            self.publish(message=f'navigation must be running on {map_name} '
                                 f'(now: {mode or "unknown"} {active or ""})'.strip())
            return
        try:
            mission = fleet_ops.validate_mission(mission, load_commands(self.commands_file))
        except ValueError as e:
            self.publish(message=f'mission invalid: {e}')
            return
        self.mission, self.request = mission, None
        self.publish(state='running', map=map_name, mission_id=mid, mission_name=mission['name'],
                     index=0, photos=[], message='starting',
                     waypoints=[{'name': w['name'], 'status': 'pending', 'message': ''}
                                for w in mission['waypoints']])
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    # ── mission loop ──────────────────────────────────────────────────
    def take_request(self, *ops):
        with self.lock:
            if self.request in ops:
                r, self.request = self.request, None
                return r
        return None

    def check(self):
        """Raise Interrupted if the operator paused or cancelled."""
        with self.lock:
            if self.request in ('pause', 'cancel'):
                raise Interrupted(self.request)

    def hold(self, state, message, ops):
        """Block in `state` until one of `ops` (or cancel) is requested; return it."""
        self.publish(state=state, message=message)
        with self.wake:
            while self.request not in ops + ('cancel',):
                self.wake.wait(0.5)
            r, self.request = self.request, None
        return r

    def run(self):
        wps = self.mission['waypoints']
        i = 0
        while i < len(wps):
            self.publish(state='running', index=i, message=f'waypoint {i + 1}/{len(wps)}')
            try:
                ok, why = self.navigate(i, wps[i])
                if not ok:
                    self.wp_status(i, 'failed', why)
                    r = self.hold('failed', f'waypoint {i + 1} failed: {why}. '
                                            'Retry, Skip or Cancel.', ('retry', 'skip'))
                    if r == 'cancel':
                        return self.end('cancelled', 'cancelled by operator')
                    if r == 'skip':
                        self.wp_status(i, 'skipped')
                        i += 1
                    continue
                self.wp_status(i, 'operating')
                result = self.operate(i, wps[i])
                if result == 'cancel':
                    return self.end('cancelled', 'cancelled by operator')
                self.wp_status(i, 'done' if result != 'skip' else 'skipped')
                i += 1
            except Interrupted as e:
                self.cancel_nav()
                if str(e) == 'cancel':
                    self.take_request('cancel')
                    self.wp_status(i, 'pending', 'cancelled')
                    return self.end('cancelled', 'cancelled by operator')
                self.take_request('pause')
                self.wp_status(i, 'pending', 'paused')
                r = self.hold('paused', f'paused at waypoint {i + 1}. Resume, Skip or Cancel.',
                              ('resume', 'retry', 'skip'))
                if r == 'cancel':
                    return self.end('cancelled', 'cancelled by operator')
                if r == 'skip':
                    self.wp_status(i, 'skipped')
                    i += 1
        self.end('done', f'mission complete ({len(wps)} waypoints)')

    def end(self, state, message):
        self.publish(state=state, message=message, index=-1)

    def navigate(self, i, wp):
        why = 'navigation failed'
        for attempt in range(1, NAV_ATTEMPTS + 1):
            self.check()
            self.wp_status(i, 'navigating', f'attempt {attempt}' if attempt > 1 else '')
            if not self.nav.wait_for_server(timeout_sec=5.0):
                return False, 'navigation is not running'
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x, goal.pose.pose.position.y = wp['x'], wp['y']
            goal.pose.pose.orientation.z = math.sin(wp['theta'] / 2)
            goal.pose.pose.orientation.w = math.cos(wp['theta'] / 2)
            handle = self.wait_future(self.nav.send_goal_async(goal), 10.0)
            if handle is None or not handle.accepted:
                why = 'goal rejected'
                continue
            self.goal_handle = handle
            result = self.wait_future(handle.get_result_async(), None)
            self.goal_handle = None
            status = result.status if result else GoalStatus.STATUS_UNKNOWN
            if status == GoalStatus.STATUS_SUCCEEDED:
                return True, ''
            self.check()  # a pause/cancel cancels the goal; report that, not a failure
            why = {GoalStatus.STATUS_ABORTED: 'navigation gave up (no path or no progress)',
                   GoalStatus.STATUS_CANCELED: 'goal cancelled'}.get(status, f'status {status}')
        return False, why

    def wait_future(self, future, timeout):
        """Wait for an rclpy future from this worker thread (executor spins elsewhere)."""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = None if timeout is None else time.monotonic() + timeout
        while not done.wait(0.2):
            if deadline and time.monotonic() > deadline:
                return None
        return future.result()

    def cancel_nav(self):
        handle = self.goal_handle
        if handle is not None:
            handle.cancel_goal_async()

    # ── operations ────────────────────────────────────────────────────
    def operate(self, i, wp):
        op = wp['op']
        kind = op['type']
        if kind == 'wait':
            secs = op.get('seconds', 0)
            if secs <= 0:
                self.wp_status(i, 'operating', 'waiting for Continue')
                r = self.hold('waiting', f'waypoint {i + 1}: press Continue', ('continue', 'skip'))
                return {'continue': 'ok'}.get(r, r)
            end = time.monotonic() + secs
            while time.monotonic() < end:
                self.check()
                self.wp_status(i, 'operating', f'waiting {end - time.monotonic():.0f} s')
                time.sleep(min(1.0, max(0.0, end - time.monotonic())))
            return 'ok'
        if kind == 'photo':
            path = self.take_photo(i, wp)
            self.wp_status(i, 'operating', f'photo {os.path.basename(path)}' if path else 'no image')
            return 'ok'
        if kind == 'command':
            ok, message = self.run_command(op['name'])
            self.wp_status(i, 'operating', message)
            return 'ok'
        return 'ok'

    def take_photo(self, i, wp):
        import cv2
        from cv_bridge import CvBridge
        img = self.rgb
        if img is None:
            return None
        bridge = CvBridge()
        folder = os.path.join(self.photos_dir, self.mission['id'])
        os.makedirs(folder, exist_ok=True)
        safe = re.sub(r'[^A-Za-z0-9_-]+', '_', wp['name'])[:30]
        stem = f"{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}_{i + 1:02d}_{safe}"
        path = os.path.join(folder, stem + '.jpg')
        cv2.imwrite(path, bridge.imgmsg_to_cv2(img, 'bgr8'), [cv2.IMWRITE_JPEG_QUALITY, 85])
        if self.depth is not None:
            try:
                cv2.imwrite(os.path.join(folder, stem + '_depth.png'),
                            bridge.imgmsg_to_cv2(self.depth, 'passthrough'))
            except Exception as e:  # noqa: BLE001 - depth is optional
                self.get_logger().warning(f'depth snapshot failed: {e}')
        rel = os.path.relpath(path, self.photos_dir)
        with self.lock:
            self.st['photos'] = (self.st['photos'] + [rel])[-50:]
        self.publish()
        return path

    def run_command(self, name):
        spec = load_commands(self.commands_file).get(name)
        if not spec:
            return False, f'unknown command {name}'
        if spec['type'] == 'buzzer':
            from ros_robot_controller_msgs.msg import BuzzerState
            if self.buzzer_pub is None:
                self.buzzer_pub = self.create_publisher(
                    BuzzerState, '/ros_robot_controller/set_buzzer', 1)
            self.buzzer_pub.publish(BuzzerState(
                freq=int(spec.get('freq', 2000)), on_time=float(spec.get('on_time', 0.1)),
                off_time=float(spec.get('off_time', 0.1)), repeat=int(spec.get('repeat', 1))))
            return True, f'{name}: buzzer'
        argv = [os.path.expanduser(str(a)) for a in spec.get('argv', [])]
        try:
            res = subprocess.run(argv, capture_output=True, text=True,
                                 timeout=float(spec.get('timeout', 30)))
        except (OSError, subprocess.TimeoutExpired) as e:
            return False, f'{name}: {e}'
        return res.returncode == 0, f'{name}: exit {res.returncode}'

    def on_photo_request(self, msg):
        try:
            rel = json.loads(msg.data)['path']
        except (ValueError, KeyError, TypeError):
            return
        path = os.path.realpath(os.path.join(self.photos_dir, rel))
        if not path.startswith(os.path.realpath(self.photos_dir) + os.sep) or not os.path.isfile(path):
            return
        with open(path, 'rb') as f:
            data = base64.b64encode(f.read()).decode()
        self.photo_pub.publish(String(data=json.dumps({'path': rel, 'jpg_b64': data})))


def main():
    rclpy.init()
    node = MissionExecutor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
