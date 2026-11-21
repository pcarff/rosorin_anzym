"""Named robot commands a mission waypoint may run (allowlist; the GCS only picks a name).

~/anzym_robot_ws/config/mission_commands.yaml (installed from the package default the first
time), for example:

    commands:
      beep:      {type: buzzer, freq: 2000, on_time: 0.1, off_time: 0.1, repeat: 2}
      log_point: {type: shell, argv: [bash, -c, "date -Is >> ~/mission_log.txt"], timeout: 5}

Types: buzzer (ros_robot_controller buzzer) and shell (argv list, no shell parsing of the
GCS input; only what is written in this file runs).
"""
import os
import shutil

import yaml

DEFAULT_FILE = os.path.join(os.path.dirname(__file__), 'mission_commands_default.yaml')


def load_commands(path: str) -> dict:
    """Commands from path; copies the packaged default there first if it does not exist."""
    if not os.path.isfile(path):
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            shutil.copyfile(DEFAULT_FILE, path)
        except OSError:
            path = DEFAULT_FILE
    try:
        with open(path) as f:
            data = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return {}
    cmds = data.get('commands') or {}
    return {k: v for k, v in cmds.items()
            if isinstance(v, dict) and v.get('type') in ('buzzer', 'shell')}
