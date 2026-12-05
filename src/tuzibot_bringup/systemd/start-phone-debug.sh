#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source .colcon/install/setup.bash

exec python3 - <<'PY'
import json
import os
from pathlib import Path

config = Path.home() / '.config/tuzibot'
relay = json.loads((config / 'cloud-relay-prod.private.json').read_text())
hardware = json.loads((config / 'phone-hardware.json').read_text())
os.environ['TUZIBOT_DEVICE_KEY'] = relay['TUZIBOT_DEVICE_KEY']
os.environ['TUZIBOT_RELAY_URL'] = relay['relay_url']
options = ['mode:=hardware', 'transport:=ble', 'enable_drive:=true', 'arm_on_ble:=true']
options.extend(f'{key}:={value}' for key, value in hardware.items())
os.execvp('ros2', ['ros2', 'launch', 'tuzibot_bringup', 'remote.launch.py', *options])
PY
