"""Swap the track in a running simulation, using Gazebo's own services (`gz service`).

The floor model is removed, created again with another image, and the robot is moved to
that track's start. Gazebo is paused meanwhile, so the robot cannot fall or drive off.
Needs the same GZ_PARTITION as the simulation (normally unset in both).
"""
import json
import math
import os
import re
import subprocess
import time

WORLD = 'line_follower'
FLOOR = 'ground_plane'
ROBOT = 'maze_bot'
ROBOT_Z = 0.034947
MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', FLOOR)


class TrackError(RuntimeError):
    pass


def load_tracks():
    """{name: {texture, x, y, yaw}}, the same list the launch file uses."""
    with open(os.path.join(MODEL_DIR, 'tracks.json')) as source:
        return json.load(source)


def _call(service, request_type, request, reply_type='gz.msgs.Boolean'):
    command = ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', request_type,
               '--reptype', reply_type, '--timeout', '3000', '--req', request]
    try:
        reply = subprocess.run(command, capture_output=True, text=True, timeout=10).stdout
    except FileNotFoundError:
        raise TrackError('The `gz` command was not found. Start the dashboard with ./run.sh '
                         'from a terminal where ROS 2 is sourced.') from None
    except subprocess.TimeoutExpired:
        reply = ''
    ok = 'data: true' in reply if reply_type == 'gz.msgs.Boolean' else bool(reply.strip())
    if not ok:
        raise TrackError(f'Gazebo did not answer "{service}". Is the simulation running?')
    return reply


def _scene():
    return _call('scene/info', 'gz.msgs.Empty', '', 'gz.msgs.Scene')


def current_track():
    """Name of the track on the floor now, or None if there is no simulation or no known floor."""
    try:
        scene = _scene()
    except TrackError:
        return None
    return next((name for name, track in load_tracks().items() if f'/{track["texture"]}"' in scene), None)


def _wait_for(condition, what, timeout=5.0):
    end = time.monotonic() + timeout
    while not condition(_scene()):
        if time.monotonic() > end:
            raise TrackError(f'Timed out while waiting for Gazebo to {what}.')
        time.sleep(0.2)


def _floor_sdf(texture):
    with open(os.path.join(MODEL_DIR, 'model.sdf')) as source:
        sdf = re.sub(r'<!--.*?-->', '', source.read(), flags=re.S)
    sdf = sdf.replace('track_long.png', texture)
    # buildings and trees that belong to this track (visuals only), from tools/make_city_tracks.py
    scenery = os.path.join(MODEL_DIR, 'scenery', texture.replace('.png', '.sdf'))
    if os.path.isfile(scenery):
        with open(scenery) as source:
            sdf = sdf.replace('</link>', source.read() + '</link>', 1)
    return sdf


def switch_track(name):
    """Put track `name` on the floor and move the robot to its start."""
    track = load_tracks()[name]
    _scene()                                                # fails early if nothing is running
    has_floor = lambda scene: f'name: "{FLOOR}"' in scene

    _call('control', 'gz.msgs.WorldControl', 'pause: true')
    try:
        if has_floor(_scene()):
            _call('remove', 'gz.msgs.Entity', f'name: "{FLOOR}" type: MODEL')
            _wait_for(lambda scene: not has_floor(scene), 'remove the old track')
        # json.dumps gives a correctly quoted protobuf text string
        _call('create', 'gz.msgs.EntityFactory', f'sdf: {json.dumps(_floor_sdf(track["texture"]))}')
        _wait_for(lambda scene: f'/{track["texture"]}"' in scene, 'load the new track')
        half = track['yaw'] / 2
        _call('set_pose', 'gz.msgs.Pose',
              f'name: "{ROBOT}" position {{x: {track["x"]} y: {track["y"]} z: {ROBOT_Z}}} '
              f'orientation {{z: {math.sin(half)} w: {math.cos(half)}}}')
    finally:
        _call('control', 'gz.msgs.WorldControl', 'pause: false')
