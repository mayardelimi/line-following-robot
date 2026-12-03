#!/usr/bin/env python3
"""Draw the extra tracks and write the track list used by gazebo_launch.py.

    python3 tools/generate_tracks.py      # then: colcon build --packages-select line_maze_solver --symlink-install

A track is a list of steps, starting at `start` and heading along +x:
    ('line', metres)              go straight
    ('arc', radius_m, degrees)    curve, positive = left
    ('turn', degrees)             sharp corner, positive = left
To add a track, add an entry to TRACKS. Keep it inside the 40 x 40 m floor (-20 .. 20)
and keep parts of the line at least about 1 m apart.
"""
import json
import math
import os

import cv2
import numpy as np

FLOOR_M = 40.0
IMAGE_PX = 4096
LINE_PX = 5                     # about 5 cm, close to the default track
SCALE = IMAGE_PX / FLOOR_M      # pixels per metre
SPAWN_AHEAD_M = 0.2             # robot starts this far along the first straight

MODEL_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'line_path_ground_plane')

# tracks that come with the project: their textures are not generated here
BUILT_IN = {
    'default': {'texture': 'path_2_4096.png', 'x': 9.464182, 'y': 13.545395, 'yaw': 0.0},
    'sharp': {'texture': 'path_1_4096.png', 'x': -2.86, 'y': 0.70, 'yaw': 0.0},
}


def s_bend(radius, angle):
    return [('arc', radius, angle), ('arc', radius, -2 * angle), ('arc', radius, angle)]


TRACKS = {
    # S-bends that get tighter
    'curves': {'start': (-14.0, 0.0), 'steps': [
        ('line', 2), *s_bend(2.0, 45), *s_bend(1.5, 60), *s_bend(1.0, 75), *s_bend(0.7, 90), ('line', 3)]},
    # U-turns that get tighter
    'hairpins': {'start': (-3.0, -5.0), 'steps': [
        ('line', 6), ('arc', 1.2, 180), ('line', 6), ('arc', 1.0, -180), ('line', 6), ('arc', 0.8, 180),
        ('line', 6), ('arc', 0.6, -180), ('line', 6), ('arc', 0.45, 180), ('line', 4)]},
    # corners with no rounding at all
    'corners': {'start': (-10.0, -2.0), 'steps': [
        ('line', 4), ('turn', 90), ('line', 3), ('turn', -90), ('line', 3), ('turn', -90), ('line', 2),
        ('turn', 90), ('line', 2.5), ('turn', 60), ('line', 2), ('turn', -120), ('line', 2),
        ('turn', 60), ('line', 3)]},
}


def trace(start, steps, spacing=0.02):
    """Points (x, y) in metres along the track."""
    x, y = start
    heading = 0.0
    points = [(x, y)]
    for step in steps:
        if step[0] == 'turn':
            heading += math.radians(step[1])
            continue
        if step[0] == 'line':
            length, bend = step[1], 0.0
        else:
            bend = math.radians(step[2])
            length = step[1] * abs(bend)
        count = max(1, math.ceil(length / spacing))
        for _ in range(count):
            middle = heading + bend / count / 2
            x += length / count * math.cos(middle)
            y += length / count * math.sin(middle)
            heading += bend / count
            points.append((x, y))
    return points


def draw(points):
    assert all(abs(v) < FLOOR_M / 2 - 0.5 for p in points for v in p), 'track leaves the floor'
    image = np.zeros((IMAGE_PX, IMAGE_PX), np.uint8)
    shift = 4                                       # sub-pixel precision
    pixels = np.array([[(x + FLOOR_M / 2) * SCALE, (FLOOR_M / 2 - y) * SCALE] for x, y in points])
    cv2.polylines(image, [np.round(pixels * 2 ** shift).astype(np.int32)], False, 255,
                  LINE_PX, cv2.LINE_AA, shift)
    return cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)


def main():
    listing = dict(BUILT_IN)
    for name, track in TRACKS.items():
        points = trace(track['start'], track['steps'])
        texture = f'track_{name}.png'
        cv2.imwrite(os.path.join(MODEL_DIR, 'materials', 'textures', texture), draw(points))
        listing[name] = {'texture': texture, 'x': track['start'][0] + SPAWN_AHEAD_M,
                         'y': track['start'][1], 'yaw': 0.0}
        length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        print(f'{name}: {length:.1f} m, ends at ({points[-1][0]:.2f}, {points[-1][1]:.2f})')
    with open(os.path.join(MODEL_DIR, 'tracks.json'), 'w') as out:
        json.dump(listing, out, indent=2)
        out.write('\n')


if __name__ == '__main__':
    main()
