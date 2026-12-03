#!/usr/bin/env python3
"""Generate city_scenery/model.sdf: grass, a ring road, trees and buildings around the track.

Everything is a visual only (no collision), so the robot's physics are unchanged, and it all
stays outside the 40 x 40 m track floor (|x|, |y| > 20 m), so the line texture is untouched.
The camera's detection regions only see the floor within ~0.35 m of the robot, so the scenery
never enters them.

Run from the package root:  python3 tools/make_city_scenery.py
The layout is seeded, so running it again gives the same file.
"""
import math
import os
import random

FLOOR_HALF = 20.0             # track floor is 40 x 40 m, centred on the origin
VERGE = (20.0, 22.0)          # grass verge with trees between the floor and the road
ROAD = (22.0, 30.0)           # ring road, 8 m wide (two lanes)
SIDEWALK = (30.0, 33.0)
BLOCK_START = 34.0            # buildings start here
GRASS_SIZE = 260.0

ASPHALT = (0.17, 0.17, 0.18)
CONCRETE = (0.62, 0.61, 0.58)
CURB = (0.75, 0.75, 0.73)
GRASS = (0.25, 0.45, 0.18)
MARKING = (0.85, 0.70, 0.10)  # yellow, so no pure white object exists outside the line
FACADES = [(0.80, 0.72, 0.60), (0.66, 0.38, 0.30), (0.55, 0.55, 0.56), (0.86, 0.83, 0.76),
           (0.45, 0.50, 0.58), (0.74, 0.60, 0.45), (0.60, 0.65, 0.62)]
GLASS = (0.16, 0.24, 0.32)
ROOF = (0.30, 0.30, 0.31)
TRUNK = (0.36, 0.25, 0.15)
LEAVES = [(0.16, 0.38, 0.12), (0.22, 0.45, 0.16), (0.12, 0.30, 0.10), (0.30, 0.48, 0.18)]

visuals = []


def material(rgb, emissive=False):
    r, g, b = rgb
    return (f'<material><ambient>{r:.3f} {g:.3f} {b:.3f} 1</ambient>'
            f'<diffuse>{r:.3f} {g:.3f} {b:.3f} 1</diffuse>'
            f'<specular>0.05 0.05 0.05 1</specular></material>')


def visual(kind, pose, geometry, rgb, shadows=True):
    name = f'{kind}_{len(visuals)}'
    x, y, z, yaw = pose
    visuals.append(
        f'      <visual name="{name}">\n'
        f'        <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>\n'
        f'        <cast_shadows>{"true" if shadows else "false"}</cast_shadows>\n'
        f'        <geometry>{geometry}</geometry>\n'
        f'        {material(rgb)}\n'
        f'      </visual>')


def box(kind, x, y, z, sx, sy, sz, rgb, yaw=0.0, shadows=True):
    visual(kind, (x, y, z, yaw), f'<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>', rgb, shadows)


def ring(kind, inner, outer, z, thickness, rgb):
    """Square ring between half-widths inner and outer, as four flat boxes."""
    mid, width, length = (inner + outer) / 2, outer - inner, 2 * outer
    for sign in (1, -1):
        box(kind, 0, sign * mid, z, length, width, thickness, rgb, shadows=False)
        box(kind, sign * mid, 0, z, width, 2 * inner, thickness, rgb, shadows=False)


def tree(x, y, rng):
    height = rng.uniform(4.0, 7.0)
    trunk_h = height * 0.4
    leaves = rng.choice(LEAVES)
    visual('trunk', (x, y, trunk_h / 2, 0),
           f'<cylinder><radius>{0.12 + height * 0.02:.3f}</radius><length>{trunk_h:.3f}</length></cylinder>', TRUNK)
    if rng.random() < 0.35:            # conifer: a tall ellipsoid
        r = height * 0.22
        visual('leaves', (x, y, trunk_h + height * 0.3, 0),
               f'<ellipsoid><radii>{r:.3f} {r:.3f} {height * 0.38:.3f}</radii></ellipsoid>', leaves)
    else:                              # broadleaf: two overlapping spheres
        r = height * 0.28
        visual('leaves', (x, y, trunk_h + r * 0.8, 0), f'<sphere><radius>{r:.3f}</radius></sphere>', leaves)
        visual('leaves', (x + rng.uniform(-0.4, 0.4), y + rng.uniform(-0.4, 0.4), trunk_h + r * 1.5, 0),
               f'<sphere><radius>{r * 0.7:.3f}</radius></sphere>', leaves)


def building(cx, cy, sx, sy, height, rng):
    facade = rng.choice(FACADES)
    box('building', cx, cy, height / 2, sx, sy, height, facade)
    box('roof', cx, cy, height + 0.15, sx + 0.3, sy + 0.3, 0.3, ROOF)
    # one band of windows per storey (3 m), slightly proud of the walls
    floor = 3.0
    for k in range(int((height - 1.5) // floor)):
        z = 1.8 + k * floor
        box('windows', cx, cy, z, sx + 0.06, sy + 0.06, 1.3, GLASS, shadows=False)
    if rng.random() < 0.4:             # rooftop plant room
        box('roof', cx + rng.uniform(-sx / 5, sx / 5), cy + rng.uniform(-sy / 5, sy / 5), height + 1.3,
            sx * 0.3, sy * 0.3, 2.0, ROOF)


def street_lamp(x, y, toward_x, toward_y):
    box('lamp', x, y, 2.5, 0.12, 0.12, 5.0, (0.25, 0.25, 0.27))
    box('lamp', x + toward_x * 0.6, y + toward_y * 0.6, 5.0, 0.4 + abs(toward_x) * 0.8,
        0.4 + abs(toward_y) * 0.8, 0.12, (0.25, 0.25, 0.27))


def main():
    rng = random.Random(7)

    # ground layers, all below the track floor (z = 0) so nothing covers it
    box('grass', 0, 0, -0.03, GRASS_SIZE, GRASS_SIZE, 0.02, GRASS, shadows=False)
    ring('curb', FLOOR_HALF, FLOOR_HALF + 0.3, -0.01, 0.02, CURB)
    ring('road', *ROAD, -0.012, 0.02, ASPHALT)
    ring('sidewalk', *SIDEWALK, -0.008, 0.02, CONCRETE)

    # dashed centre line of the ring road
    mid = sum(ROAD) / 2
    d = -mid + 1.5
    while d < mid - 1.5:
        for sign in (1, -1):
            box('marking', d, sign * mid, -0.0015, 2.0, 0.15, 0.003, MARKING, shadows=False)
            box('marking', sign * mid, d, -0.0015, 0.15, 2.0, 0.003, MARKING, shadows=False)
        d += 4.0

    # trees on the verge between the floor and the road
    t = -FLOOR_HALF
    while t <= FLOOR_HALF:
        for sign in (1, -1):
            off = rng.uniform(-0.3, 0.3)
            tree(t + off, sign * 21.2, rng)
            tree(sign * 21.2, t + off, rng)
        t += rng.uniform(4.0, 6.0)

    # street lamps on the sidewalk, facing the road
    s = -28.0
    while s <= 28.0:
        for sign in (1, -1):
            street_lamp(s, sign * 30.6, 0, -sign)
            street_lamp(sign * 30.6, s, -sign, 0)
        s += 14.0

    # blocks of buildings on all four sides, with a small park in each corner
    for side in range(4):
        along = -BLOCK_START
        while along < BLOCK_START:
            width = rng.uniform(7.0, 13.0)
            depth = rng.uniform(8.0, 14.0)
            height = rng.choice([rng.uniform(6, 12), rng.uniform(10, 20), rng.uniform(18, 34)])
            a = along + width / 2
            n = BLOCK_START + 1.0 + depth / 2
            if side == 0:
                building(a, n, width, depth, height, rng)
            elif side == 1:
                building(-a, -n, width, depth, height, rng)
            elif side == 2:
                building(n, -a, depth, width, height, rng)
            else:
                building(-n, a, depth, width, height, rng)
            along += width + rng.uniform(1.5, 4.0)
    for cx in (1, -1):
        for cy in (1, -1):
            for _ in range(6):
                tree(cx * rng.uniform(36, 46), cy * rng.uniform(36, 46), rng)

    # a second, taller skyline further out so the horizon is not empty
    for k in range(28):
        angle = 2 * math.pi * k / 28 + rng.uniform(-0.05, 0.05)
        dist = rng.uniform(75, 95)
        sx, sy = rng.uniform(10, 18), rng.uniform(10, 18)
        building(dist * math.cos(angle), dist * math.sin(angle), sx, sy, rng.uniform(25, 60), rng)

    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, '..', 'city_scenery', 'model.sdf')
    with open(out, 'w') as f:
        f.write('<?xml version="1.0"?>\n'
                '<!-- Generated by tools/make_city_scenery.py: edit that script, not this file. -->\n'
                '<sdf version="1.9">\n'
                '  <model name="city_scenery">\n'
                '    <static>true</static>\n'
                '    <link name="link">\n'
                + '\n'.join(visuals) +
                '\n    </link>\n'
                '  </model>\n'
                '</sdf>\n')
    print(f'{len(visuals)} visuals -> {os.path.normpath(out)}')


if __name__ == '__main__':
    main()
