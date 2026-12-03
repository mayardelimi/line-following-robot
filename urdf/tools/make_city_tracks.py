#!/usr/bin/env python3
"""Turn each track floor into a city street: the line is painted on an asphalt road with
sidewalks and grass beside it, and buildings and trees stand along the road.

    python3 tools/make_city_tracks.py      # then: colcon build --packages-select line_maze_solver --symlink-install

For every track texture listed in ground_plane/tracks.json it writes:
  materials/textures/line_<texture>   the line alone (white on black). Used as the emissive map, so the
                                      line renders pure white exactly as before. Created once from the
                                      original texture and then used as the source of the line.
  materials/textures/<texture>        the city floor (albedo): road, sidewalks, grass, with the same line
                                      pixels blended on top
  scenery/<name>.sdf                  buildings and trees for that track, as <visual> elements only (no
                                      collision). gazebo_launch.py and the dashboard's track switch add them
                                      to the floor model, so they change together with the track.

Safety for the camera followers:
  * line geometry and colour are untouched (the emissive map is the original texture)
  * every floor colour except the line stays far below the white threshold (180), even in full sun
  * the road is at least ROAD_HALF_M wide on each side of the line, wider than the strip the camera
    detection regions see (~0.55 m each side), and nothing stands on the road or the sidewalk
"""
import json
import os
import random
import shutil

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FLOOR_DIR = os.path.join(HERE, '..', 'ground_plane')
TEXTURES = os.path.join(FLOOR_DIR, 'materials', 'textures')
SCENERY = os.path.join(FLOOR_DIR, 'scenery')

FLOOR_M = 40.0
ROAD_HALF_M = 1.1            # asphalt from the line out to here
CURB_M = 0.15
SIDEWALK_END_M = 2.0         # sidewalk from the curb to here, then grass
BUILDING_CLEAR_M = 2.1       # whole building footprint at least this far from any line
TREE_BAND_M = (1.6, 1.85)     # street trees stand on the outer part of the sidewalk
MAX_SCENERY_BYTES = 90_000   # the dashboard sends the floor SDF on a command line (limit 128 KiB)

# colours (BGR, 0-255). With the sun the floor renders about 1.25x these values; all stay < 150.
ASPHALT = (27, 27, 29)
CURB = (112, 115, 117)
SIDEWALK = (88, 96, 101)
JOINT = (72, 78, 82)
GRASS = (44, 98, 60)

FACADE_TINTS = [(0.95, 0.88, 0.76), (0.85, 0.55, 0.45), (0.80, 0.80, 0.82), (0.98, 0.95, 0.88),
                (0.70, 0.76, 0.86), (0.92, 0.78, 0.62), (0.78, 0.86, 0.80)]   # RGB, multiplies the facade
LEAVES = [(0.16, 0.38, 0.12), (0.22, 0.45, 0.16), (0.12, 0.30, 0.10), (0.30, 0.48, 0.18)]
FOOTPRINTS = (4, 6, 9, 12)      # square buildings, metres
STOREYS = (2, 3, 4, 6, 8)    # 3 m each


# ----------------------------------------------------------------------------- floor texture
def line_source(texture):
    """The line-only image (white on black); made from the original texture on the first run."""
    path = os.path.join(TEXTURES, 'line_' + texture)
    if not os.path.isfile(path):
        original = cv2.imread(os.path.join(TEXTURES, texture))
        if original is None or np.median(original) > 0:             # already a city floor, not a line image
            raise SystemExit(f'{path} is missing and {texture} is not a line on a black floor')
        shutil.copyfile(os.path.join(TEXTURES, texture), path)     # keep the exact original bytes
    return cv2.imread(path)


def distance_to_line(line_gray):
    """Distance in metres from every pixel to the line, at full resolution."""
    size = line_gray.shape[0]
    small = 1024
    mask = cv2.resize(line_gray, (small, small), interpolation=cv2.INTER_AREA) < 20
    dist = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5) * (FLOOR_M / small)
    return cv2.resize(dist, (size, size), interpolation=cv2.INTER_LINEAR), dist


def city_floor(line_bgr, dist, rng):
    size = line_bgr.shape[0]
    px = FLOOR_M / size
    floor = np.empty_like(line_bgr, dtype=np.float32)

    zones = [(dist < ROAD_HALF_M, ASPHALT),
             ((dist >= ROAD_HALF_M) & (dist < ROAD_HALF_M + CURB_M), CURB),
             ((dist >= ROAD_HALF_M + CURB_M) & (dist < SIDEWALK_END_M), SIDEWALK),
             (dist >= SIDEWALK_END_M, GRASS)]
    for mask, colour in zones:
        floor[mask] = colour

    # paving joints every 0.6 m on the sidewalk
    coords = np.arange(size) * px
    joints = ((coords % 0.6) < 0.025)
    joint_mask = (joints[None, :] | joints[:, None]) & zones[2][0]
    floor[joint_mask] = JOINT

    # gentle texture: blotchy grass, fine grain on asphalt
    low = cv2.resize(rng.normal(0, 1, (256, 256)).astype(np.float32), (size, size), interpolation=cv2.INTER_CUBIC)
    grain = cv2.resize(rng.normal(0, 1, (1024, 1024)).astype(np.float32), (size, size), interpolation=cv2.INTER_NEAREST)
    floor += (zones[3][0] * 10 * low)[..., None]
    floor += (zones[0][0] * 3 * grain)[..., None]
    floor = np.clip(floor, 0, 150)

    # the original line and its start/end markers on top, with their anti-aliased edges: where the
    # original pixel is fully lit (line or marker) it is copied exactly, and the floor only shows
    # through in proportion to how dark the original pixel is
    line = line_bgr.astype(np.float32)
    cover = line.max(axis=2, keepdims=True) / 255.0
    out = line + (1.0 - cover) * floor
    return np.round(out).astype(np.uint8)


# ----------------------------------------------------------------------------- facades
def facade_name(width, storeys):
    return f'facade_{width}m_{storeys}f.png'


def make_facades():
    """Grey facades with a window grid; the visual's colour tints them."""
    for width in FOOTPRINTS:
        cols = max(1, width // 3)
        for storeys in STOREYS:
            w, h = 64 * cols, 64 * storeys
            img = np.full((h, w, 3), 225, np.uint8)
            for r in range(storeys):
                for c in range(cols):
                    x0, y0 = c * 64 + 14, r * 64 + 14
                    if r == storeys - 1 and c == cols // 2:                 # entrance door
                        cv2.rectangle(img, (x0 + 4, y0 + 6), (x0 + 32, 63 + r * 64), (60, 50, 45), -1)
                        continue
                    cv2.rectangle(img, (x0, y0), (x0 + 36, y0 + 32), (95, 80, 65), -1)        # glass
                    cv2.rectangle(img, (x0, y0), (x0 + 36, y0 + 32), (170, 170, 170), 2)      # frame
                    cv2.line(img, (x0 + 18, y0), (x0 + 18, y0 + 32), (170, 170, 170), 2)
            cv2.imwrite(os.path.join(TEXTURES, facade_name(width, storeys)), img)


# ----------------------------------------------------------------------------- scenery SDF
def mat(rgb, texture=None):
    c = '%.2f %.2f %.2f 1' % rgb
    pbr = (f'<pbr><metal><albedo_map>model://ground_plane/materials/textures/{texture}</albedo_map>'
           f'<roughness>0.9</roughness><metalness>0</metalness></metal></pbr>') if texture else ''
    return f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse>{pbr}</material>'


class Scenery:
    def __init__(self):
        self.parts = []

    def add(self, pose, geometry, material):
        self.parts.append(f'<visual name="city_{len(self.parts)}"><pose>{pose}</pose>'
                          f'<geometry>{geometry}</geometry>{material}</visual>')

    def building(self, x, y, width, storeys, rng):
        h = storeys * 3.0
        self.add(f'{x:.2f} {y:.2f} {h / 2:.2f} 0 0 0', f'<box><size>{width} {width} {h}</size></box>',
                 mat(rng.choice(FACADE_TINTS), facade_name(width, storeys)))
        self.add(f'{x:.2f} {y:.2f} {h + 0.15:.2f} 0 0 0',
                 f'<box><size>{width + 0.3} {width + 0.3} 0.3</size></box>', mat((0.3, 0.3, 0.31)))

    def tree(self, x, y, rng):
        h = rng.uniform(3.5, 6.0)
        self.add(f'{x:.2f} {y:.2f} {h * 0.2:.2f} 0 0 0',
                 f'<cylinder><radius>0.12</radius><length>{h * 0.4:.2f}</length></cylinder>', mat((0.36, 0.25, 0.15)))
        self.add(f'{x:.2f} {y:.2f} {h * 0.62:.2f} 0 0 0', f'<sphere><radius>{h * 0.25:.2f}</radius></sphere>',
                 mat(rng.choice(LEAVES)))

    def text(self):
        return ''.join(self.parts)


def place_scenery(dist_small, rng):
    """Buildings where their whole footprint is clear of the road, then street and park trees."""
    n = dist_small.shape[0]
    cell = FLOOR_M / n
    to_px = lambda x, y: (int((x + FLOOR_M / 2) / cell), int((FLOOR_M / 2 - y) / cell))
    taken = np.zeros_like(dist_small, dtype=bool)
    scenery = Scenery()
    buildings = trees = 0

    # candidate centres on a 1 m grid, closest to the street first so buildings line the road
    grid = [(x, y) for x in np.arange(-18.5, 18.6, 1.0) for y in np.arange(-18.5, 18.6, 1.0)]
    rng.shuffle(grid)
    grid.sort(key=lambda p: round(float(dist_small[to_px(*p)[1], to_px(*p)[0]]), 0))
    for x, y in grid:
        for width in sorted(FOOTPRINTS, reverse=True):
            half = width / 2 + 0.75                      # keep a gap between buildings
            if abs(x) + width / 2 > 19.5 or abs(y) + width / 2 > 19.5:
                continue
            box = lambda h: tuple(max(0, min(n - 1, v)) for v in (*to_px(x - h, y + h), *to_px(x + h, y - h)))
            c0, r0, c1, r1 = box(width / 2)
            if dist_small[r0:r1 + 1, c0:c1 + 1].min() < BUILDING_CLEAR_M:
                continue
            c0, r0, c1, r1 = box(half)
            if taken[r0:r1 + 1, c0:c1 + 1].any():
                continue
            storeys = rng.choice(STOREYS[:2] if width == 4 else STOREYS[:3] if width == 6 else STOREYS)
            scenery.building(x, y, width, storeys, rng)
            taken[r0:r1 + 1, c0:c1 + 1] = True
            buildings += 1
            break

    # trees keep their crowns off the buildings
    taken = cv2.dilate(taken.astype(np.uint8), np.ones((int(1.6 / cell) * 2 + 1,) * 2, np.uint8)).astype(bool)

    # street trees on the sidewalk, about 6 m apart
    band = (dist_small >= TREE_BAND_M[0]) & (dist_small <= TREE_BAND_M[1]) & ~taken
    rows, cols = np.nonzero(band)
    order = list(range(len(rows)))
    rng.shuffle(order)
    placed = []
    for i in order:
        x, y = (cols[i] + 0.5) * cell - FLOOR_M / 2, FLOOR_M / 2 - (rows[i] + 0.5) * cell
        if abs(x) > 19.5 or abs(y) > 19.5 or any((x - a) ** 2 + (y - b) ** 2 < 36 for a, b in placed):
            continue
        placed.append((x, y))
    # park trees on open grass
    park = (dist_small > BUILDING_CLEAR_M) & ~taken
    rows, cols = np.nonzero(park)
    order = list(range(len(rows)))
    rng.shuffle(order)
    for i in order[:4000]:
        x, y = (cols[i] + 0.5) * cell - FLOOR_M / 2, FLOOR_M / 2 - (rows[i] + 0.5) * cell
        if abs(x) > 19.5 or abs(y) > 19.5 or any((x - a) ** 2 + (y - b) ** 2 < 16 for a, b in placed):
            continue
        placed.append((x, y))
    for x, y in placed:
        scenery.tree(x, y, rng)
        trees += 1
        if len(scenery.text()) > MAX_SCENERY_BYTES - 400:
            break
    return scenery.text(), buildings, trees


def main():
    with open(os.path.join(FLOOR_DIR, 'tracks.json')) as source:
        tracks = json.load(source)
    os.makedirs(SCENERY, exist_ok=True)
    make_facades()
    for name, track in tracks.items():
        texture = track['texture']
        rng = np.random.default_rng(sum(map(ord, texture)))
        prng = random.Random(texture)
        line = line_source(texture)
        dist, dist_small = distance_to_line(cv2.cvtColor(line, cv2.COLOR_BGR2GRAY))
        cv2.imwrite(os.path.join(TEXTURES, texture), city_floor(line, dist, rng))
        sdf, buildings, trees = place_scenery(dist_small, prng)
        assert len(sdf) <= MAX_SCENERY_BYTES, f'{name}: scenery too large ({len(sdf)} bytes)'
        with open(os.path.join(SCENERY, texture.replace('.png', '.sdf')), 'w') as out:
            out.write(sdf)
        print(f'{name}: {buildings} buildings, {trees} trees, {len(sdf) / 1000:.0f} kB of scenery')


if __name__ == '__main__':
    main()
