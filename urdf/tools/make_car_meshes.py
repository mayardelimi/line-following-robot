#!/usr/bin/env python3
"""Write the car body meshes in urdf/meshes/ (side profiles extruded across the width)."""
import math
import os

OUT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'meshes')

# (x, z) in the chassis frame; the ground is at z = -0.035
AXLE_Z, ARCH_R, SILL_Z = 0.055, 0.105, 0.005
FRONT_X, REAR_X = -0.055, -0.600


def arch(centre):
    """Wheel arch, from its rear foot over the top to its front foot."""
    start = math.asin((SILL_Z - AXLE_Z) / ARCH_R)
    angles = [math.pi - start + (2 * start - math.pi) * i / 14 for i in range(15)]
    return [(centre + ARCH_R * math.cos(a), AXLE_Z + ARCH_R * math.sin(a)) for a in angles]


BODY = ([(-0.750, 0.030), (-0.725, SILL_Z)] + arch(REAR_X) + arch(FRONT_X) +
        [(0.062, 0.015), (0.070, 0.040), (0.070, 0.090), (0.050, 0.120), (-0.020, 0.142),
         (-0.170, 0.170), (-0.640, 0.180), (-0.735, 0.172), (-0.750, 0.140)])
CABIN = [(-0.150, 0.165), (-0.275, 0.285), (-0.320, 0.298), (-0.500, 0.298), (-0.545, 0.285), (-0.655, 0.175)]
ROOF = [(-0.262, 0.280), (-0.300, 0.299), (-0.330, 0.308), (-0.490, 0.308), (-0.535, 0.298), (-0.560, 0.280)]


def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def triangulate(points):
    """Ear clipping for a simple polygon given counter-clockwise."""
    left, found = list(range(len(points))), []
    while len(left) > 3:
        for k in range(len(left)):
            i, j, m = left[k - 1], left[k], left[(k + 1) % len(left)]
            a, b, c = points[i], points[j], points[m]
            if cross(a, b, c) <= 1e-12:
                continue
            if any(cross(a, b, p) >= 0 and cross(b, c, p) >= 0 and cross(c, a, p) >= 0
                   for p in (points[n] for n in left if n not in (i, j, m))):
                continue
            found.append((i, j, m))
            del left[k]
            break
        else:
            raise ValueError('polygon cannot be triangulated')
    return found + [tuple(left)]


def normal(a, b, c):
    u, v = [b[i] - a[i] for i in range(3)], [c[i] - a[i] for i in range(3)]
    n = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
    length = math.sqrt(sum(x * x for x in n)) or 1.0
    return [x / length for x in n]


def write(name, profile, half_width):
    area = sum(cross((0, 0), profile[i - 1], profile[i]) for i in range(len(profile)))
    points = profile if area > 0 else profile[::-1]
    points = [(x, z + 1e-4 * (x + 0.33) ** 2) for x, z in points]    # no three points exactly in line
    left = [(x, half_width, z) for x, z in points]
    right = [(x, -half_width, z) for x, z in points]
    faces = []
    for i, j, k in triangulate(points):
        faces += [(right[i], right[j], right[k]), (left[i], left[k], left[j])]
    for i in range(len(points)):
        j = (i + 1) % len(points)
        faces += [(right[i], left[i], left[j]), (right[i], left[j], right[j])]
    with open(os.path.join(OUT, name + '.stl'), 'w') as out:
        out.write(f'solid {name}\n')
        for face in faces:
            out.write('facet normal %.6f %.6f %.6f\nouter loop\n' % tuple(normal(*face)))
            out.writelines('vertex %.6f %.6f %.6f\n' % p for p in face)
            out.write('endloop\nendfacet\n')
        out.write(f'endsolid {name}\n')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    write('car_body', BODY, 0.215)
    write('car_cabin', CABIN, 0.185)
    write('car_roof', ROOF, 0.189)
