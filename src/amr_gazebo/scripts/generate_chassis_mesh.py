#!/usr/bin/env python3
"""
Generates a binary STL mesh for the 3-wheel Differential Drive AMR chassis:
  - Rear rectangle: rect_length = 100 mm (along X) x rect_width = 200 mm (along Y)
  - Front nose:     isosceles triangle (200 mm base, 30 deg half-angle -> 173.2 mm long)
  - Extruded height: chassis_height = 60 mm, resting on z = 0..height.

Origin (x=0, y=0) is placed at the REAR WHEEL AXLE, located 30 mm (3 cm) behind
the rectangle's CoG (and 80 mm behind the whole-body CoG):
  - Back edge:      x = -20.0 mm
  - Wheel axle:     x =   0.0 mm  (base_link)
  - Rectangle CoG:  x = +30.0 mm  (3 cm ahead of axle)
  - Whole-body CoG: x = +80.0 mm  (8 cm ahead of axle)
  - Triangle base:  x = +80.0 mm
  - Triangle tip:   x = +253.2 mm (total length = 273.2 mm, width = 200 mm)
"""
import math
import os
import struct


def write_binary_stl(path: str, triangles):
    with open(path, 'wb') as f:
        header = b'AMR Diff-Drive Chassis (100x200mm rect + 30deg front triangle)'
        f.write(header.ljust(80, b'\x00')[:80])
        f.write(struct.pack('<I', len(triangles)))
        for p1, p2, p3 in triangles:
            ux, uy, uz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
            vx, vy, vz = p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]
            nx = uy * vz - uz * vy
            ny = uz * vx - ux * vz
            nz = ux * vy - uy * vx
            norm = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
            f.write(struct.pack('<3f', nx / norm, ny / norm, nz / norm))
            f.write(struct.pack('<3f', *p1))
            f.write(struct.pack('<3f', *p2))
            f.write(struct.pack('<3f', *p3))
            f.write(struct.pack('<H', 0))


def build_chassis_stl(out_path: str,
                      rect_length: float = 0.100,
                      rect_width: float = 0.200,
                      taper_angle_deg: float = 30.0,
                      axle_behind_rect_cog: float = 0.030,
                      height: float = 0.060):
    half_w = rect_width / 2.0
    tri_len = half_w / math.tan(math.radians(taper_angle_deg))

    x_rect_cog = axle_behind_rect_cog
    x_back = x_rect_cog - rect_length / 2.0
    x_mid = x_rect_cog + rect_length / 2.0
    x_tip = x_mid + tri_len

    area_rect = rect_length * rect_width
    area_tri = 0.5 * rect_width * tri_len
    x_tri_cog = x_mid + tri_len / 3.0
    x_total_cog = (area_rect * x_rect_cog + area_tri * x_tri_cog) / (area_rect + area_tri)

    poly = [
        (x_back, -half_w),   # 0: rear-right
        (x_mid,  -half_w),   # 1: mid-right
        (x_tip,   0.0),      # 2: front nose tip
        (x_mid,   half_w),   # 3: mid-left
        (x_back,  half_w),   # 4: rear-left
    ]

    z0, z1 = 0.0, height
    bot = [(x, y, z0) for x, y in poly]
    top = [(x, y, z1) for x, y in poly]

    tris = []
    for i in range(1, len(poly) - 1):
        tris.append((top[0], top[i], top[i + 1]))
    for i in range(1, len(poly) - 1):
        tris.append((bot[0], bot[i + 1], bot[i]))
    n = len(poly)
    for i in range(n):
        j = (i + 1) % n
        tris.append((bot[i], bot[j], top[j]))
        tris.append((bot[i], top[j], top[i]))

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    write_binary_stl(out_path, tris)
    print(f'Wrote {out_path} ({len(tris)} triangles)')
    print(f'  Total length:   {(rect_length + tri_len)*1000:.1f} mm  '
          f'(back={x_back*1000:.1f} mm .. tip=+{x_tip*1000:.1f} mm), width={rect_width*1000:.1f} mm')
    print(f'  Rect CoG x:     +{x_rect_cog*1000:.1f} mm ahead of wheel axle')
    print(f'  Whole-body CoG: +{x_total_cog*1000:.1f} mm ahead of wheel axle')


if __name__ == '__main__':
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    build_chassis_stl(os.path.join(pkg_dir, 'meshes', 'chassis.stl'))
