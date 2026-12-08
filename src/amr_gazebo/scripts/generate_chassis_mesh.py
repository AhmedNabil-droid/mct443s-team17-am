#!/usr/bin/env python3
"""
Generates a binary STL mesh matching the final Autodesk Inventor CAD assembly
for the MCT443s Team 17 3-wheel Differential Drive AMR chassis:
  - Rear width:          170.0 mm
  - Straight side length: 150.0 mm
  - Tapered front sides: 100.0 mm each at 30 deg inward
      -> nose forward length = 100 * cos(30 deg) = 86.6025 mm
      -> lateral taper/side  = 100 * sin(30 deg) = 50.0 mm
      -> flat front face     = 170 - 2*50 = 70.0 mm  (TOF400F mount face)
  - Total chassis length: 150.0 + 86.6025 = 236.6025 mm
  - Chassis height:       55.0 mm (extruded z = 0..0.055)

Origin (x=0, y=0) is placed at the REAR WHEEL AXLE (`base_link`):
  - Back face (`Car_Back`):  x = -40.0 mm  (axle is 40 mm from back)
  - Whole-body CoG (CAD):    x = +47.119 mm (87.119 mm from back, 85.003 mm from side)
  - Taper corners:           x = +110.0 mm
  - Ball wheel center:       x = +146.6025 mm (50 mm behind front flat face)
  - Front flat face (70 mm): x = +196.6025 mm
"""
import math
import os
import struct


def write_binary_stl(path: str, triangles):
    with open(path, 'wb') as f:
        header = b'AMR CAD Chassis (170x150mm + 100mm@30deg taper + 70mm front, h=55mm)'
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
                      rear_width: float = 0.170,
                      side_length: float = 0.150,
                      taper_side_length: float = 0.100,
                      taper_angle_deg: float = 30.0,
                      axle_from_back: float = 0.040,
                      height: float = 0.055):
    half_rear_w = rear_width / 2.0
    nose_len = taper_side_length * math.cos(math.radians(taper_angle_deg))
    taper_inward = taper_side_length * math.sin(math.radians(taper_angle_deg))
    front_width = rear_width - 2.0 * taper_inward
    half_front_w = front_width / 2.0

    x_back = -axle_from_back
    x_taper = x_back + side_length
    x_front = x_taper + nose_len

    # 6-vertex CCW convex hexagon footprint (with 70 mm flat nose)
    poly = [
        (x_back,  -half_rear_w),   # 0: rear-right
        (x_taper, -half_rear_w),   # 1: taper-right
        (x_front, -half_front_w),  # 2: front-right
        (x_front,  half_front_w),  # 3: front-left
        (x_taper,  half_rear_w),   # 4: taper-left
        (x_back,   half_rear_w),   # 5: rear-left
    ]

    z0, z1 = 0.0, height
    bot = [(x, y, z0) for x, y in poly]
    top = [(x, y, z1) for x, y in poly]

    tris = []
    # Top face (fan from vertex 0, CCW -> +Z)
    for i in range(1, len(poly) - 1):
        tris.append((top[0], top[i], top[i + 1]))
    # Bottom face (CW -> -Z)
    for i in range(1, len(poly) - 1):
        tris.append((bot[0], bot[i + 1], bot[i]))
    # Side walls
    n = len(poly)
    for i in range(n):
        j = (i + 1) % n
        tris.append((bot[i], bot[j], top[j]))
        tris.append((bot[i], top[j], top[i]))

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    write_binary_stl(out_path, tris)
    print(f'Wrote {out_path} ({len(tris)} triangles)')
    print(f'  Rear width:     {rear_width*1000:.1f} mm | Front face: {front_width*1000:.1f} mm')
    print(f'  Total length:   {(side_length + nose_len)*1000:.2f} mm '
          f'(back={x_back*1000:.1f} mm .. front=+{x_front*1000:.2f} mm)')
    print(f'  Chassis height: {height*1000:.1f} mm')


if __name__ == '__main__':
    pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    build_chassis_stl(os.path.join(pkg_dir, 'meshes', 'chassis.stl'))
