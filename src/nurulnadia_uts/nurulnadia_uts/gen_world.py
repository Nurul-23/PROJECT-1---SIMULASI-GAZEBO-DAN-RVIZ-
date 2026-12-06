#!/usr/bin/env python3
"""Generate worlds/arena.sdf (Gazebo Sim). Jalankan: python3 gen_world.py [output.sdf]"""
import math
import os
import sys

try:
    from . import course as c
except ImportError:
    import course as c

COLORS = {'green': (0.1, 0.85, 0.1), 'red': (0.9, 0.1, 0.1), 'blue': (0.1, 0.3, 0.9),
          'wall': (0.65, 0.45, 0.25), 'stone': (0.62, 0.62, 0.65), 'floor': (0.93, 0.93, 0.93),
          'pad': (0.55, 0.38, 0.2), 'gold': (0.85, 0.68, 0.15), 'tileA': (0.93, 0.90, 0.82), 'grass': (0.22, 0.52, 0.18), 'sand': (0.82, 0.72, 0.50), 'asphalt': (0.17, 0.17, 0.19), 'white': (0.92, 0.92, 0.92), 'clay': (0.72, 0.52, 0.32), 'tileB': (0.40, 0.40, 0.48),
          'darkstone': (0.22, 0.20, 0.22), 'wood': (0.50, 0.34, 0.18), 'thatch': (0.78, 0.62, 0.25), 'darkwood': (0.30, 0.20, 0.10), 'bgreen': (0.2, 0.7, 0.3),
          'concrete': (0.58, 0.59, 0.62), 'yellow': (0.95, 0.80, 0.10),
          'dirt': (0.48, 0.33, 0.20), 'slate_ground': (0.30, 0.32, 0.37), 'cream': (0.86, 0.83, 0.72),
          'slate': (0.36, 0.38, 0.45), 'black': (0.02, 0.02, 0.02)}


def mat(col):
    r, g, b = COLORS[col]
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"


def box(sx, sy, sz):
    return f"<box><size>{sx} {sy} {sz}</size></box>"


def cyl(r, h):
    return f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"


def sph(r):
    return f"<sphere><radius>{r}</radius></sphere>"


def vis(name, geom, col, pose="0 0 0 0 0 0"):
    return f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>{mat(col)}</visual>'


def col(name, geom, pose="0 0 0 0 0 0"):
    return f'<collision name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry></collision>'


def model(name, x, y, z, body, yaw=0.0):
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{body}</link></model>\n')


def build():
    o = []
    # ---- lantai: pasir di luar arena, rumput di dalam, jalan mengikuti rute mobil ----
    o.append(model('ground', 0, 0, 0, vis('v', box(120, 80, 0.01), c.OUTSIDE_COLOR) + col('c', box(120, 80, 0.1), '0 0 -0.05 0 0 0')))
    o.append(model('floor', 0, 0, 0, vis('v', box(c.ARENA_W + 0.3, c.ARENA_H + 0.3, 0.02), c.FLOOR_COLOR)))
    # tutup segitiga lantai di luar dinding miring dengan warna tanah luar (supaya bentuk segi-delapan terlihat)
    k = c.CHAMFER
    pat = ''
    for n, (sx, sy) in enumerate([(1, 1), (-1, 1), (1, -1), (-1, -1)]):
        cx0, cy0 = sx * (c.HX - k / 2), sy * (c.HY - k / 2)
        out = 0.5 * (k / math.sqrt(2)) + 0.12
        px, py = cx0 + sx * out / math.sqrt(2) * 1.0, cy0 + sy * out / math.sqrt(2) * 1.0
        yaw = -math.pi / 4 if sx * sy > 0 else math.pi / 4
        pat += vis(f'cut{n}', box(k * math.sqrt(2) + 0.6, k / math.sqrt(2) + 0.5, 0.02), c.OUTSIDE_COLOR,
                   f'{px:.3f} {py:.3f} 0.002 0 0 {yaw:.4f}')
    if k > 0:
        o.append(model('corner_cut', 0, 0, 0, pat))
    pts = c.road_points()
    rd = ''.join(vis(f'a{k}', cyl(c.ROAD_W / 2, 0.024), c.ROAD_COLOR, f'{x:.3f} {y:.3f} 0 0 0 0') for k, (x, y) in enumerate(pts))
    o.append(model('road', 0, 0, 0, rd))
    # marka putus-putus di tengah jalan (mengikuti rute)
    mk, acc, k = '', 0.0, 0
    for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
        d = math.dist((x0, y0), (x1, y1))
        acc += d
        if acc >= 1.2:
            acc = 0.0
            yaw = math.atan2(y1 - y0, x1 - x0)
            mk += vis(f'm{k}', box(0.5, 0.1, 0.03), c.LANE_COLOR, f'{x1:.3f} {y1:.3f} 0 0 0 {yaw:.4f}')
            k += 1
    o.append(model('lane', 0, 0, 0, mk))
    # grid hitam di lantai (hanya visual, tanpa collision; di atas jalan + marka)
    gr = ''
    for k, (x0, y0, x1, y1) in enumerate(c.grid_lines()):
        L = math.dist((x0, y0), (x1, y1))
        gr += vis(f'g{k}', box(L if y0 == y1 else c.GRID_W, c.GRID_W if y0 == y1 else L, 0.004), c.GRID_COLOR,
                  f'{(x0 + x1) / 2:.3f} {(y0 + y1) / 2:.3f} 0.0145 0 0 0')
    o.append(model('grid', 0, 0, 0, gr))

    for i, (cx, cy, sx, sy, yaw) in enumerate(c.WALLS):
        g = box(sx, sy, c.WALL_H)
        o.append(model(f'wall_{i}', cx, cy, c.WALL_H / 2, vis('v', g, c.WALL_COLOR) + col('c', g), yaw))

    # ---- bola, objek, pad ----
    for side in ('left',):   # satu lapangan
        for i, (x, y, cname) in enumerate(c.balls(side)):
            g = sph(c.BALL_R)
            o.append(model(f'ball_{side}_{i}_{cname}', x, y, c.BALL_R, vis('v', g, cname) + col('c', g)))
        for j, (u, v) in enumerate(c.BLUE_BALLS):
            x, y = c.world_xy(u, v, side)
            g = sph(c.BLUE_BALL_R)
            o.append(model(f'start_ball_{side}_{j}', x, y, c.BLUE_BALL_R, vis('v', g, 'blue') + col('c', g)))
        for nm, (u, v), cn in (('blue_box', c.BLUE_BOX, 'blue'), ('green_box', c.GREEN_BOX, 'bgreen')):
            x, y = c.world_xy(u, v, side)
            g = box(*c.BOX_SIZE)
            o.append(model(f'{nm}_{side}', x, y, c.BOX_SIZE[2] / 2, vis('v', g, cn) + col('c', g)))
        x, y = c.world_xy(c.PAD[0], c.PAD[1], side)
        hb = vis('plank', box(c.PAD[2], c.PAD[3], 0.02), 'cream', f'{x:.3f} {y:.3f} 0.015 0 0 0')
        for k, (wx, wy, su, sv) in enumerate(c.hut_walls(side)):
            hb += vis(f'w{k}', box(su, sv, c.HUT_H), 'darkwood', f'{wx:.3f} {wy:.3f} {c.HUT_H / 2:.3f} 0 0 0')
            hb += col(f'wc{k}', box(su, sv, c.HUT_H), f'{wx:.3f} {wy:.3f} {c.HUT_H / 2:.3f} 0 0 0')
        rx, ry = c.world_xy(c.HUT_ROOF[0], c.HUT_ROOF[1], side)
        hb += vis('roof', box(1.8, c.HUT_ROOF[2], 0.06), c.ROOF_COLOR, f'{rx:.3f} {ry:.3f} 1.08 0 0 0')   # atap datar
        for k, (pu, pv) in enumerate(c.HUT_POSTS):
            px, py = c.world_xy(pu, pv, side)
            hb += vis(f'post{k}', cyl(0.06, 1.05), 'darkwood', f'{px:.3f} {py:.3f} 0.525 0 0 0')
        o.append(model(f'hut_{side}', 0, 0, 0, hb))

    head = '''<?xml version="1.0"?>
<sdf version="1.9">
<world name="castle_arena">
<physics name="default" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<scene><ambient>0.5 0.5 0.5 1</ambient><background>0.8 0.85 0.9 1</background><shadows>true</shadows><grid>false</grid><origin_visual>false</origin_visual></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -1</direction></light>
'''
    return head + ''.join(o) + '</world>\n</sdf>\n'


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'worlds', 'arena.sdf')
    with open(out, 'w') as f:
        f.write(build())
    print('tulis', out)


if __name__ == '__main__':
    main()
