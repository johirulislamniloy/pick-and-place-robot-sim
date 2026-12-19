#!/usr/bin/env python3
"""Room-based random world generator + offline geometric validator (Phase 1).

Separate from the original open-field ``worldgen.py``: existing worlds and the
open-field generator stay untouched.  Produces a 20x20 m world with two walled
coloured rooms, real door openings, room-centre GPS targets, safe object
placement and obstacle-induced navigation detours.

Offline A* results are validation evidence only.  The live mission still uses
SLAM/Nav2 on the robot.

Examples
--------
Generate a reproducible room world (separate filename):

    python3 tools/room_worldgen.py generate --seed 12345

Validate a generated room world by re-parsing its SDF:

    python3 tools/room_worldgen.py validate \
        --world src/rus2_description/worlds/room_random_world_seed12345.world

Check reproducibility:

    python3 tools/room_worldgen.py repro --seed 12345
"""
import argparse
import hashlib
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import worldgen as open_world  # noqa: E402  (reuse identical object/target blocks)
from worldgen_core import DATUM, obstacle_shape  # noqa: E402
from world_geometry import (  # noqa: E402
    INNER, WORLD_HALF, WALL_T, WALL_H, ROBOT_RADIUS, ROT_CLEAR, OBJECT_SIZE,
    GRASP_DIST, STAGING_DIST, CORRIDOR_LEN, CORRIDOR_WIDTH,
    SPAWN_CLEAR, MIN_OBSTACLE_GAP, WALL_GAP, GRID_RES, INFLATE_MARGIN,
    box_shape, circle_shape, object_shape, point_distance,
    shape_distance, segment_shape_distance, corridor_rect, corridor_pose,
    Grid, astar, path_length, path_min_clearance,
)

# ---- room-layout constants -------------------------------------------------
ROOM_INNER = 4.80              # clear interior width/height
ROOM_Y_LIMIT = 5.00            # random room-centre y range (+/- m)
DOOR_WIDTH_CHOICES = (1.40, 1.45, 1.50)
DOOR_WIDTH_MIN = 1.30
DOOR_WIDTH_MAX = 1.60
DOOR_JAMB_MIN = 0.35
DOOR_APPROACH_LEN = 1.50
DOOR_APPROACH_CLEAR = 0.60
DOOR_INSIDE_DEPTH = 0.90
DOOR_INSIDE_SIDE_MARGIN = 0.20
OBJECT_RADIUS_MIN = 1.40
OBJECT_RADIUS_MAX = 1.70
OBJECT_WALL_CLEAR = 0.60
OBJECT_DOOR_ROUTE_CLEAR = 0.80
CORRIDOR_WALL_CLEAR = 0.10
ROOM_CLEAR_MIN = 4.70
OBSTACLE_COUNT_MIN = 12
OBSTACLE_COUNT_MAX = 16
NAV2_INFLATION_RADIUS = 0.55   # nav2_params.yaml inflation_radius
DOOR_NAV2_MIN_BAND = 0.20
MEANINGFUL_EXTRA = 0.60
MEANINGFUL_RATIO = 1.12
MEANINGFUL_OBSTACLE_EXTRA = 0.40
TOTAL_OBSTACLE_EXTRA_MIN = 0.80
MAX_ATTEMPTS = 60
MAX_VALID_CANDIDATES = 3
BLOCKER_POINTS = 8
BLOCKER_COARSE_RES = 0.10
BLOCKER_FINE_TOP = 2
AXES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
SPAWN = (0.0, 0.0)


def _f3(v):
    return f'{float(v):.3f}'


def _local_cartesian():
    p = str(ROOT / 'src' / 'rus2_gps')
    if p not in sys.path:
        sys.path.insert(0, p)
    from rus2_gps.local_cartesian import Wgs84LocalCartesian
    return Wgs84LocalCartesian(DATUM['latitude'], DATUM['longitude'],
                               DATUM['altitude'])


def mission_choose_axis(dx, dy):
    """Same dominant-axis rule as the existing mission node."""
    if abs(dx) >= abs(dy):
        return (1.0 if dx >= 0 else -1.0, 0.0)
    return (0.0, 1.0 if dy >= 0 else -1.0)


# ---- room / wall / door geometry ------------------------------------------
def _sample_rooms(rng):
    red_side = rng.choice(('left', 'right'))
    rooms = []
    for color, side in (('red', red_side),
                        ('blue', 'right' if red_side == 'left' else 'left')):
        if side == 'left':
            x_min, x_max = -INNER, -INNER + ROOM_INNER
            inner_wall_x = x_max + WALL_T / 2.0
            outer_face_x = x_max + WALL_T
            inside_sign = -1.0
        else:
            x_min, x_max = INNER - ROOM_INNER, INNER
            inner_wall_x = x_min - WALL_T / 2.0
            outer_face_x = x_min - WALL_T
            inside_sign = 1.0
        cx = round((x_min + x_max) / 2.0, 3)
        cy = round(rng.uniform(-ROOM_Y_LIMIT, ROOM_Y_LIMIT), 3)
        y_min = round(cy - ROOM_INNER / 2.0, 3)
        y_max = round(cy + ROOM_INNER / 2.0, 3)
        door_w = round(rng.choice(DOOR_WIDTH_CHOICES), 3)
        max_off = ROOM_INNER / 2.0 - door_w / 2.0 - DOOR_JAMB_MIN
        door_cy = round(cy + rng.uniform(-max_off, max_off), 3)
        door_y_min = round(door_cy - door_w / 2.0, 3)
        door_y_max = round(door_cy + door_w / 2.0, 3)
        inner_face_x = round(x_max if side == 'left' else x_min, 3)
        outside_sign = -inside_sign
        outside_x = round(outer_face_x + outside_sign * 1.0, 3)
        span_min = round(cy - ROOM_INNER / 2.0 - WALL_T, 3)
        span_max = round(cy + ROOM_INNER / 2.0 + WALL_T, 3)
        walls = [
            {'name': f'{color}_room_south', 'room': f'{color}_room',
             'x': cx, 'y': round(cy - ROOM_INNER / 2.0 - WALL_T / 2.0, 3),
             'sx': ROOM_INNER, 'sy': WALL_T, 'height': WALL_H},
            {'name': f'{color}_room_north', 'room': f'{color}_room',
             'x': cx, 'y': round(cy + ROOM_INNER / 2.0 + WALL_T / 2.0, 3),
             'sx': ROOM_INNER, 'sy': WALL_T, 'height': WALL_H},
        ]
        bottom_len = round(door_y_min - span_min, 3)
        top_len = round(span_max - door_y_max, 3)
        walls.append({
            'name': f'{color}_room_inner_bottom', 'room': f'{color}_room',
            'x': round(inner_wall_x, 3),
            'y': round((span_min + door_y_min) / 2.0, 3),
            'sx': WALL_T, 'sy': bottom_len, 'height': WALL_H})
        walls.append({
            'name': f'{color}_room_inner_top', 'room': f'{color}_room',
            'x': round(inner_wall_x, 3),
            'y': round((door_y_max + span_max) / 2.0, 3),
            'sx': WALL_T, 'sy': top_len, 'height': WALL_H})
        door = {
            'room': f'{color}_room', 'color': color,
            'x_plane': round(inner_wall_x, 3),
            'inner_face_x': inner_face_x,
            'outer_face_x': round(outer_face_x, 3),
            'inside_sign': int(inside_sign),
            'outside_sign': int(outside_sign),
            'center_y': door_cy,
            'y_min': door_y_min, 'y_max': door_y_max,
            'width': door_w,
            'outside_x': outside_x,
            'outside_far_x': round(outer_face_x + outside_sign * DOOR_APPROACH_LEN, 3),
            'wall_span_min': span_min, 'wall_span_max': span_max,
        }
        rooms.append({
            'id': f'{color}_room', 'color': color, 'side': side,
            'center': {'x': cx, 'y': cy},
            'inner_bounds': {'x_min': round(x_min, 3), 'x_max': round(x_max, 3),
                             'y_min': y_min, 'y_max': y_max},
            'inner_width': ROOM_INNER, 'inner_height': ROOM_INNER,
            'wall_span_min': span_min, 'wall_span_max': span_max,
            'door': door, 'walls': walls,
        })
    return rooms


def _room_wall_list(rooms):
    walls = []
    for room in rooms:
        walls.extend(room['walls'])
    return walls


def _room_interior_shape(room):
    b = room['inner_bounds']
    return box_shape(room['id'] + '_interior',
                     (b['x_min'] + b['x_max']) / 2.0,
                     (b['y_min'] + b['y_max']) / 2.0,
                     b['x_max'] - b['x_min'], b['y_max'] - b['y_min'], WALL_H)


def _outer_wall_shapes():
    w = 2.0 * WORLD_HALF + WALL_T
    t, h = WALL_T, WALL_H
    return [
        box_shape('outer_north', 0.0, WORLD_HALF, w, t, h),
        box_shape('outer_south', 0.0, -WORLD_HALF, w, t, h),
        box_shape('outer_east', WORLD_HALF, 0.0, t, w, h),
        box_shape('outer_west', -WORLD_HALF, 0.0, t, w, h),
    ]


def _door_inside_zone_shape(room):
    door = room['door']
    sign = door['inside_sign']
    depth = DOOR_INSIDE_DEPTH
    cx = door['inner_face_x'] + sign * depth / 2.0
    cy = door['center_y']
    return box_shape(room['id'] + '_door_inside_zone', cx, cy, depth,
                     door['width'] + 2.0 * DOOR_INSIDE_SIDE_MARGIN, WALL_H)


def _sample_objects(rng, rooms):
    objects = {}
    for room in rooms:
        color = room['color']
        cx, cy = room['center']['x'], room['center']['y']
        b = room['inner_bounds']
        door = room['door']
        chosen = None
        for _ in range(2000):
            dist = round(rng.uniform(OBJECT_RADIUS_MIN, OBJECT_RADIUS_MAX), 3)
            base_axis = rng.choice(AXES)
            base_ang = math.atan2(base_axis[1], base_axis[0])
            delta = math.radians(rng.uniform(-20.0, 20.0))
            ang = base_ang + delta
            ox = round(cx + dist * math.cos(ang), 3)
            oy = round(cy + dist * math.sin(ang), 3)
            if not (b['x_min'] + OBJECT_WALL_CLEAR + OBJECT_SIZE / 2.0
                    <= ox <= b['x_max'] - OBJECT_WALL_CLEAR - OBJECT_SIZE / 2.0):
                continue
            if not (b['y_min'] + OBJECT_WALL_CLEAR + OBJECT_SIZE / 2.0
                    <= oy <= b['y_max'] - OBJECT_WALL_CLEAR - OBJECT_SIZE / 2.0):
                continue
            axis = mission_choose_axis(ox - cx, oy - cy)
            if axis != base_axis:
                continue
            obj = {'x': ox, 'y': oy, 'size': OBJECT_SIZE,
                   'axis': [axis[0], axis[1]]}
            obj_shape = object_shape(color, obj)
            # Centre rotation clearance and door-to-centre route clearance.
            if point_distance(obj_shape, cx, cy) < ROT_CLEAR:
                continue
            route_clear = segment_shape_distance(
                obj_shape, (cx, cy), (door['x_plane'], door['center_y']))
            if route_clear < OBJECT_DOOR_ROUTE_CLEAR:
                continue
            if shape_distance(obj_shape, _door_inside_zone_shape(room)) <= 0.0:
                continue
            rect = corridor_rect(obj, axis)
            if (rect.x - rect.hx < b['x_min'] + CORRIDOR_WALL_CLEAR
                    or rect.x + rect.hx > b['x_max'] - CORRIDOR_WALL_CLEAR
                    or rect.y - rect.hy < b['y_min'] + CORRIDOR_WALL_CLEAR
                    or rect.y + rect.hy > b['y_max'] - CORRIDOR_WALL_CLEAR):
                continue
            staging = corridor_pose(obj, axis, STAGING_DIST)
            grasp = corridor_pose(obj, axis, GRASP_DIST)
            margin = ROBOT_RADIUS + INFLATE_MARGIN
            if not all(b['x_min'] + margin <= p['x'] <= b['x_max'] - margin
                       and b['y_min'] + margin <= p['y'] <= b['y_max'] - margin
                       for p in (staging, grasp)):
                continue
            obj['target_id'] = 'gps_target_1' if color == 'red' else 'gps_target_2'
            obj['target_distance'] = dist
            obj['staging'] = staging
            obj['grasp'] = grasp
            obj['corridor'] = {
                'length': CORRIDOR_LEN, 'width': CORRIDOR_WIDTH,
                'cx': round(rect.x, 3), 'cy': round(rect.y, 3),
                'hx': round(rect.hx, 3), 'hy': round(rect.hy, 3),
            }
            obj['room_id'] = room['id']
            chosen = obj
            break
        if chosen is None:
            return None
        objects[color] = chosen
    return objects


# ---- obstacle placement ----------------------------------------------------
def _sample_obstacle(rng, idx):
    if rng.random() < 0.72:
        sx = round(rng.uniform(0.25, 1.00), 3)
        sy = round(rng.uniform(0.25, 0.80), 3)
        lim_x = INNER - WALL_GAP - sx / 2.0
        lim_y = INNER - WALL_GAP - sy / 2.0
        return {'name': f'obstacle_{idx:02d}', 'type': 'box',
                'x': round(rng.uniform(-lim_x, lim_x), 3),
                'y': round(rng.uniform(-lim_y, lim_y), 3),
                'sx': sx, 'sy': sy, 'height': 0.5}
    r = round(rng.uniform(0.15, 0.45), 3)
    lim = INNER - WALL_GAP - r
    return {'name': f'obstacle_{idx:02d}', 'type': 'cylinder',
            'x': round(rng.uniform(-lim, lim), 3),
            'y': round(rng.uniform(-lim, lim), 3),
            'radius': r, 'height': 0.5}


def _blocker_variant(rng, idx, x, y, kind):
    if kind == 'box':
        sx = round(rng.uniform(0.85, 1.00), 3)
        sy = round(rng.uniform(0.70, 0.80), 3)
        return {'name': f'obstacle_{idx:02d}', 'type': 'box',
                'x': round(x, 3), 'y': round(y, 3),
                'sx': sx, 'sy': sy, 'height': 0.5}
    r = round(rng.uniform(0.38, 0.45), 3)
    return {'name': f'obstacle_{idx:02d}', 'type': 'cylinder',
            'x': round(x, 3), 'y': round(y, 3),
            'radius': r, 'height': 0.5}


def _obstacle_allowed(shape, existing_shapes, wall_shapes, room_shapes,
                      door_list, object_shapes):
    rx = shape.hx if shape.kind == 'box' else shape.r
    ry = shape.hy if shape.kind == 'box' else shape.r
    if abs(shape.x) + rx > INNER - WALL_GAP + 1e-6:
        return False
    if abs(shape.y) + ry > INNER - WALL_GAP + 1e-6:
        return False
    if point_distance(shape, SPAWN[0], SPAWN[1]) < SPAWN_CLEAR - 1e-9:
        return False
    for other in existing_shapes:
        if shape_distance(shape, other) < MIN_OBSTACLE_GAP - 1e-9:
            return False
    for wall in wall_shapes:
        if shape_distance(shape, wall) < WALL_GAP - 1e-9:
            return False
    for room_shape in room_shapes:
        if shape_distance(shape, room_shape) <= 1e-9:
            return False
    for door in door_list:
        p1 = (door['outer_face_x'], door['center_y'])
        p2 = (door['outside_far_x'], door['center_y'])
        if segment_shape_distance(shape, p1, p2) < DOOR_APPROACH_CLEAR - 1e-9:
            return False
    for obj_shape in object_shapes:
        if shape_distance(shape, obj_shape) < 0.40 - 1e-9:
            return False
    return True


def _grid_plus_shape(base_grid, shape):
    """Copy a Grid's blocked cells and add one more inflated shape."""
    g = Grid.__new__(Grid)
    g.res = base_grid.res
    g.bounds = base_grid.bounds
    g.n = base_grid.n
    g.inflate = base_grid.inflate
    g.blocked = bytearray(base_grid.blocked)
    if shape.kind == 'box':
        rx, ry = shape.hx + g.inflate, shape.hy + g.inflate
    else:
        rx = ry = shape.r + g.inflate
    res = g.res
    bounds = g.bounds
    i0 = max(0, int(math.floor((shape.x - rx + bounds) / res)))
    i1 = min(g.n - 1, int(math.ceil((shape.x + rx + bounds) / res)))
    j0 = max(0, int(math.floor((shape.y - ry + bounds) / res)))
    j1 = min(g.n - 1, int(math.ceil((shape.y + ry + bounds) / res)))
    for j in range(j0, j1 + 1):
        y = -bounds + j * res
        row = j * g.n
        for i in range(i0, i1 + 1):
            x = -bounds + i * res
            if point_distance(shape, x, y) <= g.inflate:
                g.blocked[row + i] = 1
    return g


def _blocker_meets_detour(full_len, straight, walls_len):
    """Margined copy of the hard meaningful-detour thresholds."""
    obs_extra = full_len - walls_len
    total_extra = full_len - straight
    ratio = full_len / straight if straight > 1e-9 else 0.0
    return (obs_extra >= MEANINGFUL_OBSTACLE_EXTRA + 0.10 - 1e-9
            and total_extra >= MEANINGFUL_EXTRA + 0.10 - 1e-9
            and ratio >= MEANINGFUL_RATIO + 0.01 - 1e-9)


def _place_obstacles(rng, count, rooms, objects, wall_dicts):
    interior_walls = [box_shape(w['name'], w['x'], w['y'],
                                w['sx'], w['sy'], w['height'])
                      for w in wall_dicts]
    wall_shapes = _outer_wall_shapes() + interior_walls
    room_shapes = [_room_interior_shape(r) for r in rooms]
    obj_shapes = [object_shape(c, objects[c]) for c in ('red', 'blue')]
    doors = [r['door'] for r in rooms]
    result = []
    shapes = []

    def allowed(d):
        sh = obstacle_shape(d)
        return (sh, _obstacle_allowed(sh, shapes, interior_walls,
                                      room_shapes, doors, obj_shapes))

    # Two deliberate route blockers, one on each walls-only spawn route.
    # A candidate is accepted only after an actual offline A* detour check,
    # preventing an obstacle that merely sits on one arbitrary staircase path.
    wall_grid = Grid(wall_shapes)
    for room in rooms:
        c = room['center']
        goal = (c['x'], c['y'])
        path = astar(wall_grid, SPAWN, goal)
        if path is None:
            return None
        base_len = path_length(path)
        straight = math.hypot(goal[0] - SPAWN[0], goal[1] - SPAWN[1])
        eligible = [
            p for p in path
            if 1.30 <= math.hypot(p[0] - SPAWN[0], p[1] - SPAWN[1]) <= 4.20
            and abs(p[0]) <= 3.00
        ]
        if not eligible:
            return None
        if len(eligible) > BLOCKER_POINTS:
            idxs = sorted({
                int(round(i * (len(eligible) - 1) / (BLOCKER_POINTS - 1)))
                for i in range(BLOCKER_POINTS)})
            points = [eligible[i] for i in idxs]
        else:
            points = eligible
        # Rank candidates on a 0.10 m grid (fast), then verify the best two
        # on the exact 0.05 m validation grid used by the validator.
        base_grid_c = Grid(wall_shapes + shapes, res=BLOCKER_COARSE_RES)
        base_path_c = astar(base_grid_c, SPAWN, goal)
        if base_path_c is None:
            return None
        base_len_c = path_length(base_path_c)
        coarse = []
        for px, py in points:
            for kind in ('box', 'cylinder'):
                d = _blocker_variant(rng, len(result) + 1, px, py, kind)
                sh, ok = allowed(d)
                if not ok:
                    continue
                test_grid_c = _grid_plus_shape(base_grid_c, sh)
                test_path_c = astar(test_grid_c, SPAWN, goal)
                if test_path_c is None:
                    continue
                extra_c = path_length(test_path_c) - base_len_c
                coarse.append((extra_c, d, sh))
        if not coarse:
            return None
        coarse.sort(key=lambda item: item[0], reverse=True)
        base_grid_f = Grid(wall_shapes + shapes)
        best = None
        best_score = -1e18
        for _extra_c, d, sh in coarse[:BLOCKER_FINE_TOP]:
            test_grid = _grid_plus_shape(base_grid_f, sh)
            test_path = astar(test_grid, SPAWN, goal)
            if test_path is None:
                continue
            full_len = path_length(test_path)
            obs_extra = full_len - base_len
            is_mean = _blocker_meets_detour(full_len, straight, base_len)
            score = obs_extra + (1.0 if is_mean else 0.0)
            if score > best_score:
                best_score = score
                best = (d, sh)
        if best is None:
            return None
        result.append(best[0])
        shapes.append(best[1])

    attempts = 0
    while len(result) < count and attempts < 40000:
        attempts += 1
        d = _sample_obstacle(rng, len(result) + 1)
        sh, ok = allowed(d)
        if not ok:
            continue
        result.append(d)
        shapes.append(sh)
    if len(result) < count:
        return None
    return result


# ---- SDF build / parse -----------------------------------------------------
def _interior_walls_sdf(walls):
    parts = ['\n    <!-- interior room walls (physical collision geometry) -->\n',
             '    <model name="room_walls_interior">\n',
             '      <static>true</static>\n']
    for w in walls:
        h = w.get('height', WALL_H)
        z = h / 2.0
        s = f'<box><size>{_f3(w["sx"])} {_f3(w["sy"])} {_f3(h)}</size></box>'
        parts.append(f'''      <link name="{w['name']}">
        <pose>{_f3(w['x'])} {_f3(w['y'])} {_f3(z)} 0 0 0</pose>
        <collision name="c"><geometry>{s}</geometry></collision>
        <visual name="v"><geometry>{s}</geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/White</name>
          </script></material>
        </visual>
      </link>
''')
    parts.append('    </model>\n')
    return ''.join(parts)


def build_world(layout):
    text = open_world.build_world(layout)
    marker = '  </world>\n'
    if text.count(marker) != 1:
        raise ValueError('unexpected world wrapper from open_world.build_world')
    return text.replace(marker, _interior_walls_sdf(layout['walls']) + marker)


def _parse_box(geom):
    box = geom.find('box')
    if box is None:
        return None
    size = [float(v) for v in box.find('size').text.split()]
    return size


def parse_world(path):
    """Parse room-world SDF: datum, walls, obstacles, objects, markers."""
    root = ET.parse(path).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError('no <world> element')
    world_name = world.get('name')
    spherical = world.find('spherical_coordinates')
    datum = {}
    if spherical is not None:
        for tag, key in (('latitude_deg', 'latitude'),
                         ('longitude_deg', 'longitude'),
                         ('elevation', 'altitude'),
                         ('heading_deg', 'heading_deg')):
            el = spherical.find(tag)
            datum[key] = float(el.text) if el is not None else None
    obstacles, objects, markers, walls = [], {}, {}, []
    has_outer = False
    for model in world.findall('model'):
        name = model.get('name', '')
        if name == 'room_walls':
            has_outer = True
            continue
        if name == 'room_walls_interior':
            for link in model.findall('link'):
                pose = link.find('pose')
                vals = ([float(v) for v in pose.text.split()]
                        if pose is not None and pose.text else [0, 0, 0])
                coll = link.find('collision')
                geom = coll.find('geometry') if coll is not None else None
                size = _parse_box(geom) if geom is not None else None
                if size is None:
                    continue
                walls.append({'name': link.get('name', ''),
                              'x': vals[0], 'y': vals[1],
                              'sx': size[0], 'sy': size[1],
                              'height': size[2]})
            continue
        pose_el = model.find('pose')
        vals = ([float(v) for v in pose_el.text.split()]
                if pose_el is not None and pose_el.text else [0, 0, 0])
        x, y = vals[0], vals[1]
        if name.startswith('obstacle_'):
            link = model.find('link')
            coll = link.find('collision') if link is not None else None
            geom = coll.find('geometry') if coll is not None else None
            if geom is None:
                continue
            if geom.find('box') is not None:
                size = _parse_box(geom)
                obstacles.append({'name': name, 'type': 'box',
                                  'x': x, 'y': y, 'sx': size[0],
                                  'sy': size[1], 'height': size[2]})
            elif geom.find('cylinder') is not None:
                cyl = geom.find('cylinder')
                obstacles.append({
                    'name': name, 'type': 'cylinder', 'x': x, 'y': y,
                    'radius': float(cyl.find('radius').text),
                    'height': float(cyl.find('length').text)})
        elif name in ('red_box', 'blue_box'):
            objects[name.split('_')[0]] = {'x': x, 'y': y,
                                           'size': OBJECT_SIZE}
        elif name.startswith('gps_target_'):
            markers[name] = {'x': x, 'y': y}
    return {'world_name': world_name, 'datum': datum, 'has_outer': has_outer,
            'walls': walls, 'obstacles': obstacles, 'objects': objects,
            'markers': markers}


# ---- validation helpers ----------------------------------------------------
def _close(a, b, tol=1e-6):
    return abs(float(a) - float(b)) <= tol


def _door_wall_gap_check(interior_shapes, room):
    door = room['door']
    plane = door['x_plane']
    segs = [
        s for s in interior_shapes
        if s.kind == 'box' and abs(s.x - plane) <= 0.02
        and s.hx <= WALL_T / 2.0 + 0.01 and s.hy > 0.05
    ]
    if not segs:
        return False, 'no inner-wall segments found at door plane'
    intervals = sorted((s.y - s.hy, s.y + s.hy) for s in segs)
    tol = 0.015
    merged = []
    for a, b in intervals:
        if merged and a <= merged[-1][1] + tol:
            merged[-1] = (merged[-1][0], max(merged[-1][1], b))
        else:
            merged.append((a, b))
    gaps = [(merged[k][1], merged[k + 1][0])
            for k in range(len(merged) - 1)
            if merged[k + 1][0] - merged[k][1] > tol]
    span_min = room['wall_span_min']
    span_max = room['wall_span_max']
    cover_ok = (abs(merged[0][0] - span_min) <= tol
                and abs(merged[-1][1] - span_max) <= tol)
    if not cover_ok:
        return False, (f'inner wall span ({merged[0][0]:.3f}..'
                       f'{merged[-1][1]:.3f}) != expected '
                       f'({span_min:.3f}..{span_max:.3f})')
    if len(gaps) != 1:
        return False, f'expected exactly one door gap, found {len(gaps)}'
    ga, gb = gaps[0]
    width = gb - ga
    if (abs(ga - door['y_min']) > tol or abs(gb - door['y_max']) > tol
            or abs(width - door['width']) > tol):
        return False, (f'opening {ga:.3f}..{gb:.3f} ({width:.3f} m) != '
                       f'door {door["y_min"]:.3f}..{door["y_max"]:.3f} '
                       f'({door["width"]:.3f} m)')
    coverage = sum(b - a for a, b in merged)
    expected = (span_max - span_min) - door['width']
    if abs(coverage - expected) > 2.0 * tol:
        return False, f'wall coverage {coverage:.3f} != expected {expected:.3f}'
    return True, (f'opening {ga:.3f}..{gb:.3f}, width {width:.3f} m, '
                  f'wall coverage {coverage:.3f} m')


def _path_plane_crossings(path, plane_x):
    ys = []
    for x, y in path:
        if abs(x - plane_x) <= 1e-6:
            ys.append(y)
    for k in range(len(path) - 1):
        x0, y0 = path[k]
        x1, y1 = path[k + 1]
        if (x0 - plane_x) * (x1 - plane_x) < 0.0:
            t = (plane_x - x0) / (x1 - x0)
            ys.append(y0 + t * (y1 - y0))
    uniq = []
    for y in sorted(ys):
        if not uniq or abs(y - uniq[-1]) > 1e-5:
            uniq.append(y)
    return uniq


def validate_layout(layout, wall_boxes=None, wall_shapes=None,
                    obstacle_shapes=None, object_poses=None):
    checks, paths, metrics = [], {}, {}
    passed_checks = True

    def add(name, ok, detail):
        nonlocal passed_checks
        checks.append({'name': name, 'passed': bool(ok), 'detail': detail})
        if not ok:
            passed_checks = False
        return bool(ok)

    rooms_list = layout.get('rooms', [])
    rooms_by_color = {}
    for r in rooms_list:
        if r.get('color') in ('red', 'blue'):
            rooms_by_color[r['color']] = r
    if not add('exactly one red room and one blue room',
               len(rooms_list) == 2
               and set(rooms_by_color) == {'red', 'blue'},
               f'{len(rooms_list)} room(s): '
               f'{[r.get("color") for r in rooms_list]}'):
        return {'passed': False, 'checks': checks, 'paths': paths,
                'metrics': metrics}

    if wall_boxes is None:
        wall_boxes = layout.get('walls', [])
    interior_shapes = [
        box_shape(w['name'], w['x'], w['y'], w['sx'], w['sy'], w['height'])
        for w in wall_boxes]
    if wall_shapes is None:
        wall_shapes = _outer_wall_shapes() + interior_shapes
    if object_poses is None:
        object_poses = layout['objects']
    obj_shapes = {c: object_shape(c, object_poses[c])
                  for c in ('red', 'blue') if c in object_poses}
    if obstacle_shapes is None:
        obstacle_shapes = [obstacle_shape(o) for o in layout.get('obstacles', [])]
    all_shapes = list(wall_shapes) + list(obstacle_shapes) + list(obj_shapes.values())
    objs = layout['objects']
    targets = layout.get('targets', [])
    target_by_color = {t['color']: t for t in targets if t.get('color')}

    # ---- rooms / walls / doors -------------------------------------------
    add('room colours use opposite left/right sides',
        rooms_by_color['red']['side'] != rooms_by_color['blue']['side']
        and set(rooms_by_color[c]['side'] for c in ('red', 'blue'))
        == {'left', 'right'},
        f'red={rooms_by_color["red"]["side"]}, '
        f'blue={rooms_by_color["blue"]["side"]}')

    for color in ('red', 'blue'):
        room = rooms_by_color[color]
        b = room['inner_bounds']
        w = b['x_max'] - b['x_min']
        h = b['y_max'] - b['y_min']
        cx = (b['x_min'] + b['x_max']) / 2.0
        cy = (b['y_min'] + b['y_max']) / 2.0
        add(f'{color} room inner size >= {ROOM_CLEAR_MIN} m',
            w >= ROOM_CLEAR_MIN - 1e-9 and h >= ROOM_CLEAR_MIN - 1e-9,
            f'{w:.3f} x {h:.3f} m')
        add(f'{color} room centre matches interior bounds',
            _close(cx, room['center']['x'], 0.002)
            and _close(cy, room['center']['y'], 0.002),
            f'centre ({room["center"]["x"]:.3f}, {room["center"]["y"]:.3f})')
        add(f'{color} room lies inside 20x20 boundary',
            abs(b['x_min']) <= INNER + 1e-6
            and abs(b['x_max']) <= INNER + 1e-6
            and abs(b['y_min']) <= INNER + 1e-6
            and abs(b['y_max']) <= INNER + 1e-6,
            f'x {b["x_min"]:.3f}..{b["x_max"]:.3f}, '
            f'y {b["y_min"]:.3f}..{b["y_max"]:.3f}')

        door = room['door']
        add(f'{color} door width >= {DOOR_WIDTH_MIN} m',
            door['width'] >= DOOR_WIDTH_MIN - 1e-9
            and door['width'] <= DOOR_WIDTH_MAX + 1e-9,
            f'{door["width"]:.3f} m')
        nav2_band = door['width'] - 2.0 * NAV2_INFLATION_RADIUS
        metrics[f'{color}_door_nav2_inflation_band_m'] = round(nav2_band, 3)
        add(f'{color} door allows predicted Nav2 inflation band '
            f'>= {DOOR_NAV2_MIN_BAND} m',
            nav2_band >= DOOR_NAV2_MIN_BAND - 1e-9,
            f'width {door["width"]:.3f} m - 2 x '
            f'{NAV2_INFLATION_RADIUS:.2f} m = {nav2_band:.3f} m')
        add(f'{color} door faces the central arena',
            (room['side'] == 'left'
             and door['x_plane'] > room['center']['x']
             and door['outside_sign'] > 0
             and door['inside_sign'] < 0)
            or (room['side'] == 'right'
                and door['x_plane'] < room['center']['x']
                and door['outside_sign'] < 0
                and door['inside_sign'] > 0),
            f'side={room["side"]}, plane x={door["x_plane"]:.3f}')
        span = room['wall_span_max'] - room['wall_span_min']
        jamb_lo = door['y_min'] - room['wall_span_min']
        jamb_hi = room['wall_span_max'] - door['y_max']
        add(f'{color} door has >= {DOOR_JAMB_MIN} m jambs and valid wall span',
            jamb_lo >= DOOR_JAMB_MIN - 0.015
            and jamb_hi >= DOOR_JAMB_MIN - 0.015
            and _close(span, ROOM_INNER + 2.0 * WALL_T, 0.015),
            f'jamb_lo={jamb_lo:.3f}, jamb_hi={jamb_hi:.3f}, span={span:.3f}')
        gap_ok, gap_detail = _door_wall_gap_check(interior_shapes, room)
        add(f'{color} physical wall opening matches door metadata',
            gap_ok, gap_detail)
        south_ok = any(
            abs(s.x - cx) <= 0.02
            and abs(s.y - (b['y_min'] - WALL_T / 2.0)) <= 0.02
            and abs(s.hx - w / 2.0) <= 0.02
            and abs(s.hy - WALL_T / 2.0) <= 0.02
            and abs(s.height - WALL_H) <= 0.02
            for s in interior_shapes)
        north_ok = any(
            abs(s.x - cx) <= 0.02
            and abs(s.y - (b['y_max'] + WALL_T / 2.0)) <= 0.02
            and abs(s.hx - w / 2.0) <= 0.02
            and abs(s.hy - WALL_T / 2.0) <= 0.02
            and abs(s.height - WALL_H) <= 0.02
            for s in interior_shapes)
        add(f'{color} physical north/south room walls present',
            south_ok and north_ok,
            f'south={south_ok}, north={north_ok}, thickness={WALL_T} m, '
            f'height={WALL_H} m')

        centre = (room['center']['x'], room['center']['y'])
        interior = _room_interior_shape(room)
        wall_clear = min(point_distance(s, *centre) for s in wall_shapes)
        add(f'{color} room centre wall clearance >= {ROT_CLEAR} m',
            wall_clear >= ROT_CLEAR - 1e-9,
            f'nearest wall edge {wall_clear:.3f} m')
        metrics[f'{color}_centre_wall_clearance'] = round(wall_clear, 3)
        obj_clear = point_distance(obj_shapes[color], *centre)
        add(f'{color} room centre clear of object >= {ROT_CLEAR} m',
            obj_clear >= ROT_CLEAR - 1e-9,
            f'nearest object edge {obj_clear:.3f} m')
        metrics[f'{color}_centre_object_clearance'] = round(obj_clear, 3)

        # No random obstacle inside either room.
        inside_obs = [o for o, s in zip(layout.get('obstacles', []),
                                       obstacle_shapes)
                      if shape_distance(s, interior) <= 1e-9]
        add(f'{color} room interior obstacle-free',
            len(inside_obs) == 0,
            f'{len(inside_obs)} obstacle(s) inside room')

        # Object placement checks.
        obj = objs[color]
        target = target_by_color.get(color)
        if target is None:
            add(f'{color} room-centre GPS target exists', False, 'missing target')
            continue
        tpt = (target['x'], target['y'])
        add(f'{color} GPS target is the room centre',
            _close(tpt[0], room['center']['x'], 0.002)
            and _close(tpt[1], room['center']['y'], 0.002),
            f'target ({tpt[0]:.3f}, {tpt[1]:.3f})')
        s_obj = obj_shapes[color]
        d_obj = math.hypot(obj['x'] - tpt[0], obj['y'] - tpt[1])
        metrics[f'{color}_object_distance'] = round(d_obj, 3)
        add(f'{color} object distance {OBJECT_RADIUS_MIN}-{OBJECT_RADIUS_MAX} m',
            OBJECT_RADIUS_MIN - 1e-9 <= d_obj <= OBJECT_RADIUS_MAX + 1e-9,
            f'distance {d_obj:.3f} m')
        add(f'{color} object inside room with >= {OBJECT_WALL_CLEAR} m wall clearance',
            obj['x'] - OBJECT_SIZE / 2.0 >= b['x_min'] + OBJECT_WALL_CLEAR - 1e-9
            and obj['x'] + OBJECT_SIZE / 2.0 <= b['x_max'] - OBJECT_WALL_CLEAR + 1e-9
            and obj['y'] - OBJECT_SIZE / 2.0 >= b['y_min'] + OBJECT_WALL_CLEAR - 1e-9
            and obj['y'] + OBJECT_SIZE / 2.0 <= b['y_max'] - OBJECT_WALL_CLEAR + 1e-9,
            f'object ({obj["x"]:.3f}, {obj["y"]:.3f})')
        route_clear = segment_shape_distance(
            s_obj, tpt, (door['x_plane'], door['center_y']))
        metrics[f'{color}_object_door_route_clearance'] = round(route_clear, 3)
        add(f'{color} object clear of door-to-centre route >= {OBJECT_DOOR_ROUTE_CLEAR} m',
            route_clear >= OBJECT_DOOR_ROUTE_CLEAR - 1e-9,
            f'edge clearance {route_clear:.3f} m')
        zone_dist = shape_distance(s_obj, _door_inside_zone_shape(room))
        add(f'{color} object not in doorway zone',
            zone_dist > 0.0,
            f'distance to inside door zone {zone_dist:.3f} m')
        los_clear = min((segment_shape_distance(s, tpt, (obj['x'], obj['y']))
                         for s in wall_shapes + list(obstacle_shapes)
                         if s.name not in (f'{color}_box',)),
                        default=1e9)
        metrics[f'{color}_target_object_los_clearance'] = round(los_clear, 3)
        add(f'{color} room centre-to-object line of sight clear',
            los_clear >= 0.10 - 1e-9,
            f'nearest blocker {los_clear:.3f} m')

        axis = tuple(obj.get('axis', ()))
        expected_axis = mission_choose_axis(obj['x'] - tpt[0],
                                            obj['y'] - tpt[1])
        add(f'{color} approach axis matches mission dominant-axis rule',
            axis in AXES and axis == expected_axis,
            f'axis={axis}, mission_axis={expected_axis}')
        rect = corridor_rect(obj, axis if axis in AXES else (1, 0))
        rect_ok = (rect.x - rect.hx >= b['x_min'] + CORRIDOR_WALL_CLEAR - 1e-9
                   and rect.x + rect.hx <= b['x_max'] - CORRIDOR_WALL_CLEAR + 1e-9
                   and rect.y - rect.hy >= b['y_min'] + CORRIDOR_WALL_CLEAR - 1e-9
                   and rect.y + rect.hy <= b['y_max'] - CORRIDOR_WALL_CLEAR + 1e-9)
        add(f'{color} 0.90x1.10 m approach corridor inside room',
            rect_ok,
            f'centre ({rect.x:.3f},{rect.y:.3f}), '
            f'extent {2*rect.hx:.2f}x{2*rect.hy:.2f} m')
        for pose_name, dist in (('staging', STAGING_DIST),
                                ('grasp', GRASP_DIST)):
            p = obj[pose_name]
            expected = corridor_pose(obj, axis if axis in AXES else (1, 0), dist)
            clear = (min(point_distance(s, p['x'], p['y'])
                         for s in all_shapes) - ROBOT_RADIUS)
            add(f'{color} {pose_name} pose matches corridor and is clear',
                _close(p['x'], expected['x'], 0.003)
                and _close(p['y'], expected['y'], 0.003)
                and _close(p['yaw'], expected['yaw'], 0.01)
                and clear >= 0.02 - 1e-9,
                f'pose ({p["x"]:.3f},{p["y"]:.3f}) yaw={p["yaw"]:.3f}, '
                f'clearance {clear:.3f} m')
        add(f'{color} object within camera detection range',
            d_obj <= 4.0,
            f'{d_obj:.3f} m <= 4.0 m detector max_range')

    # ---- obstacles --------------------------------------------------------
    add('obstacle count 12..16',
        OBSTACLE_COUNT_MIN <= len(obstacle_shapes) <= OBSTACLE_COUNT_MAX,
        f'{len(obstacle_shapes)} obstacles')
    min_gap = 1e9
    for i in range(len(obstacle_shapes)):
        for j in range(i + 1, len(obstacle_shapes)):
            min_gap = min(min_gap, shape_distance(obstacle_shapes[i],
                                                  obstacle_shapes[j]))
    if len(obstacle_shapes) < 2:
        min_gap = 0.0
    metrics['min_obstacle_gap'] = round(min_gap, 3)
    add(f'obstacle spacing >= {MIN_OBSTACLE_GAP} m',
        min_gap >= MIN_OBSTACLE_GAP - 1e-9,
        f'min edge gap {min_gap:.3f} m')
    spawn_clear = min((point_distance(s, SPAWN[0], SPAWN[1])
                       for s in obstacle_shapes), default=1e9)
    metrics['spawn_clearance'] = round(spawn_clear, 3)
    add(f'spawn clearance >= {SPAWN_CLEAR} m',
        spawn_clear >= SPAWN_CLEAR - 1e-9,
        f'nearest obstacle {spawn_clear:.3f} m')
    bounds_ok = True
    for s in obstacle_shapes:
        rx = s.hx if s.kind == 'box' else s.r
        ry = s.hy if s.kind == 'box' else s.r
        if (abs(s.x) + rx > INNER - WALL_GAP + 0.005
                or abs(s.y) + ry > INNER - WALL_GAP + 0.005):
            bounds_ok = False
    add(f'obstacles inside boundary with >= {WALL_GAP} m outer-wall gap',
        bounds_ok,
        f'usable centre bound +/-{INNER - WALL_GAP:.2f} m before half-size')
    wall_gap_ok = True
    min_wall_gap = 1e9
    for s in obstacle_shapes:
        for w in interior_shapes:
            d = shape_distance(s, w)
            min_wall_gap = min(min_wall_gap, d)
            if d < WALL_GAP - 0.005:
                wall_gap_ok = False
    metrics['min_obstacle_wall_gap'] = round(min_wall_gap, 3)
    add(f'obstacles clear of room walls >= {WALL_GAP} m',
        wall_gap_ok,
        f'min edge gap {min_wall_gap:.3f} m')
    door_ok = True
    min_door_clear = 1e9
    for room in rooms_list:
        door = room['door']
        p1 = (door['outer_face_x'], door['center_y'])
        p2 = (door['outside_far_x'], door['center_y'])
        for s in obstacle_shapes:
            d = segment_shape_distance(s, p1, p2)
            min_door_clear = min(min_door_clear, d)
            if d < DOOR_APPROACH_CLEAR - 1e-9:
                door_ok = False
    metrics['min_obstacle_door_clearance'] = round(min_door_clear, 3)
    add(f'door approach zones obstacle-free >= {DOOR_APPROACH_CLEAR} m',
        door_ok,
        f'min obstacle clearance {min_door_clear:.3f} m')

    # ---- GPS target lat/lon roundtrip -----------------------------------
    target_ids_ok = (
        len(targets) == 2
        and set(t.get('id') for t in targets) == {'gps_target_1', 'gps_target_2'}
        and set(t.get('color') for t in targets) == {'red', 'blue'}
        and target_by_color.get('red', {}).get('id') == 'gps_target_1'
        and target_by_color.get('blue', {}).get('id') == 'gps_target_2')
    add('two room-centre GPS targets (red=1, blue=2)', target_ids_ok,
        f'targets={[(t.get("id"), t.get("color")) for t in targets]}')
    lc = _local_cartesian()
    gps_ok = True
    max_gps_err = 0.0
    for color in ('red', 'blue'):
        t = target_by_color.get(color)
        if t is None:
            gps_ok = False
            continue
        lat, lon, h = lc.reverse(t['x'], t['y'], 0.0)
        e, n, _u = lc.forward(lat, lon, h)
        err = math.hypot(e - t['x'], n - t['y'])
        max_gps_err = max(max_gps_err, err)
        if (t.get('lat') is None or t.get('lon') is None
                or abs(t['lat'] - round(lat, 9)) > 1e-9
                or abs(t['lon'] - round(lon, 9)) > 1e-9):
            gps_ok = False
    metrics['gps_roundtrip_error_m'] = max_gps_err
    add('GPS target lat/lon roundtrip', gps_ok and max_gps_err < 1e-6,
        f'max local-cartesian roundtrip error {max_gps_err:.2e} m')

    # ---- required collision-free offline A* routes ----------------------
    margin = ROBOT_RADIUS + INFLATE_MARGIN
    full_grid = Grid(all_shapes)
    wall_grid = Grid(wall_shapes)
    room_pt = {c: (rooms_by_color[c]['center']['x'],
                   rooms_by_color[c]['center']['y'])
               for c in ('red', 'blue')}
    door_pt = {c: (rooms_by_color[c]['door']['outside_far_x'],
                   rooms_by_color[c]['door']['center_y'])
               for c in ('red', 'blue')}
    stage_pt = {c: (object_poses[c]['staging']['x'],
                    object_poses[c]['staging']['y'])
                for c in ('red', 'blue')}

    routes = [
        ('spawn->red_room_centre', SPAWN, room_pt['red'], ('red',), True),
        ('spawn->blue_room_centre', SPAWN, room_pt['blue'], ('blue',), True),
        ('red_room_centre->blue_room_centre', room_pt['red'],
         room_pt['blue'], ('red', 'blue'), True),
        ('red_room_centre->red_staging', room_pt['red'],
         stage_pt['red'], (), False),
        ('blue_room_centre->blue_staging', room_pt['blue'],
         stage_pt['blue'], (), False),
        ('red_room_centre->red_door_outside', room_pt['red'],
         door_pt['red'], ('red',), False),
        ('blue_room_centre->blue_door_outside', room_pt['blue'],
         door_pt['blue'], ('blue',), False),
        ('red_staging->red_door_outside', stage_pt['red'],
         door_pt['red'], ('red',), False),
        ('blue_staging->blue_door_outside', stage_pt['blue'],
         door_pt['blue'], ('blue',), False),
        ('red_staging->blue_room_centre', stage_pt['red'],
         room_pt['blue'], ('red', 'blue'), False),
        ('blue_staging->red_room_centre', stage_pt['blue'],
         room_pt['red'], ('blue', 'red'), False),
    ]

    for name, start, goal, must_cross, complexity in routes:
        straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
        path = astar(full_grid, start, goal)
        if path is None:
            paths[name] = {
                'passed': False, 'straight_distance_m': round(straight, 3),
                'length_m': None, 'min_clearance_m': None,
                'waypoints': 0, 'door_crossings': {},
            }
            add(f'path {name}', False, 'NO collision-free path found')
            continue
        length = path_length(path)
        clear = path_min_clearance(path, all_shapes)
        crossing_info = {}
        cross_ok = True
        cross_parts = []
        for color in ('red', 'blue'):
            door = rooms_by_color[color]['door']
            ys = _path_plane_crossings(path, door['x_plane'])
            crossing_info[color] = [round(y, 3) for y in ys]
            if color in must_cross and not ys:
                cross_ok = False
                cross_parts.append(f'{color}: door not crossed')
            if ys:
                jc = min(min(y - door['y_min'], door['y_max'] - y)
                         for y in ys)
                cross_parts.append(
                    f'{color}: y={[round(y, 3) for y in ys]} '
                    f'min_jamb_clearance={jc:.3f}')
                if jc < margin - 1e-9:
                    cross_ok = False
            elif color not in must_cross:
                cross_parts.append(f'{color}: not crossed')
        entry = {
            'passed': bool(clear >= INFLATE_MARGIN - 1e-9 and cross_ok),
            'straight_distance_m': round(straight, 3),
            'length_m': round(length, 3),
            'min_clearance_m': round(clear, 3),
            'waypoints': len(path),
            'door_crossings': crossing_info,
        }
        if straight > 1e-9:
            entry['detour_extra_m'] = round(length - straight, 3)
            entry['detour_ratio'] = round(length / straight, 3)
        paths[name] = entry
        add(f'path {name}', entry['passed'],
            f'length {length:.3f} m, clearance {clear:.3f} m, '
            f'waypoints {len(path)}')
        add(f'door crossing legal on {name}', cross_ok,
            '; '.join(cross_parts) if cross_parts else 'no door plane crossing')
        if complexity and entry['passed']:
            wpath = astar(wall_grid, start, goal)
            if wpath is None:
                add(f'walls-only path {name}', False,
                    'NO walls-only path found')
            else:
                wlen = path_length(wpath)
                entry['walls_only_length_m'] = round(wlen, 3)
                entry['obstacle_extra_m'] = round(length - wlen, 3)
                add(f'walls-only path {name}', True,
                    f'length {wlen:.3f} m, full {length:.3f} m, '
                    f'obstacle-induced extra {length - wlen:.3f} m')

    # ---- path-complexity metrics and meaningful-detour rule -------------
    complexity_specs = [
        ('spawn_red', 'spawn->red_room_centre', SPAWN, room_pt['red']),
        ('spawn_blue', 'spawn->blue_room_centre', SPAWN, room_pt['blue']),
        ('red_blue', 'red_room_centre->blue_room_centre',
         room_pt['red'], room_pt['blue']),
    ]
    for key, route_name, start, goal in complexity_specs:
        entry = paths.get(route_name, {})
        straight = math.hypot(goal[0] - start[0], goal[1] - start[1])
        full_len = entry.get('length_m')
        walls_len = entry.get('walls_only_length_m')
        if full_len is None:
            continue
        extra = full_len - straight
        ratio = full_len / straight if straight > 1e-9 else float('inf')
        obs_extra = (full_len - walls_len) if walls_len is not None else None
        metrics[f'{key}_straight_m'] = round(straight, 3)
        metrics[f'{key}_full_m'] = round(full_len, 3)
        metrics[f'{key}_detour_extra_m'] = round(extra, 3)
        metrics[f'{key}_detour_ratio'] = round(ratio, 3)
        if walls_len is not None:
            metrics[f'{key}_walls_only_m'] = round(walls_len, 3)
        if obs_extra is not None:
            metrics[f'{key}_obstacle_extra_m'] = round(obs_extra, 3)

    def _meaningful(key):
        extra = metrics.get(f'{key}_detour_extra_m')
        ratio = metrics.get(f'{key}_detour_ratio')
        obs = metrics.get(f'{key}_obstacle_extra_m')
        if extra is None or ratio is None or obs is None:
            return False
        return (extra >= MEANINGFUL_EXTRA - 1e-9
                and ratio >= MEANINGFUL_RATIO - 1e-9
                and obs >= MEANINGFUL_OBSTACLE_EXTRA - 1e-9)

    red_meaningful = _meaningful('spawn_red')
    blue_meaningful = _meaningful('spawn_blue')
    meaningful_count = int(red_meaningful) + int(blue_meaningful)
    metrics['spawn_red_meaningful'] = red_meaningful
    metrics['spawn_blue_meaningful'] = blue_meaningful
    metrics['spawn_meaningful_count'] = meaningful_count
    metrics['both_spawn_routes_meaningful'] = bool(
        red_meaningful and blue_meaningful)
    add('at least one spawn route has meaningful detour', meaningful_count >= 1,
        f'red={red_meaningful}, blue={blue_meaningful}; need extra >= '
        f'{MEANINGFUL_EXTRA} m, ratio >= {MEANINGFUL_RATIO}, obstacle extra '
        f'>= {MEANINGFUL_OBSTACLE_EXTRA} m')
    obs_tot = (metrics.get('spawn_red_obstacle_extra_m', 0.0)
               + metrics.get('spawn_blue_obstacle_extra_m', 0.0))
    metrics['spawn_total_obstacle_extra_m'] = round(obs_tot, 3)
    add('total spawn obstacle-induced detour >= '
        f'{TOTAL_OBSTACLE_EXTRA_MIN} m',
        obs_tot >= TOTAL_OBSTACLE_EXTRA_MIN - 1e-9,
        f'red+blue obstacle-induced extra {obs_tot:.3f} m')

    return {
        'passed': passed_checks,
        'checks': checks,
        'paths': paths,
        'metrics': metrics,
    }


# ---- SDF + manifest consistency validator ----------------------------------
def validate_world(world_path, manifest_path):
    with open(manifest_path, 'r', encoding='utf-8') as f:
        layout = json.load(f)
    parsed = parse_world(world_path)
    extra = []

    def add(name, ok, detail):
        extra.append({'name': name, 'passed': bool(ok), 'detail': detail})

    add('world XML name matches manifest',
        parsed.get('world_name') == layout.get('world_name'),
        f'XML={parsed.get("world_name")!r}, '
        f'manifest={layout.get("world_name")!r}')
    add('world filename matches manifest',
        Path(world_path).name == layout.get('world_file'),
        f'file={Path(world_path).name!r}, '
        f'manifest={layout.get("world_file")!r}')
    add('20x20 m outer boundary walls present', parsed.get('has_outer'),
        'room_walls model found' if parsed.get('has_outer')
        else 'missing room_walls')

    sp = parsed.get('datum', {})
    datum_ok = (
        sp.get('latitude') is not None
        and _close(sp['latitude'], DATUM['latitude'], 1e-7)
        and _close(sp['longitude'], DATUM['longitude'], 1e-7)
        and _close(sp['heading_deg'], DATUM['heading_deg'], 1e-7))
    add('spherical_coordinates datum/heading match project datum', datum_ok,
        f'lat={sp.get("latitude")}, lon={sp.get("longitude")}, '
        f'heading={sp.get("heading_deg")}, elevation={sp.get("altitude")}')

    # Interior wall geometry consistency.
    m_walls = layout.get('walls', [])
    p_walls = parsed.get('walls', [])
    walls_ok = len(m_walls) == len(p_walls) and len(p_walls) > 0
    wall_bad = ''
    if walls_ok:
        p_by_name = {w['name']: w for w in p_walls}
        for mw in m_walls:
            pw = p_by_name.get(mw.get('name'))
            if pw is None:
                walls_ok = False
                wall_bad = f'missing {mw.get("name")}'
                break
            if (not _close(mw['x'], pw['x'], 0.002)
                    or not _close(mw['y'], pw['y'], 0.002)
                    or not _close(mw['sx'], pw['sx'], 0.002)
                    or not _close(mw['sy'], pw['sy'], 0.002)
                    or not _close(mw.get('height', WALL_H), pw['height'],
                                  0.002)):
                walls_ok = False
                wall_bad = f'geometry mismatch for {mw.get("name")}'
                break
    add('manifest room walls match world SDF interior walls', walls_ok,
        f'{len(p_walls)} physical wall boxes parsed'
        + (f' ({wall_bad})' if wall_bad else ''))

    # Obstacle geometry consistency.
    m_obs = layout.get('obstacles', [])
    p_obs = parsed.get('obstacles', [])
    obs_ok = len(m_obs) == len(p_obs)
    obs_bad = ''
    if obs_ok:
        p_by_name = {o.get('name'): o for o in p_obs}
        for a in m_obs:
            b = p_by_name.get(a.get('name'))
            if b is None:
                obs_ok = False
                obs_bad = f'missing {a.get("name")}'
                break
            if (a.get('type') != b.get('type')
                    or not _close(a['x'], b['x'], 0.002)
                    or not _close(a['y'], b['y'], 0.002)):
                obs_ok = False
                obs_bad = f'{a.get("name")} pose/type mismatch'
                break
            if b['type'] == 'box':
                if (not _close(a['sx'], b['sx'], 0.002)
                        or not _close(a['sy'], b['sy'], 0.002)):
                    obs_ok = False
                    obs_bad = f'{a.get("name")} size mismatch'
                    break
            elif not _close(a['radius'], b['radius'], 0.002):
                obs_ok = False
                obs_bad = f'{a.get("name")} radius mismatch'
                break
    add('manifest obstacles match world SDF', obs_ok,
        f'{len(p_obs)} obstacles parsed'
        + (f' ({obs_bad})' if obs_bad else ''))

    # Object geometry consistency.
    obj_ok = True
    obj_bad = ''
    for color in ('red', 'blue'):
        m = layout.get('objects', {}).get(color)
        p = parsed.get('objects', {}).get(color)
        if m is None or p is None:
            obj_ok = False
            obj_bad = f'missing {color} object'
        elif not _close(m['x'], p['x'], 0.002) or not _close(m['y'], p['y'], 0.002):
            obj_ok = False
            obj_bad = f'{color} object pose mismatch'
    add('manifest objects match world SDF', obj_ok,
        'red/blue box poses match' + (f' ({obj_bad})' if obj_bad else ''))

    # GPS target marker consistency.
    m_targets = layout.get('targets', [])
    markers = parsed.get('markers', {})
    markers_ok = len(markers) == len(m_targets)
    marker_bad = ''
    for t in m_targets:
        mk = markers.get(t.get('id'))
        if mk is None:
            markers_ok = False
            marker_bad = f'missing {t.get("id")}'
            break
        if not _close(mk['x'], t['x'], 0.002) or not _close(mk['y'], t['y'], 0.002):
            markers_ok = False
            marker_bad = f'{t.get("id")} pose mismatch'
            break
    add('GPS target markers match manifest', markers_ok,
        f'{len(markers)} marker(s) parsed'
        + (f' ({marker_bad})' if marker_bad else ''))

    # Rebuild geometry from parsed SDF walls/obstacles/objects, not manifest.
    merged_objects = {}
    ok_geo = True
    for color in ('red', 'blue'):
        p = parsed.get('objects', {}).get(color)
        m = layout.get('objects', {}).get(color)
        if p is None or m is None:
            ok_geo = False
            break
        o = dict(m)
        o['x'] = p['x']
        o['y'] = p['y']
        o['size'] = OBJECT_SIZE
        merged_objects[color] = o
    if not ok_geo:
        return ({'passed': False, 'checks': extra, 'paths': {}, 'metrics': {}},
                layout, parsed)

    wall_boxes = parsed.get('walls', [])
    interior_shapes = [
        box_shape(w['name'], w['x'], w['y'], w['sx'], w['sy'], w['height'])
        for w in wall_boxes]
    wall_shapes = _outer_wall_shapes() + interior_shapes
    obstacle_shapes = [obstacle_shape(o) for o in p_obs]
    val = validate_layout(layout, wall_boxes=wall_boxes,
                          wall_shapes=wall_shapes,
                          obstacle_shapes=obstacle_shapes,
                          object_poses=merged_objects)
    val['checks'] = extra + val['checks']
    val['passed'] = all(c['passed'] for c in val['checks'])
    return val, layout, parsed


# ---- generation orchestration ----------------------------------------------
def _try_layout(rng, seed, count):
    rooms = _sample_rooms(rng)
    objects = _sample_objects(rng, rooms)
    if objects is None:
        return None
    walls = _room_wall_list(rooms)
    obstacles = _place_obstacles(rng, count, rooms, objects, walls)
    if obstacles is None:
        return None
    lc = _local_cartesian()
    targets = []
    for room in rooms:
        color = room['color']
        c = room['center']
        obj = objects[color]
        lat, lon, _h = lc.reverse(c['x'], c['y'], 0.0)
        targets.append({
            'id': 'gps_target_1' if color == 'red' else 'gps_target_2',
            'color': color,
            'room': room['id'],
            'x': c['x'], 'y': c['y'],
            'lat': round(lat, 9), 'lon': round(lon, 9),
            'distance': round(math.hypot(c['x'] - obj['x'],
                                         c['y'] - obj['y']), 3),
        })
    return {
        'phase': 1,
        'seed': int(seed),
        'generator': 'tools/room_worldgen.py',
        'world_name': f'room_random_world_seed{seed}',
        'world_file': f'room_random_world_seed{seed}.world',
        'world_size': 2.0 * WORLD_HALF,
        'wall_thickness': WALL_T,
        'room_clear_size': ROOM_INNER,
        'datum': dict(DATUM),
        'door_limits': {
            'generated_choices': list(DOOR_WIDTH_CHOICES),
            'validated_min_width': DOOR_WIDTH_MIN,
            'validated_max_width': DOOR_WIDTH_MAX,
            'jamb_min': DOOR_JAMB_MIN,
            'predicted_nav2_inflation_radius': NAV2_INFLATION_RADIUS,
            'predicted_nav2_centre_band_min': DOOR_NAV2_MIN_BAND,
        },
        'robot': {
            'radius': ROBOT_RADIUS,
            'rotation_clearance': ROT_CLEAR,
            'base_length': 0.40,
            'base_width': 0.25,
            'grasp_dist': GRASP_DIST,
            'staging_dist': STAGING_DIST,
            'approach_corridor': {'length': CORRIDOR_LEN,
                                  'width': CORRIDOR_WIDTH},
        },
        'spawn': {'x': SPAWN[0], 'y': SPAWN[1], 'yaw': 0.0},
        'rooms': rooms,
        'walls': walls,
        'obstacle_count': len(obstacles),
        'obstacles': obstacles,
        'objects': objects,
        'targets': targets,
        'path_complexity_thresholds': {
            'meaningful_extra_m': MEANINGFUL_EXTRA,
            'meaningful_ratio': MEANINGFUL_RATIO,
            'meaningful_obstacle_extra_m': MEANINGFUL_OBSTACLE_EXTRA,
            'total_spawn_obstacle_extra_m': TOTAL_OBSTACLE_EXTRA_MIN,
            'navigation_note': ('offline A* used only for geometric '
                                'validation; live mission uses SLAM + Nav2'),
        },
    }


def _layout_score(layout):
    m = layout.get('validation', {}).get('metrics', {})

    def g(k, default=0.0):
        v = m.get(k)
        return float(default) if v is None else float(v)

    score = 0.0
    meaningful = 0
    for key in ('spawn_red', 'spawn_blue'):
        extra = g(f'{key}_detour_extra_m')
        ratio = g(f'{key}_detour_ratio', 1.0)
        obs = g(f'{key}_obstacle_extra_m')
        if (extra >= MEANINGFUL_EXTRA - 1e-9
                and ratio >= MEANINGFUL_RATIO - 1e-9
                and obs >= MEANINGFUL_OBSTACLE_EXTRA - 1e-9):
            meaningful += 1
            score += 20.0
        score += min(obs, 3.0) * 4.0
        if extra > 3.5:
            score -= (extra - 3.5) * 1.0
    if meaningful == 2:
        score += 15.0
    score += min(g('spawn_red_obstacle_extra_m'),
                 g('spawn_blue_obstacle_extra_m')) * 3.0
    score += min(g('red_blue_obstacle_extra_m'), 2.5) * 2.0
    if g('red_blue_obstacle_extra_m') >= 0.20:
        score += 4.0
    max_ratio = max(g('spawn_red_detour_ratio', 1.0),
                    g('spawn_blue_detour_ratio', 1.0))
    if max_ratio > 1.8:
        score -= (max_ratio - 1.8) * 6.0
    return score


def _spawn_detour_precheck(layout):
    """Fast generation gate: only the two spawn-route detour checks."""
    interior_shapes = [
        box_shape(w['name'], w['x'], w['y'], w['sx'], w['sy'], w['height'])
        for w in layout.get('walls', [])]
    wall_shapes = _outer_wall_shapes() + interior_shapes
    obstacle_shapes = [obstacle_shape(o) for o in layout.get('obstacles', [])]
    object_shapes = [object_shape(c, layout['objects'][c])
                     for c in ('red', 'blue')]
    all_shapes = wall_shapes + obstacle_shapes + object_shapes
    wall_grid = Grid(wall_shapes)
    full_grid = Grid(all_shapes)
    room_by_color = {r['color']: r for r in layout.get('rooms', [])}
    details = {}
    meaningful = 0
    total_obs_extra = 0.0
    for color in ('red', 'blue'):
        room = room_by_color.get(color)
        if room is None:
            return False, {'reason': f'missing {color} room', 'routes': details}
        c = room['center']
        goal = (c['x'], c['y'])
        straight = math.hypot(goal[0] - SPAWN[0], goal[1] - SPAWN[1])
        wall_path = astar(wall_grid, SPAWN, goal)
        full_path = astar(full_grid, SPAWN, goal)
        if wall_path is None or full_path is None:
            return False, {'reason': f'{color} spawn route disconnected',
                           'routes': details}
        walls_len = path_length(wall_path)
        full_len = path_length(full_path)
        extra = full_len - straight
        ratio = full_len / straight if straight > 1e-9 else 0.0
        obs_extra = full_len - walls_len
        is_mean = (obs_extra >= MEANINGFUL_OBSTACLE_EXTRA - 1e-9
                   and extra >= MEANINGFUL_EXTRA - 1e-9
                   and ratio >= MEANINGFUL_RATIO - 1e-9)
        meaningful += int(is_mean)
        total_obs_extra += obs_extra
        details[color] = {
            'straight_m': round(straight, 3),
            'walls_only_m': round(walls_len, 3),
            'full_m': round(full_len, 3),
            'detour_extra_m': round(extra, 3),
            'detour_ratio': round(ratio, 3),
            'obstacle_extra_m': round(obs_extra, 3),
            'meaningful': is_mean,
        }
    passed = (meaningful >= 1
              and total_obs_extra >= TOTAL_OBSTACLE_EXTRA_MIN - 1e-9)
    return passed, {
        'meaningful_count': meaningful,
        'total_obstacle_extra_m': round(total_obs_extra, 3),
        'routes': details,
    }


def generate(seed, obstacle_count=None, max_attempts=MAX_ATTEMPTS,
             max_candidates=MAX_VALID_CANDIDATES):
    if obstacle_count is None:
        count = random.Random((int(seed) << 1) ^ 0x5EED).randint(
            OBSTACLE_COUNT_MIN, OBSTACLE_COUNT_MAX)
    else:
        count = int(obstacle_count)
        if not OBSTACLE_COUNT_MIN <= count <= OBSTACLE_COUNT_MAX:
            raise ValueError(
                f'obstacle count must be {OBSTACLE_COUNT_MIN}..'
                f'{OBSTACLE_COUNT_MAX}')
    best_layout = None
    best_score = -1e18
    valid_candidates = 0
    last_reason = 'no candidate produced'
    for attempt in range(max_attempts):
        rng = random.Random(
            ((int(seed) & 0xFFFFFFFF) << 32)
            ^ ((attempt + 1) * 0x9E3779B1) ^ 0xC0FFEE)
        layout = _try_layout(rng, int(seed), count)
        if layout is None:
            last_reason = 'layout sampling failed'
            continue
        layout['attempt'] = attempt
        pre_ok, pre = _spawn_detour_precheck(layout)
        if not pre_ok:
            last_reason = ('spawn detour precheck failed: '
                           f'{pre.get("reason", pre)}')
            continue
        val = validate_layout(layout)
        if not val['passed']:
            failed = [c['name'] for c in val['checks'] if not c['passed']]
            last_reason = 'invalid: ' + ', '.join(failed[:3])
            continue
        layout['validation'] = val
        layout['score'] = round(_layout_score(layout), 3)
        valid_candidates += 1
        if layout['score'] > best_score:
            best_score = layout['score']
            best_layout = layout
        if valid_candidates >= max_candidates:
            break
    if best_layout is None:
        raise RuntimeError(
            f'could not generate a valid room layout for seed {seed} in '
            f'{max_attempts} attempts ({last_reason})')
    best_layout['valid_candidates_evaluated'] = valid_candidates
    return best_layout


# ---- terminal output -------------------------------------------------------
def print_layout(layout):
    print('=' * 78)
    print('PHASE 1 ROOM-BASED RANDOM WORLD')
    print(f'seed          : {layout["seed"]}  (attempt '
          f'{layout.get("attempt", 0)}, '
          f'valid candidates evaluated '
          f'{layout.get("valid_candidates_evaluated", 1)})')
    print(f'world         : {layout["world_file"]}  '
          f'({layout["world_name"]})')
    print(f'size          : {layout["world_size"]:.1f} x '
          f'{layout["world_size"]:.1f} m')
    print(f'room interior : {layout.get("room_clear_size", ROOM_INNER):.2f} x '
          f'{layout.get("room_clear_size", ROOM_INNER):.2f} m clear')
    print(f'obstacles     : {layout["obstacle_count"]}')
    print(f'spawn         : ({layout["spawn"]["x"]:.2f}, '
          f'{layout["spawn"]["y"]:.2f})')
    for room in layout.get('rooms', []):
        c = room['center']
        b = room['inner_bounds']
        d = room['door']
        print(f'{room["color"]:4s} room   : centre ({c["x"]:+.3f}, '
              f'{c["y"]:+.3f}) side={room["side"]}  '
              f'inner x[{b["x_min"]:+.3f},{b["x_max"]:+.3f}] '
              f'y[{b["y_min"]:+.3f},{b["y_max"]:+.3f}]')
        print(f'     door     : x_plane={d["x_plane"]:+.3f} '
              f'y={d["center_y"]:+.3f} width={d["width"]:.3f} m '
              f'(opening {d["y_min"]:+.3f}..{d["y_max"]:+.3f}), '
              f'outside=({d["outside_far_x"]:+.3f}, '
              f'{d["center_y"]:+.3f})')
    for color in ('red', 'blue'):
        o = layout['objects'][color]
        print(f'{color:4s} object : ({o["x"]:+.3f}, {o["y"]:+.3f})  '
              f'axis={tuple(o["axis"])}  corridor 0.90x1.10')
        print(f'     staging  : ({o["staging"]["x"]:+.3f}, '
              f'{o["staging"]["y"]:+.3f}) yaw={o["staging"]["yaw"]:+.3f}')
        print(f'     grasp    : ({o["grasp"]["x"]:+.3f}, '
              f'{o["grasp"]["y"]:+.3f}) yaw={o["grasp"]["yaw"]:+.3f}')
    for t in layout['targets']:
        print(f'{t["id"]} : ({t["x"]:+.3f}, {t["y"]:+.3f})  '
              f'lat={t["lat"]:.9f} lon={t["lon"]:.9f}  '
              f'dist_to_{t["color"]}={t["distance"]:.3f} m')
    print('obstacles:')
    for o in layout['obstacles']:
        if o['type'] == 'box':
            desc = f'box {o["sx"]:.2f}x{o["sy"]:.2f}x{o["height"]:.2f}'
        else:
            desc = f'cyl r={o["radius"]:.2f} h={o["height"]:.2f}'
        print(f'  {o["name"]:12s} {desc:24s} '
              f'({o["x"]:+.3f}, {o["y"]:+.3f})')


def print_validation(val):
    print('-' * 78)
    print('GEOMETRIC VALIDATION (offline; live navigation still uses SLAM/Nav2)')
    for c in val['checks']:
        status = 'PASS' if c['passed'] else 'FAIL'
        print(f'[{status}] {c["name"]}: {c["detail"]}')
    m = val.get('metrics', {})
    if m:
        print('key metrics:')
        for key in ('spawn_red_detour_extra_m', 'spawn_red_detour_ratio',
                    'spawn_red_obstacle_extra_m',
                    'spawn_blue_detour_extra_m', 'spawn_blue_detour_ratio',
                    'spawn_blue_obstacle_extra_m',
                    'red_blue_detour_extra_m', 'red_blue_obstacle_extra_m',
                    'spawn_total_obstacle_extra_m',
                    'spawn_meaningful_count',
                    'both_spawn_routes_meaningful',
                    'red_door_nav2_inflation_band_m',
                    'blue_door_nav2_inflation_band_m',
                    'min_obstacle_gap', 'min_obstacle_wall_gap',
                    'min_obstacle_door_clearance', 'spawn_clearance',
                    'red_centre_wall_clearance',
                    'blue_centre_wall_clearance',
                    'red_centre_object_clearance',
                    'blue_centre_object_clearance',
                    'red_object_door_route_clearance',
                    'blue_object_door_route_clearance',
                    'red_object_distance', 'blue_object_distance',
                    'gps_roundtrip_error_m'):
            if key in m:
                print(f'  {key}: {m[key]}')
    if val.get('paths'):
        print('offline A* paths (grid 0.05 m, inflation '
              f'{ROBOT_RADIUS + INFLATE_MARGIN:.2f} m):')
        for name, p in val['paths'].items():
            if not p.get('passed'):
                print(f'  {name}: FAILED')
                continue
            parts = [f'length {p["length_m"]:.2f} m']
            if p.get('straight_distance_m') is not None:
                parts.append(f'straight {p["straight_distance_m"]:.2f} m')
            if p.get('walls_only_length_m') is not None:
                parts.append(f'walls-only {p["walls_only_length_m"]:.2f} m')
            if p.get('obstacle_extra_m') is not None:
                parts.append(f'obstacle-extra {p["obstacle_extra_m"]:.2f} m')
            if p.get('detour_ratio') is not None:
                parts.append(f'ratio {p["detour_ratio"]:.2f}')
            parts.append(f'min-clearance {p["min_clearance_m"]:.3f} m')
            parts.append(f'{p["waypoints"]} pts')
            if p.get('door_crossings'):
                dc = ', '.join(
                    f'{c}:{ys}' for c, ys in p['door_crossings'].items()
                    if ys)
                if dc:
                    parts.append(f'door-crossings[{dc}]')
            print(f'  {name}: ' + ', '.join(parts))
        print('NOTE: these A* paths are validation evidence only; they are '
              'NOT supplied to Nav2.')
    print('-' * 78)
    print('VALIDATION: ' + ('PASS' if val.get('passed') else 'FAIL'))


def print_gps_targets(layout):
    by_color = {t['color']: t for t in layout['targets']}
    print('=' * 78)
    print('WORLD GENERATED SUCCESSFULLY')
    print(f'Random Seed: {layout["seed"]}')
    for color, label in (('red', 'RED'), ('blue', 'BLUE')):
        t = by_color[color]
        print(f'{label} TARGET:')
        print(f'  Map (x, y): ({t["x"]:+.3f}, {t["y"]:+.3f})')
        print(f'  Latitude: {t["lat"]:.9f}')
        print(f'  Longitude: {t["lon"]:.9f}')
    print('Manually enter these two lat/lon pairs at the mission prompt:')
    for color in ('red', 'blue'):
        t = by_color[color]
        print(f'  {color:4s}: {t["lat"]:.9f} {t["lon"]:.9f}')
    print('=' * 78)


# ---- CLI -------------------------------------------------------------------
def cmd_generate(args):
    layout = generate(args.seed, args.obstacles)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    default_name = f'room_random_world_seed{args.seed}.world'
    world_path = out_dir / (args.output if args.output else default_name)
    layout['world_file'] = world_path.name
    manifest_path = (Path(args.manifest) if args.manifest
                     else world_path.with_suffix('.manifest.json'))
    manifest_path.parent.mkdir(parents=True, exist_ok=True)
    world_text = build_world(layout)
    manifest_text = json.dumps(layout, indent=2) + '\n'
    world_path.write_text(world_text, encoding='utf-8')
    manifest_path.write_text(manifest_text, encoding='utf-8')
    print_layout(layout)
    print_validation(layout['validation'])
    print_gps_targets(layout)
    print(f'world file     : {world_path}')
    print(f'manifest file  : {manifest_path}')
    print(f'world sha256   : '
          f'{hashlib.sha256(world_text.encode()).hexdigest()}')
    return 0 if layout['validation']['passed'] else 1


def cmd_validate(args):
    world_path = Path(args.world)
    manifest_path = (Path(args.manifest) if args.manifest
                     else world_path.with_suffix('.manifest.json'))
    if not world_path.exists():
        print(f'ERROR: world not found: {world_path}', file=sys.stderr)
        return 2
    if not manifest_path.exists():
        print(f'ERROR: manifest not found: {manifest_path}', file=sys.stderr)
        return 2
    val, layout, _parsed = validate_world(world_path, manifest_path)
    if args.json:
        print(json.dumps(val, indent=2))
    else:
        print_layout(layout)
        print_validation(val)
        print(f'world file     : {world_path}')
        print(f'manifest file  : {manifest_path}')
    return 0 if val['passed'] else 1


def cmd_repro(args):
    a = generate(args.seed, args.obstacles)
    b = generate(args.seed, args.obstacles)
    wa, wb = build_world(a), build_world(b)
    ma = json.dumps(a, indent=2) + '\n'
    mb = json.dumps(b, indent=2) + '\n'
    ha = hashlib.sha256(wa.encode()).hexdigest()
    hb = hashlib.sha256(wb.encode()).hexdigest()
    mha = hashlib.sha256(ma.encode()).hexdigest()
    mhb = hashlib.sha256(mb.encode()).hexdigest()
    print(f'seed {args.seed}:')
    print(f'  world sha256 run1: {ha}')
    print(f'  world sha256 run2: {hb}')
    print(f'  manifest sha256 run1: {mha}')
    print(f'  manifest sha256 run2: {mhb}')
    ok = ha == hb and mha == mhb
    c = generate(args.seed + 1, args.obstacles)
    wc = build_world(c)
    hc = hashlib.sha256(wc.encode()).hexdigest()
    print(f'seed {args.seed + 1} world sha256: {hc}')
    print(f'  different seed produces different world: {hc != ha}')
    print('REPRODUCIBILITY: ' + ('PASS' if ok and hc != ha else 'FAIL'))
    return 0 if ok and hc != ha else 1


def main():
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)

    g = sub.add_parser('generate', help='generate a room world + manifest')
    g.add_argument('--seed', type=int, default=42)
    g.add_argument('--obstacles', type=int, default=None,
                   help='12..16; omitted = random 12..16 from seed')
    g.add_argument('--out-dir', default=str(ROOT / 'src' / 'rus2_description'
                                            / 'worlds'))
    g.add_argument('--output', default=None,
                   help='world filename (default '
                        'room_random_world_seed<seed>.world)')
    g.add_argument('--manifest', default=None)
    g.set_defaults(func=cmd_generate)

    v = sub.add_parser('validate',
                       help='validate a generated room world + manifest')
    v.add_argument('--world', required=True)
    v.add_argument('--manifest', default=None)
    v.add_argument('--json', action='store_true')
    v.set_defaults(func=cmd_validate)

    r = sub.add_parser('repro', help='check room-world seed reproducibility')
    r.add_argument('--seed', type=int, default=42)
    r.add_argument('--obstacles', type=int, default=None)
    r.set_defaults(func=cmd_repro)

    args = p.parse_args()
    return args.func(args)


if __name__ == '__main__':
    raise SystemExit(main())


