#!/usr/bin/env python3
"""Phase-2 random world layout: generation + offline geometric validation.

No ROS imports.  World file writing / CLI live in ``worldgen.py``.
"""
import math
import random

from world_geometry import (
    INNER, WORLD_HALF, WALL_T, ROBOT_RADIUS, ROT_CLEAR, OBJECT_SIZE,
    GRASP_DIST, STAGING_DIST, TARGET_MIN, TARGET_MAX, TARGET_SEP,
    OBJECT_SEP, SPAWN_CLEAR, MIN_OBSTACLE_GAP, WALL_GAP,
    MIN_ROUTE_OBJECT_CLEAR, Shape, box_shape, circle_shape, object_shape,
    point_distance, shape_distance, segment_shape_distance, corridor_rect,
    rect_inside_bounds, corridor_pose, Grid, astar, path_length,
    path_min_clearance,
)

DATUM = {
    'latitude': 23.8103000,
    'longitude': 90.4125000,
    'altitude': 0.0,
    'heading_deg': 180.0,
    'surface_model': 'EARTH_WGS84',
    'world_frame_orientation': 'ENU',
}
AXES = [(1, 0), (-1, 0), (0, 1), (0, -1)]
SPAWN = (0.0, 0.0)
OBJECT_MIN_SPAWN = 2.5
OBJECT_LIMIT = 7.5
TARGET_LIMIT = INNER - ROT_CLEAR - 0.05


def _local_cartesian():
    import sys
    from pathlib import Path
    root = Path(__file__).resolve().parents[1]
    p = str(root / 'src' / 'rus2_gps')
    if p not in sys.path:
        sys.path.insert(0, p)
    from rus2_gps.local_cartesian import Wgs84LocalCartesian
    return Wgs84LocalCartesian(DATUM['latitude'], DATUM['longitude'],
                               DATUM['altitude'])


def obstacle_shape(d):
    if d['type'] == 'box':
        return box_shape(d['name'], d['x'], d['y'], d['sx'], d['sy'],
                         d.get('height', 0.5))
    return circle_shape(d['name'], d['x'], d['y'], d['radius'],
                        d.get('height', 0.5))


def _sample_object(rng):
    for _ in range(1000):
        x = round(rng.uniform(-OBJECT_LIMIT, OBJECT_LIMIT), 3)
        y = round(rng.uniform(-OBJECT_LIMIT, OBJECT_LIMIT), 3)
        if math.hypot(x, y) < OBJECT_MIN_SPAWN:
            continue
        return {'x': x, 'y': y, 'size': OBJECT_SIZE}
    return None


def _valid_axes(obj, other_obj):
    obj_shape = object_shape('self', obj)
    other_shape = object_shape('other', other_obj)
    valid = []
    for a in AXES:
        rect = corridor_rect(obj, a)
        if not rect_inside_bounds(rect, INNER - 0.02):
            continue
        if shape_distance(rect, other_shape) < 0.10:
            continue
        if point_distance(rect, SPAWN[0], SPAWN[1]) < 0.40:
            continue
        valid.append(a)
    return valid


def _choose_axis(rng, obj, other_obj):
    valid = _valid_axes(obj, other_obj)
    if not valid:
        return None
    n = math.hypot(obj['x'], obj['y'])
    if n > 1e-6:
        ux, uy = obj['x'] / n, obj['y'] / n
        preferred = [a for a in valid if a[0] * ux + a[1] * uy > 0.20]
    else:
        preferred = []
    return rng.choice(preferred if preferred else valid)


def _sample_target(rng, obj, other_obj, existing):
    a = obj['axis']
    perp = (-a[1], a[0])
    for _ in range(600):
        d = rng.uniform(TARGET_MIN, TARGET_MAX)
        theta = math.radians(rng.uniform(-35.0, 35.0))
        ux = math.cos(theta) * a[0] + math.sin(theta) * perp[0]
        uy = math.cos(theta) * a[1] + math.sin(theta) * perp[1]
        tx = round(obj['x'] - d * ux, 3)
        ty = round(obj['y'] - d * uy, 3)
        if abs(tx) > TARGET_LIMIT or abs(ty) > TARGET_LIMIT:
            continue
        if math.hypot(tx - other_obj['x'], ty - other_obj['y']) < ROT_CLEAR + 0.15:
            continue
        if any(math.hypot(tx - t['x'], ty - t['y']) < TARGET_SEP
               for t in existing):
            continue
        actual_d = math.hypot(tx - obj['x'], ty - obj['y'])
        if not (TARGET_MIN <= actual_d <= TARGET_MAX):
            continue
        return {'x': tx, 'y': ty, 'distance': round(actual_d, 3)}
    return None


def _route_ok(red, blue, t1, t2):
    segments = [((SPAWN[0], SPAWN[1]), (t1['x'], t1['y'])),
                ((SPAWN[0], SPAWN[1]), (t2['x'], t2['y'])),
                ((t1['x'], t1['y']), (t2['x'], t2['y']))]
    for name, obj in (('red', red), ('blue', blue)):
        s = object_shape(name, obj)
        for p, q in segments:
            if segment_shape_distance(s, p, q) < MIN_ROUTE_OBJECT_CLEAR:
                return False
    return True


def _place_objects_and_targets(rng):
    for _ in range(1200):
        red = _sample_object(rng)
        if red is None:
            continue
        blue = None
        for _ in range(200):
            cand = _sample_object(rng)
            if (cand is not None
                    and math.hypot(cand['x'] - red['x'],
                                   cand['y'] - red['y']) >= OBJECT_SEP):
                blue = cand
                break
        if blue is None:
            continue
        ok = True
        for color, obj, other in (('red', red, blue), ('blue', blue, red)):
            ax = _choose_axis(rng, obj, other)
            if ax is None:
                ok = False
                break
            obj['axis'] = [ax[0], ax[1]]
        if not ok:
            continue
        t1 = _sample_target(rng, red, blue, [])
        if t1 is None:
            continue
        t2 = _sample_target(rng, blue, red, [t1])
        if t2 is None:
            continue
        if not _route_ok(red, blue, t1, t2):
            continue
        for color, obj, t in (('red', red, t1), ('blue', blue, t2)):
            obj['target_id'] = 'gps_target_1' if color == 'red' else 'gps_target_2'
            obj['target_distance'] = t['distance']
            obj['staging'] = corridor_pose(obj, obj['axis'], STAGING_DIST)
            obj['grasp'] = corridor_pose(obj, obj['axis'], GRASP_DIST)
            rect = corridor_rect(obj, obj['axis'])
            obj['corridor'] = {
                'length': 1.10, 'width': 0.90,
                'cx': round(rect.x, 3), 'cy': round(rect.y, 3),
                'hx': round(rect.hx, 3), 'hy': round(rect.hy, 3),
            }
        targets = [
            {'id': 'gps_target_1', 'color': 'red',
             'x': t1['x'], 'y': t1['y']},
            {'id': 'gps_target_2', 'color': 'blue',
             'x': t2['x'], 'y': t2['y']},
        ]
        return {'red': red, 'blue': blue}, targets
    return None


def _sample_obstacle(rng, idx):
    if rng.random() < 0.72:
        sx = round(rng.uniform(0.25, 1.00), 3)
        sy = round(rng.uniform(0.25, 0.80), 3)
        lim_x = INNER - WALL_GAP - sx / 2.0
        lim_y = INNER - WALL_GAP - sy / 2.0
        x = round(rng.uniform(-lim_x, lim_x), 3)
        y = round(rng.uniform(-lim_y, lim_y), 3)
        return {'name': f'obstacle_{idx:02d}', 'type': 'box',
                'x': x, 'y': y, 'sx': sx, 'sy': sy, 'height': 0.5}
    r = round(rng.uniform(0.15, 0.45), 3)
    lim = INNER - WALL_GAP - r
    x = round(rng.uniform(-lim, lim), 3)
    y = round(rng.uniform(-lim, lim), 3)
    return {'name': f'obstacle_{idx:02d}', 'type': 'cylinder',
            'x': x, 'y': y, 'radius': r, 'height': 0.5}


def _obstacle_allowed(shape, existing, objects, targets):
    if point_distance(shape, SPAWN[0], SPAWN[1]) < SPAWN_CLEAR:
        return False
    for s in existing:
        if shape_distance(shape, s) < MIN_OBSTACLE_GAP:
            return False
    for color, obj in objects.items():
        if point_distance(shape, obj['x'], obj['y']) < 0.55:
            return False
        rect = corridor_rect(obj, obj['axis'])
        if shape_distance(shape, rect) < 0.10:
            return False
    for t in targets:
        if point_distance(shape, t['x'], t['y']) < ROT_CLEAR + 0.05:
            return False
        obj = objects[t['color']]
        p = (t['x'], t['y'])
        s_pt = (obj['staging']['x'], obj['staging']['y'])
        if segment_shape_distance(shape, p, s_pt) < ROBOT_RADIUS + 0.15:
            return False
        o_pt = (obj['x'], obj['y'])
        if segment_shape_distance(shape, p, o_pt) < 0.10:
            return False
    return True


def _place_obstacles(rng, objects, targets, count):
    result = []
    shapes = []
    attempts = 0
    limit = 60000
    while len(result) < count and attempts < limit:
        attempts += 1
        d = _sample_obstacle(rng, len(result) + 1)
        sh = obstacle_shape(d)
        if not _obstacle_allowed(sh, shapes, objects, targets):
            continue
        result.append(d)
        shapes.append(sh)
    if len(result) < count:
        return None
    return result


def _try_layout(rng, seed, count):
    res = _place_objects_and_targets(rng)
    if res is None:
        return None
    objects, targets = res
    obstacles = _place_obstacles(rng, objects, targets, count)
    if obstacles is None:
        return None
    lc = _local_cartesian()
    for t in targets:
        lat, lon, _h = lc.reverse(t['x'], t['y'], 0.0)
        t['lat'] = round(lat, 9)
        t['lon'] = round(lon, 9)
        obj = objects[t['color']]
        t['distance'] = round(math.hypot(t['x'] - obj['x'],
                                         t['y'] - obj['y']), 3)
    return {
        'phase': 2,
        'seed': seed,
        'world_name': f'random_world_seed{seed}',
        'world_file': f'random_world_seed{seed}.world',
        'world_size': 2.0 * WORLD_HALF,
        'wall_thickness': WALL_T,
        'datum': dict(DATUM),
        'robot': {
            'radius': ROBOT_RADIUS,
            'rotation_clearance': ROT_CLEAR,
            'base_length': 0.40,
            'base_width': 0.25,
            'grasp_dist': GRASP_DIST,
            'staging_dist': STAGING_DIST,
            'approach_corridor': {'length': 1.10, 'width': 0.90},
        },
        'spawn': {'x': SPAWN[0], 'y': SPAWN[1], 'yaw': 0.0},
        'obstacle_count': len(obstacles),
        'obstacles': obstacles,
        'objects': objects,
        'targets': targets,
    }


def generate(seed, obstacle_count=None, max_attempts=200):
    if obstacle_count is None:
        count = random.Random((int(seed) << 1) ^ 0x5EED).randint(12, 20)
    else:
        count = int(obstacle_count)
        if not 12 <= count <= 20:
            raise ValueError('obstacle count must be 12..20')
    for attempt in range(max_attempts):
        rng = random.Random(
            ((int(seed) & 0xFFFFFFFF) << 32)
            ^ ((attempt + 1) * 0x9E3779B1) ^ 0xC0FFEE)
        layout = _try_layout(rng, int(seed), count)
        if layout is None:
            continue
        layout['attempt'] = attempt
        val = validate_layout(layout)
        if val['passed']:
            layout['validation'] = val
            return layout
    raise RuntimeError(
        f'could not generate a valid layout for seed {seed} in '
        f'{max_attempts} attempts')


def _shape_list(layout):
    obstacles = [obstacle_shape(o) for o in layout['obstacles']]
    objects = {c: object_shape(c, layout['objects'][c])
               for c in ('red', 'blue')}
    return obstacles, objects


def validate_layout(layout, obstacles=None, objects=None):
    """Validate layout geometry, corridors and A* paths.

    If ``obstacles``/``objects`` are supplied they come from parsing a world
    file; otherwise they are built from ``layout``.  Returns a dict with
    ``passed``, ``checks``, ``paths`` and ``metrics``.
    """
    if obstacles is None or objects is None:
        obs0, obj0 = _shape_list(layout)
        if obstacles is None:
            obstacles = obs0
        if objects is None:
            objects = obj0
    checks = []
    paths = {}
    metrics = {}

    def add(name, ok, detail):
        checks.append({'name': name, 'passed': bool(ok), 'detail': detail})
        return bool(ok)

    objs = layout['objects']
    targets = layout['targets']
    obj_shapes = {'red': object_shape('red', objs['red']),
                  'blue': object_shape('blue', objs['blue'])}
    all_shapes = list(obstacles) + list(obj_shapes.values())

    # 1. Bounds -----------------------------------------------------------
    bounds_ok = True
    for s in obstacles:
        rx = s.hx if s.kind == 'box' else s.r
        ry = s.hy if s.kind == 'box' else s.r
        if (abs(s.x) + rx > INNER + 1e-9
                or abs(s.y) + ry > INNER + 1e-9):
            bounds_ok = False
    for s in obj_shapes.values():
        if (abs(s.x) + s.hx > INNER + 1e-9
                or abs(s.y) + s.hy > INNER + 1e-9):
            bounds_ok = False
    add('world bounds (20x20, walls at +/-10)', bounds_ok,
        f'all obstacles/objects inside inner +/-{INNER:.2f} m')

    # 2. Obstacle spacing ------------------------------------------------
    min_gap = 1e9
    for i in range(len(obstacles)):
        for j in range(i + 1, len(obstacles)):
            min_gap = min(min_gap, shape_distance(obstacles[i],
                                                  obstacles[j]))
    if len(obstacles) < 2:
        min_gap = 0.0
    metrics['min_obstacle_gap'] = round(min_gap, 3)
    add('obstacle count 12..20',
        12 <= len(obstacles) <= 20,
        f'{len(obstacles)} obstacles')
    add('obstacle spacing', min_gap >= MIN_OBSTACLE_GAP - 1e-9,
        f'min edge gap {min_gap:.3f} m (>= {MIN_OBSTACLE_GAP})')

    # 3. Spawn clearance --------------------------------------------------
    spawn_dist = min(point_distance(s, SPAWN[0], SPAWN[1])
                     for s in all_shapes) if all_shapes else 1e9
    metrics['spawn_clearance'] = round(spawn_dist, 3)
    add('spawn clearance', spawn_dist >= SPAWN_CLEAR - 1e-9,
        f'nearest shape {spawn_dist:.3f} m from spawn (>= {SPAWN_CLEAR})')

    # 4. Objects ----------------------------------------------------------
    obj_sep = shape_distance(obj_shapes['red'], obj_shapes['blue'])
    metrics['object_separation'] = round(obj_sep, 3)
    add('object separation', obj_sep >= OBJECT_SEP - 1e-9,
        f'red-blue gap {obj_sep:.3f} m (>= {OBJECT_SEP})')

    # 5. Targets, LOS, corridors, poses ----------------------------------
    for color in ('red', 'blue'):
        obj = objs[color]
        t_info = next(t for t in targets if t['color'] == color)
        t_pt = (t_info['x'], t_info['y'])
        o_pt = (obj['x'], obj['y'])
        own = obj_shapes[color]
        other = obj_shapes['blue' if color == 'red' else 'red']
        d_target = math.hypot(t_pt[0] - o_pt[0], t_pt[1] - o_pt[1])

        # target distance
        in_range = TARGET_MIN - 1e-9 <= d_target <= TARGET_MAX + 1e-9
        metrics[f'{color}_target_distance'] = round(d_target, 3)
        add(f'{color} target distance {TARGET_MIN}-{TARGET_MAX} m', in_range,
            f'distance {d_target:.3f} m')

        # target inside world and 360-degree clearance
        t_bound = (abs(t_pt[0]) + ROT_CLEAR <= INNER + 1e-9
                   and abs(t_pt[1]) + ROT_CLEAR <= INNER + 1e-9)
        add(f'{color} target inside world', t_bound,
            f'target ({t_pt[0]:.3f}, {t_pt[1]:.3f}), clearance radius '
            f'{ROT_CLEAR} m')
        t_clear = min(point_distance(s, t_pt[0], t_pt[1])
                      for s in all_shapes) if all_shapes else 1e9
        metrics[f'{color}_target_clearance'] = round(t_clear, 3)
        add(f'{color} target 360-deg clearance',
            t_clear >= ROT_CLEAR - 1e-9,
            f'nearest shape {t_clear:.3f} m (>= {ROT_CLEAR})')

        # line of sight target -> object
        blockers = [s for s in obstacles] + [other]
        los_clear = min(segment_shape_distance(s, t_pt, o_pt)
                        for s in blockers) if blockers else 1e9
        metrics[f'{color}_los_clearance'] = round(los_clear, 3)
        add(f'{color} target-to-object line of sight',
            los_clear >= 0.10 - 1e-9,
            f'nearest blocker to sight line {los_clear:.3f} m (>= 0.10)')

        # approach corridor 0.90 x 1.10 m
        axis = tuple(obj['axis'])
        axis_ok = axis in AXES
        rect = corridor_rect(obj, axis)
        corr_bound = rect_inside_bounds(rect, INNER - 0.01)
        corr_clear = min((shape_distance(rect, s)
                          for s in list(obstacles) + [other]), default=1e9)
        metrics[f'{color}_corridor_clearance'] = round(corr_clear, 3)
        add(f'{color} axis-aligned approach axis', axis_ok,
            f'axis {axis}')
        add(f'{color} approach corridor 0.90x1.10 m inside world',
            corr_bound,
            f'corridor centre ({rect.x:.3f},{rect.y:.3f})')
        add(f'{color} approach corridor clear of obstacles', corr_clear >= 0.05,
            f'min distance obstacle-to-corridor {corr_clear:.3f} m (>= 0.05)')

        # staging / grasp poses
        for pose_name in ('staging', 'grasp'):
            p = obj[pose_name]
            clear = (min(point_distance(s, p['x'], p['y'])
                         for s in all_shapes) - ROBOT_RADIUS
                     if all_shapes else 1e9)
            add(f'{color} {pose_name} pose clearance', clear >= 0.02,
                f'pose ({p["x"]:.3f},{p["y"]:.3f}) min clearance '
                f'{clear:.3f} m (>= 0.02)')

    # target separation
    t1 = next(t for t in targets if t['color'] == 'red')
    t2 = next(t for t in targets if t['color'] == 'blue')
    t_sep = math.hypot(t1['x'] - t2['x'], t1['y'] - t2['y'])
    metrics['target_separation'] = round(t_sep, 3)
    add('GPS target separation', t_sep >= TARGET_SEP - 1e-9,
        f'target1-target2 distance {t_sep:.3f} m (>= {TARGET_SEP})')

    # 6. Objects do not block main navigation routes ----------------------
    segments = [((SPAWN[0], SPAWN[1]), (t1['x'], t1['y'])),
                ((SPAWN[0], SPAWN[1]), (t2['x'], t2['y'])),
                ((t1['x'], t1['y']), (t2['x'], t2['y']))]
    route_min = 1e9
    for name in ('red', 'blue'):
        s = obj_shapes[name]
        for p, q in segments:
            route_min = min(route_min, segment_shape_distance(s, p, q))
    metrics['object_route_clearance'] = round(route_min, 3)
    add('objects do not block main routes',
        route_min >= MIN_ROUTE_OBJECT_CLEAR - 1e-9,
        f'min object-to-route distance {route_min:.3f} m '
        f'(>= {MIN_ROUTE_OBJECT_CLEAR})')

    # 7. GPS lat/lon roundtrip -------------------------------------------
    lc = _local_cartesian()
    gps_ok = True
    max_gps_err = 0.0
    for t in targets:
        lat, lon, h = lc.reverse(t['x'], t['y'], 0.0)
        e, n, u = lc.forward(lat, lon, h)
        err = math.hypot(e - t['x'], n - t['y'])
        max_gps_err = max(max_gps_err, err)
        if abs(round(lat, 9) - t.get('lat', round(lat, 9))) > 1e-9:
            gps_ok = False
        if abs(round(lon, 9) - t.get('lon', round(lon, 9))) > 1e-9:
            gps_ok = False
    metrics['gps_roundtrip_error'] = max_gps_err
    add('GPS target lat/lon roundtrip', gps_ok and max_gps_err < 1e-6,
        f'max local-cartesian roundtrip error {max_gps_err:.2e} m')

    # 8. Collision-free paths (offline A*) --------------------------------
    grid = Grid(all_shapes)
    sr = (objs['red']['staging']['x'], objs['red']['staging']['y'])
    sb = (objs['blue']['staging']['x'], objs['blue']['staging']['y'])
    pairs = [
        ('spawn->gps_target_1', SPAWN, (t1['x'], t1['y'])),
        ('spawn->gps_target_2', SPAWN, (t2['x'], t2['y'])),
        ('gps_target_1->gps_target_2', (t1['x'], t1['y']),
         (t2['x'], t2['y'])),
        ('gps_target_1->staging_red', (t1['x'], t1['y']), sr),
        ('staging_red->gps_target_2', sr, (t2['x'], t2['y'])),
        ('gps_target_2->staging_blue', (t2['x'], t2['y']), sb),
        ('staging_blue->gps_target_1', sb, (t1['x'], t1['y'])),
    ]
    for name, p, q in pairs:
        path = astar(grid, p, q)
        if path is None:
            paths[name] = {'passed': False, 'length_m': None,
                           'min_clearance_m': None}
            add(f'path {name}', False, 'NO collision-free path found')
            continue
        length = path_length(path)
        clear = path_min_clearance(path, all_shapes)
        paths[name] = {
            'passed': clear >= 0.0,
            'length_m': round(length, 3),
            'min_clearance_m': round(clear, 3),
            'waypoints': len(path),
        }
        add(f'path {name}', clear >= 0.0,
            f'length {length:.3f} m, min clearance {clear:.3f} m')

    # Target marker/world consistency is checked in the CLI validator.
    passed = all(c['passed'] for c in checks)
    return {
        'passed': passed,
        'checks': checks,
        'paths': paths,
        'metrics': metrics,
    }
