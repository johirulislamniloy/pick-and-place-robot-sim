#!/usr/bin/env python3
"""Phase-2 random 20x20 m world generator + offline geometric validator.

Examples
--------
Generate a reproducible world (seed 42, random 12-20 obstacles):

    python3 tools/worldgen.py generate --seed 42

Validate an existing generated world (re-parses the SDF, checks geometry,
rotation clearance, grasp corridors, line of sight and collision-free A*
paths):

    python3 tools/worldgen.py validate \
        --world src/rus2_description/worlds/random_world_seed42.world

Check reproducibility:

    python3 tools/worldgen.py repro --seed 42
"""
import argparse
import hashlib
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

from world_geometry import (  # noqa: E402
    INNER, WORLD_HALF, WALL_T, WALL_H, ROBOT_RADIUS, ROT_CLEAR,
    OBJECT_SIZE, box_shape, circle_shape,
)
from worldgen_core import (  # noqa: E402
    DATUM, generate, validate_layout, obstacle_shape,
)


def _f3(v):
    return f'{float(v):.3f}'


def _walls_block():
    w = 2.0 * WORLD_HALF + WALL_T        # 20.10
    t = WALL_T
    z = WALL_H / 2.0
    h = WALL_H
    return f'''    <model name="room_walls">
      <static>true</static>
      <link name="link">
        <collision name="north_c">
          <pose>0 {_f3(WORLD_HALF)} {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(w)} {_f3(t)} {_f3(h)}</size></box></geometry>
        </collision>
        <visual name="north_v">
          <pose>0 {_f3(WORLD_HALF)} {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(w)} {_f3(t)} {_f3(h)}</size></box></geometry>
        </visual>
        <collision name="south_c">
          <pose>0 {_f3(-WORLD_HALF)} {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(w)} {_f3(t)} {_f3(h)}</size></box></geometry>
        </collision>
        <visual name="south_v">
          <pose>0 {_f3(-WORLD_HALF)} {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(w)} {_f3(t)} {_f3(h)}</size></box></geometry>
        </visual>
        <collision name="east_c">
          <pose>{_f3(WORLD_HALF)} 0 {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(t)} {_f3(w)} {_f3(h)}</size></box></geometry>
        </collision>
        <visual name="east_v">
          <pose>{_f3(WORLD_HALF)} 0 {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(t)} {_f3(w)} {_f3(h)}</size></box></geometry>
        </visual>
        <collision name="west_c">
          <pose>{_f3(-WORLD_HALF)} 0 {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(t)} {_f3(w)} {_f3(h)}</size></box></geometry>
        </collision>
        <visual name="west_v">
          <pose>{_f3(-WORLD_HALF)} 0 {_f3(z)} 0 0 0</pose>
          <geometry><box><size>{_f3(t)} {_f3(w)} {_f3(h)}</size></box></geometry>
        </visual>
      </link>
    </model>
'''


def _obstacle_block(d):
    z = d.get('height', 0.5) / 2.0
    if d['type'] == 'box':
        geom = (f'<box><size>{_f3(d["sx"])} {_f3(d["sy"])} '
                f'{_f3(d.get("height", 0.5))}</size></box>')
    else:
        geom = (f'<cylinder><radius>{_f3(d["radius"])}</radius>'
                f'<length>{_f3(d.get("height", 0.5))}</length></cylinder>')
    return f'''    <model name="{d['name']}">
      <static>true</static>
      <pose>{_f3(d['x'])} {_f3(d['y'])} {_f3(z)} 0 0 0</pose>
      <link name="link">
        <collision name="c"><geometry>{geom}</geometry></collision>
        <visual name="v"><geometry>{geom}</geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Grey</name>
          </script></material>
        </visual>
      </link>
    </model>
'''


def _object_block(color, obj):
    mat = 'Gazebo/Red' if color == 'red' else 'Gazebo/Blue'
    s = _f3(OBJECT_SIZE)
    return f'''    <model name="{color}_box">
      <pose>{_f3(obj['x'])} {_f3(obj['y'])} {_f3(OBJECT_SIZE / 2.0)} 0 0 0</pose>
      <allow_auto_disable>false</allow_auto_disable>
      <link name="link">
        <collision name="c">
          <geometry><box><size>{s} {s} {s}</size></box></geometry>
          <surface>
            <friction><ode><mu>5.0</mu><mu2>5.0</mu2></ode></friction>
            <contact>
              <ode>
                <kp>100000</kp>
                <kd>100</kd>
                <max_vel>0.01</max_vel>
                <min_depth>0.001</min_depth>
              </ode>
            </contact>
          </surface>
        </collision>
        <visual name="v">
          <geometry><box><size>{s} {s} {s}</size></box></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>{mat}</name>
          </script></material>
        </visual>
        <inertial>
          <mass>0.05</mass>
          <inertia><ixx>8.3e-5</ixx><iyy>8.3e-5</iyy><izz>8.3e-5</izz>
                   <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
      </link>
    </model>
'''


def _target_marker_block(t):
    # Visual-only flat marker (no collision) so it does not affect lidar,
    # navigation, or the red/blue colour detector.
    return f'''    <model name="{t['id']}">
      <static>true</static>
      <pose>{_f3(t['x'])} {_f3(t['y'])} 0.005 0 0 0</pose>
      <link name="link">
        <visual name="v">
          <geometry><cylinder><radius>0.18</radius><length>0.01</length></cylinder></geometry>
          <material><script>
            <uri>file://media/materials/scripts/gazebo.material</uri>
            <name>Gazebo/Yellow</name>
          </script></material>
        </visual>
      </link>
    </model>
'''


def build_world(layout):
    parts = []
    parts.append('<?xml version="1.0"?>\n')
    parts.append('<sdf version="1.6">\n')
    parts.append(f'  <world name="{layout["world_name"]}">\n')
    parts.append(f'''    <spherical_coordinates>
      <surface_model>{DATUM['surface_model']}</surface_model>
      <world_frame_orientation>{DATUM['world_frame_orientation']}</world_frame_orientation>
      <latitude_deg>{DATUM['latitude']:.7f}</latitude_deg>
      <longitude_deg>{DATUM['longitude']:.7f}</longitude_deg>
      <elevation>{DATUM['altitude']:.1f}</elevation>
      <heading_deg>{DATUM['heading_deg']:.1f}</heading_deg>
    </spherical_coordinates>

    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_update_rate>1000</real_time_update_rate>
      <ode>
        <solver>
          <type>quick</type>
          <iters>500</iters>
          <sor>1.3</sor>
        </solver>
      </ode>
    </physics>

    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/</namespace></ros>
      <update_rate>1.0</update_rate>
    </plugin>

    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>

    <!-- 20 x 20 m boundary walls -->
''')
    parts.append(_walls_block())
    parts.append('\n    <!-- randomized static obstacles (lidar-visible height 0.5 m) -->\n')
    for d in layout['obstacles']:
        parts.append(_obstacle_block(d))
    parts.append('\n    <!-- randomized red and blue graspable objects -->\n')
    parts.append(_object_block('red', layout['objects']['red']))
    parts.append(_object_block('blue', layout['objects']['blue']))
    parts.append('\n    <!-- visual-only GPS search target markers (no collision) -->\n')
    for t in layout['targets']:
        parts.append(_target_marker_block(t))
    parts.append('  </world>\n')
    parts.append('</sdf>\n')
    return ''.join(parts)


def parse_world(path):
    """Parse generated SDF back into obstacles/objects/markers + metadata."""
    tree = ET.parse(path)
    root = tree.getroot()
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
    obstacles = []
    objects = {}
    markers = {}
    has_walls = False
    for model in world.findall('model'):
        name = model.get('name', '')
        pose_el = model.find('pose')
        vals = ([float(v) for v in pose_el.text.split()]
                if pose_el is not None and pose_el.text else [0, 0, 0])
        x, y = vals[0], vals[1]
        if name == 'room_walls':
            has_walls = True
            continue
        if name.startswith('obstacle_'):
            link = model.find('link')
            collision = link.find('collision') if link is not None else None
            geom = collision.find('geometry') if collision is not None else None
            if geom is None:
                continue
            box = geom.find('box')
            cyl = geom.find('cylinder')
            if box is not None:
                size = [float(v) for v in box.find('size').text.split()]
                obstacles.append({'name': name, 'type': 'box',
                                  'x': x, 'y': y, 'sx': size[0],
                                  'sy': size[1], 'height': size[2]})
            elif cyl is not None:
                r = float(cyl.find('radius').text)
                h = float(cyl.find('length').text)
                obstacles.append({'name': name, 'type': 'cylinder',
                                  'x': x, 'y': y, 'radius': r, 'height': h})
        elif name in ('red_box', 'blue_box'):
            color = name.split('_')[0]
            objects[color] = {'x': x, 'y': y, 'size': OBJECT_SIZE}
        elif name.startswith('gps_target_'):
            markers[name] = {'x': x, 'y': y}
    return {
        'world_name': world_name,
        'datum': datum,
        'obstacles': obstacles,
        'objects': objects,
        'markers': markers,
        'has_walls': has_walls,
    }


def _close(a, b, tol=1e-6):
    return abs(float(a) - float(b)) <= tol


def validate_world(world_path, manifest_path):
    with open(manifest_path, 'r', encoding='utf-8') as f:
        layout = json.load(f)
    parsed = parse_world(world_path)
    extra = []

    def add(name, ok, detail):
        extra.append({'name': name, 'passed': bool(ok), 'detail': detail})

    add('world file name matches manifest',
        parsed['world_name'] == layout.get('world_name'),
        f'XML world name={parsed["world_name"]!r}, '
        f'manifest={layout.get("world_name")!r}')
    add('20x20 boundary walls present', parsed['has_walls'],
        'room_walls model found' if parsed['has_walls'] else 'missing room_walls')

    # datum
    sp = parsed['datum']
    datum_ok = (sp.get('latitude') is not None
                and _close(sp['latitude'], DATUM['latitude'], 1e-7)
                and _close(sp['longitude'], DATUM['longitude'], 1e-7)
                and _close(sp['heading_deg'], DATUM['heading_deg'], 1e-7))
    add('spherical_coordinates datum/heading', datum_ok,
        f'lat={sp.get("latitude")}, lon={sp.get("longitude")}, '
        f'heading={sp.get("heading_deg")}')

    # obstacle consistency
    m_obs = layout.get('obstacles', [])
    p_obs = parsed['obstacles']
    obs_ok = len(m_obs) == len(p_obs)
    detail_bad = ''
    if obs_ok:
        for a, b in zip(m_obs, p_obs):
            if (a.get('name') != b.get('name')
                    or a.get('type') != b.get('type')
                    or not _close(a['x'], b['x'])
                    or not _close(a['y'], b['y'])):
                obs_ok = False
                detail_bad = f'{a.get("name")} vs {b.get("name")}'
                break
            if b['type'] == 'box':
                if (not _close(a['sx'], b['sx'])
                        or not _close(a['sy'], b['sy'])):
                    obs_ok = False
                    detail_bad = f'{a.get("name")} size mismatch'
                    break
            elif not _close(a['radius'], b['radius']):
                obs_ok = False
                detail_bad = f'{a.get("name")} radius mismatch'
                break
    add('manifest obstacles match world SDF', obs_ok,
        f'{len(p_obs)} obstacles parsed'
        + (f' ({detail_bad})' if detail_bad else ''))

    # object consistency
    obj_ok = True
    for color in ('red', 'blue'):
        m = layout['objects'][color]
        p = parsed['objects'].get(color)
        if p is None or not _close(m['x'], p['x']) or not _close(m['y'], p['y']):
            obj_ok = False
    add('manifest objects match world SDF', obj_ok,
        'red/blue box poses match')

    # target marker consistency
    m_targets = layout.get('targets', [])
    markers_ok = len(parsed['markers']) == len(m_targets)
    for t in m_targets:
        mk = parsed['markers'].get(t['id'])
        if mk is None or not _close(mk['x'], t['x']) or not _close(mk['y'], t['y']):
            markers_ok = False
    add('GPS target markers match manifest', markers_ok,
        f'{len(parsed["markers"])} marker(s) parsed')

    # Build geometry from the parsed world (not from the manifest).
    obstacles = [obstacle_shape(o) for o in p_obs]
    objects = {c: box_shape(c, parsed['objects'][c]['x'],
                            parsed['objects'][c]['y'],
                            OBJECT_SIZE, OBJECT_SIZE, OBJECT_SIZE)
               for c in ('red', 'blue')} if obj_ok else None
    if objects is None:
        val = {'passed': False, 'checks': extra, 'paths': {}, 'metrics': {}}
        return val, layout, parsed
    val = validate_layout(layout, obstacles=obstacles, objects=objects)
    val['checks'] = extra + val['checks']
    val['passed'] = all(c['passed'] for c in val['checks'])
    return val, layout, parsed


def print_layout(layout):
    print('=' * 78)
    print('PHASE 2 RANDOM WORLD')
    print(f'seed          : {layout["seed"]}  (generation attempt '
          f'{layout.get("attempt", 0)})')
    print(f'world         : {layout["world_file"]}  ({layout["world_name"]})')
    print(f'size          : {layout["world_size"]:.1f} x '
          f'{layout["world_size"]:.1f} m')
    print(f'obstacles     : {layout["obstacle_count"]}')
    print(f'spawn         : ({layout["spawn"]["x"]:.2f}, '
          f'{layout["spawn"]["y"]:.2f})')
    for color in ('red', 'blue'):
        o = layout['objects'][color]
        print(f'{color:4s} object   : ({o["x"]:+.3f}, {o["y"]:+.3f})  '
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
    print('GEOMETRIC VALIDATION')
    for c in val['checks']:
        status = 'PASS' if c['passed'] else 'FAIL'
        print(f'[{status}] {c["name"]}: {c["detail"]}')
    if val.get('paths'):
        print('paths (offline A*, robot radius 0.30 m inflated):')
        for name, p in val['paths'].items():
            if p.get('passed'):
                print(f'  {name}: {p["length_m"]:.2f} m, '
                      f'min clearance {p["min_clearance_m"]:.3f} m, '
                      f'{p["waypoints"]} pts')
            else:
                print(f'  {name}: FAILED')
    print('-' * 78)
    print('VALIDATION: ' + ('PASS' if val['passed'] else 'FAIL'))


def print_gps_targets(layout):
    """Print the generated GPS search coordinates in the manual-input format."""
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


def cmd_generate(args):
    layout = generate(args.seed, args.obstacles)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    world_path = (out_dir / args.output if args.output
                  else out_dir / f'random_world_seed{args.seed}.world')
    manifest_path = (Path(args.manifest) if args.manifest
                     else world_path.with_suffix('.manifest.json'))
    world_text = build_world(layout)
    manifest_text = json.dumps(layout, indent=2) + '\n'
    world_path.write_text(world_text, encoding='utf-8')
    manifest_path.write_text(manifest_text, encoding='utf-8')
    print_layout(layout)
    print_validation(layout['validation'])
    print_gps_targets(layout)
    print(f'world file     : {world_path}')
    print(f'manifest file  : {manifest_path}')
    print(f'world sha256   : {hashlib.sha256(world_text.encode()).hexdigest()}')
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
    val, layout, parsed = validate_world(world_path, manifest_path)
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
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)

    g = sub.add_parser('generate', help='generate a random world + manifest')
    g.add_argument('--seed', type=int, default=42)
    g.add_argument('--obstacles', type=int, default=None,
                   help='12..20; omitted = random 12..20 from seed')
    g.add_argument('--out-dir', default=str(ROOT / 'src' / 'rus2_description'
                                            / 'worlds'))
    g.add_argument('--output', default=None,
                   help='world filename (default random_world_seed<seed>.world)')
    g.add_argument('--manifest', default=None)
    g.set_defaults(func=cmd_generate)

    v = sub.add_parser('validate', help='validate a generated world')
    v.add_argument('--world', required=True)
    v.add_argument('--manifest', default=None)
    v.add_argument('--json', action='store_true')
    v.set_defaults(func=cmd_validate)

    r = sub.add_parser('repro', help='check seed reproducibility')
    r.add_argument('--seed', type=int, default=42)
    r.add_argument('--obstacles', type=int, default=None)
    r.set_defaults(func=cmd_repro)

    args = p.parse_args()
    return args.func(args)


if __name__ == '__main__':
    raise SystemExit(main())
