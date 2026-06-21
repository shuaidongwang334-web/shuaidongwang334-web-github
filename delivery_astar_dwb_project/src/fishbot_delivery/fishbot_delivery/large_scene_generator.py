#!/usr/bin/env python3
import os
import yaml


def world_to_pixel(x, y, origin_x, origin_y, resolution, height_px):
    px = int(round((x - origin_x) / resolution))
    py = height_px - 1 - int(round((y - origin_y) / resolution))
    return px, py


def fill_rect(grid, rect, origin_x, origin_y, resolution):
    height_px = len(grid)
    width_px = len(grid[0])
    x = float(rect['x'])
    y = float(rect['y'])
    w = float(rect['w'])
    h = float(rect['h'])
    x1, y1 = x - w / 2.0, y - h / 2.0
    x2, y2 = x + w / 2.0, y + h / 2.0
    px1, py1 = world_to_pixel(x1, y1, origin_x, origin_y, resolution, height_px)
    px2, py2 = world_to_pixel(x2, y2, origin_x, origin_y, resolution, height_px)
    min_px, max_px = max(0, min(px1, px2)), min(width_px - 1, max(px1, px2))
    min_py, max_py = max(0, min(py1, py2)), min(height_px - 1, max(py1, py2))
    for py in range(min_py, max_py + 1):
        row = grid[py]
        for px in range(min_px, max_px + 1):
            row[px] = 0


def write_pgm(path, grid):
    height = len(grid)
    width = len(grid[0])
    with open(path, 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        for row in grid:
            f.write(bytes(row))


def sdf_box_model(name, x, y, w, h, z=0.75, height=1.5, color='0.35 0.35 0.35 1'):
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{w:.3f} {h:.3f} {height:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{w:.3f} {h:.3f} {height:.3f}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>'''


def generate_world(scene):
    map_cfg = scene['map']
    wall_height = float(map_cfg.get('wall_height', 1.6))
    models = []
    for rect in scene.get('static_rects', []):
        height = wall_height if 'outer_wall' in rect['name'] else 2.2
        color = '0.18 0.18 0.20 1' if 'outer_wall' in rect['name'] else '0.25 0.25 0.32 1'
        if 'garden' in rect['name']:
            height = 0.25
            color = '0.05 0.45 0.12 1'
        models.append(sdf_box_model(rect['name'], float(rect['x']), float(rect['y']),
                                    float(rect['w']), float(rect['h']),
                                    z=height / 2.0, height=height, color=color))

    # 给地面加一个大平面，视觉上像小区道路
    width = float(map_cfg['width_m'])
    height = float(map_cfg['height_m'])
    floor = sdf_box_model('ground_plane_delivery', 0.0, 0.0, width, height, z=-0.005,
                          height=0.01, color='0.82 0.82 0.78 1')

    return f'''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="large_delivery_world">
    <plugin name="gazebo_ros_init" filename="libgazebo_ros_init.so"/>
    <plugin name="gazebo_ros_factory" filename="libgazebo_ros_factory.so"/>

    <scene>
      <ambient>0.65 0.65 0.65 1</ambient>
      <background>0.70 0.78 0.88 1</background>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 15 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>

    {floor}
    {''.join(models)}
  </world>
</sdf>
'''


def main():
    # 该脚本建议在源码空间运行：python3 src/fishbot_delivery/fishbot_delivery/large_scene_generator.py
    root = os.getcwd()
    # 自动兼容在工作空间根目录或包目录运行
    if os.path.isdir(os.path.join(root, 'src')):
        src_dir = os.path.join(root, 'src')
    elif os.path.isdir(os.path.join(root, 'fishbot_delivery')) and os.path.isdir(os.path.join(root, 'fishbot_navigation2')):
        src_dir = root
    else:
        src_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))

    delivery_pkg = os.path.join(src_dir, 'fishbot_delivery')
    nav_pkg = os.path.join(src_dir, 'fishbot_navigation2')
    desc_pkg = os.path.join(src_dir, 'fishbot_description')

    scene_file = os.path.join(delivery_pkg, 'config', 'realistic_scene.yaml')
    with open(scene_file, 'r', encoding='utf-8') as f:
        scene = yaml.safe_load(f)

    map_cfg = scene['map']
    width_m = float(map_cfg['width_m'])
    height_m = float(map_cfg['height_m'])
    resolution = float(map_cfg['resolution'])
    origin_x = float(map_cfg['origin_x'])
    origin_y = float(map_cfg['origin_y'])
    width_px = int(round(width_m / resolution))
    height_px = int(round(height_m / resolution))

    grid = [[254 for _ in range(width_px)] for _ in range(height_px)]
    for rect in scene.get('static_rects', []):
        fill_rect(grid, rect, origin_x, origin_y, resolution)

    map_name = map_cfg.get('name', 'large_delivery_map')
    maps_dir = os.path.join(nav_pkg, 'maps')
    os.makedirs(maps_dir, exist_ok=True)
    pgm_path = os.path.join(maps_dir, map_name + '.pgm')
    yaml_path = os.path.join(maps_dir, map_name + '.yaml')
    write_pgm(pgm_path, grid)
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write(f'image: {map_name}.pgm\n')
        f.write(f'resolution: {resolution}\n')
        f.write(f'origin: [{origin_x}, {origin_y}, 0.0]\n')
        f.write('negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\nmode: trinary\n')

    world_dir = os.path.join(desc_pkg, 'world')
    os.makedirs(world_dir, exist_ok=True)
    world_path = os.path.join(world_dir, 'large_delivery_world.world')
    with open(world_path, 'w', encoding='utf-8') as f:
        f.write(generate_world(scene))

    points_path = os.path.join(delivery_pkg, 'config', 'large_delivery_points.yaml')
    points_data = {
        'waypoints': scene.get('waypoints', []),
        'depot': scene.get('depot', {}),
    }
    with open(points_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(points_data, f, allow_unicode=True, sort_keys=False)

    print('Generated:')
    print(' ', pgm_path)
    print(' ', yaml_path)
    print(' ', world_path)
    print(' ', points_path)


if __name__ == '__main__':
    main()
