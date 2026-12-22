#!/usr/bin/env python3
"""Generate a wet-road Gazebo world aligned with the rover's mapped route."""
from pathlib import Path
import json
import math

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / 'ros2_ws/src/research_robot/worlds'
ASSET_DIR = WORLD_DIR / 'rainy_road'
TERRAIN_DIR = WORLD_DIR / 'terrain'
WORLD_SIZE_M = 120.0
ROAD_END_M = 58.0
ROAD_HALF_WIDTH_M = 2.30

ROAD_SECTIONS = (
    (0.0, 12.0, 'wet_asphalt', 0.62, (0.12, 0.15, 0.17, 1), 0.32),
    (12.0, 24.0, 'rain_soaked_asphalt', 0.43, (0.09, 0.12, 0.15, 1), 0.22),
    (24.0, 34.0, 'standing_water', 0.24, (0.07, 0.11, 0.15, 1), 0.10),
    (34.0, 46.0, 'rain_soaked_asphalt', 0.36, (0.09, 0.12, 0.15, 1), 0.18),
    (46.0, ROAD_END_M, 'wet_asphalt', 0.54, (0.12, 0.15, 0.17, 1), 0.30),
)


def center_y(x):
    """Match the shared mapped ghat route so autonomy follows the road."""
    return 10.0 * math.sin(0.13 * x) + 1.2 * math.sin(0.37 * x)


def center_dy_dx(x):
    return 1.3 * math.cos(0.13 * x) + 0.444 * math.cos(0.37 * x)


def write_strip_obj(path, x0, x1, lateral_samples, z, step=0.5):
    count = max(2, int(math.ceil((x1 - x0) / step)) + 1)
    xs = np.linspace(x0, x1, count)
    vertices = []
    for x in xs:
        y = center_y(float(x))
        slope = center_dy_dx(float(x))
        scale = math.sqrt(1.0 + slope * slope)
        normal_x, normal_y = -slope / scale, 1.0 / scale
        for lateral in lateral_samples:
            vertices.append((x + normal_x * lateral,
                             y + normal_y * lateral, z))
    with path.open('w', encoding='ascii') as mesh:
        mesh.write('# Procedural road strip, world metre coordinates\n')
        for x, y, h in vertices:
            mesh.write(f'v {x:.4f} {y:.4f} {h:.4f}\n')
        for _ in vertices:
            mesh.write('vn 0.000000 0.000000 1.000000\n')
        columns = len(lateral_samples)
        for ix in range(count - 1):
            for iy in range(columns - 1):
                a = ix * columns + iy + 1
                b = (ix + 1) * columns + iy + 1
                c = (ix + 1) * columns + iy + 2
                d = ix * columns + iy + 2
                mesh.write(f'f {a}//{a} {b}//{b} {c}//{c}\n')
                mesh.write(f'f {a}//{a} {c}//{c} {d}//{d}\n')


def road_piece(index, section):
    x0, x1, kind, mu, color, roughness = section
    mesh = f'wet_road_{index:02d}.obj'
    write_strip_obj(ASSET_DIR / mesh, x0, x1,
                    np.linspace(-ROAD_HALF_WIDTH_M, ROAD_HALF_WIDTH_M, 11), 0.008)
    r, g, b, a = color
    centers = list(np.arange(x0 + 0.65, x1, 1.30))
    if not centers or centers[-1] < x1 - 0.65:
        centers.append(x1 - 0.65)
    collisions = []
    for tile_index, x in enumerate(centers):
        yaw = math.atan(center_dy_dx(float(x)))
        collisions.append(f'''    <link name="road_contact_{tile_index:02d}">
      <pose>{x:.3f} {center_y(float(x)):.3f} -0.050 0 0 {yaw:.6f}</pose>
      <collision name="wet_asphalt_contact">
        <geometry><box><size>1.50 {ROAD_HALF_WIDTH_M * 2:.2f} 0.10</size></box></geometry>
        <surface>
          <friction><ode><mu>{mu:.2f}</mu><mu2>{mu * 0.88:.2f}</mu2></ode></friction>
          <contact><ode><kp>120000</kp><kd>1200</kd><max_vel>0.015</max_vel><min_depth>0.001</min_depth></ode></contact>
        </surface>
      </collision>
    </link>
''')
    return f'''  <model name="rainy_road_{index:02d}_{kind}">
    <static>true</static>
{''.join(collisions)}    <link name="road_visual">
      <visual name="{kind}_visual">
        <geometry><mesh><uri>model://research_robot/worlds/rainy_road/{mesh}</uri></mesh></geometry>
        <material>
          <ambient>{r * 0.85:.3f} {g * 0.85:.3f} {b * 0.85:.3f} {a}</ambient>
          <diffuse>{r} {g} {b} {a}</diffuse>
          <specular>0.48 0.55 0.63 1</specular><shininess>72</shininess>
          <pbr><metal><roughness>{roughness:.2f}</roughness><metalness>0.0</metalness></metal></pbr>
        </material>
      </visual>
    </link>
  </model>
'''


def continuous_road_base():
    """Provide an uninterrupted asphalt layer beneath the wet-grip sections."""
    write_strip_obj(
        ASSET_DIR / 'continuous_asphalt.obj', 0.0, ROAD_END_M,
        np.linspace(-ROAD_HALF_WIDTH_M - 0.06, ROAD_HALF_WIDTH_M + 0.06, 13),
        0.004,
        step=0.25,
    )
    return '''  <model name="continuous_rainy_road_base">
    <static>true</static><link name="continuous_asphalt">
      <visual name="uninterrupted_asphalt">
        <geometry><mesh><uri>model://research_robot/worlds/rainy_road/continuous_asphalt.obj</uri></mesh></geometry>
        <material>
          <ambient>0.08 0.10 0.12 1</ambient><diffuse>0.11 0.14 0.16 1</diffuse>
          <specular>0.38 0.43 0.49 1</specular><shininess>56</shininess>
          <pbr><metal><roughness>0.38</roughness><metalness>0.0</metalness></metal></pbr>
        </material>
      </visual>
    </link>
  </model>
'''


def lane_markings():
    pieces = ['''  <model name="rainy_road_markings">
    <static>true</static><link name="markings">
''']
    # Continuous pale edge lines, as visible geometry without collision.
    pieces.append('''      <visual name="edge_lines"><geometry><mesh><uri>model://research_robot/worlds/rainy_road/edge_markings.obj</uri></mesh></geometry>
        <material><ambient>0.66 0.70 0.72 1</ambient><diffuse>0.78 0.82 0.84 1</diffuse><emissive>0.04 0.05 0.06 1</emissive></material></visual>
''')
    # Two transparent edge strips in the OBJ and reflective amber center dashes.
    for i, x in enumerate(np.arange(1.2, ROAD_END_M - 0.3, 3.0)):
        yaw = math.atan(center_dy_dx(float(x)))
        pieces.append(f'''      <visual name="center_dash_{i:02d}">
        <pose>{x:.3f} {center_y(float(x)):.3f} 0.012 0 0 {yaw:.6f}</pose>
        <geometry><box><size>1.45 0.075 0.012</size></box></geometry>
        <material><ambient>0.90 0.68 0.19 1</ambient><diffuse>0.98 0.76 0.24 1</diffuse><emissive>0.10 0.06 0.01 1</emissive></material>
      </visual>
''')
    pieces.append('    </link>\n  </model>\n')
    write_edge_markings(ASSET_DIR / 'edge_markings.obj')
    return ''.join(pieces)


def write_edge_markings(path):
    xs = np.linspace(0.0, ROAD_END_M, 180)
    vertices = []
    for x in xs:
        y = center_y(float(x))
        slope = center_dy_dx(float(x))
        scale = math.sqrt(1.0 + slope * slope)
        nx, ny = -slope / scale, 1.0 / scale
        for side in (-1.0, 1.0):
            for offset in (-0.055, 0.055):
                lateral = side * (ROAD_HALF_WIDTH_M - 0.10) + offset
                vertices.append((x + nx * lateral, y + ny * lateral, 0.012))
    with path.open('w', encoding='ascii') as mesh:
        mesh.write('# Reflective edge stripes, visual only\n')
        for x, y, z in vertices:
            mesh.write(f'v {x:.4f} {y:.4f} {z:.4f}\n')
        for _ in vertices:
            mesh.write('vn 0.000000 0.000000 1.000000\n')
        for ix in range(len(xs) - 1):
            for stripe in range(2):
                a = ix * 4 + stripe * 2 + 1
                b = (ix + 1) * 4 + stripe * 2 + 1
                c, d = b + 1, a + 1
                mesh.write(f'f {a}//{a} {b}//{b} {c}//{c}\n')
                mesh.write(f'f {a}//{a} {c}//{c} {d}//{d}\n')


def roadside_trees():
    pieces = []
    for index, x in enumerate(np.arange(4.0, ROAD_END_M - 2.0, 8.0)):
        slope = center_dy_dx(float(x))
        scale = math.sqrt(1.0 + slope * slope)
        normal_x, normal_y = -slope / scale, 1.0 / scale
        for side in (-1.0, 1.0):
            px = x + side * 8.0 * normal_x
            py = center_y(float(x)) + side * 8.0 * normal_y
            pieces.append(f'''  <model name="rain_tree_{index:02d}_{'left' if side < 0 else 'right'}">
    <static>true</static><pose>{px:.3f} {py:.3f} -0.14 0 0 0</pose>
    <link name="tree">
      <collision name="trunk_collision"><pose>0 0 1.05 0 0 0</pose><geometry><cylinder><radius>0.12</radius><length>2.1</length></cylinder></geometry>
        <surface><friction><ode><mu>0.65</mu><mu2>0.55</mu2></ode></friction></surface></collision>
      <visual name="trunk"><pose>0 0 1.05 0 0 0</pose><geometry><cylinder><radius>0.13</radius><length>2.1</length></cylinder></geometry>
        <material><ambient>0.13 0.09 0.07 1</ambient><diffuse>0.23 0.15 0.10 1</diffuse></material></visual>
      <visual name="rain_dark_foliage"><pose>0 0 2.95 0 0 0</pose><geometry><cone><radius>1.05</radius><length>3.1</length></cone></geometry>
        <material><ambient>0.08 0.15 0.12 1</ambient><diffuse>0.13 0.27 0.20 1</diffuse></material></visual>
    </link>
  </model>
''')
    return ''.join(pieces)


def rain_emitter():
    pieces = []
    # Localized, overlapping emitters keep rain over the road instead of
    # diluting particles across the entire valley-sized world.
    for index, x in enumerate((6.0, 18.0, 30.0, 42.0, 54.0)):
        yaw = math.atan(center_dy_dx(x))
        pieces.append(f'''  <model name="rain_sheet_{index:02d}">
    <static>true</static><pose>{x:.3f} {center_y(x):.3f} 6.5 0 1.570796 {yaw:.6f}</pose>
    <link name="rain_link">
      <particle_emitter name="rainfall" type="box">
        <emitting>true</emitting><size>8 8 16</size>
        <particle_size>0.028 0.28 0.028</particle_size>
        <lifetime>1.0</lifetime><min_velocity>8</min_velocity><max_velocity>12</max_velocity>
        <scale_rate>0</scale_rate><rate>800</rate><particle_scatter_ratio>0.015</particle_scatter_ratio>
        <color_start>0.88 0.95 1.0 0.98</color_start><color_end>0.76 0.85 0.96 0.55</color_end>
        <material><ambient>0.72 0.82 0.92 0.88</ambient><diffuse>0.90 0.95 1.0 0.96</diffuse><specular>0.95 0.98 1.0 1</specular></material>
      </particle_emitter>
    </link>
  </model>
''')
    return ''.join(pieces)


def make_world():
    pieces = ['''<?xml version="1.0"?>
<sdf version="1.9">
<world name="research_lab">
  <gravity>0 0 -9.81</gravity>
  <physics name="rainy_road_ode_1ms" type="ignored">
    <max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>1000</real_time_update_rate>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>
  <scene><ambient>0.27 0.30 0.34 1</ambient><background>0.34 0.40 0.47 1</background><shadows>true</shadows></scene>
  <gui fullscreen="0"><camera name="rainy_road_rover_view"><pose>-1.0 -1.5 0.9 0 0.409 0.983</pose><view_controller>orbit</view_controller><projection_type>perspective</projection_type></camera></gui>
  <light name="overcast_sun" type="directional"><pose>0 0 30 0 0 0</pose><cast_shadows>true</cast_shadows>
    <diffuse>0.53 0.59 0.66 1</diffuse><specular>0.20 0.23 0.28 1</specular><direction>-0.36 0.12 -0.92</direction></light>
  <model name="rain_wet_ground"><static>true</static><pose>0 0 -0.16 0 0 0</pose><link name="ground">
    <collision name="ground_collision"><geometry><plane><normal>0 0 1</normal><size>150 100</size></plane></geometry>
      <surface><friction><ode><mu>0.55</mu><mu2>0.48</mu2></ode></friction></surface></collision>
    <visual name="dark_wet_verge"><geometry><plane><normal>0 0 1</normal><size>150 100</size></plane></geometry>
      <material><ambient>0.12 0.16 0.14 1</ambient><diffuse>0.18 0.22 0.19 1</diffuse></material></visual>
  </link></model>
''']
    pieces.append(continuous_road_base())
    for index, section in enumerate(ROAD_SECTIONS):
        pieces.append(road_piece(index, section))
    pieces.append(lane_markings())
    pieces.append(roadside_trees())
    pieces.append(rain_emitter())
    pieces.append('''</world>
</sdf>
''')
    return ''.join(pieces)


def make_preview():
    size = 640
    preview = np.zeros((size, size, 3), dtype=np.uint8)
    preview[:] = (43, 53, 47)

    def pixel(x, y):
        return (round((x + WORLD_SIZE_M / 2) / WORLD_SIZE_M * (size - 1)),
                round((WORLD_SIZE_M / 2 - y) / WORLD_SIZE_M * (size - 1)))

    route = [pixel(float(x), center_y(float(x))) for x in np.linspace(0, ROAD_END_M, 350)]
    cv2.polylines(preview, [np.asarray(route, np.int32)], False, (23, 29, 33), 32, cv2.LINE_AA)
    for x0, x1, kind, _, _, _ in ROAD_SECTIONS:
        points = [pixel(float(x), center_y(float(x))) for x in np.linspace(x0, x1, max(2, int((x1 - x0) * 4)))]
        color = (80, 91, 98) if kind == 'standing_water' else (100, 109, 113)
        cv2.polylines(preview, [np.asarray(points, np.int32)], False, color, 23, cv2.LINE_AA)
    for side in (-1, 1):
        edge = [pixel(float(x), center_y(float(x)) + side * (ROAD_HALF_WIDTH_M - 0.10))
                for x in np.linspace(0, ROAD_END_M, 350)]
        cv2.polylines(preview, [np.asarray(edge, np.int32)], False, (175, 183, 184), 2, cv2.LINE_AA)
    for x in np.arange(1.2, ROAD_END_M - 0.3, 3.0):
        cv2.circle(preview, pixel(float(x), center_y(float(x))), 2, (70, 167, 231), -1, cv2.LINE_AA)
    cv2.circle(preview, pixel(0.0, 0.0), 6, (205, 175, 120), -1, cv2.LINE_AA)
    cv2.putText(preview, 'WET ASPHALT', (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                (210, 216, 218), 1, cv2.LINE_AA)
    return preview


def main():
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    (WORLD_DIR / 'rainy_road.sdf').write_text(make_world(), encoding='utf-8')
    cv2.imwrite(str(TERRAIN_DIR / 'rainy_road_preview.png'), make_preview())
    route = {
        'world_size_m': WORLD_SIZE_M,
        'route_end_x_m': ROAD_END_M,
        'waypoints': [
            {'x': round(float(x), 3), 'y': round(center_y(float(x)), 3)}
            for x in np.linspace(0.0, ROAD_END_M, 117)
        ],
        'speed_breakers': [],
    }
    (TERRAIN_DIR / 'rainy_road_route.json').write_text(
        json.dumps(route, indent=2) + '\n', encoding='utf-8')
    print(f'Generated rainy road world: {WORLD_DIR / "rainy_road.sdf"}')
    print(f'Road segments: {len(ROAD_SECTIONS)}, road length: {ROAD_END_M:.1f} m, width: {ROAD_HALF_WIDTH_M * 2:.1f} m')
    print(f'Rain mesh assets: {ASSET_DIR}')


if __name__ == '__main__':
    main()
