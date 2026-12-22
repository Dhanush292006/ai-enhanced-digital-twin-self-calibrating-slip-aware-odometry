#!/usr/bin/env python3
"""Generate an original, tiled alpine terrain mesh for Gazebo Harmonic.

The terrain is authored locally from deterministic ridge, valley, and erosion
fields. Every tile uses one metre-valued mesh for rendering and collision, with
geology-specific friction; no background image stands in for the mountains.
"""
from pathlib import Path
import json
import math

import cv2
import numpy as np
from scipy.ndimage import gaussian_filter


ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / "ros2_ws/src/research_robot/worlds"
ASSET_DIR = WORLD_DIR / "terrain"
GRID_SIZE = 481                 # 0.25 m samples over 120 m
WORLD_SIZE_M = 120.0
TILE_COUNT = 5
TILE_SIZE_M = WORLD_SIZE_M / TILE_COUNT
TILE_SAMPLES = (GRID_SIZE - 1) // TILE_COUNT + 1
HEIGHT_RANGE_M = 32.0
HEIGHT_ORIGIN_Z = -2.4
SPAWN_HEIGHT_M = 2.4
SEED = 20261219
ROUTE_END_X_M = 58.0
SPEED_BREAKER_X_M = (11.0, 22.0, 34.0, 46.0, 55.0)

GEOLOGY = {
    "brown_soil": {"texture": "brown_soil.png", "mu": 0.62, "mu2": 0.50},
    "dry_grass": {"texture": "dry_grass.png", "mu": 0.50, "mu2": 0.42},
    "gravel": {"texture": "gravel.png", "mu": 0.48, "mu2": 0.40},
    "loose_gravel": {"texture": "loose_gravel.png", "mu": 0.34, "mu2": 0.30},
    "limestone": {"texture": "limestone.png", "mu": 0.72, "mu2": 0.62},
    "dark_rock": {"texture": "dark_rock.png", "mu": 0.85, "mu2": 0.70},
}

# Each 20 m collision tile has a single stable ODE friction pair. The texture
# itself remains detailed, and elevation blends expose limestone and dark rock.
GEOLOGY_TILES = (
    ("limestone", "dark_rock", "limestone", "limestone", "dark_rock"),
    ("brown_soil", "gravel", "dry_grass", "loose_gravel", "limestone"),
    ("gravel", "brown_soil", "brown_soil", "gravel", "loose_gravel"),
    ("dry_grass", "limestone", "brown_soil", "gravel", "dark_rock"),
    ("limestone", "dark_rock", "limestone", "dark_rock", "limestone"),
)


def smoothstep(low, high, values):
    t = np.clip((values - low) / (high - low), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def fractal_field(shape, seed, components):
    """Return a normalized, spatially correlated field at the requested grid."""
    rng = np.random.default_rng(seed)
    rows, cols = shape
    result = np.zeros(shape, dtype=np.float64)
    weight_sq = 0.0
    for cells, weight in components:
        small = rng.standard_normal((cells, cells)).astype(np.float32)
        layer = cv2.resize(small, (cols, rows), interpolation=cv2.INTER_CUBIC)
        layer = layer.astype(np.float64)
        layer -= layer.mean()
        layer /= max(float(layer.std()), 1e-9)
        result += weight * layer
        weight_sq += weight * weight
    result /= math.sqrt(weight_sq)
    return result


def route_center_y(x):
    """Winding, locally authored ghat-road centerline in world coordinates."""
    return 10.0 * np.sin(0.13 * x) + 1.2 * np.sin(0.37 * x)


def make_heightmap():
    axis = np.linspace(-WORLD_SIZE_M / 2, WORLD_SIZE_M / 2, GRID_SIZE)
    x, y = np.meshgrid(axis, axis)

    # Broad, folded ridges with independent crest undulation. Their asymmetric
    # cross-sections and overlapping shoulders produce connected mountain mass,
    # rather than a field of isolated cones.
    warp = fractal_field((GRID_SIZE, GRID_SIZE), SEED + 1,
                         ((5, 1.0), (13, 0.48), (31, 0.22)))
    detail = fractal_field((GRID_SIZE, GRID_SIZE), SEED + 2,
                           ((11, 0.65), (29, 0.40), (73, 0.22), (181, 0.11), (361, 0.05)))
    fine = fractal_field((GRID_SIZE, GRID_SIZE), SEED + 3,
                         ((29, 0.55), (73, 0.34), (181, 0.18), (361, 0.08)))

    ridge_south_y = -34.0 + 0.14 * x + 3.2 * np.sin(0.047 * x + 0.8) + 1.25 * warp
    ridge_north_y = 35.0 - 0.18 * x + 2.5 * np.sin(0.039 * x - 0.4) - 0.95 * warp
    south_width = 11.5 + 2.2 * np.sin(0.025 * x + 1.1)
    north_width = 13.5 + 1.7 * np.cos(0.031 * x)
    south_ridge = 16.5 * np.exp(-np.power(np.abs(y - ridge_south_y) / south_width, 1.42))
    north_ridge = 18.5 * np.exp(-np.power(np.abs(y - ridge_north_y) / north_width, 1.38))

    # An irregular east-facing ridge bends around the high alpine pass. A low
    # saddle in its crest makes the route cross real terrain at the pass.
    east_crest_x = 49.0 + 5.3 * np.sin(0.053 * y + 0.3) + 1.5 * np.sin(0.15 * y)
    east_width = 10.5 + 1.8 * np.sin(0.036 * y)
    east_ridge = 20.0 * np.exp(-np.power(np.abs(x - east_crest_x) / east_width, 1.50))
    pass_notch = np.exp(-0.5 * (((x - 49.0) / 8.0) ** 2 + ((y - 2.0) / 8.0) ** 2))
    east_ridge *= 1.0 - 0.60 * pass_notch

    west_ridge_x = -47.0 + 3.6 * np.sin(0.062 * y - 0.7)
    west_ridge = 15.0 * np.exp(-np.power(np.abs(x - west_ridge_x) / 12.0, 1.48))

    massifs = np.zeros_like(x)
    massif_specs = (
        (-35.0, 5.0, 13.0, 16.0, 21.0, 0.26),
        (-16.0, 43.0, 15.0, 19.0, 14.0, -0.20),
        (18.0, 43.0, 17.5, 20.0, 15.0, 0.16),
        (-27.0, -47.0, 16.0, 20.0, 13.0, -0.18),
        (20.0, -43.0, 13.5, 23.0, 16.0, 0.28),
        (51.0, 39.0, 17.0, 15.0, 18.0, -0.16),
    )
    for cx, cy, peak, wx, wy, angle in massif_specs:
        ca, sa = math.cos(angle), math.sin(angle)
        dx, dy = x - cx, y - cy
        u, v = ca * dx + sa * dy, -sa * dx + ca * dy
        radius = np.power((np.abs(u) / wx) ** 1.65 + (np.abs(v) / wy) ** 1.65, 1.0 / 1.65)
        lobe = peak * np.exp(-0.5 * radius * radius)
        massifs = np.maximum(massifs, lobe)

    mountain_relief = np.maximum.reduce((south_ridge, north_ridge, east_ridge,
                                         west_ridge, massifs))

    # Broad drainage basins cut through the shoulders. A shallow valley follows
    # the approach, while two curved side valleys reveal natural relief nearby.
    valley_a = -3.8 * np.exp(-0.5 * ((y - (-17.0 + 0.12 * x + 2.0 * np.sin(0.05 * x))) / 5.0) ** 2)
    valley_b = -3.2 * np.exp(-0.5 * ((y - (18.0 - 0.10 * x + 2.4 * np.sin(0.046 * x))) / 4.5) ** 2)
    drainage = valley_a + valley_b

    background = (2.8 + mountain_relief + drainage
                  + 0.68 * detail + 0.20 * fine
                  + 0.14 * np.sin(0.35 * x + 0.21 * y) * np.sin(0.27 * y - 0.08 * x))
    background = np.clip(background, 0.65, 29.5)

    # A real, continuous trail profile climbs the shoulder, crosses the saddle,
    # then descends into a broad valley. Its 5 m running surface is lightly
    # roughened; the plateau surrounding the spawn is kept genuinely level.
    path_x = np.array([-60, -45, -30, -15, 0, 9, 18, 28, 38, 45, 52, 60, 72, 85, 100, 120], dtype=float)
    path_h = np.array([4.4, 5.0, 5.8, 5.0, SPAWN_HEIGHT_M, 3.4, 5.4, 8.0,
                       11.0, 11.5, 10.2, 8.8, 7.1, 6.2, 8.2, 9.5], dtype=float)
    path_height = np.interp(x, path_x, path_h)
    path_y = route_center_y(x)
    lateral = y - path_y
    route_mask = 1.0 - smoothstep(5.0, 25.0, np.abs(lateral))
    pass_roughness = smoothstep(29.0, 33.0, x) * (1.0 - smoothstep(46.0, 50.0, x))
    route_surface = (path_height + 0.025 * lateral +
                     (0.035 + 0.060 * pass_roughness) * fine +
                     0.018 * pass_roughness * detail)
    terrain = background * (1.0 - route_mask) + route_surface * route_mask

    radius = np.hypot(x, y)
    plateau_mask = 1.0 - smoothstep(4.5, 9.0, radius)
    terrain = terrain * (1.0 - plateau_mask) + SPAWN_HEIGHT_M * plateau_mask

    # Low rounded speed breakers are sculpted into the height field so their
    # visual surface and collision surface remain the same continuous mesh.
    for breaker_x in SPEED_BREAKER_X_M:
        breaker_y = float(route_center_y(breaker_x))
        tangent = 0.13 * 10.0 * math.cos(0.13 * breaker_x) + \
            0.37 * 1.2 * math.cos(0.37 * breaker_x)
        angle = math.atan(tangent)
        along = ((x - breaker_x) * math.cos(angle) +
                 (y - breaker_y) * math.sin(angle))
        across = (-(x - breaker_x) * math.sin(angle) +
                  (y - breaker_y) * math.cos(angle))
        across_lane = 1.0 - smoothstep(2.25, 3.25, np.abs(across))
        terrain += 0.075 * np.exp(-0.5 * (along / 0.72) ** 2) * across_lane

    # A compact scree traverse borrows the angular loose-rock character in the
    # reference images. Clasts are baked into the same height mesh as the road.
    rng = np.random.default_rng(SEED + 80)
    scree_clast_count = 88
    for _ in range(scree_clast_count):
        cx = float(rng.uniform(31.0, 47.0))
        cy = float(route_center_y(cx) + rng.uniform(-3.0, 3.0))
        rx = float(rng.uniform(0.22, 0.55))
        ry = float(rng.uniform(0.20, 0.48))
        bump_h = float(rng.uniform(0.025, 0.075))
        radial = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2
        terrain += bump_h * np.exp(-1.65 * radial) * (1.0 - smoothstep(1.3, 3.0, radial))

    # Small exposed-rock ribs are part of the terrain mesh itself. They therefore
    # render and collide together instead of appearing as detached props.
    rng = np.random.default_rng(SEED + 100)
    outcrop_count = 0
    attempts = 0
    while outcrop_count < 34 and attempts < 3000:
        attempts += 1
        cx = float(rng.uniform(-54.0, 54.0))
        cy = float(rng.uniform(-54.0, 54.0))
        if min(WORLD_SIZE_M / 2 - abs(cx), WORLD_SIZE_M / 2 - abs(cy)) < 25.0:
            continue
        path_cy = float(route_center_y(cx))
        if math.hypot(cx, cy) < 11.0 or abs(cy - path_cy) < 9.0:
            continue
        rx = float(rng.uniform(0.55, 1.25))
        ry = float(rng.uniform(0.45, 1.05))
        bump_h = float(rng.uniform(0.28, 0.62))
        radial = ((x - cx) / rx) ** 2 + ((y - cy) / ry) ** 2
        terrain += bump_h * np.exp(-2.2 * radial) * (1.0 - smoothstep(1.5, 3.0, radial))
        outcrop_count += 1
    # Feather the near and far edges for the standard south-facing overview.
    # The east-west course remains unmodified so its pass grade stays physical.
    edge_distance = WORLD_SIZE_M / 2 - np.abs(y)
    edge_fade = smoothstep(0.0, 12.0, edge_distance)
    terrain = SPAWN_HEIGHT_M + (terrain - SPAWN_HEIGHT_M) * edge_fade
    terrain = gaussian_filter(terrain, sigma=0.72, mode="nearest")
    terrain = np.clip(terrain, 0.50, HEIGHT_RANGE_M - 0.15)

    spacing = WORLD_SIZE_M / (GRID_SIZE - 1)
    dy, dx = np.gradient(terrain, spacing, spacing)
    slope_deg = np.degrees(np.arctan(np.hypot(dx, dy)))
    gray = np.rint(terrain / HEIGHT_RANGE_M * 255.0).astype(np.uint8)

    # The approach grade is reported separately so navigation constraints can
    # be checked without averaging the steep off-trail alpine faces into it.
    route_slope_samples = []
    for route_x in np.arange(0.0, ROUTE_END_X_M + 0.1, 0.5):
        col = int(np.clip(round((route_x + WORLD_SIZE_M / 2) / spacing), 0, GRID_SIZE - 1))
        route_y = float(route_center_y(route_x))
        row = int(np.clip(round((route_y + WORLD_SIZE_M / 2) / spacing), 0, GRID_SIZE - 1))
        route_slope_samples.append(slope_deg[row, col])
    route_slope = np.asarray(route_slope_samples)
    return gray, terrain, slope_deg, route_slope, axis, outcrop_count


def texture_image(base_bgr, seed, kind):
    rng = np.random.default_rng(seed)
    size = 512
    field = fractal_field((size, size), seed,
                          ((4, 0.9), (12, 0.6), (32, 0.42), (80, 0.24), (192, 0.16), (384, 0.08)))
    detail = rng.normal(0.0, 1.0, (size, size)).astype(np.float32)
    detail = cv2.GaussianBlur(detail, (0, 0), 0.8)
    detail /= max(float(detail.std()), 1e-6)
    variation = 14.0 if kind in ("limestone", "dark_rock") else 18.0
    texture = np.empty((size, size, 3), dtype=np.float32)
    for channel, base in enumerate(base_bgr):
        texture[:, :, channel] = base + variation * field + 5.0 * detail

    # Mineral clasts and fractured seams give the generated material visible
    # scale when the rover camera is close to the surface.
    if kind in ("gravel", "loose_gravel", "limestone", "dark_rock"):
        count = 950 if kind in ("gravel", "loose_gravel") else 230
        for _ in range(count):
            px = int(rng.integers(0, size))
            py = int(rng.integers(0, size))
            radius = int(rng.integers(1, 4 if kind != "limestone" else 6))
            delta = int(rng.integers(-30, 31))
            color = tuple(int(np.clip(c + delta, 0, 255)) for c in base_bgr)
            cv2.ellipse(texture, (px, py), (radius * 2, max(1, radius)),
                        float(rng.uniform(0, 180)), 0, 360, color, -1, cv2.LINE_AA)
    if kind in ("limestone", "dark_rock"):
        for _ in range(75):
            x0, y0 = int(rng.integers(0, size)), int(rng.integers(0, size))
            dx, dy = int(rng.integers(-42, 43)), int(rng.integers(-14, 15))
            color = tuple(int(np.clip(c * rng.uniform(0.65, 0.88), 0, 255)) for c in base_bgr)
            cv2.line(texture, (x0, y0), (x0 + dx, y0 + dy), color,
                     int(rng.integers(1, 3)), cv2.LINE_AA)

    image = np.uint8(np.clip(texture, 0, 255))
    height = np.uint8(np.clip(128.0 + 19.0 * field + 5.0 * detail, 0, 255))
    nx = -cv2.Sobel(height, cv2.CV_32F, 1, 0, ksize=3) * 0.12
    ny = -cv2.Sobel(height, cv2.CV_32F, 0, 1, ksize=3) * 0.12
    nz = np.ones_like(nx)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    # cv2 writes BGR arrays, so store the tangent-space XYZ vector in reversed
    # channel order for the on-disk RGB normal map.
    normal = np.dstack((255.0 * nz / norm,
                        128.0 + 127.0 * ny / norm,
                        128.0 + 127.0 * nx / norm))
    return image, np.uint8(np.clip(normal, 0, 255))




def terrain_preview(albedo, height, slope_deg):
    """Show the same generated grass, gravel, and scree blend as Gazebo."""
    spacing = WORLD_SIZE_M / (GRID_SIZE - 1)
    dy, dx = np.gradient(height, spacing, spacing)
    shade = np.clip(0.82 + 0.36 * (-0.62 * dx - 0.52 * dy), 0.46, 1.18)
    shade = cv2.resize(shade.astype(np.float32), (albedo.shape[1], albedo.shape[0]),
                       interpolation=cv2.INTER_LINEAR)
    shaded = np.uint8(np.clip(albedo.astype(np.float32) * shade[..., None], 0, 255))
    preview = cv2.resize(shaded, (640, 640), interpolation=cv2.INTER_AREA)
    # Overlay the winding course and the transverse physical speed breakers.
    def pixel(x, y):
        return (int(round((x + WORLD_SIZE_M / 2) / WORLD_SIZE_M * 639)),
                int(round((WORLD_SIZE_M / 2 - y) / WORLD_SIZE_M * 639)))

    route_pixels = [pixel(float(x), float(route_center_y(x)))
                    for x in np.linspace(0.0, ROUTE_END_X_M, 300)]
    cv2.polylines(preview, [np.asarray(route_pixels, dtype=np.int32)], False,
                  (45, 52, 55), 7, cv2.LINE_AA)
    cv2.polylines(preview, [np.asarray(route_pixels, dtype=np.int32)], False,
                  (171, 184, 195), 4, cv2.LINE_AA)
    cv2.circle(preview, pixel(0.0, 0.0), 6, (205, 175, 120), -1, cv2.LINE_AA)
    for breaker_x in SPEED_BREAKER_X_M:
        breaker_y = float(route_center_y(breaker_x))
        tangent = 0.13 * 10.0 * math.cos(0.13 * breaker_x) + \
            0.37 * 1.2 * math.cos(0.37 * breaker_x)
        normal_angle = math.atan(tangent) + math.pi / 2.0
        dx, dy = 2.7 * math.cos(normal_angle), 2.7 * math.sin(normal_angle)
        cv2.line(preview, pixel(breaker_x - dx, breaker_y - dy),
                 pixel(breaker_x + dx, breaker_y + dy), (42, 195, 230), 3, cv2.LINE_AA)
    return preview








def world_header():
    return '''<?xml version="1.0"?>
<sdf version="1.9">
  <world name="research_lab">
    <gravity>0 0 -9.81</gravity>
    <physics name="alpine_ode_1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.42 0.43 0.45 1</ambient>
      <background>0.56 0.68 0.81 1</background>
      <shadows>true</shadows>
    </scene>
    <gui fullscreen="0">
      <camera name="alpine_course_overview">
        <pose>0 -90 60 0 0.588 1.571</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>
    <light name="high_alpine_sun" type="directional">
      <pose>0 0 50 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <diffuse>0.96 0.92 0.84 1</diffuse>
      <specular>0.28 0.27 0.24 1</specular>
      <direction>-0.42 0.24 -0.88</direction>
    </light>
    <!-- Deep subsoil prevents any fallback plane from touching the route. -->
    <model name="deep_subsoil">
      <static>true</static><pose>0 0 -28 0 0 0</pose>
      <link name="subsoil">
        <collision name="subsoil_collision"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <surface><friction><ode><mu>0.55</mu><mu2>0.45</mu2></ode></friction></surface>
        </collision>
      </link>
    </model>
'''


def write_tile_mesh(terrain, row, col):
    """Write a 0.25 m tiled mesh whose vertex z values are world metres."""
    center_x = -WORLD_SIZE_M / 2 + (col + 0.5) * TILE_SIZE_M
    center_y = -WORLD_SIZE_M / 2 + (row + 0.5) * TILE_SIZE_M
    first_y = row * (TILE_SAMPLES - 1)
    first_x = col * (TILE_SAMPLES - 1)
    window = terrain[first_y:first_y + TILE_SAMPLES,
                     first_x:first_x + TILE_SAMPLES]
    spacing = WORLD_SIZE_M / (GRID_SIZE - 1)
    gy, gx = np.gradient(terrain, spacing, spacing)
    normals = np.dstack((-gx, -gy, np.ones_like(gx)))
    normals /= np.linalg.norm(normals, axis=2, keepdims=True)
    normal_window = normals[first_y:first_y + TILE_SAMPLES,
                            first_x:first_x + TILE_SAMPLES]
    path = ASSET_DIR / f"alpine_mesh_r{row:02d}_c{col:02d}.obj"
    with open(path, "w", encoding="ascii") as mesh:
        mesh.write("# Locally generated alpine terrain tile; z is metres\n")
        for rr in range(TILE_SAMPLES):
            y_local = (rr * spacing) - TILE_SIZE_M / 2.0
            for cc in range(TILE_SAMPLES):
                x_local = (cc * spacing) - TILE_SIZE_M / 2.0
                z_world = window[rr, cc] + HEIGHT_ORIGIN_Z
                mesh.write(f"v {x_local:.4f} {y_local:.4f} {z_world:.4f}\n")
        for rr in range(TILE_SAMPLES):
            for cc in range(TILE_SAMPLES):
                u = (col * TILE_SIZE_M + cc * spacing) / WORLD_SIZE_M
                v = (row * TILE_SIZE_M + rr * spacing) / WORLD_SIZE_M
                mesh.write(f"vt {u:.6f} {v:.6f}\n")
        for rr in range(TILE_SAMPLES):
            for cc in range(TILE_SAMPLES):
                nx, ny, nz = normal_window[rr, cc]
                mesh.write(f"vn {nx:.6f} {ny:.6f} {nz:.6f}\n")
        for rr in range(TILE_SAMPLES - 1):
            for cc in range(TILE_SAMPLES - 1):
                a = rr * TILE_SAMPLES + cc + 1
                b = a + 1
                d = a + TILE_SAMPLES
                c = d + 1
                mesh.write(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n")
                mesh.write(f"f {a}/{a}/{a} {c}/{c}/{c} {d}/{d}/{d}\n")
    return path.name, center_x, center_y


def tile_sdf(row, col, geo, mesh_name, center_x, center_y):
    material = GEOLOGY[geo]
    uri = f"model://research_robot/worlds/terrain/{mesh_name}"
    return f'''    <model name="alpine_mesh_r{row:02d}_c{col:02d}_{geo}">
      <static>true</static><pose>{center_x:.3f} {center_y:.3f} 0 0 0 0</pose>
      <link name="terrain">
        <collision name="geological_mesh_collision">
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
          <surface>
            <friction><ode><mu>{material['mu']:.2f}</mu><mu2>{material['mu2']:.2f}</mu2></ode></friction>
            <contact><ode><kp>120000</kp><kd>1200</kd><max_vel>0.015</max_vel><min_depth>0.001</min_depth></ode></contact>
          </surface>
        </collision>
        <visual name="textured_alpine_mesh">
          <geometry><mesh><uri>{uri}</uri></mesh></geometry>
          <material>
            <ambient>0.82 0.82 0.82 1</ambient><diffuse>0.82 0.82 0.82 1</diffuse>
            <pbr><metal><albedo_map>model://research_robot/worlds/terrain/alpine_surface.png</albedo_map><roughness>0.96</roughness><metalness>0.0</metalness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>
'''


def make_albedo_map(terrain, slope_deg):
    """Bake locally generated geology into one seamless terrain texture.

    Collision tiles retain geology-specific friction, but the visual material
    follows elevation and slope continuously to hide square mesh boundaries.
    """
    output_size = 2048
    terrain_map = cv2.resize(terrain.astype(np.float32), (output_size, output_size),
                             interpolation=cv2.INTER_CUBIC)
    slope_map = cv2.resize(slope_deg.astype(np.float32), (output_size, output_size),
                           interpolation=cv2.INTER_LINEAR)
    geology_noise = fractal_field((512, 512), SEED + 710,
                                  ((7, 0.65), (21, 0.42), (67, 0.24), (190, 0.10)))
    geology_noise = cv2.resize(geology_noise.astype(np.float32), (output_size, output_size),
                               interpolation=cv2.INTER_CUBIC)
    coarse_noise = fractal_field((512, 512), SEED + 711, ((9, 0.7), (33, 0.3)))
    coarse_noise = cv2.resize(coarse_noise.astype(np.float32), (output_size, output_size),
                              interpolation=cv2.INTER_CUBIC)
    axis = np.linspace(-WORLD_SIZE_M / 2, WORLD_SIZE_M / 2, output_size)
    x, y = np.meshgrid(axis, axis)
    lateral = y - route_center_y(x)
    route_ends = smoothstep(-2.0, 1.5, x) * (1.0 - smoothstep(ROUTE_END_X_M - 2.0,
                                                              ROUTE_END_X_M + 2.0, x))
    route_mask = (1.0 - smoothstep(2.15, 3.6, np.abs(lateral))) * route_ends
    pass_zone = (smoothstep(29.0, 35.0, x) *
                 (1.0 - smoothstep(46.0, 52.0, x)) *
                 (1.0 - smoothstep(10.0, 21.0, np.abs(lateral))) * route_ends)

    high_ground = smoothstep(12.0, 24.0, terrain_map)
    steep_ground = smoothstep(19.0, 45.0, slope_map)
    exposed_rock = np.clip(0.32 * high_ground + 0.64 * steep_ground + 0.58 * pass_zone,
                           0.0, 0.96)
    dark_share = np.clip(0.26 + 0.34 * smoothstep(17.0, 28.0, terrain_map)
                         + 0.13 * geology_noise, 0.05, 0.82)
    dark_rock = exposed_rock * dark_share
    limestone = exposed_rock - dark_rock

    scree_share = np.clip(0.14 + 0.40 * smoothstep(12.0, 38.0, slope_map)
                          + 0.14 * coarse_noise + 0.18 * pass_zone, 0.08, 0.88)
    scree = (1.0 - exposed_rock) * scree_share
    lowland = 1.0 - exposed_rock - scree
    grass_share = np.clip(0.56 + 0.15 * geology_noise + 0.09 * coarse_noise, 0.25, 0.82)
    dry_grass = lowland * grass_share
    brown_soil = lowland - dry_grass
    gravel_share = np.clip(0.42 + 0.26 * coarse_noise, 0.14, 0.78)
    loose_gravel = scree * gravel_share
    gravel = scree - loose_gravel

    weights = {
        "brown_soil": brown_soil,
        "dry_grass": dry_grass,
        "gravel": gravel,
        "loose_gravel": loose_gravel,
        "limestone": limestone,
        "dark_rock": dark_rock,
    }
    rough_pass = np.clip(pass_zone * (0.55 + 0.18 * coarse_noise), 0.0, 0.85)
    road_gravel = 0.88 - 0.30 * rough_pass
    road_loose = 0.12 + 0.22 * rough_pass
    road_rock = 0.08 * rough_pass
    for name in weights:
        weights[name] *= 1.0 - route_mask
    weights["gravel"] += route_mask * road_gravel
    weights["loose_gravel"] += route_mask * road_loose
    weights["dark_rock"] += route_mask * road_rock
    canvas = np.zeros((output_size, output_size, 3), dtype=np.float32)
    for name, weight in weights.items():
        texture = cv2.imread(str(ASSET_DIR / GEOLOGY[name]["texture"]), cv2.IMREAD_COLOR)
        # Four repetitions keep the mineral clasts at a plausible sub-metre scale.
        texture = np.tile(texture, (4, 4, 1)).astype(np.float32)
        canvas += texture * weight[..., None].astype(np.float32)
    return np.uint8(np.clip(canvas, 0, 255))






def write_world(terrain, outcrop_count):
    pieces = [world_header()]
    for row in range(TILE_COUNT):
        for col in range(TILE_COUNT):
            mesh_name, center_x, center_y = write_tile_mesh(terrain, row, col)
            pieces.append(tile_sdf(row, col, GEOLOGY_TILES[row][col], mesh_name,
                                   center_x, center_y))
    pieces.append("  </world>\n</sdf>\n")
    world_path = WORLD_DIR / "mountain_terrain.sdf"
    world_path.write_text("".join(pieces), encoding="utf-8")
    # Preserve the old comparison-world filename for existing experiment
    # scripts, while ensuring it resolves to the same physical alpine terrain.
    (WORLD_DIR / "terrain_comparison.sdf").write_text("".join(pieces), encoding="utf-8")
    return outcrop_count


def main():
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    for obsolete_asset in ("mountain_heightmap.pgm", "comparison_heightmap.pgm",
                           "alpine_heightfield.pgm",
                           "grass.png", "soil.png", "rock.png", "asphalt.png",
                           "flat_normal.png", "alpine_boulder.obj", "dry_alpine_tuft.obj"):
        (ASSET_DIR / obsolete_asset).unlink(missing_ok=True)
    gray, terrain, slope, route_slope, axis, outcrop_count = make_heightmap()
    colors = {
        "brown_soil": ((64, 91, 122), 41),
        "dry_grass": ((56, 105, 67), 42),
        "gravel": ((137, 148, 158), 43),
        "loose_gravel": ((93, 105, 118), 44),
        "limestone": ((158, 160, 164), 45),
        "dark_rock": ((64, 70, 77), 46),
    }
    for name, (color, seed) in colors.items():
        image, normal = texture_image(color, seed, name)
        cv2.imwrite(str(ASSET_DIR / GEOLOGY[name]["texture"]), image)
        cv2.imwrite(str(ASSET_DIR / f"{name}_normal.png"), normal)
    for stale_tile in ASSET_DIR.glob("alpine_tile_*.pgm"):
        stale_tile.unlink(missing_ok=True)
    albedo = make_albedo_map(terrain, slope)
    cv2.imwrite(str(ASSET_DIR / "alpine_surface.png"), albedo)
    cv2.imwrite(str(ASSET_DIR / "mountain_preview.png"), terrain_preview(albedo, terrain, slope))
    outcrop_count = write_world(terrain, outcrop_count)

    spawn_height = terrain[np.hypot(*np.meshgrid(axis, axis)) < 1.0] + HEIGHT_ORIGIN_Z
    world_elevation = terrain + HEIGHT_ORIGIN_Z
    slope_stats = np.percentile(slope, [50, 90, 95, 99, 100]).tolist()
    route_stats = np.percentile(route_slope, [50, 90, 95, 99, 100]).tolist()
    stats = {
        "terrain_style": "procedural_rocky_tirumala_ghat_inspired",
        "inspiration": ["Tirupati / Tirumala hill-road character"],
        "world_size_m": WORLD_SIZE_M,
        "grid_samples": GRID_SIZE,
        "horizontal_resolution_m": WORLD_SIZE_M / (GRID_SIZE - 1),
        "height_range_m": HEIGHT_RANGE_M,
        "terrain_min_elevation_m": float(world_elevation.min()),
        "terrain_max_elevation_m": float(world_elevation.max()),
        "height_max_m": float(world_elevation.max()),
        "terrain_relief_m": float(world_elevation.max() - world_elevation.min()),
        "tile_count": TILE_COUNT * TILE_COUNT,
        "tile_size_m": TILE_SIZE_M,
        "collision_matches_visible_terrain_mesh": True,
        "spawn_plateau_elevation_m": float(spawn_height.mean()),
        "spawn_plateau_range_m": [float(spawn_height.min()), float(spawn_height.max())],
        "overall_slope_percentiles_deg_50_90_95_99_max": slope_stats,
        "route_slope_percentiles_deg_50_90_95_99_max": route_stats,
        "surface_friction": {name: {"mu": data["mu"], "mu2": data["mu2"]}
                             for name, data in GEOLOGY.items()},
        "embedded_rock_outcrop_count": outcrop_count,
        "rocky_scree_clast_count": 88,
        "sparse_alpine_vegetation": "procedural green and dry-grass material patches",
        "route_regions": ["smooth plateau", "brown soil", "gravel trail",
                          "loose gravel", "rough scree traverse", "rocky pass", "downhill valley",
                          "physical speed breakers"],
        "route_end_x_m": ROUTE_END_X_M,
        "speed_breaker_count": len(SPEED_BREAKER_X_M),
        "generated_locally": True,
        "source_dem": None,
    }
    (ASSET_DIR / "mountain_stats.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    route = {
        "world_size_m": WORLD_SIZE_M,
        "route_end_x_m": ROUTE_END_X_M,
        "waypoints": [
            {"x": round(float(x), 3), "y": round(float(route_center_y(x)), 3)}
            for x in np.linspace(0.0, ROUTE_END_X_M, 117)
        ],
        "speed_breakers": [
            {"x": round(float(x), 3), "y": round(float(route_center_y(x)), 3),
             "height_m": 0.075}
            for x in SPEED_BREAKER_X_M
        ],
    }
    (ASSET_DIR / "mountain_route.json").write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")
    print(f"Generated {GRID_SIZE} x {GRID_SIZE} alpine terrain mesh over {WORLD_SIZE_M:.0f} m x {WORLD_SIZE_M:.0f} m")
    print(f"Terrain tiles: {TILE_COUNT * TILE_COUNT} x {TILE_SIZE_M:.0f} m, {TILE_SAMPLES} x {TILE_SAMPLES} vertices each")
    print(f"Elevation range: {terrain.min():.2f} to {terrain.max():.2f} m; relief {terrain.max() - terrain.min():.2f} m")
    print("Overall slope (50/90/95/99/max deg):", np.round(slope_stats, 1).tolist())
    print("Route slope (50/90/95/99/max deg):", np.round(route_stats, 1).tolist())
    print(f"Flat spawn pad range inside 1 m: {spawn_height.min():.4f} to {spawn_height.max():.4f} m")
    print(f"Added {outcrop_count} embedded rocky outcrops to the render/collision meshes")
    print(f"Carved {len(SPEED_BREAKER_X_M)} physical speed breakers into the ghat route")


if __name__ == "__main__":
    main()
