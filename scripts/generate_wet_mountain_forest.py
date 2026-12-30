#!/usr/bin/env python3
"""Build the local wet mountain forest world from the project's terrain field.

Terrain and road are exported as bounded OBJ meshes shared by Gazebo visual
and collision geometry.  The route is removed from the terrain tiles before
the road meshes are written, so each trail surface can carry its own ODE
friction pair without hidden, overlapping ground contacts.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / "ros2_ws/src/research_robot/worlds"
ASSET_DIR = WORLD_DIR / "mountain_forest"
TERRAIN_DIR = WORLD_DIR / "terrain"
sys.path.insert(0, str(ROOT / "scripts"))
from generate_mountain_terrain import (  # noqa: E402
    HEIGHT_ORIGIN_Z,
    TILE_COUNT,
    TILE_SIZE_M,
    WORLD_SIZE_M,
    make_heightmap,
    route_center_y,
)


GRID_STEP_M = 0.5
ROAD_START_X_M = 0.0
ROAD_END_X_M = 58.0
ROAD_HALF_WIDTH_M = 2.8
SEED = 20261230

SURFACES = {
    "dry_gravel": {"mu": 0.75, "mu2": 0.68, "texture": "dry_gravel.png"},
    "wet_gravel": {"mu": 0.40, "mu2": 0.34, "texture": "wet_gravel.png"},
    "mud": {"mu": 0.25, "mu2": 0.20, "texture": "mud.png"},
    "wet_rock": {"mu": 0.20, "mu2": 0.16, "texture": "wet_rock.png"},
    "puddle": {"mu": 0.15, "mu2": 0.12, "texture": "puddle_water.png"},
}

ROAD_ZONES = (
    (0.0, 7.5, "dry_gravel"),
    (7.5, 15.5, "wet_gravel"),
    (15.5, 23.0, "mud"),
    (23.0, 30.0, "wet_rock"),
    (30.0, 37.0, "wet_gravel"),
    (37.0, 44.0, "mud"),
    (44.0, 51.0, "wet_rock"),
    (51.0, 58.0, "wet_gravel"),
)
PUDDLES = (
    {"x": 18.2, "rx": 1.55, "ry": 1.12, "phase": 0.3},
    {"x": 33.4, "rx": 1.30, "ry": 1.35, "phase": 1.8},
    {"x": 47.2, "rx": 1.75, "ry": 1.16, "phase": 3.2},
)


def forest_route_y(x: float) -> float:
    """Ease the original winding course into a straight robot launch apron."""
    x = float(x)
    if x >= 8.0:
        return float(route_center_y(x))
    t = np.clip(x / 8.0, 0.0, 1.0)
    blend = t * t * (3.0 - 2.0 * t)
    return float(route_center_y(x)) * float(blend)


def smooth_noise(size: int, seed: int, layers) -> np.ndarray:
    rng = np.random.default_rng(seed)
    output = np.zeros((size, size), dtype=np.float32)
    weight_sum = 0.0
    for cells, weight in layers:
        field = rng.standard_normal((cells, cells)).astype(np.float32)
        field = cv2.resize(field, (size, size), interpolation=cv2.INTER_CUBIC)
        field -= field.mean()
        field /= max(float(field.std()), 1e-6)
        output += weight * field
        weight_sum += weight * weight
    return output / math.sqrt(weight_sum)


def write_texture(path: Path, base_bgr, seed: int, kind: str) -> None:
    size = 768
    rng = np.random.default_rng(seed)
    low = smooth_noise(size, seed, ((5, 1.0), (18, 0.48), (60, 0.25), (180, 0.12)))
    fine = cv2.GaussianBlur(rng.normal(0, 1, (size, size)).astype(np.float32), (0, 0), 0.8)
    fine /= max(float(fine.std()), 1e-6)
    texture = np.empty((size, size, 3), np.float32)
    for c, value in enumerate(base_bgr):
        texture[:, :, c] = value + 13.0 * low + 5.0 * fine

    if kind in ("dry_gravel", "wet_gravel", "wet_rock"):
        pebble_count = 1300 if kind != "wet_rock" else 420
        for _ in range(pebble_count):
            x, y = int(rng.integers(size)), int(rng.integers(size))
            r = int(rng.integers(1, 5 if kind != "wet_rock" else 8))
            delta = int(rng.integers(-28, 29))
            color = tuple(int(np.clip(v + delta, 0, 255)) for v in base_bgr)
            cv2.ellipse(texture, (x, y), (r * 2, max(1, r)),
                        float(rng.uniform(0, 180)), 0, 360, color, -1, cv2.LINE_AA)
    elif kind == "mud":
        # Shallow, branching wet ruts and scattered gravel grains in the tile.
        for line in range(11):
            x0 = int(rng.integers(size))
            y0 = int(rng.integers(size))
            x1 = int(np.clip(x0 + rng.integers(-150, 151), 0, size - 1))
            y1 = int(np.clip(y0 + rng.integers(90, 310), 0, size - 1))
            shade = int(rng.integers(-12, 6))
            color = tuple(int(np.clip(v + shade, 0, 255)) for v in base_bgr)
            cv2.line(texture, (x0, y0), (x1, y1), color,
                     int(rng.integers(2, 7)), cv2.LINE_AA)
        for _ in range(700):
            x, y = int(rng.integers(size)), int(rng.integers(size))
            cv2.circle(texture, (x, y), int(rng.integers(1, 3)),
                       (79, 87, 94), -1, cv2.LINE_AA)
    elif kind == "puddle":
        # Brown silt under slate reflections; no external photograph is used.
        for _ in range(38):
            x = int(rng.integers(size))
            y = int(rng.integers(size))
            dx = int(rng.integers(20, 100))
            dy = int(rng.integers(1, 5))
            cv2.ellipse(texture, (x, y), (dx, dy), float(rng.uniform(-20, 20)),
                        0, 360, (116, 123, 130), 1, cv2.LINE_AA)

    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), np.uint8(np.clip(texture, 0, 255)))


def make_forest_floor(height: np.ndarray, slope: np.ndarray) -> np.ndarray:
    """Bake original procedural grass/soil/rock patches into a seamless map."""
    size = 2048
    h = cv2.resize(height.astype(np.float32), (size, size), interpolation=cv2.INTER_CUBIC)
    s = cv2.resize(slope.astype(np.float32), (size, size), interpolation=cv2.INTER_LINEAR)
    noise = cv2.resize(smooth_noise(512, SEED + 1,
                                    ((7, .8), (23, .45), (73, .23), (185, .12))),
                       (size, size), interpolation=cv2.INTER_CUBIC)
    detail = cv2.resize(smooth_noise(512, SEED + 2,
                                     ((19, .7), (71, .35), (190, .16))),
                        (size, size), interpolation=cv2.INTER_CUBIC)
    rock = np.clip(.12 + .50 * np.clip((s - 16.0) / 38.0, 0, 1)
                   + .23 * np.clip((h - 14.0) / 17.0, 0, 1), .08, .82)
    grass = np.clip(.57 + .17 * noise + .11 * detail, .23, .78) * (1.0 - rock)
    soil = 1.0 - rock - grass
    # OpenCV stores BGR; colors are muted under cloud and rain.
    palette = {
        "grass": np.array((45.0, 78.0, 49.0), np.float32),
        "soil": np.array((55.0, 62.0, 57.0), np.float32),
        "rock": np.array((117.0, 119.0, 119.0), np.float32),
    }
    image = (grass[..., None] * palette["grass"]
             + soil[..., None] * palette["soil"]
             + rock[..., None] * palette["rock"])
    image += (8.0 * noise + 4.0 * detail)[..., None]
    return np.uint8(np.clip(image, 0, 255))


def sample_height(height: np.ndarray, x: float, y: float) -> float:
    step = WORLD_SIZE_M / (height.shape[0] - 1)
    col = np.clip((x + WORLD_SIZE_M / 2) / step, 0, height.shape[1] - 1)
    row = np.clip((y + WORLD_SIZE_M / 2) / step, 0, height.shape[0] - 1)
    c0, r0 = int(math.floor(col)), int(math.floor(row))
    c1, r1 = min(c0 + 1, height.shape[1] - 1), min(r0 + 1, height.shape[0] - 1)
    fx, fy = col - c0, row - r0
    top = float(height[r0, c0]) * (1 - fx) + float(height[r0, c1]) * fx
    bottom = float(height[r1, c0]) * (1 - fx) + float(height[r1, c1]) * fx
    return top * (1 - fy) + bottom * fy + HEIGHT_ORIGIN_Z


def write_obj(path: Path, vertices, uvs, faces) -> None:
    points = np.asarray(vertices, dtype=np.float64)
    triangles = np.asarray(faces, dtype=np.int64) - 1
    normals = np.zeros_like(points)
    if len(triangles):
        p0 = points[triangles[:, 0]]
        p1 = points[triangles[:, 1]]
        p2 = points[triangles[:, 2]]
        face_normals = np.cross(p1 - p0, p2 - p0)
        np.add.at(normals, triangles[:, 0], face_normals)
        np.add.at(normals, triangles[:, 1], face_normals)
        np.add.at(normals, triangles[:, 2], face_normals)
    lengths = np.linalg.norm(normals, axis=1)
    invalid = lengths < 1e-10
    normals[invalid] = (0.0, 0.0, 1.0)
    lengths[invalid] = 1.0
    normals /= lengths[:, None]
    with path.open("w", encoding="ascii") as mesh:
        mesh.write("# Generated locally; metre-valued vertices, used for rendering and collision\n")
        mesh.write("mtllib mountain_forest.mtl\nusemtl research_surface\n")
        for x, y, z in vertices:
            mesh.write(f"v {x:.4f} {y:.4f} {z:.4f}\n")
        for u, v in uvs:
            mesh.write(f"vt {u:.6f} {v:.6f}\n")
        for nx, ny, nz in normals:
            mesh.write(f"vn {nx:.6f} {ny:.6f} {nz:.6f}\n")
        for a, b, c in faces:
            mesh.write(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}\n")


def write_terrain_tiles(height: np.ndarray) -> int:
    axis = np.linspace(-WORLD_SIZE_M / 2, WORLD_SIZE_M / 2, height.shape[0])
    vertices_per_tile = int(round(TILE_SIZE_M / GRID_STEP_M)) + 1
    stride = int(round(GRID_STEP_M / (WORLD_SIZE_M / (height.shape[0] - 1))))
    written_faces = 0
    for row in range(TILE_COUNT):
        for col in range(TILE_COUNT):
            start_r = int(round(row * TILE_SIZE_M / GRID_STEP_M))
            start_c = int(round(col * TILE_SIZE_M / GRID_STEP_M))
            center_x = -WORLD_SIZE_M / 2 + (col + .5) * TILE_SIZE_M
            center_y = -WORLD_SIZE_M / 2 + (row + .5) * TILE_SIZE_M
            vertices = []
            uvs = []
            for rr in range(vertices_per_tile):
                iy = min((start_r + rr) * stride, height.shape[0] - 1)
                y = axis[iy]
                for cc in range(vertices_per_tile):
                    ix = min((start_c + cc) * stride, height.shape[1] - 1)
                    x = axis[ix]
                    vertices.append((x - center_x, y - center_y,
                                     float(height[iy, ix]) + HEIGHT_ORIGIN_Z))
                    uvs.append(((x + WORLD_SIZE_M / 2) / WORLD_SIZE_M,
                                (y + WORLD_SIZE_M / 2) / WORLD_SIZE_M))
            faces = []
            for rr in range(vertices_per_tile - 1):
                for cc in range(vertices_per_tile - 1):
                    i00 = rr * vertices_per_tile + cc + 1
                    i10 = i00 + 1
                    i01 = i00 + vertices_per_tile
                    i11 = i01 + 1
                    x = -WORLD_SIZE_M / 2 + (start_c + cc + .5) * GRID_STEP_M
                    y = -WORLD_SIZE_M / 2 + (start_r + rr + .5) * GRID_STEP_M
                    # Drop the route footprint from this terrain tile. The trail
                    # meshes own the visible and colliding surface in the gap.
                    cut = (ROAD_START_X_M - .5 <= x <= ROAD_END_X_M + .5
                           and abs(y - forest_route_y(x)) <= 2.48)
                    if not cut:
                        faces.extend(((i00, i10, i11), (i00, i11, i01)))
            name = f"forest_terrain_r{row:02d}_c{col:02d}.obj"
            write_obj(ASSET_DIR / name, vertices, uvs, faces)
            written_faces += len(faces)
            tile_mu = .54 if row in (1, 2, 3) else .48
            tile_mu2 = tile_mu - .08
            # Terrain and its visual share one mesh and have contact friction.
            terrain_models.append(f'''  <model name="forest_terrain_r{row:02d}_c{col:02d}">
    <static>true</static><pose>{center_x:.3f} {center_y:.3f} 0 0 0 0</pose>
    <link name="terrain">
      <collision name="terrain_contact"><geometry><mesh><uri>model://research_robot/worlds/mountain_forest/{name}</uri></mesh></geometry>
        <surface><friction><ode><mu>{tile_mu:.2f}</mu><mu2>{tile_mu2:.2f}</mu2></ode><bullet><friction>{tile_mu:.2f}</friction><friction2>{tile_mu2:.2f}</friction2></bullet></friction>
          <contact><ode><kp>120000</kp><kd>1200</kd><max_vel>0.015</max_vel><min_depth>0.001</min_depth></ode></contact></surface>
      </collision>
      <visual name="wet_forest_floor"><geometry><mesh><uri>model://research_robot/worlds/mountain_forest/{name}</uri></mesh></geometry>
        <material><ambient>0.78 0.80 0.78 1</ambient><diffuse>0.82 0.84 0.82 1</diffuse>
          <pbr><metal><albedo_map>model://research_robot/worlds/mountain_forest/textures/forest_floor.png</albedo_map><roughness>0.98</roughness><metalness>0.0</metalness></metal></pbr>
        </material>
      </visual>
    </link>
  </model>
''')
    return written_faces


def surface_for_x(x: float) -> str:
    for start, end, surface in ROAD_ZONES:
        if start <= x < end or math.isclose(x, ROAD_END_X_M):
            return surface
    return "wet_gravel"


def puddle_for_cell(x: float, across: float) -> bool:
    for patch in PUDDLES:
        nx = (x - patch["x"]) / patch["rx"]
        angle = math.atan2(across, max(abs(x - patch["x"]), .01))
        irregular = 1.0 + .09 * math.sin(4.0 * angle + patch["phase"])
        ny = across / patch["ry"]
        if nx * nx + ny * ny < irregular * irregular:
            return True
    return False


def write_road_meshes(height: np.ndarray) -> dict[str, int]:
    xs = np.arange(ROAD_START_X_M, ROAD_END_X_M + GRID_STEP_M * .5, GRID_STEP_M)
    across = np.arange(-ROAD_HALF_WIDTH_M, ROAD_HALF_WIDTH_M + .001, .4)
    vertices = []
    uvs = []
    zgrid = []
    across_grid = []
    for x in xs:
        y_center = forest_route_y(float(x))
        dx = .02
        tangent = (forest_route_y(min(ROAD_END_X_M, float(x) + dx))
                   - forest_route_y(max(ROAD_START_X_M, float(x) - dx))) / (2 * dx)
        norm = math.sqrt(1.0 + tangent * tangent)
        nx, ny = -tangent / norm, 1.0 / norm
        row_z, row_across = [], []
        for offset in across:
            px = float(x) + float(offset) * nx
            py = y_center + float(offset) * ny
            base = sample_height(height, px, py)
            # Two shallow wheel ruts and subtle native mesh roughness.
            rut = .035 * math.exp(-((float(offset) - .62) / .19) ** 2)
            rut += .035 * math.exp(-((float(offset) + .62) / .19) ** 2)
            micro = .009 * math.sin(.77 * float(x) + 1.8 * float(offset))
            z = base - rut + micro
            vertices.append((px, py, z))
            uvs.append((float(x) * .23, (float(offset) + ROAD_HALF_WIDTH_M) * .48))
            row_z.append(z)
            row_across.append(float(offset))
        zgrid.append(row_z)
        across_grid.append(row_across)

    grouped: dict[str, list[tuple[int, int, int]]] = {name: [] for name in SURFACES}
    cross_count = len(across)
    puddle_triangles = 0
    for ri in range(len(xs) - 1):
        cx = (float(xs[ri]) + float(xs[ri + 1])) * .5
        for ci in range(cross_count - 1):
            lateral = (float(across[ci]) + float(across[ci + 1])) * .5
            kind = "puddle" if puddle_for_cell(cx, lateral) else surface_for_x(cx)
            a = ri * cross_count + ci + 1
            b = a + 1
            d = a + cross_count
            c = d + 1
            # x increases along the path; across increases toward the left.
            # The across axis is the second index, so reverse this triangle
            # winding to keep the surface normal pointing upward.
            grouped[kind].extend(((a, d, c), (a, c, b)))
            if kind == "puddle":
                puddle_triangles += 2

    counts = {}
    road_models.append('''  <model name="muddy_mountain_trail">
    <static>true</static>
''')
    for kind, faces in grouped.items():
        if not faces:
            continue
        name = f"trail_{kind}.obj"
        road_vertices = list(vertices)
        if kind == "puddle":
            road_vertices = [(x, y, z + .008) for x, y, z in vertices]
        write_obj(ASSET_DIR / name, road_vertices, uvs, faces)
        surface = SURFACES[kind]
        shininess = "72" if kind == "puddle" else "20"
        roughness = ".12" if kind == "puddle" else ".88"
        specular = "0.50 0.55 0.58 1" if kind == "puddle" else "0.12 0.13 0.12 1"
        road_models.append(f'''    <link name="surface_{kind}">
      <collision name="{kind}_contact"><geometry><mesh><uri>model://research_robot/worlds/mountain_forest/{name}</uri></mesh></geometry>
        <surface><friction><ode><mu>{surface['mu']:.2f}</mu><mu2>{surface['mu2']:.2f}</mu2></ode><bullet><friction>{surface['mu']:.2f}</friction><friction2>{surface['mu2']:.2f}</friction2></bullet></friction>
          <contact><ode><kp>90000</kp><kd>900</kd><max_vel>0.012</max_vel><min_depth>0.0008</min_depth></ode></contact></surface>
      </collision>
      <visual name="textured_{kind}"><geometry><mesh><uri>model://research_robot/worlds/mountain_forest/{name}</uri></mesh></geometry>
        <material><ambient>0.80 0.82 0.82 1</ambient><diffuse>0.88 0.90 0.90 1</diffuse><specular>{specular}</specular><shininess>{shininess}</shininess>
          <pbr><metal><albedo_map>model://research_robot/worlds/mountain_forest/textures/{surface['texture']}</albedo_map><roughness>{roughness}</roughness><metalness>0.0</metalness></metal></pbr>
        </material>
      </visual>
    </link>
''')
        counts[kind] = len(faces)
    road_models.append('  </model>\n')
    counts["puddle_triangles"] = puddle_triangles
    return counts


def choose_scatter(height: np.ndarray, slope: np.ndarray, count: int,
                   seed: int, min_distance: float, *, road_clearance: float,
                   spawn_clearance: float, max_slope: float):
    rng = random.Random(seed)
    result = []
    for _ in range(count * 300):
        x = rng.uniform(-56.0, 56.0)
        y = rng.uniform(-56.0, 56.0)
        if math.hypot(x, y) < spawn_clearance:
            continue
        if 0.0 <= x <= ROAD_END_X_M and abs(y - forest_route_y(x)) < road_clearance:
            continue
        col = int(round((x + WORLD_SIZE_M / 2) / GRID_STEP_M))
        row = int(round((y + WORLD_SIZE_M / 2) / GRID_STEP_M))
        col = int(np.clip(col, 0, slope.shape[1] - 1))
        row = int(np.clip(row, 0, slope.shape[0] - 1))
        ground_z = sample_height(height, x, y)
        if ground_z < -.2 or float(slope[row, col]) > max_slope:
            continue
        if any((x - item[0]) ** 2 + (y - item[1]) ** 2 < min_distance ** 2
               for item in result):
            continue
        result.append((x, y, ground_z, rng.uniform(0.0, math.tau)))
        if len(result) == count:
            break
    if len(result) < count:
        raise RuntimeError(f"Could place only {len(result)} of {count} requested props")
    return result


def make_tree_models(trees) -> str:
    pieces = []
    rng = random.Random(SEED + 30)
    foliage_colors = (
        ((.055, .12, .075), (.095, .205, .125)),
        ((.045, .105, .070), (.080, .180, .110)),
        ((.065, .14, .080), (.115, .225, .125)),
        ((.055, .13, .085), (.105, .215, .145)),
    )
    for index, (x, y, z, yaw) in enumerate(trees):
        height_scale = rng.uniform(.82, 1.30)
        trunk_len = 3.0 * height_scale
        trunk_r = rng.uniform(.10, .17) * height_scale
        total_height = 9.8 * height_scale
        base_radius = rng.uniform(1.65, 2.45) * height_scale
        palette = rng.choice(foliage_colors)
        # Three color tones break up the repeated, asymmetric branch layers.
        pieces.append(f'''  <model name="pine_{index:03d}">
    <static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose>
    <link name="tree">
      <collision name="trunk_contact"><pose>0 0 {trunk_len/2:.3f} 0 0 0</pose><geometry><cylinder><radius>{trunk_r:.3f}</radius><length>{trunk_len:.3f}</length></cylinder></geometry>
        <surface><friction><ode><mu>0.65</mu><mu2>0.55</mu2></ode></friction></surface></collision>
      <visual name="bark"><pose>0 0 {trunk_len/2:.3f} 0 0 0</pose><geometry><cylinder><radius>{trunk_r*1.08:.3f}</radius><length>{trunk_len:.3f}</length></cylinder></geometry>
        <material><ambient>0.12 0.075 0.045 1</ambient><diffuse>0.23 0.135 0.075 1</diffuse><specular>0.025 0.02 0.015 1</specular></material></visual>
''')
        layers = (
            (trunk_len + 0.95 * height_scale, 3.55 * height_scale, .90 * base_radius, palette[0]),
            (trunk_len + 1.75 * height_scale, 3.45 * height_scale, .73 * base_radius, palette[1]),
            (trunk_len + 2.52 * height_scale, 3.10 * height_scale, .56 * base_radius, palette[0]),
            (trunk_len + 3.22 * height_scale, 2.65 * height_scale, .40 * base_radius, palette[1]),
            (trunk_len + 3.80 * height_scale, 2.10 * height_scale, .25 * base_radius, palette[0]),
        )
        for layer_i, (cz, length, radius, color) in enumerate(layers):
            dx, dy = rng.uniform(-.12, .12) * height_scale, rng.uniform(-.12, .12) * height_scale
            pieces.append(f'''      <visual name="bough_{layer_i}"><pose>{dx:.3f} {dy:.3f} {cz:.3f} 0 0 {rng.uniform(-.12,.12):.3f}</pose><geometry><cone><radius>{radius:.3f}</radius><length>{length:.3f}</length></cone></geometry>
        <material><ambient>{color[0]:.3f} {color[1]:.3f} {color[2]:.3f} 1</ambient><diffuse>{color[0]*1.50:.3f} {color[1]*1.50:.3f} {color[2]*1.50:.3f} 1</diffuse><specular>0.025 0.035 0.025 1</specular></material></visual>
''')
        pieces.append('    </link>\n  </model>\n')
    return "".join(pieces)


def make_rocks(rocks) -> str:
    pieces = []
    rng = random.Random(SEED + 41)
    for index, (x, y, z, yaw) in enumerate(rocks):
        sx, sy, sz = rng.uniform(.38, .92), rng.uniform(.32, .78), rng.uniform(.20, .55)
        tone = rng.choice(((.26, .28, .29), (.34, .33, .30), (.22, .24, .25), (.40, .39, .36)))
        pieces.append(f'''  <model name="trail_rock_{index:03d}">
    <static>true</static><pose>{x:.3f} {y:.3f} {z + sz/2:.3f} {rng.uniform(-.25,.25):.3f} {rng.uniform(-.25,.25):.3f} {yaw:.3f}</pose>
    <link name="rock"><collision name="rock_contact"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
      <surface><friction><ode><mu>0.72</mu><mu2>0.62</mu2></ode></friction></surface></collision>
      <visual name="wet_stone"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry><material>
        <ambient>{tone[0]:.3f} {tone[1]:.3f} {tone[2]:.3f} 1</ambient><diffuse>{tone[0]*1.35:.3f} {tone[1]*1.35:.3f} {tone[2]*1.35:.3f} 1</diffuse><specular>0.12 0.13 0.14 1</specular><shininess>28</shininess></material></visual>
    </link>
  </model>
''')
    return "".join(pieces)


def make_shrubs(shrubs) -> str:
    pieces = []
    rng = random.Random(SEED + 57)
    for index, (x, y, z, yaw) in enumerate(shrubs):
        radius = rng.uniform(.22, .42)
        shade = rng.choice(((.075, .15, .085), (.09, .18, .095), (.10, .20, .11)))
        pieces.append(f'''  <model name="alpine_shrub_{index:03d}">
    <static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}</pose><link name="shrub">
      <collision name="shrub_contact"><pose>0 0 {radius*.60:.3f} 0 0 0</pose><geometry><sphere><radius>{radius*.72:.3f}</radius></sphere></geometry></collision>
      <visual name="leaf_cluster_a"><pose>{-radius*.52:.3f} 0 {radius*.64:.3f} 0 0 0</pose><geometry><sphere><radius>{radius*.78:.3f}</radius></sphere></geometry><material><ambient>{shade[0]:.3f} {shade[1]:.3f} {shade[2]:.3f} 1</ambient><diffuse>{shade[0]*1.7:.3f} {shade[1]*1.6:.3f} {shade[2]*1.7:.3f} 1</diffuse></material></visual>
      <visual name="leaf_cluster_b"><pose>{radius*.48:.3f} {radius*.15:.3f} {radius*.73:.3f} 0 0 0</pose><geometry><sphere><radius>{radius*.68:.3f}</radius></sphere></geometry><material><ambient>{shade[0]:.3f} {shade[1]:.3f} {shade[2]:.3f} 1</ambient><diffuse>{shade[0]*1.55:.3f} {shade[1]*1.5:.3f} {shade[2]*1.6:.3f} 1</diffuse></material></visual>
    </link></model>
''')
    return "".join(pieces)


def make_rain_emitters() -> str:
    pieces = []
    for index, (x, y, yaw) in enumerate(((12, 3, .15), (31, -2, -.3), (49, 4, .45))):
        pieces.append(f'''  <model name="mountain_rain_{index}"><static>true</static><pose>{x} {y} 14 0 0 {yaw}</pose><link name="rain">
    <particle_emitter name="rainfall" type="box"><emitting>true</emitting><size>25 22 18</size>
      <particle_size>0.018 0.22 0.018</particle_size><lifetime>1.25</lifetime><min_velocity>7</min_velocity><max_velocity>10</max_velocity>
      <scale_rate>0</scale_rate><rate>420</rate><particle_scatter_ratio>0.025</particle_scatter_ratio>
      <color_start>0.78 0.87 0.94 0.60</color_start><color_end>0.72 0.80 0.88 0.24</color_end>
      <material><ambient>0.70 0.80 0.88 0.54</ambient><diffuse>0.83 0.91 0.97 0.68</diffuse><specular>0.92 0.96 1.0 0.85</specular></material>
    </particle_emitter>
  </link></model>
''')
    return "".join(pieces)


def route_description() -> dict:
    waypoints = []
    for x in np.arange(ROAD_START_X_M, ROAD_END_X_M + .001, .5):
        x = float(x)
        surface = surface_for_x(x)
        if any(abs(x - patch["x"]) <= patch["rx"] for patch in PUDDLES):
            # Mark only the middle of the road as puddle friction; the route
            # center point goes through the physically colliding water patch.
            across_center = 0.0
            if puddle_for_cell(x, across_center):
                surface = "puddle"
        waypoints.append({"x": round(x, 3), "y": round(forest_route_y(x), 3),
                          "surface": surface, "mu": SURFACES[surface]["mu"]})
    return {
        "world_size_m": WORLD_SIZE_M,
        "route_end_x_m": ROAD_END_X_M,
        "road_half_width_m": ROAD_HALF_WIDTH_M,
        "waypoints": waypoints,
        "speed_breakers": [],
        "puddles": [{"x": patch["x"], "y": round(forest_route_y(patch["x"]), 3),
                     "length_m": patch["rx"] * 2.0} for patch in PUDDLES],
        "friction_coefficients": {name: value["mu"] for name, value in SURFACES.items()},
        "spawn": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw_rad": 0.0},
        "topics": ["/model/research_rover/odometry", "/odom/encoder", "/odom/ekf",
                   "/odom/digital_twin", "/imu/data", "/scan", "/joint_states", "/clock"],
    }


def terrain_preview(floor_texture: np.ndarray, height: np.ndarray,
                    trees, route: dict) -> np.ndarray:
    spacing = WORLD_SIZE_M / (height.shape[0] - 1)
    gy, gx = np.gradient(height, spacing, spacing)
    shade = np.clip(.86 + .30 * (-.55 * gx - .60 * gy), .48, 1.20)
    shade = cv2.resize(shade.astype(np.float32), (floor_texture.shape[1], floor_texture.shape[0]))
    color = np.uint8(np.clip(floor_texture.astype(np.float32) * shade[..., None], 0, 255))
    preview = cv2.resize(color, (720, 720), interpolation=cv2.INTER_AREA)

    def pixel(x, y):
        return (int(round((x + WORLD_SIZE_M / 2) / WORLD_SIZE_M * 719)),
                int(round((WORLD_SIZE_M / 2 - y) / WORLD_SIZE_M * 719)))

    line = np.asarray([pixel(float(p["x"]), float(p["y"]))
                       for p in route["waypoints"]], dtype=np.int32)
    cv2.polylines(preview, [line], False, (35, 37, 38), 28, cv2.LINE_AA)
    cv2.polylines(preview, [line], False, (65, 74, 79), 21, cv2.LINE_AA)
    for patch in route["puddles"]:
        cv2.ellipse(preview, pixel(patch["x"], patch["y"]), (13, 7), 0, 0, 360,
                    (135, 151, 157), -1, cv2.LINE_AA)
    rng = np.random.default_rng(SEED + 90)
    for x, y, _, _ in trees:
        px, py = pixel(x, y)
        radius = int(rng.integers(1, 3))
        cv2.circle(preview, (px, py), radius, (25, 54, 36), -1, cv2.LINE_AA)
    cv2.circle(preview, pixel(0.0, 0.0), 5, (225, 205, 156), -1, cv2.LINE_AA)
    return preview


def world_header() -> str:
    return '''<?xml version="1.0"?>
<sdf version="1.9">
<world name="research_lab">
  <gravity>0 0 -9.81</gravity>
  <physics name="wet_mountain_forest_dart" type="dart">
    <max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>1000</real_time_update_rate>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
  <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>
  <scene>
    <ambient>0.30 0.34 0.34 1</ambient><background>0.39 0.45 0.50 1</background><shadows>true</shadows>
    <fog><color>0.40 0.45 0.49 1</color><type>linear</type><start>38</start><end>145</end></fog>
  </scene>
  <light name="cloud_filtered_sun" type="directional"><pose>-20 -30 90 0 0 0</pose><cast_shadows>true</cast_shadows>
    <diffuse>0.62 0.68 0.72 1</diffuse><specular>0.20 0.22 0.24 1</specular><direction>-0.42 0.25 -0.87</direction></light>
  <model name="deep_subsoil"><static>true</static><pose>0 0 -36 0 0 0</pose><link name="subsoil">
    <collision name="subsoil_contact"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
      <surface><friction><ode><mu>0.50</mu><mu2>0.42</mu2></ode></friction></surface></collision>
  </link></model>
'''


def main() -> None:
    global terrain_models, road_models
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    (ASSET_DIR / "textures").mkdir(exist_ok=True)
    (ASSET_DIR / "mountain_forest.mtl").write_text(
        "newmtl research_surface\nKa 0.20 0.20 0.20\nKd 0.55 0.55 0.55\nKs 0.05 0.05 0.05\nNs 20\n",
        encoding="ascii",
    )
    terrain_models = []
    road_models = []

    _, height, slope, _, _, _ = make_heightmap()
    floor = make_forest_floor(height, slope)
    cv2.imwrite(str(ASSET_DIR / "textures/forest_floor.png"), floor)
    texture_specs = (
        ("dry_gravel.png", (112, 119, 126), "dry_gravel"),
        ("wet_gravel.png", (75, 84, 91), "wet_gravel"),
        ("mud.png", (48, 57, 66), "mud"),
        ("wet_rock.png", (69, 74, 80), "wet_rock"),
        ("puddle_water.png", (57, 70, 78), "puddle"),
    )
    for index, (name, color, kind) in enumerate(texture_specs):
        write_texture(ASSET_DIR / "textures" / name, color, SEED + index + 10, kind)

    terrain_face_count = write_terrain_tiles(height)
    road_face_count = write_road_meshes(height)
    trees = choose_scatter(height, slope, 360, SEED + 20, 3.45,
                           road_clearance=4.5, spawn_clearance=4.0, max_slope=39.0)
    rocks = choose_scatter(height, slope, 110, SEED + 21, 1.25,
                           road_clearance=3.1, spawn_clearance=2.0, max_slope=52.0)
    shrubs = choose_scatter(height, slope, 210, SEED + 22, .72,
                            road_clearance=3.4, spawn_clearance=2.4, max_slope=48.0)
    route = route_description()
    route_path = TERRAIN_DIR / "mountain_forest_route.json"
    route_path.write_text(json.dumps(route, indent=2) + "\n", encoding="utf-8")

    pieces = [world_header(), *terrain_models, *road_models,
              make_tree_models(trees), make_rocks(rocks), make_shrubs(shrubs),
              make_rain_emitters(), "</world>\n</sdf>\n"]
    world_path = WORLD_DIR / "wet_mountain_forest.sdf"
    world_path.write_text("".join(pieces), encoding="utf-8")

    preview = terrain_preview(floor, height, trees, route)
    cv2.imwrite(str(TERRAIN_DIR / "mountain_forest_preview.png"), preview)
    world_elevation = height + HEIGHT_ORIGIN_Z
    stats = {
        "world_size_m": WORLD_SIZE_M,
        "terrain_samples": int(height.shape[0]),
        "terrain_resolution_m": GRID_STEP_M,
        "terrain_tiles": TILE_COUNT * TILE_COUNT,
        "terrain_collision_faces": terrain_face_count,
        "road_collision_faces_by_surface": road_face_count,
        "terrain_min_elevation_m": float(world_elevation.min()),
        "terrain_max_elevation_m": float(world_elevation.max()),
        "terrain_relief_m": float(world_elevation.max() - world_elevation.min()),
        "route_length_m": float(sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"])
                                     for a, b in zip(route["waypoints"], route["waypoints"][1:]))),
        "route_end_x_m": ROAD_END_X_M,
        "road_half_width_m": ROAD_HALF_WIDTH_M,
        "pine_tree_count": len(trees),
        "collidable_rock_count": len(rocks),
        "collidable_shrub_count": len(shrubs),
        "puddle_count": len(PUDDLES),
        "friction_coefficients_mu": {name: data["mu"] for name, data in SURFACES.items()},
        "visible_and_collision_geometry_share_mesh": True,
        "terrain_source": "locally generated deterministic mountain height field; no external DEM or photograph",
    }
    (TERRAIN_DIR / "mountain_forest_stats.json").write_text(
        json.dumps(stats, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {world_path}")
    print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    main()
