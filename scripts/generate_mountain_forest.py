#!/usr/bin/env python3
"""Place optional local Alpine tree models on the generated terrain surface."""
from pathlib import Path
import math
import random
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
WORLDS = ROOT / 'ros2_ws/src/research_robot/worlds'
sys.path.insert(0, str(ROOT / 'scripts'))
from generate_mountain_terrain import make_heightmap, WORLD_SIZE_M


def main():
    _, heights, slopes = make_heightmap()
    rng = random.Random(240619)
    trees = []
    for _ in range(120000):
        x = rng.uniform(-18.6, 18.6)
        y = rng.uniform(-18.6, 18.6)
        if math.hypot(x, y) < 3.2:
            continue
        ix = round((x / WORLD_SIZE_M + 0.5) * (heights.shape[1] - 1))
        iy = round((y / WORLD_SIZE_M + 0.5) * (heights.shape[0] - 1))
        z = float(heights[iy, ix])
        if z < 0.24 or z > 3.25 or float(slopes[iy, ix]) > 34:
            continue
        if any((x - tx) ** 2 + (y - ty) ** 2 < rng.uniform(1.55, 2.55) ** 2
               for tx, ty, *_ in trees):
            continue
        kind = rng.choice(('alpine_conifer', 'alpine_conifer',
                           'alpine_conifer', 'alpine_broadleaf'))
        trees.append((x, y, z, rng.uniform(0, math.tau), kind))
        if len(trees) == 105:
            break
    if len(trees) < 70:
        raise RuntimeError(f'Only found {len(trees)} valid tree positions')

    path = WORLDS / 'mountain_terrain.sdf'
    document = ET.parse(path)
    world = document.getroot().find('world')
    for include in list(world.findall('include')):
        if (include.findtext('name') or '').startswith('mountain_tree_'):
            world.remove(include)
    for i, (x, y, z, yaw, kind) in enumerate(trees):
        include = ET.SubElement(world, 'include')
        ET.SubElement(include, 'uri').text = (
            f'model://research_robot/worlds/models/{kind}')
        ET.SubElement(include, 'name').text = f'mountain_tree_{i:03d}'
        ET.SubElement(include, 'pose').text = (
            f'{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.3f}')
    ET.indent(document, space='  ')
    document.write(path, encoding='utf-8', xml_declaration=True)
    print(f'Wrote {len(trees)} mountain trees to {path}')


if __name__ == '__main__':
    main()
