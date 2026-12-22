# Rocky alpine simulation course

`mountain_terrain.sdf` is the default Gazebo Harmonic world for the odometry project. It contains locally generated three-dimensional terrain inspired by the open alpine character of Gardetta Pass and Campo Imperatore. It is a procedural research environment, not a surveyed elevation model of either site.

## Terrain layout

- 120 m x 120 m terrain sampled on a 481 x 481 grid at 0.25 m spacing.
- 25 adjacent 24 m x 24 m terrain tiles. Each tile has a mesh with metre-valued vertices and shared edge samples.
- A level spawn plateau, soil approach, gravel ascent, rocky saddle/pass, side slopes, and a descent into a broad valley.
- Folded ridges, drainage channels, exposed limestone and darker rock, procedural rock outcrops, and sparse dry grass material patches.
- Directional daylight and cast shadows. The mountain shape is the mesh itself; no scenery image is used as a terrain substitute.

Each tile uses the same OBJ surface mesh for rendering and collision. This keeps the displayed surface and robot contact geometry aligned. Each collision mesh has a geology-specific ODE friction pair:

| Surface | `mu` | `mu2` |
|---|---:|---:|
| Brown soil | 0.62 | 0.50 |
| Dry grass | 0.50 | 0.42 |
| Gravel | 0.48 | 0.40 |
| Loose gravel | 0.34 | 0.30 |
| Limestone | 0.72 | 0.62 |
| Dark exposed rock | 0.85 | 0.70 |

Material textures are generated locally and repeated over the terrain tiles. The embedded rock outcrops are height variations in the shared render/collision mesh. Surface friction is a simplified ODE contact model, not a set of laboratory-measured material properties.

## Robot and research compatibility

The original differential-drive rover remains unchanged: two driven wheels, original center caster, 0.36 m x 0.26 m x 0.10 m chassis, 0.05 m wheel radius, 0.30 m wheel separation, and the existing IMU and camera mounts. The world name remains `research_lab` to preserve ROS/Gazebo bridge topic names. ROS 2 Jazzy launch, odometry nodes, slip parameters, dashboard camera feed, manual control, and depth-based safe-stop decisions remain available.

The dashboard also retains `smooth_terrain.sdf` as the flat control world. Its wheel-to-body speed difference is a slip proxy; use contact-speed or ground-truth measurements for slip validation.

## Generate and launch

From the project root, regenerate the local terrain meshes, material textures, and preview with:

```bash
python3 scripts/generate_mountain_terrain.py
```

Then build and launch in ROS 2 Jazzy:

```bash
cd ros2_ws
colcon build --symlink-install
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch research_bringup sim.launch.py \
  world:=mountain_terrain.sdf headless:=false dashboard:=true \
  left_friction:=1.0 right_friction:=1.0 \
  left_slip:=0.02 right_slip:=0.02
```

Or run `bash scripts/open_terrain_demo.sh` from the project root after building. The dashboard opens at `http://127.0.0.1:8080`. Replace `mountain_terrain.sdf` with `smooth_terrain.sdf` for a flat-ground control run.

Generated mesh and material files are in `ros2_ws/src/research_robot/worlds/terrain/`; terrain summary metrics are in `mountain_stats.json`.
