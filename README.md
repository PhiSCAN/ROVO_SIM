# ROVO_SIM

Rovo simulation workspace. One script clones submodules, builds inside
`navigation2:development` container, launches DDS + Gazebo + RViz +
`rovo_fake_pico` UDP bridge.

## Setup

```bash
git clone --recurse-submodules git@github.com:phicode-robotics/ROVO_SIM.git
cd ROVO_SIM
./colcon_build.sh
./scripts/initialize_simulation_headless.sh
```

`colcon_build.sh` runs `rosdep update`, `rosdep install`, and `colcon build`
inside the `navigation2:development` container, producing `build/`,
`install/`, and `log/` in the repo root. Run it once after cloning.

Default world: `empty`.

`initialize_simulation_headless.sh` starts Gazebo server-only with EGL sensor
rendering. Select the world on this script (default: `empty`). To view the
running simulation, run
`scripts/attach_gazebo_gui.sh` on a client PC on the same network. The client
needs a Gazebo Sim version compatible with the Orin's Gazebo 11 server. Both
scripts use the Gazebo Transport partition `rovo_sim`; set `GZ_PARTITION` to
the same value on both sides if you override it. If the client has multiple
network interfaces, set `GZ_IP` to its LAN address before starting the GUI.

```bash
# On the Orin
./scripts/initialize_simulation_headless.sh terrain

# On the client PC (with Gazebo Sim installed and on the same LAN)
./scripts/attach_gazebo_gui.sh
```

## LAZ terrain

`Point cloud-001.laz` is a 272-million-point LAS 1.2 cloud, and `dem.tif` is a
0.5 m georeferenced DTM; both use WGS 84 / UTM zone 43N. The terrain world
combines class-2 LAZ ground returns with the DTM: the DEM supplies a continuous
base and fills missing returns, while the point cloud adds local ground detail.
The terrain world uses the 0.5 m mesh `lidar_terrain.stl` (about 353 MiB) for
both visual and collision geometry. A coarser 1 m mesh,
`lidar_terrain_1m.stl` (about 89 MiB), is retained for comparison. The camera
and LiDAR are configured for 30 Hz and 10 Hz respectively; actual rates depend
on the machine and world.

To regenerate it, install `laspy[lazrs]`, `numpy`, `rasterio`, `scipy`, and
`pyproj`, then run:

```bash
python3 tools/convert_laz_to_terrain.py "Point cloud-001.laz" dem.tif \
  ros2_ws/src/veera_simulator/meshes/terrain/lidar_terrain.stl --cell-size 0.5
```

Build the workspace and launch the terrain world with:

```bash
./colcon_build.sh
./scripts/initialize_simulation_headless.sh terrain
```

The converter output covers the combined valid DTM/ground-return footprint and
is centered on the DTM bounds. The terrain world spawns the robot at
`(125.446, 282.865, -11.3239)`, matching the current verified pose on a fully
meshed patch. The
converter reports any DTM/cloud vertical offset and how much it fills. Use
smaller grid spacing for more detail (at the cost of a larger/slower mesh).

## Worlds

```bash
./scripts/initialize_simulation_headless.sh empty
./scripts/initialize_simulation_headless.sh warehouse
./scripts/initialize_simulation_headless.sh pipeline
./scripts/initialize_simulation_headless.sh office
./scripts/initialize_simulation_headless.sh orchard
./scripts/initialize_simulation_headless.sh solar_farm
./scripts/initialize_simulation_headless.sh construction
./scripts/initialize_simulation_headless.sh terrain
```

For the original all-in-one behavior, use
`scripts/initialize_simulation.sh [WORLD] [MODEL]`. It opens Gazebo in the
available desktop or SSH-forwarded display, and falls back to headless mode
when `DISPLAY` is unset.

## Drive

In a separate terminal:

```bash
./initialize_teleop.sh
```

Execs into the running container, runs `teleop_twist_keyboard` publishing
TwistStamped on `/gcs_cmd_vel`.

## Enable realsense driver

```bash
rm src/realsense-ros/COLCON_IGNORE
```

## Update submodules

```bash
git submodule update --remote --merge
```
